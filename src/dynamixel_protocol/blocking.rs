//! The blocking API runs the exchanges of `exchange.rs` over its [`Transport`], through a
//! link whose futures complete at once: [`block_on`] only ever polls each future once.
//! The errors of the port come out as the `io::Error`s they are, see [`run`].

use core::future::Future;
use core::pin::pin;
use core::task::{Context, Poll, Waker};
use std::io;
use std::time::{Duration, Instant};

use crate::link::{AsyncTransport, TransportError};
use crate::{Result, SyncReadError, Transport};

/// Run `future`, which never waits: every await in it is on a [`BlockingLink`], whose IO
/// is done by the time it returns.
fn block_on<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    match future
        .as_mut()
        .poll(&mut Context::from_waker(Waker::noop()))
    {
        Poll::Ready(output) => output,
        Poll::Pending => unreachable!("a blocking exchange never waits on a future"),
    }
}

/// Run the exchange `future`, and report a failure of the port as an [`io::Error`], the
/// type the blocking API has for it, where the exchanges say [`TransportError`]. The
/// error of a sync read keeps its [`SyncReadError`] around it.
pub(crate) fn run<T>(future: impl Future<Output = Result<T>>) -> Result<T> {
    block_on(future).map_err(|e| match e.downcast::<SyncReadError>() {
        Ok(e) => SyncReadError::boxed(e.id, port_error(e.cause)),
        Err(e) => port_error(e),
    })
}

/// `e` with a [`TransportError`] turned back into the [`io::Error`] it came from.
fn port_error(e: Box<dyn std::error::Error>) -> Box<dyn std::error::Error> {
    match e.downcast::<TransportError>() {
        Ok(e) => match *e {
            // Worded as serialport words it.
            TransportError::TimedOut => Box::new(io::Error::new(
                io::ErrorKind::TimedOut,
                "Operation timed out",
            )),
            TransportError::Link(e) => e,
            e @ TransportError::Io(_) => Box::new(e),
        },
        Err(e) => e,
    }
}

/// A blocking [`Transport`] seen as an [`AsyncTransport`].
pub(crate) struct BlockingLink<'a, T: Transport + ?Sized> {
    port: &'a mut T,
}

impl<'a, T: Transport + ?Sized> BlockingLink<'a, T> {
    pub(crate) fn new(port: &'a mut T) -> Self {
        BlockingLink { port }
    }
}

/// A timeout is the protocol's business (a motor that did not answer); anything else is
/// the port's, and keeps the OS error.
fn link_error(e: io::Error) -> TransportError {
    match e.kind() {
        io::ErrorKind::TimedOut => TransportError::TimedOut,
        _ => TransportError::Link(Box::new(e)),
    }
}

impl<T: Transport + ?Sized> AsyncTransport for BlockingLink<'_, T> {
    async fn read(&mut self, buf: &mut [u8]) -> core::result::Result<usize, TransportError> {
        loop {
            match self.port.read(buf) {
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                res => return res.map_err(link_error),
            }
        }
    }

    async fn write_all(&mut self, buf: &[u8]) -> core::result::Result<(), TransportError> {
        self.port.write_all(buf).map_err(link_error)
    }

    async fn read_exact(&mut self, buf: &mut [u8]) -> core::result::Result<(), TransportError> {
        self.port.read_exact(buf).map_err(link_error)
    }

    async fn discard_input(&mut self) -> core::result::Result<usize, TransportError> {
        let n = self.port.bytes_to_read().map_err(link_error)?;
        if n > 0 {
            let mut stale = vec![0u8; n];
            self.port.read_exact(&mut stale).map_err(link_error)?;
        }
        Ok(n)
    }

    async fn delay(&mut self, duration: Duration) {
        std::thread::sleep(duration);
    }

    fn timeout(&self) -> Duration {
        self.port.timeout()
    }

    fn set_timeout(&mut self, timeout: Duration) -> core::result::Result<(), TransportError> {
        self.port.set_timeout(timeout).map_err(link_error)
    }

    /// Exactly `window`, against the clock, then the port's own timeout back.
    async fn listen(
        &mut self,
        window: Duration,
        received: &mut Vec<u8>,
    ) -> core::result::Result<(), TransportError> {
        let timeout = self.port.timeout();
        let deadline = Instant::now() + window;
        let mut chunk = [0u8; 256];
        let res = loop {
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                break Ok(());
            }
            if let Err(e) = self.port.set_timeout(left) {
                break Err(link_error(e));
            }
            match self.port.read(&mut chunk) {
                Ok(0) => break Ok(()),
                Ok(n) => received.extend_from_slice(&chunk[..n]),
                Err(e) if e.kind() == io::ErrorKind::TimedOut => break Ok(()),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => break Err(link_error(e)),
            }
        };
        self.port.set_timeout(timeout).map_err(link_error)?;
        res
    }
}
