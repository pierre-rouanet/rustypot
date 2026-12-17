//! What works without a heap, and the errors it reports.
//!
//! Every exchange with the motors needs no heap. Two controllers per servo expose them as
//! they are: the async one, in the servo's `asynch` module, and the blocking one over it, in
//! its `noalloc` module. With `default-features = false` nothing links an allocator; the
//! `alloc` feature then adds what returns `Vec`s (scanning, registers by name), and `std`
//! the blocking controllers over a serial port.
//!
//! The method names are the same everywhere:
//!
//! | `std` controller | `noalloc` controller |
//! |---|---|
//! | `read_x(1)?[0]` | the same: a `[T; 1]` (async: the value itself) |
//! | `sync_read_x(&[1, 2])?`, a `Vec<T>` | the same, a `[T; 2]` |
//! | `sync_read_x(ids)?`, `ids` a slice | `sync_read_x_into(ids, &mut values)?` |
//! | `write_x(1, v)?`, `sync_write_x(&ids, &vs)?` | the same |
//!
//! They talk over an [`AsyncTransport`]. The blocking one polls it until it is done, so a
//! UART that is polled implements it with functions that just do not await.
//!
//! ```no_run
//! # use rustypot::noalloc::{AsyncTransport, Error};
//! # fn demo(uart: impl AsyncTransport) -> Result<(), Error> {
//! use rustypot::servo::dynamixel::xl330::noalloc::Xl330Controller;
//!
//! let mut c = Xl330Controller::new(uart);
//! c.sync_write_torque_enable(&[1, 2], &[true, true])?;
//! let [a, b] = c.sync_read_present_position(&[1, 2])?;
//! c.sync_write_goal_position(&[1, 2], &[a + 0.1, b - 0.1])?;
//! # Ok(()) }
//! ```

use core::future::Future;
use core::pin::pin;
use core::task::{Context, Poll, Waker};
use core::{fmt, hint};

pub use crate::link::{AsyncTransport, TransportError};
use crate::StatusError;
pub use rustypot_core::Error as PacketError;

/// The packet buffer of a controller made with `new`. The longest packet sent or received
/// has to fit: here, a sync write or a fast sync read of 4 bytes to 15 motors at least.
pub const DEFAULT_BUFFER: usize = 128;

/// Why an exchange failed, and at which motor when a sync read can tell.
#[derive(Debug)]
pub struct Error {
    /// The motor whose answer is missing or wrong, for a sync read.
    pub id: Option<u8>,
    pub kind: ErrorKind,
}

#[derive(Debug)]
#[non_exhaustive]
pub enum ErrorKind {
    /// The link failed, or no answer came within its timeout.
    Transport(TransportError),
    /// A packet that cannot be built or is not as asked. `BufferTooSmall` means the
    /// controller needs a larger buffer.
    Packet(PacketError),
    /// The motor answered with another number of bytes than asked.
    ResponseSize {
        expected: usize,
        got: usize,
        status: StatusError,
    },
    /// A sync read or write needs one value per id.
    ValueCount { ids: usize, values: usize },
    /// The input never went quiet before an instruction.
    Busy,
    /// The instruction could not be sent.
    Send(TransportError),
    /// The protocol has no such instruction.
    Unsupported,
}

impl Error {
    /// Whether the motor did not answer in time.
    pub fn is_timeout(&self) -> bool {
        matches!(
            self.kind,
            ErrorKind::Transport(TransportError::TimedOut)
                | ErrorKind::Packet(PacketError::Truncated)
        )
    }

    pub(crate) fn at(self, id: u8) -> Self {
        Error {
            id: Some(id),
            ..self
        }
    }
}

impl From<ErrorKind> for Error {
    fn from(kind: ErrorKind) -> Self {
        Error { id: None, kind }
    }
}
impl From<TransportError> for Error {
    fn from(e: TransportError) -> Self {
        ErrorKind::Transport(e).into()
    }
}
impl From<PacketError> for Error {
    fn from(e: PacketError) -> Self {
        ErrorKind::Packet(e).into()
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        if let Some(id) = self.id {
            write!(f, "motor {id}: ")?;
        }
        match &self.kind {
            ErrorKind::Transport(e) => e.fmt(f),
            ErrorKind::Packet(e) => e.fmt(f),
            ErrorKind::ResponseSize {
                expected,
                got,
                status,
            } => write!(f, "expected {expected} bytes, got {got} ({status})"),
            ErrorKind::ValueCount { ids, values } => write!(f, "{values} values for {ids} ids"),
            ErrorKind::Send(e) => write!(f, "sending: {e}"),
            ErrorKind::Unsupported => write!(f, "Operation not supported"),
            ErrorKind::Busy => write!(f, "the bus never went quiet"),
        }
    }
}

impl core::error::Error for Error {}

/// Poll `future` until it is done.
pub fn block_on<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    let mut context = Context::from_waker(Waker::noop());
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return output;
        }
        hint::spin_loop();
    }
}

#[cfg(all(test, feature = "std"))]
mod tests;
