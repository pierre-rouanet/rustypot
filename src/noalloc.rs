//! The motor controllers without a heap.
//!
//! Each servo module has a `noalloc` module with the controller of that servo: the same
//! method names as the one that allocates, with arrays where it has `Vec`s and the
//! [`Error`] enum where it has boxed errors. It needs no feature, so a build with
//! `default-features = false` links no allocator.
//!
//! | with `alloc` | here |
//! |---|---|
//! | `read_x(1)?[0]` | the same: a `[T; 1]` (async: the value itself, as in [`asynch`](crate::asynch)) |
//! | `sync_read_x(&[1, 2])?`, a `Vec<T>` | the same, a `[T; 2]` |
//! | `sync_read_x(ids)?`, `ids` a slice | `sync_read_x_into(ids, &mut values)?` |
//! | `write_x(1, v)?`, `sync_write_x(&ids, &vs)?` | the same |
//!
//! The controllers talk over an [`AsyncTransport`]. The blocking ones poll it until it is
//! done, so a UART that is polled implements it with functions that just do not await.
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
use core::time::Duration;
use core::{fmt, hint};

use rustypot_core::{v1, v2};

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

    fn at(self, id: u8) -> Self {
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
            ErrorKind::Busy => write!(f, "the bus never went quiet"),
        }
    }
}

impl core::error::Error for Error {}

type Result<T> = core::result::Result<T, Error>;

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

const FLUSH_RETRIES: usize = 3;
const FLUSH_RETRY_DELAY: Duration = Duration::from_millis(5);

/// The exchanges of protocol `P` (1 or 2) over `T`, with every packet in one buffer of `N`
/// bytes. What the controllers are made of; it knows no register.
pub struct Bus<T, const P: u8, const N: usize> {
    transport: T,
    buf: [u8; N],
    fast_sync_read: bool,
}

/// Build a packet with the writer of protocol `$p`. Both writers have the same methods.
macro_rules! packet {
    ($p:expr, $buf:expr, $id:expr, $instruction:ident, $addr:expr, |$w:ident, $v1:ident| $body:expr) => {
        if $p == 1 {
            let mut $w = v1::Writer::new($buf, $id, v1::instruction::$instruction)?;
            $w.push(v1::address($addr)?)?;
            let $v1 = true;
            $body
            $w.finish()?
        } else {
            let mut $w = v2::Writer::new($buf, $id, v2::instruction::$instruction)?;
            $w.extend(&$addr.to_le_bytes())?;
            let $v1 = false;
            $body
            $w.finish()?
        }
    };
}

/// A length, as each protocol carries it.
macro_rules! push_length {
    ($w:ident, $v1:ident, $length:expr) => {
        if $v1 {
            $w.push(u8::try_from($length).map_err(|_| PacketError::TooLong)?)?
        } else {
            let length = u16::try_from($length).map_err(|_| PacketError::TooLong)?;
            $w.extend(&length.to_le_bytes())?
        }
    };
}

impl<T: AsyncTransport, const P: u8, const N: usize> Bus<T, P, N> {
    const HEADER: usize = if P == 1 {
        v1::HEADER_SIZE
    } else {
        v2::HEADER_SIZE
    };

    pub const fn new(transport: T) -> Self {
        Bus {
            transport,
            buf: [0; N],
            fast_sync_read: false,
        }
    }

    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.transport
    }

    pub fn into_transport(self) -> T {
        self.transport
    }

    /// Protocol 2 only: it has no effect on protocol 1.
    pub fn set_fast_sync_read(&mut self, enabled: bool) {
        self.fast_sync_read = enabled && P == 2;
    }

    /// Drop what is left of earlier exchanges, then send the first `n` bytes of the buffer.
    async fn send(&mut self, n: usize) -> Result<()> {
        let mut retries = FLUSH_RETRIES;
        while self.transport.discard_input().await? != 0 {
            if retries == 0 {
                return Err(ErrorKind::Busy.into());
            }
            retries -= 1;
            self.transport.delay(FLUSH_RETRY_DELAY).await;
        }
        Ok(self.transport.write_all(&self.buf[..n]).await?)
    }

    /// The parameters and error field of the status packet of `id`.
    async fn status(&mut self, id: u8) -> Result<(&[u8], StatusError)> {
        let header = self
            .buf
            .get_mut(..Self::HEADER)
            .ok_or(PacketError::BufferTooSmall)?;
        self.transport.read_exact(header).await?;
        let n = Self::HEADER
            + if P == 1 {
                v1::payload_size(header)?
            } else {
                v2::payload_size(header)?
            };
        let payload = self
            .buf
            .get_mut(Self::HEADER..n)
            .ok_or(PacketError::BufferTooSmall)?;
        self.transport.read_exact(payload).await?;
        let (params, error) = if P == 1 {
            let s = v1::parse_status(&self.buf[..n], id)?;
            (s.params, s.code)
        } else {
            let s = v2::parse_status(&mut self.buf[..n], id)?;
            (s.params, s.error)
        };
        Ok((params, StatusError::new(error)))
    }

    /// Whether `id` answers.
    pub async fn ping(&mut self, id: u8) -> Result<bool> {
        let n = if P == 1 {
            v1::ping(&mut self.buf, id)?
        } else {
            v2::ping(&mut self.buf, id)?
        };
        self.send(n).await?;
        Ok(self.status(id).await.is_ok())
    }

    /// Whether `id` answered that it reboots.
    pub async fn reboot(&mut self, id: u8) -> Result<bool> {
        let n = if P == 1 {
            v1::reboot(&mut self.buf, id)?
        } else {
            v2::reboot(&mut self.buf, id)?
        };
        self.send(n).await?;
        Ok(self.status(id).await.is_ok())
    }

    /// Fill `data` from address `addr` of `id`.
    pub async fn read(&mut self, id: u8, addr: u16, data: &mut [u8]) -> Result<StatusError> {
        let n = packet!(P, &mut self.buf, id, READ, addr, |w, is_v1| {
            push_length!(w, is_v1, data.len());
        });
        self.send(n).await?;
        let (params, status) = self.status(id).await?;
        sized(params, data.len(), status)?;
        data.copy_from_slice(params);
        Ok(status)
    }

    pub async fn write(&mut self, id: u8, addr: u16, data: &[u8]) -> Result<StatusError> {
        let n = packet!(P, &mut self.buf, id, WRITE, addr, |w, _v1| {
            w.extend(data)?;
        });
        self.send(n).await?;
        Ok(self.status(id).await?.1)
    }

    /// Write `to_bytes(values[i])` to `addr` of `ids[i]`, in one instruction.
    pub async fn sync_write<V, const S: usize>(
        &mut self,
        ids: &[u8],
        addr: u16,
        values: &[V],
        to_bytes: impl Fn(&V) -> [u8; S],
    ) -> Result<()> {
        paired(ids.len(), values.len())?;
        let n = packet!(
            P,
            &mut self.buf,
            v2::BROADCAST_ID,
            SYNC_WRITE,
            addr,
            |w, is_v1| {
                push_length!(w, is_v1, S);
                for (&id, value) in ids.iter().zip(values) {
                    w.push(id)?;
                    w.extend(&to_bytes(value))?;
                }
            }
        );
        self.send(n).await
    }

    /// Read `S` bytes from `addr` of each of `ids`: `each(index, bytes, status)`, in order.
    pub async fn sync_read<const S: usize>(
        &mut self,
        ids: &[u8],
        addr: u16,
        mut each: impl FnMut(usize, [u8; S], StatusError),
    ) -> Result<()> {
        if P == 2 && self.fast_sync_read {
            return self.fast_sync_read(ids, addr, each).await;
        }
        let n = packet!(
            P,
            &mut self.buf,
            v2::BROADCAST_ID,
            SYNC_READ,
            addr,
            |w, is_v1| {
                push_length!(w, is_v1, S);
                w.extend(ids)?;
            }
        );
        self.send(n).await?;
        for (i, &id) in ids.iter().enumerate() {
            let (params, status) = self.status(id).await.map_err(|e| e.at(id))?;
            let bytes = sized(params, S, status).map_err(|e| e.at(id))?;
            each(i, array(bytes), status);
        }
        Ok(())
    }

    async fn fast_sync_read<const S: usize>(
        &mut self,
        ids: &[u8],
        addr: u16,
        mut each: impl FnMut(usize, [u8; S], StatusError),
    ) -> Result<()> {
        let length = u16::try_from(S).map_err(|_| PacketError::TooLong)?;
        let n = v2::fast_sync_read(&mut self.buf, ids, addr, length)?;
        let size = v2::FAST_SYNC_HEADER_SIZE + ids.len() * (S + 4);
        if size > N {
            return Err(PacketError::BufferTooSmall.into());
        }
        self.send(n).await?;
        // A short answer is not an error yet: the parser says at which motor it stops.
        let mut got = 0;
        while got < size {
            match self.transport.read(&mut self.buf[got..size]).await {
                Ok(0) | Err(TransportError::TimedOut) => break,
                Ok(n) => got += n,
                Err(e) => return Err(e.into()),
            }
        }
        v2::parse_fast_sync_status(&self.buf[..got], ids, length, |i, error, bytes| {
            each(i, array(bytes), StatusError::new(error))
        })
        .map_err(|e| Error {
            id: e.index.and_then(|i| ids.get(i).copied()),
            kind: ErrorKind::Packet(e.error),
        })
    }

    /// One value per id, for an array of ids.
    #[doc(hidden)]
    pub async fn sync_read_array<V, const S: usize, const K: usize>(
        &mut self,
        ids: &[u8; K],
        addr: u16,
        from_bytes: impl Fn([u8; S]) -> V,
    ) -> Result<[V; K]> {
        let mut raw = [[0; S]; K];
        self.sync_read(ids, addr, |i, bytes, _| raw[i] = bytes)
            .await?;
        Ok(raw.map(from_bytes))
    }

    /// One value per id, for any number of ids. `out` is not whole after an error.
    #[doc(hidden)]
    pub async fn sync_read_into<V, const S: usize>(
        &mut self,
        ids: &[u8],
        addr: u16,
        out: &mut [V],
        from_bytes: impl Fn([u8; S]) -> V,
    ) -> Result<()> {
        paired(ids.len(), out.len())?;
        self.sync_read(ids, addr, |i, bytes, _| out[i] = from_bytes(bytes))
            .await
    }

    #[doc(hidden)]
    pub async fn read_array<const S: usize>(&mut self, id: u8, addr: u16) -> Result<[u8; S]> {
        let mut data = [0; S];
        self.read(id, addr, &mut data).await?;
        Ok(data)
    }
}

fn paired(ids: usize, values: usize) -> Result<()> {
    if ids != values {
        return Err(ErrorKind::ValueCount { ids, values }.into());
    }
    Ok(())
}

fn sized(params: &[u8], expected: usize, status: StatusError) -> Result<&[u8]> {
    if params.len() != expected {
        return Err(ErrorKind::ResponseSize {
            expected,
            got: params.len(),
            status,
        }
        .into());
    }
    Ok(params)
}

/// `bytes`, whose length was checked.
fn array<const S: usize>(bytes: &[u8]) -> [u8; S] {
    let mut out = [0; S];
    out.copy_from_slice(bytes);
    out
}

/// Generates `pub mod noalloc` for a servo. Invoked by `generate_servo!`.
#[doc(hidden)]
#[macro_export]
macro_rules! generate_servo_noalloc {
    // The register types of the Orbitas allocate to be written.
    (Orbita2dFoc, $($rest:tt)+) => {};
    (Orbita2dPoulpe, $($rest:tt)+) => {};
    (Orbita3dFoc, $($rest:tt)+) => {};
    (Orbita3dPoulpe, $($rest:tt)+) => {};
    ($servo_name:ident, $protocol:ident,
     $(($reg_name:ident, $reg_access:ident, $reg_addr:expr, $reg_type:ty, $conv:ident)),+ $(,)?
    ) => {
        paste::paste! {
            /// This servo's controllers without a heap, see [`rustypot::noalloc`]($crate::noalloc).
            pub mod noalloc {
                #[allow(unused_imports)]
                use super::*;
                use $crate::noalloc::{block_on, AsyncTransport, Error, DEFAULT_BUFFER};

                #[doc = concat!("Blocking controller of ", stringify!($servo_name), " motors, without a heap. `N` bytes hold the longest packet.")]
                pub struct [<$servo_name:camel Controller>]<T, const N: usize = DEFAULT_BUFFER>(
                    asynch::[<$servo_name:camel Controller>]<T, N>,
                );

                impl<T: AsyncTransport> [<$servo_name:camel Controller>]<T> {
                    /// A controller talking over `transport`.
                    pub const fn new(transport: T) -> Self {
                        Self::with_buffer(transport)
                    }
                }

                impl<T: AsyncTransport, const N: usize> [<$servo_name:camel Controller>]<T, N> {
                    /// The same with a packet buffer of `N` bytes.
                    pub const fn with_buffer(transport: T) -> Self {
                        Self(asynch::[<$servo_name:camel Controller>]::with_buffer(transport))
                    }

                    /// The link to the bus.
                    pub fn transport_mut(&mut self) -> &mut T {
                        self.0.transport_mut()
                    }

                    /// Turn the fast sync read routing of the `sync_read_*` methods on or
                    /// off (protocol 2 only).
                    pub fn set_fast_sync_read(&mut self, enabled: bool) {
                        self.0.set_fast_sync_read(enabled)
                    }

                    /// Ping motor `id`: whether it answered.
                    pub fn ping(&mut self, id: u8) -> Result<bool, Error> {
                        block_on(self.0.ping(id))
                    }

                    /// Reboot motor `id`: whether it answered.
                    pub fn reboot(&mut self, id: u8) -> Result<bool, Error> {
                        block_on(self.0.reboot(id))
                    }

                    /// Fill `data` from address `addr` of motor `id`.
                    pub fn read_raw_data(&mut self, id: u8, addr: u16, data: &mut [u8]) -> Result<$crate::StatusError, Error> {
                        block_on(self.0.read_raw_data(id, addr, data))
                    }

                    /// Write `data` to address `addr` of motor `id`.
                    pub fn write_raw_data(&mut self, id: u8, addr: u16, data: &[u8]) -> Result<$crate::StatusError, Error> {
                        block_on(self.0.write_raw_data(id, addr, data))
                    }
                }

                $($crate::generate_noalloc_reg!(blocking, $servo_name, $reg_name, $reg_access, $reg_addr, $reg_type, $conv);)+

                /// The async controller, see [`rustypot::noalloc`]($crate::noalloc).
                pub mod asynch {
                    #[allow(unused_imports)]
                    use super::super::*;
                    use $crate::noalloc::{AsyncTransport, Bus, Error, DEFAULT_BUFFER};

                    #[doc = concat!("Async controller of ", stringify!($servo_name), " motors, without a heap. `N` bytes hold the longest packet.")]
                    pub struct [<$servo_name:camel Controller>]<T, const N: usize = DEFAULT_BUFFER>(
                        Bus<T, { $crate::protocol_version!($protocol) }, N>,
                    );

                    impl<T: AsyncTransport> [<$servo_name:camel Controller>]<T> {
                        /// A controller talking over `transport`.
                        pub const fn new(transport: T) -> Self {
                            Self::with_buffer(transport)
                        }
                    }

                    impl<T: AsyncTransport, const N: usize> [<$servo_name:camel Controller>]<T, N> {
                        /// The same with a packet buffer of `N` bytes.
                        pub const fn with_buffer(transport: T) -> Self {
                            Self(Bus::new(transport))
                        }

                        /// The link to the bus.
                        pub fn transport_mut(&mut self) -> &mut T {
                            self.0.transport_mut()
                        }

                        /// Turn the fast sync read routing of the `sync_read_*` methods on
                        /// or off (protocol 2 only).
                        pub fn set_fast_sync_read(&mut self, enabled: bool) {
                            self.0.set_fast_sync_read(enabled)
                        }

                        /// Ping motor `id`: whether it answered.
                        pub async fn ping(&mut self, id: u8) -> Result<bool, Error> {
                            self.0.ping(id).await
                        }

                        /// Reboot motor `id`: whether it answered.
                        pub async fn reboot(&mut self, id: u8) -> Result<bool, Error> {
                            self.0.reboot(id).await
                        }

                        /// Fill `data` from address `addr` of motor `id`.
                        pub async fn read_raw_data(&mut self, id: u8, addr: u16, data: &mut [u8]) -> Result<$crate::StatusError, Error> {
                            self.0.read(id, addr, data).await
                        }

                        /// Write `data` to address `addr` of motor `id`.
                        pub async fn write_raw_data(&mut self, id: u8, addr: u16, data: &[u8]) -> Result<$crate::StatusError, Error> {
                            self.0.write(id, addr, data).await
                        }
                    }

                    $($crate::generate_noalloc_reg!(asynch, $servo_name, $reg_name, $reg_access, $reg_addr, $reg_type, $conv);)+
                }
            }
        }
    };
}

/// The accessors of one register: raw, and converted when it has a conversion.
#[doc(hidden)]
#[macro_export]
macro_rules! generate_noalloc_reg {
    ($mode:ident, $servo_name:ident, $reg_name:ident, $reg_access:ident, $reg_addr:expr, $reg_type:ty, None) => {
        $crate::generate_noalloc_access!(
            $mode, $servo_name, $reg_name, $reg_access, $reg_addr, $reg_type,
            <$reg_type>::from_le_bytes,
            |v: &$reg_type| v.to_le_bytes()
        );
    };
    ($mode:ident, $servo_name:ident, $reg_name:ident, $reg_access:ident, $reg_addr:expr, $reg_type:ty, $conv:ident) => {
        paste::paste! {
            $crate::generate_noalloc_reg!($mode, $servo_name, [<raw_ $reg_name>], $reg_access, $reg_addr, $reg_type, None);
        }
        $crate::generate_noalloc_access!(
            $mode, $servo_name, $reg_name, $reg_access, $reg_addr, <$conv as Conversion>::UsiType,
            |b| $conv::from_raw(<$reg_type>::from_le_bytes(b)),
            |v: &<$conv as Conversion>::UsiType| $conv::to_raw(*v).to_le_bytes()
        );
    };
}

#[doc(hidden)]
#[macro_export]
macro_rules! generate_noalloc_access {
    ($mode:ident, $servo_name:ident, $reg_name:ident, rw, $($rest:tt)+) => {
        $crate::generate_noalloc_access!($mode, $servo_name, $reg_name, r, $($rest)+);
        $crate::generate_noalloc_access!($mode, $servo_name, $reg_name, w, $($rest)+);
    };
    (asynch, $servo_name:ident, $reg_name:ident, r, $addr:expr, $t:ty, $from:expr, $to:expr) => {
        paste::paste! {
            impl<T: AsyncTransport, const N: usize> [<$servo_name:camel Controller>]<T, N> {
                #[doc = concat!("Read register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ")")]
                pub async fn [<read_ $reg_name>](&mut self, id: u8) -> Result<$t, Error> {
                    Ok(($from)(self.0.read_array(id, $addr).await?))
                }

                #[doc = concat!("Sync read register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ")")]
                pub async fn [<sync_read_ $reg_name>]<const K: usize>(&mut self, ids: &[u8; K]) -> Result<[$t; K], Error> {
                    self.0.sync_read_array(ids, $addr, $from).await
                }

                #[doc = concat!("Sync read register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ") into `values`, one per id")]
                pub async fn [<sync_read_ $reg_name _into>](&mut self, ids: &[u8], values: &mut [$t]) -> Result<(), Error> {
                    self.0.sync_read_into(ids, $addr, values, $from).await
                }
            }
        }
    };
    (asynch, $servo_name:ident, $reg_name:ident, w, $addr:expr, $t:ty, $from:expr, $to:expr) => {
        paste::paste! {
            impl<T: AsyncTransport, const N: usize> [<$servo_name:camel Controller>]<T, N> {
                #[doc = concat!("Write register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ")")]
                pub async fn [<write_ $reg_name>](&mut self, id: u8, value: $t) -> Result<(), Error> {
                    self.0.write(id, $addr, &($to)(&value)).await.map(|_| ())
                }

                #[doc = concat!("Sync write register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ")")]
                pub async fn [<sync_write_ $reg_name>](&mut self, ids: &[u8], values: &[$t]) -> Result<(), Error> {
                    self.0.sync_write(ids, $addr, values, $to).await
                }
            }
        }
    };
    (blocking, $servo_name:ident, $reg_name:ident, r, $addr:expr, $t:ty, $from:expr, $to:expr) => {
        paste::paste! {
            impl<T: AsyncTransport, const N: usize> [<$servo_name:camel Controller>]<T, N> {
                #[doc = concat!("Read register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ")")]
                pub fn [<read_ $reg_name>](&mut self, id: u8) -> Result<[$t; 1], Error> {
                    block_on(self.0.[<read_ $reg_name>](id)).map(|v| [v])
                }

                #[doc = concat!("Sync read register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ")")]
                pub fn [<sync_read_ $reg_name>]<const K: usize>(&mut self, ids: &[u8; K]) -> Result<[$t; K], Error> {
                    block_on(self.0.[<sync_read_ $reg_name>](ids))
                }

                #[doc = concat!("Sync read register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ") into `values`, one per id")]
                pub fn [<sync_read_ $reg_name _into>](&mut self, ids: &[u8], values: &mut [$t]) -> Result<(), Error> {
                    block_on(self.0.[<sync_read_ $reg_name _into>](ids, values))
                }
            }
        }
    };
    (blocking, $servo_name:ident, $reg_name:ident, w, $addr:expr, $t:ty, $from:expr, $to:expr) => {
        paste::paste! {
            impl<T: AsyncTransport, const N: usize> [<$servo_name:camel Controller>]<T, N> {
                #[doc = concat!("Write register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ")")]
                pub fn [<write_ $reg_name>](&mut self, id: u8, value: $t) -> Result<(), Error> {
                    block_on(self.0.[<write_ $reg_name>](id, value))
                }

                #[doc = concat!("Sync write register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ")")]
                pub fn [<sync_write_ $reg_name>](&mut self, ids: &[u8], values: &[$t]) -> Result<(), Error> {
                    block_on(self.0.[<sync_write_ $reg_name>](ids, values))
                }
            }
        }
    };
}

#[cfg(all(test, feature = "std"))]
mod tests;
