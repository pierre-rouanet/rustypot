//! Every exchange with the motors, written once, and without a heap.
//!
//! All the APIs end here: the controllers without a heap call it directly; the ones that
//! return `Vec`s and boxed errors go through `boxed.rs`, and the blocking ones drive it
//! with [`block_on`](crate::noalloc::block_on). So they all send the same bytes, read the
//! same way and fail the same way. Packets are built and parsed by [`rustypot_core`].

use core::time::Duration;

use rustypot_core::{v1, v2, Error as PacketError};

use super::{DynamixelProtocolHandler, ProtocolKind, CLEAR_TIMEOUT};
use crate::link::{AsyncTransport, TransportError};
use crate::noalloc::{Error, ErrorKind};
#[allow(unused_imports)]
use crate::prelude::*;
use crate::StatusError;

type Result<T> = core::result::Result<T, Error>;

/// Where a packet is built, then its answer read.
pub(crate) trait Buffer {
    /// At least `n` bytes, or `BufferTooSmall`.
    fn at_least(&mut self, n: usize) -> core::result::Result<&mut [u8], PacketError>;
}

impl<const N: usize> Buffer for [u8; N] {
    fn at_least(&mut self, n: usize) -> core::result::Result<&mut [u8], PacketError> {
        if n > N {
            return Err(PacketError::BufferTooSmall);
        }
        Ok(self)
    }
}

#[cfg(feature = "alloc")]
impl Buffer for Vec<u8> {
    fn at_least(&mut self, n: usize) -> core::result::Result<&mut [u8], PacketError> {
        // A v2 packet is at most 64 KiB, stuffed.
        if n > 1 << 18 {
            return Err(PacketError::BufferTooSmall);
        }
        if self.len() < n {
            self.resize(n.max(256), 0);
        }
        Ok(self)
    }
}

/// Build a packet with `write`, in a buffer grown until it fits if it can grow.
fn encode(
    buf: &mut impl Buffer,
    mut write: impl FnMut(&mut [u8]) -> core::result::Result<usize, PacketError>,
) -> Result<usize> {
    let mut size = 0;
    loop {
        let bytes = buf.at_least(size)?;
        size = (bytes.len() * 4).max(1);
        match write(bytes) {
            Err(PacketError::BufferTooSmall) => {}
            res => return Ok(res?),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Proto {
    V1,
    V2,
}

impl Proto {
    pub(super) fn header_size(self) -> usize {
        match self {
            Proto::V1 => v1::HEADER_SIZE,
            Proto::V2 => v2::HEADER_SIZE,
        }
    }

    pub(super) fn payload_size(self, header: &[u8]) -> core::result::Result<usize, PacketError> {
        match self {
            Proto::V1 => v1::payload_size(header),
            Proto::V2 => v2::payload_size(header),
        }
    }

    /// The parameters and error field of the status packet `frame`, from `id`.
    pub(super) fn status(
        self,
        frame: &mut [u8],
        id: u8,
    ) -> core::result::Result<(&[u8], StatusError), PacketError> {
        match self {
            Proto::V1 => v1::parse_status(frame, id).map(|s| (s.params, s.code)),
            Proto::V2 => v2::parse_status(frame, id).map(|s| (s.params, s.error)),
        }
        .map(|(params, error)| (params, StatusError::new(error)))
    }
}

/// `length` as protocol v1 carries it.
fn short(length: u16) -> core::result::Result<u8, PacketError> {
    u8::try_from(length).map_err(|_| PacketError::TooLong)
}

const MAX_FLUSH_RETRIES: usize = 3;
const FLUSH_RETRY_DELAY: Duration = Duration::from_millis(5);

/// Send the packet in the first `n` bytes of `buf`, after dropping whatever is left of
/// earlier exchanges.
///
/// Leftovers mean an old, corrupted message: drop them and wait a little for the rest of
/// it, a few times, then give up rather than mix it with the answer to come.
async fn send(port: &mut impl AsyncTransport, buf: &mut impl Buffer, n: usize) -> Result<()> {
    let mut retries = MAX_FLUSH_RETRIES;
    while port.discard_input().await? != 0 {
        if retries == 0 {
            return Err(ErrorKind::Busy.into());
        }
        retries -= 1;
        port.delay(FLUSH_RETRY_DELAY).await;
    }
    port.write_all(&buf.at_least(n)?[..n])
        .await
        .map_err(|e| ErrorKind::Send(e).into())
}

/// One status packet off the wire from `id`: its parameters and error field.
async fn status<'a>(
    port: &mut impl AsyncTransport,
    buf: &'a mut impl Buffer,
    proto: Proto,
    id: u8,
) -> Result<(&'a [u8], StatusError)> {
    let header = proto.header_size();
    let bytes = &mut buf.at_least(header)?[..header];
    port.read_exact(bytes).await?;
    let end = header + proto.payload_size(bytes)?;
    let frame = &mut buf.at_least(end)?[..end];
    port.read_exact(&mut frame[header..]).await?;
    Ok(proto.status(frame, id)?)
}

/// `answer`, which must carry `length` bytes: see [`ResponseSize`](ErrorKind::ResponseSize).
fn sized((data, status): (&[u8], StatusError), length: u16) -> Result<(&[u8], StatusError)> {
    let expected = usize::from(length);
    if data.len() != expected {
        return Err(ErrorKind::ResponseSize {
            expected,
            got: data.len(),
            status,
        }
        .into());
    }
    Ok((data, status))
}

/// Fill `data` unless the link times out first: how many bytes came.
async fn read_until_timeout(port: &mut impl AsyncTransport, data: &mut [u8]) -> Result<usize> {
    let mut filled = 0;
    while filled < data.len() {
        match port.read(&mut data[filled..]).await {
            Ok(0) | Err(TransportError::TimedOut) => break,
            Ok(n) => filled += n,
            Err(e) => return Err(e.into()),
        }
    }
    Ok(filled)
}

/// The exchanges of a handler over a link, each packet in `buf`.
pub(crate) struct Exchange<'a, T, B> {
    dph: &'a DynamixelProtocolHandler,
    port: &'a mut T,
    buf: &'a mut B,
}

impl<'a, T: AsyncTransport, B: Buffer> Exchange<'a, T, B> {
    pub(crate) fn new(dph: &'a DynamixelProtocolHandler, port: &'a mut T, buf: &'a mut B) -> Self {
        Exchange { dph, port, buf }
    }

    /// Leave the configured gap on the bus after a transaction, whether or not it
    /// succeeded: a transaction that timed out has used the bus just the same.
    pub(super) async fn post_delay(&mut self) {
        if let Some(delay) = self.dph.post_delay {
            self.port.delay(delay).await;
        }
    }

    /// Send a ping, to one motor or to all.
    pub(super) async fn send_ping(&mut self, id: u8) -> Result<()> {
        let n = match self.dph.proto() {
            Proto::V1 => encode(self.buf, |b| v1::ping(b, id)),
            Proto::V2 => encode(self.buf, |b| v2::ping(b, id)),
        }?;
        send(self.port, self.buf, n).await
    }

    pub(crate) async fn ping(&mut self, id: u8) -> Result<bool> {
        self.send_ping(id).await?;
        Ok(status(self.port, self.buf, self.dph.proto(), id)
            .await
            .is_ok())
    }

    pub(crate) async fn reboot(&mut self, id: u8) -> Result<bool> {
        let proto = self.dph.proto();
        let n = match proto {
            Proto::V1 => encode(self.buf, |b| v1::reboot(b, id)),
            Proto::V2 => encode(self.buf, |b| v2::reboot(b, id)),
        }?;
        send(self.port, self.buf, n).await?;
        Ok(status(self.port, self.buf, proto, id).await.is_ok())
    }

    pub(crate) async fn factory_reset(
        &mut self,
        id: u8,
        conserve_id_only: bool,
        conserve_id_and_baudrate: bool,
    ) -> Result<StatusError> {
        let proto = self.dph.proto();
        let n = match proto {
            Proto::V1 if conserve_id_only || conserve_id_and_baudrate => {
                return Err(ErrorKind::Unsupported.into())
            }
            Proto::V1 => encode(self.buf, |b| v1::factory_reset(b, id)),
            Proto::V2 => {
                // See https://emanual.robotis.com/docs/en/dxl/protocol2/
                let keep = match (conserve_id_only, conserve_id_and_baudrate) {
                    (false, false) => 0xFF,
                    (true, false) => 0x01,
                    (_, true) => 0x02,
                };
                encode(self.buf, |b| v2::factory_reset(b, id, keep))
            }
        }?;
        send(self.port, self.buf, n).await?;
        Ok(status(self.port, self.buf, proto, id).await?.1)
    }

    pub(crate) async fn reset_turn_count(&mut self, id: u8) -> Result<StatusError> {
        let proto = self.dph.proto();
        let n = match proto {
            Proto::V1 => encode(self.buf, |b| v1::reset_turn_count(b, id)),
            Proto::V2 => encode(self.buf, |b| v2::clear_multi_turn(b, id)),
        }?;
        // On v2 the clear can take a while: wait longer, then put the timeout back.
        let timeout = self.port.timeout();
        let res = async {
            if proto == Proto::V2 {
                self.port.set_timeout(timeout.max(CLEAR_TIMEOUT))?;
            }
            send(self.port, self.buf, n).await?;
            Ok(status(self.port, self.buf, proto, id).await?.1)
        }
        .await;
        if proto == Proto::V2 {
            self.port.set_timeout(timeout)?;
        }
        self.post_delay().await;
        res
    }

    /// Send the `n` bytes of the buffer to motor `id` and read its answer.
    async fn request(&mut self, proto: Proto, id: u8, n: usize) -> Result<(&[u8], StatusError)> {
        let res = match send(self.port, self.buf, n).await {
            Ok(()) => status(self.port, self.buf, proto, id).await,
            Err(e) => Err(e),
        };
        // Not `post_delay`: `res` borrows the buffer.
        if let Some(delay) = self.dph.post_delay {
            self.port.delay(delay).await;
        }
        res
    }

    /// The `length` bytes at `addr` of motor `id`, and its error field.
    pub(crate) async fn read(
        &mut self,
        id: u8,
        addr: u16,
        length: u16,
    ) -> Result<(&[u8], StatusError)> {
        let proto = self.dph.proto();
        let n = match proto {
            Proto::V1 => encode(self.buf, |b| v1::read(b, id, addr, short(length)?)),
            Proto::V2 => encode(self.buf, |b| v2::read(b, id, addr, length)),
        }?;
        sized(self.request(proto, id, n).await?, length)
    }

    /// Write `data` at `addr` of motor `id`: the parameters of its status packet (Feetech
    /// feedback), and its error field.
    pub(crate) async fn write(
        &mut self,
        id: u8,
        addr: u16,
        data: &[u8],
    ) -> Result<(&[u8], StatusError)> {
        let proto = self.dph.proto();
        let n = match proto {
            Proto::V1 => encode(self.buf, |b| v1::write(b, id, addr, data)),
            Proto::V2 => encode(self.buf, |b| v2::write(b, id, addr, data)),
        }?;
        self.request(proto, id, n).await
    }

    /// Write one item of `data` at `addr` of each of `ids`, in one instruction.
    pub(crate) async fn sync_write<I>(&mut self, ids: &[u8], addr: u16, data: I) -> Result<()>
    where
        I: IntoIterator<Item: AsRef<[u8]>> + Clone,
    {
        let n = match self.dph.proto() {
            Proto::V1 => encode(self.buf, |b| v1::sync_write(b, ids, addr, data.clone())),
            Proto::V2 => encode(self.buf, |b| v2::sync_write(b, ids, addr, data.clone())),
        }?;
        let res = send(self.port, self.buf, n).await;
        self.post_delay().await;
        res
    }

    /// The `length` bytes at `addr` of each of `ids`, given to `each` in that order with
    /// the motor's index and error field. A fast sync read when the handler says so. A
    /// failure names its motor.
    pub(crate) async fn sync_read(
        &mut self,
        ids: &[u8],
        addr: u16,
        length: u16,
        each: impl FnMut(usize, &[u8], StatusError),
    ) -> Result<()> {
        if self.dph.fast_sync_read_enabled() {
            return self.fast_sync_read(ids, addr, length, each).await;
        }
        let res = self.plain_sync_read(ids, addr, length, each).await;
        self.post_delay().await;
        res
    }

    /// One status packet per motor.
    async fn plain_sync_read(
        &mut self,
        ids: &[u8],
        addr: u16,
        length: u16,
        mut each: impl FnMut(usize, &[u8], StatusError),
    ) -> Result<()> {
        let proto = self.dph.proto();
        let n = match proto {
            Proto::V1 => encode(self.buf, |b| v1::sync_read(b, ids, addr, short(length)?)),
            Proto::V2 => encode(self.buf, |b| v2::sync_read(b, ids, addr, length)),
        }?;
        send(self.port, self.buf, n).await?;
        for (i, &id) in ids.iter().enumerate() {
            let (data, error) = status(self.port, self.buf, proto, id)
                .await
                .and_then(|answer| sized(answer, length))
                .map_err(|e| e.at(id))?;
            each(i, data, error);
        }
        Ok(())
    }

    /// One status packet for all the motors (protocol v2, instruction 0x8A).
    pub(crate) async fn fast_sync_read(
        &mut self,
        ids: &[u8],
        addr: u16,
        length: u16,
        each: impl FnMut(usize, &[u8], StatusError),
    ) -> Result<()> {
        // Protocol v1 never reaches the bus, so it has no gap to leave.
        if self.dph.proto() == Proto::V1 {
            return Err(ErrorKind::Unsupported.into());
        }
        let res = self.one_packet_sync_read(ids, addr, length, each).await;
        self.post_delay().await;
        res
    }

    /// A short packet is not an error here but what says which motor did not answer: the
    /// parser finds where it stops.
    async fn one_packet_sync_read(
        &mut self,
        ids: &[u8],
        addr: u16,
        length: u16,
        mut each: impl FnMut(usize, &[u8], StatusError),
    ) -> Result<()> {
        let n = encode(self.buf, |b| v2::fast_sync_read(b, ids, addr, length))?;
        send(self.port, self.buf, n).await?;
        let header = &mut self.buf.at_least(v2::HEADER_SIZE)?[..v2::HEADER_SIZE];
        let mut got = read_until_timeout(self.port, header).await?;
        if got == v2::HEADER_SIZE {
            if let Ok(payload) = v2::payload_size(header) {
                let end = got + payload;
                let frame = &mut self.buf.at_least(end)?[got..end];
                got += read_until_timeout(self.port, frame).await?;
            }
        }
        v2::parse_fast_sync_status(
            &self.buf.at_least(got)?[..got],
            ids,
            length,
            |i, error, data| each(i, data, StatusError::new(error)),
        )
        .map_err(|e| Error {
            id: e.index.and_then(|i| ids.get(i).copied()),
            kind: ErrorKind::Packet(e.error),
        })
    }
}

/// What the controllers without a heap call: registers as arrays of `S` bytes.
impl<T: AsyncTransport, B: Buffer> Exchange<'_, T, B> {
    pub(crate) async fn read_into(
        &mut self,
        id: u8,
        addr: u16,
        data: &mut [u8],
    ) -> Result<StatusError> {
        let length = u16::try_from(data.len()).map_err(|_| PacketError::TooLong)?;
        let (bytes, status) = self.read(id, addr, length).await?;
        data.copy_from_slice(bytes);
        Ok(status)
    }

    pub(crate) async fn read_array<const S: usize>(
        &mut self,
        id: u8,
        addr: u16,
    ) -> Result<[u8; S]> {
        let mut data = [0; S];
        self.read_into(id, addr, &mut data).await?;
        Ok(data)
    }

    pub(crate) async fn sync_read_array<V, const S: usize, const K: usize>(
        &mut self,
        ids: &[u8; K],
        addr: u16,
        from_bytes: impl Fn([u8; S]) -> V,
    ) -> Result<[V; K]> {
        let mut raw = [[0; S]; K];
        self.sync_read(ids, addr, S as u16, |i, bytes, _| {
            raw[i].copy_from_slice(bytes)
        })
        .await?;
        Ok(raw.map(from_bytes))
    }

    /// `values` is not whole after an error.
    pub(crate) async fn sync_read_into<V, const S: usize>(
        &mut self,
        ids: &[u8],
        addr: u16,
        values: &mut [V],
        from_bytes: impl Fn([u8; S]) -> V,
    ) -> Result<()> {
        paired(ids.len(), values.len())?;
        self.sync_read(ids, addr, S as u16, |i, bytes, _| {
            let mut data = [0; S];
            data.copy_from_slice(bytes);
            values[i] = from_bytes(data)
        })
        .await
    }

    pub(crate) async fn sync_write_values<V, const S: usize>(
        &mut self,
        ids: &[u8],
        addr: u16,
        values: &[V],
        to_bytes: impl Fn(&V) -> [u8; S] + Copy,
    ) -> Result<()> {
        paired(ids.len(), values.len())?;
        self.sync_write(ids, addr, values.iter().map(to_bytes))
            .await
    }
}

fn paired(ids: usize, values: usize) -> Result<()> {
    if ids != values {
        return Err(ErrorKind::ValueCount { ids, values }.into());
    }
    Ok(())
}

impl DynamixelProtocolHandler {
    pub(super) fn proto(&self) -> Proto {
        match self.protocol {
            ProtocolKind::V1(_) => Proto::V1,
            ProtocolKind::V2(..) => Proto::V2,
        }
    }
}
