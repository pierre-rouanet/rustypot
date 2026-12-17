//! The exchanges of `exchange.rs` as the APIs with a heap have them: packets in a buffer
//! that grows, values in `Vec`s, boxed errors. Nothing here talks to the bus on its own,
//! but for the broadcast ping, whose answers have no known length.

use core::time::Duration;

use rustypot_core::{v2, Error as PacketError};

use super::exchange::{Exchange, Proto};
use super::{
    CommunicationErrorKind, DynamixelProtocolHandler, ResponseSizeError, StatusError, SyncReadError,
};
use crate::link::AsyncTransport;
use crate::noalloc::{Error, ErrorKind};
#[allow(unused_imports)]
use crate::prelude::*;
use crate::Result;

/// An [`Error`] as the APIs with a heap report it.
fn boxed(e: Error) -> Box<dyn core::error::Error> {
    let cause: Box<dyn core::error::Error> = match e.kind {
        ErrorKind::Transport(e) => Box::new(e),
        ErrorKind::ResponseSize {
            expected,
            got,
            status,
        } => ResponseSizeError {
            expected,
            got,
            status,
        }
        .boxed(),
        kind => Box::new(match kind {
            ErrorKind::Packet(PacketError::Checksum) => CommunicationErrorKind::ChecksumError,
            ErrorKind::Packet(PacketError::IncorrectId { expected, got }) => {
                CommunicationErrorKind::IncorrectId(expected, got)
            }
            ErrorKind::Packet(PacketError::AddressOutOfRange(addr)) => {
                CommunicationErrorKind::AddressOutOfRange(addr)
            }
            // What a read that stopped waiting leaves.
            ErrorKind::Packet(PacketError::Truncated) | ErrorKind::Busy | ErrorKind::Send(_) => {
                CommunicationErrorKind::TimeoutError
            }
            ErrorKind::Unsupported => CommunicationErrorKind::Unsupported,
            _ => CommunicationErrorKind::ParsingError,
        }),
    };
    match e.id {
        Some(id) => SyncReadError::boxed(id, cause),
        None => cause,
    }
}

/// The ids of the status packets in `bytes`. Anything that does not frame one (a stray
/// byte, a packet cut short, a bad checksum) is skipped a byte at a time until the next
/// header, so it costs that packet and not the ones after it.
fn status_packet_ids(proto: Proto, bytes: &[u8]) -> Vec<u8> {
    let header = proto.header_size();
    let mut ids = Vec::new();
    let mut start = 0;
    while start + header <= bytes.len() {
        let packet = proto
            .payload_size(&bytes[start..start + header])
            .ok()
            .map(|payload| bytes.len().min(start + header + payload))
            .map(|end| bytes[start..end].to_vec());
        match packet {
            Some(mut packet) => {
                let id = packet[if proto == Proto::V1 { 2 } else { 4 }];
                if proto.status(&mut packet, id).is_ok() {
                    ids.push(id);
                    start += packet.len();
                } else {
                    start += 1;
                }
            }
            None => start += 1,
        }
    }
    ids
}

impl DynamixelProtocolHandler {
    pub(crate) async fn ping_async(&self, port: &mut impl AsyncTransport, id: u8) -> Result<bool> {
        Exchange::new(self, port, &mut Vec::new())
            .ping(id)
            .await
            .map_err(boxed)
    }

    pub(crate) async fn broadcast_ping_async(
        &self,
        port: &mut impl AsyncTransport,
        window: Duration,
    ) -> Result<Vec<u8>> {
        // The broadcast id is the same on both protocols.
        let sent = Exchange::new(self, port, &mut Vec::new())
            .send_ping(v2::BROADCAST_ID)
            .await;
        let mut received = Vec::new();
        let res = match sent {
            Ok(()) => port
                .listen(window, &mut received)
                .await
                .map_err(Error::from),
            Err(e) => Err(e),
        };
        Exchange::new(self, port, &mut Vec::new())
            .post_delay()
            .await;
        res.map_err(boxed)?;
        Ok(status_packet_ids(self.proto(), &received))
    }

    pub(crate) async fn reboot_async(
        &self,
        port: &mut impl AsyncTransport,
        id: u8,
    ) -> Result<bool> {
        Exchange::new(self, port, &mut Vec::new())
            .reboot(id)
            .await
            .map_err(boxed)
    }

    pub(crate) async fn factory_reset_async(
        &self,
        port: &mut impl AsyncTransport,
        id: u8,
        conserve_id_only: bool,
        conserve_id_and_baudrate: bool,
    ) -> Result<StatusError> {
        Exchange::new(self, port, &mut Vec::new())
            .factory_reset(id, conserve_id_only, conserve_id_and_baudrate)
            .await
            .map_err(boxed)
    }

    /// Feetech's parameter reset: the factory reset instruction (0x06) of protocol v1,
    /// which keeps the id on these servos.
    #[cfg(feature = "std")]
    pub(crate) async fn reset_feetech_parameters_async(
        &self,
        port: &mut impl AsyncTransport,
        id: u8,
    ) -> Result<StatusError> {
        if self.proto() != Proto::V1 {
            return Err(Box::new(CommunicationErrorKind::Unsupported));
        }
        let mut buf = Vec::new();
        let mut exchange = Exchange::new(self, port, &mut buf);
        let res = exchange.factory_reset(id, false, false).await;
        exchange.post_delay().await;
        res.map_err(boxed)
    }

    pub(crate) async fn reset_turn_count_async(
        &self,
        port: &mut impl AsyncTransport,
        id: u8,
    ) -> Result<StatusError> {
        Exchange::new(self, port, &mut Vec::new())
            .reset_turn_count(id)
            .await
            .map_err(boxed)
    }

    pub(crate) async fn read_with_error_async(
        &self,
        port: &mut impl AsyncTransport,
        id: u8,
        addr: u16,
        length: u8,
    ) -> Result<(Vec<u8>, StatusError)> {
        Exchange::new(self, port, &mut Vec::new())
            .read(id, addr, length.into())
            .await
            .map(|(data, error)| (data.to_vec(), error))
            .map_err(boxed)
    }

    pub(crate) async fn write_with_error_async(
        &self,
        port: &mut impl AsyncTransport,
        id: u8,
        addr: u16,
        data: &[u8],
    ) -> Result<StatusError> {
        Exchange::new(self, port, &mut Vec::new())
            .write(id, addr, data)
            .await
            .map(|(_, error)| error)
            .map_err(boxed)
    }

    pub(crate) async fn write_fb_async(
        &self,
        port: &mut impl AsyncTransport,
        id: u8,
        addr: u16,
        data: &[u8],
    ) -> Result<Vec<u8>> {
        if self.proto() == Proto::V2 {
            return Err(Box::new(CommunicationErrorKind::Unsupported));
        }
        Exchange::new(self, port, &mut Vec::new())
            .write(id, addr, data)
            .await
            .map(|(feedback, _)| feedback.to_vec())
            .map_err(boxed)
    }

    pub(crate) async fn sync_read_with_error_async(
        &self,
        port: &mut impl AsyncTransport,
        ids: &[u8],
        addr: u16,
        length: u8,
    ) -> Result<Vec<(Vec<u8>, StatusError)>> {
        let mut values = Vec::with_capacity(ids.len());
        Exchange::new(self, port, &mut Vec::new())
            .sync_read(ids, addr, length.into(), |_, data, error| {
                values.push((data.to_vec(), error))
            })
            .await
            .map_err(boxed)?;
        Ok(values)
    }

    pub(crate) async fn fast_sync_read_async(
        &self,
        port: &mut impl AsyncTransport,
        ids: &[u8],
        addr: u16,
        length: u8,
    ) -> Result<Vec<Vec<u8>>> {
        let mut values = Vec::with_capacity(ids.len());
        Exchange::new(self, port, &mut Vec::new())
            .fast_sync_read(ids, addr, length.into(), |_, data, _| {
                values.push(data.to_vec())
            })
            .await
            .map_err(boxed)?;
        Ok(values)
    }

    pub(crate) async fn sync_write_async(
        &self,
        port: &mut impl AsyncTransport,
        ids: &[u8],
        addr: u16,
        data: &[Vec<u8>],
    ) -> Result<()> {
        Exchange::new(self, port, &mut Vec::new())
            .sync_write(ids, addr, data)
            .await
            .map_err(boxed)
    }
}
