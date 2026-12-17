//! The controllers without a heap against the ones with: the same calls, the same answers
//! from the bus, and the two must send the same bytes and give the same values.

use core::time::Duration;

use rustypot_core::{v1, v2};

use super::*;
use crate::fake_port::FakePort;
use crate::servo::dynamixel::{mx, xl330};
use crate::servo::feetech::sts3215;

/// Answers each write with the next of `answers`, a few bytes per read.
struct Link {
    answers: std::collections::VecDeque<Vec<u8>>,
    pending: std::collections::VecDeque<u8>,
    written: Vec<Vec<u8>>,
}

impl Link {
    fn new(answers: &[&[u8]]) -> Self {
        Link {
            answers: answers.iter().map(|a| a.to_vec()).collect(),
            pending: Default::default(),
            written: vec![],
        }
    }
}

impl AsyncTransport for Link {
    async fn read(&mut self, buf: &mut [u8]) -> core::result::Result<usize, TransportError> {
        let n = buf.len().min(self.pending.len()).min(3);
        if n == 0 {
            return Err(TransportError::TimedOut);
        }
        for (slot, b) in buf.iter_mut().zip(self.pending.drain(..n)) {
            *slot = b;
        }
        Ok(n)
    }
    async fn write_all(&mut self, buf: &[u8]) -> core::result::Result<(), TransportError> {
        self.written.push(buf.to_vec());
        self.pending = self.answers.pop_front().unwrap_or_default().into();
        Ok(())
    }
    async fn discard_input(&mut self) -> core::result::Result<usize, TransportError> {
        Ok(self.pending.drain(..).count())
    }
    async fn delay(&mut self, _: Duration) {}
    fn timeout(&self) -> Duration {
        Duration::ZERO
    }
    fn set_timeout(&mut self, _: Duration) -> core::result::Result<(), TransportError> {
        Ok(())
    }
}

fn v1_status(id: u8, error: u8, params: &[u8]) -> Vec<u8> {
    let mut buf = [0; 64];
    let n = v1::status(&mut buf, id, error, params).unwrap();
    buf[..n].to_vec()
}

fn v2_status(id: u8, error: u8, params: &[u8]) -> Vec<u8> {
    let mut buf = [0; 64];
    let n = v2::status(&mut buf, id, error, params).unwrap();
    buf[..n].to_vec()
}

/// Run the same expression on both controllers of a servo, and compare bytes and values.
macro_rules! same {
    ($servo:ident :: $controller:ident, $with:ident, [$($answer:expr),*], |$c:ident| $call:expr) => {{
        let answers: &[&[u8]] = &[$(&$answer),*];
        let port = FakePort::new(answers.iter().map(|a| a.to_vec()).collect());
        let written = port.written();
        let with_heap = {
            let mut $c = $servo::$controller::new().with_serial_port(Box::new(port)).$with();
            $call.unwrap()
        };
        let mut $c = $servo::noalloc::$controller::new(Link::new(answers));
        let without = $call.unwrap();
        assert_eq!(with_heap, without);
        assert_eq!(*written.lock().unwrap(), $c.transport_mut().written);
    }};
}

#[test]
fn protocol_2_says_and_reads_the_same() {
    let position = |v: i32| v.to_le_bytes();
    same!(
        xl330::Xl330Controller,
        with_protocol_v2,
        [v2_status(1, 0, &[])],
        |c| c.ping(1)
    );
    same!(
        xl330::Xl330Controller,
        with_protocol_v2,
        [v2_status(1, 0, &position(-3000))],
        |c| c.read_present_position(1)
    );
    same!(
        xl330::Xl330Controller,
        with_protocol_v2,
        [v2_status(1, 0, &position(2048))],
        |c| c.read_raw_present_position(1)
    );
    same!(
        xl330::Xl330Controller,
        with_protocol_v2,
        [v2_status(1, 0x80, &[])],
        |c| c.write_goal_position(1, 0.3)
    );
    same!(xl330::Xl330Controller, with_protocol_v2, [[]], |c| c
        .sync_write_goal_position(&[1, 2], &[0.5, -0.5]));
    same!(xl330::Xl330Controller, with_protocol_v2, [[]], |c| c
        .sync_write_torque_enable(&[1, 2], &[true, false]));
    let both = [
        v2_status(1, 0, &position(100)),
        v2_status(2, 0, &position(4000)),
    ]
    .concat();
    same!(xl330::Xl330Controller, with_protocol_v2, [both], |c| c
        .sync_read_present_position(&[1, 2]));
}

#[test]
fn stuffed_bytes_go_both_ways() {
    // FF FF FD in the value: one more byte on the wire.
    let v = i32::from_le_bytes([0xFF, 0xFF, 0xFD, 0x00]);
    same!(
        xl330::Xl330Controller,
        with_protocol_v2,
        [v2_status(1, 0, &v.to_le_bytes())],
        |c| c.read_raw_present_position(1)
    );
    same!(
        xl330::Xl330Controller,
        with_protocol_v2,
        [v2_status(1, 0, &[])],
        |c| c.write_raw_goal_position(1, v)
    );
}

#[test]
fn protocol_1_says_and_reads_the_same() {
    same!(
        mx::MxController,
        with_protocol_v1,
        [v1_status(1, 0, &[0, 8])],
        |c| c.read_present_position(1)
    );
    same!(
        mx::MxController,
        with_protocol_v1,
        [v1_status(1, 0, &[])],
        |c| c.write_goal_position(1, 1.0)
    );
    same!(sts3215::Sts3215Controller, with_protocol_v1, [[]], |c| c
        .sync_write_goal_position(&[1, 2], &[0.5, -0.5]));
    let both = [v1_status(1, 0, &[0, 8]), v1_status(2, 0, &[1, 4])].concat();
    same!(sts3215::Sts3215Controller, with_protocol_v1, [both], |c| c
        .sync_read_present_position(&[1, 2]));
}

#[test]
fn a_fast_sync_read_gives_each_motor_its_value_and_names_the_missing_one() {
    let mut answer = [0; 64];
    let mut n = v2::fast_sync_header(&mut answer, 2, 4).unwrap();
    let mut crc = rustypot_core::crc::crc16(&answer[..n]);
    for (id, v) in [(1, 2048i32), (2, 1024)] {
        let v = v.to_le_bytes();
        n += v2::fast_sync_block(&mut answer[n..], id, 0, Some(&v), 4, &mut crc).unwrap();
    }
    let mut c = xl330::noalloc::Xl330Controller::new(Link::new(&[&answer[..n], &answer[..18]]));
    c.set_fast_sync_read(true);
    assert_eq!(
        c.sync_read_raw_present_position(&[1, 2]).unwrap(),
        [2048, 1024]
    );
    let e = c.sync_read_raw_present_position(&[1, 2]).unwrap_err();
    assert_eq!((e.id, e.is_timeout()), (Some(2), true));
}

#[test]
fn a_sync_read_names_the_silent_motor() {
    let mut c = xl330::noalloc::Xl330Controller::new(Link::new(&[&v2_status(1, 0, &[0; 4])]));
    let e = c.sync_read_present_position(&[1, 2]).unwrap_err();
    assert_eq!((e.id, e.is_timeout()), (Some(2), true));
    assert_eq!(e.to_string(), "motor 2: Timeout error");
}

#[test]
fn any_number_of_ids_reads_into_a_slice() {
    let both = [v2_status(1, 0, &[0; 4]), v2_status(2, 0, &[1, 0, 0, 0])].concat();
    let mut c = xl330::noalloc::Xl330Controller::new(Link::new(&[&both]));
    let mut values = [0; 2];
    c.sync_read_raw_present_position_into(&[1, 2], &mut values)
        .unwrap();
    assert_eq!(values, [0, 1]);
    let e = c.sync_read_raw_present_position_into(&[1, 2, 3], &mut values);
    assert_eq!(e.unwrap_err().to_string(), "2 values for 3 ids");
}

#[test]
fn a_packet_too_long_for_the_buffer_is_refused_before_the_bus() {
    let mut c = xl330::noalloc::Xl330Controller::<_, 20>::with_buffer(Link::new(&[]));
    let e = c.sync_write_goal_position(&[1, 2], &[0.0; 2]).unwrap_err();
    assert!(matches!(
        e.kind,
        ErrorKind::Packet(PacketError::BufferTooSmall)
    ));
    assert!(c.transport_mut().written.is_empty());
}

#[test]
fn an_answer_of_another_size_is_an_error() {
    let mut c = xl330::noalloc::Xl330Controller::new(Link::new(&[&v2_status(1, 7, &[])]));
    let e = c.read_present_position(1).unwrap_err();
    assert_eq!(e.to_string(), "expected 4 bytes, got 0 (status error 0x07)");
}
