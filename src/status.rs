use core::fmt;

#[cfg(feature = "alloc")]
use crate::prelude::*;
#[cfg(feature = "alloc")]
use crate::DynamixelErrorV1;

/// The error field of a status packet.
///
/// A motor can answer a request it could serve while still reporting a fault, so this
/// travels beside the data rather than in place of it. The byte is kept raw because its
/// layout depends on the protocol; the accessors below name the two readings.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StatusError(u8);

impl StatusError {
    /// Wrap a status packet's error byte.
    pub fn new(byte: u8) -> Self {
        StatusError(byte)
    }

    /// The byte as it arrived.
    pub fn byte(self) -> u8 {
        self.0
    }

    /// Whether the motor reported nothing at all.
    pub fn is_ok(self) -> bool {
        self.0 == 0
    }

    /// Protocol v1 reading: the conditions the motor is reporting.
    ///
    /// On v1 the byte is a bitfield of motor conditions, so several can be set at once.
    /// Meaningless on a v2 motor, where the same bits mean something else entirely.
    #[cfg(feature = "alloc")]
    pub fn v1_conditions(self) -> Vec<DynamixelErrorV1> {
        DynamixelErrorV1::from_byte(self.0)
    }

    /// Protocol v2 reading: the instruction error number, 0 when there is none.
    ///
    /// On v2 bits 0-6 are a number, not a bitfield: 1 Result Fail, 2 Instruction Error,
    /// 3 CRC Error, 4 Data Range Error, 5 Data Length Error, 6 Data Limit Error,
    /// 7 Access Error.
    pub fn v2_instruction_error(self) -> u8 {
        self.0 & 0x7F
    }

    /// Protocol v2 reading: the alert bit.
    ///
    /// Set means a hardware fault is latched, and says nothing about which one -- that
    /// lives in the motor's Hardware Error Status register.
    pub fn v2_alert(self) -> bool {
        self.0 & 0x80 != 0
    }
}

impl fmt::Display for StatusError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        if self.is_ok() {
            write!(f, "no error")
        } else {
            write!(f, "status error 0x{:02X}", self.0)
        }
    }
}
