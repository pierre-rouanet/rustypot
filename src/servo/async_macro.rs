//! The controllers without a heap that `generate_servo!` makes for each servo: an async one
//! in its `asynch` module, and a blocking one over it in its `noalloc` module. They follow
//! the blocking controller over a serial port name for name; see
//! [`rustypot::noalloc`](crate::noalloc) for what differs.

/// Generates `pub mod asynch` and `pub mod noalloc` for a servo. Invoked by
/// `generate_servo!`.
#[doc(hidden)]
#[macro_export]
macro_rules! generate_servo_async {
    ($servo_name:ident, $protocol:ident,
     $(($reg_name:ident, $reg_access:ident, $reg_addr:expr, $reg_type:ty, $conv:ident)),+ $(,)?
    ) => {
        /// The async controller of this servo, over any
        /// [`AsyncTransport`]($crate::asynch::AsyncTransport). Its typed register methods
        /// need no heap.
        pub mod asynch {
            #[allow(unused_imports)]
            use super::*;
            use $crate::dynamixel_protocol::exchange::Exchange;
            use $crate::noalloc::{AsyncTransport, Error, DEFAULT_BUFFER};
            use $crate::StatusError;

            $crate::generate_async_controller!($servo_name, $protocol);
            $crate::generate_async_protocol_options!($servo_name, $protocol);
            $(
                $crate::generate_noalloc_reg!(asynch, $servo_name, $reg_name, $reg_access, $reg_addr, $reg_type, $conv);
            )+
        }

        /// The blocking controller of this servo without a heap, see
        /// [`rustypot::noalloc`]($crate::noalloc).
        pub mod noalloc {
            #[allow(unused_imports)]
            use super::*;
            use $crate::noalloc::{block_on, AsyncTransport, Error, DEFAULT_BUFFER};
            use $crate::StatusError;

            $crate::generate_noalloc_controller!($servo_name);
            $crate::generate_async_protocol_options!($servo_name, $protocol);
            $(
                $crate::generate_noalloc_reg!(blocking, $servo_name, $reg_name, $reg_access, $reg_addr, $reg_type, $conv);
            )+
        }
    };
}

#[doc(hidden)]
#[macro_export]
macro_rules! generate_async_controller {
    ($servo_name:ident, $protocol:ident) => {
        paste::paste! {
            #[doc = concat!("Async controller of ", stringify!($servo_name), " motors: a protocol handler and the link to the bus, which it owns.")]
            ///
            /// Built with the servo's protocol; [`with_protocol_handler`](Self::with_protocol_handler)
            /// swaps in another handler (a post delay, say). Pass `&mut link` to keep the
            /// link for other uses. `N` bytes hold the longest packet of the typed methods.
            pub struct [<$servo_name:camel Controller>]<T, const N: usize = DEFAULT_BUFFER> {
                dph: $crate::asynch::DynamixelProtocolHandler,
                transport: T,
                buf: [u8; N],
            }

            impl<T: AsyncTransport> [<$servo_name:camel Controller>]<T> {
                /// A controller talking over `transport`, with this servo's protocol.
                pub fn new(transport: T) -> Self {
                    Self::with_buffer(transport)
                }
            }

            impl<T: AsyncTransport, const N: usize> [<$servo_name:camel Controller>]<T, N> {
                /// The same with a packet buffer of `N` bytes.
                pub fn with_buffer(transport: T) -> Self {
                    Self {
                        dph: $crate::asynch::DynamixelProtocolHandler::of_version(
                            $crate::protocol_version!($protocol),
                        )
                        .unwrap(),
                        transport,
                        buf: [0; N],
                    }
                }

                /// Use `dph` for every exchange.
                pub fn with_protocol_handler(self, dph: $crate::asynch::DynamixelProtocolHandler) -> Self {
                    Self { dph, ..self }
                }

                /// The protocol handler.
                pub fn protocol_handler(&self) -> &$crate::asynch::DynamixelProtocolHandler {
                    &self.dph
                }

                /// The protocol handler, to change its settings.
                pub fn protocol_handler_mut(&mut self) -> &mut $crate::asynch::DynamixelProtocolHandler {
                    &mut self.dph
                }

                /// The link to the bus.
                pub fn transport_mut(&mut self) -> &mut T {
                    &mut self.transport
                }

                /// The link to the bus, back.
                pub fn into_transport(self) -> T {
                    self.transport
                }

                fn exchange(&mut self) -> Exchange<'_, T, [u8; N]> {
                    Exchange::new(&self.dph.0, &mut self.transport, &mut self.buf)
                }

                /// Ping motor `id`: whether it answered.
                pub async fn ping(&mut self, id: u8) -> Result<bool, Error> {
                    self.exchange().ping(id).await
                }

                /// Reboot motor `id`: whether it answered.
                pub async fn reboot(&mut self, id: u8) -> Result<bool, Error> {
                    self.exchange().reboot(id).await
                }

                /// Reset motor `id` to its factory settings.
                pub async fn factory_reset(
                    &mut self,
                    id: u8,
                    conserve_id_only: bool,
                    conserve_id_and_baudrate: bool,
                ) -> Result<(), Error> {
                    self.exchange()
                        .factory_reset(id, conserve_id_only, conserve_id_and_baudrate)
                        .await
                        .map(|_| ())
                }

                /// Zero the turn count of motor `id`, with its torque off, and return the
                /// status packet's error field. Check that the servo has the
                /// instruction: [`ServoInfo::supports_turn_count_reset`]($crate::servo::ServoInfo).
                pub async fn reset_turn_count(&mut self, id: u8) -> Result<StatusError, Error> {
                    self.exchange().reset_turn_count(id).await
                }

                /// Fill `data` from address `addr` of motor `id`, and return the status
                /// packet's error field.
                pub async fn read_raw_data(&mut self, id: u8, addr: u16, data: &mut [u8]) -> Result<StatusError, Error> {
                    self.exchange().read_into(id, addr, data).await
                }

                /// Write `data` to address `addr` of motor `id`, and return the status
                /// packet's error field.
                pub async fn write_raw_data(&mut self, id: u8, addr: u16, data: &[u8]) -> Result<StatusError, Error> {
                    self.exchange().write(id, addr, data).await.map(|(_, status)| status)
                }
            }

            /// Access by name, scanning and raw sync instructions, with their results in
            /// `Vec`s.
            #[cfg(feature = "alloc")]
            impl<T: AsyncTransport, const N: usize> [<$servo_name:camel Controller>]<T, N> {
                /// Read `length` raw bytes from address `addr` of every motor of `ids`.
                pub async fn sync_read_raw_data(
                    &mut self,
                    ids: &[u8],
                    addr: u16,
                    length: u8,
                ) -> $crate::Result<Vec<Vec<u8>>> {
                    self.dph.sync_read(&mut self.transport, ids, addr, length).await
                }

                /// Same as [`sync_read_raw_data`](Self::sync_read_raw_data), plus each motor's error field.
                pub async fn sync_read_raw_data_with_error(
                    &mut self,
                    ids: &[u8],
                    addr: u16,
                    length: u8,
                ) -> $crate::Result<Vec<(Vec<u8>, $crate::StatusError)>> {
                    self.dph.sync_read_with_error(&mut self.transport, ids, addr, length).await
                }

                /// Read register `name` of motor `id` as an integer, decoded through
                /// this servo's [`DEFINITION`](super::DEFINITION).
                pub async fn read_register(&mut self, id: u8, name: &str) -> $crate::Result<i64> {
                    $crate::asynch::definition::read_register(&super::DEFINITION, &self.dph, &mut self.transport, id, name).await
                }

                /// Same as [`read_register`](Self::read_register), plus the status packet's error field.
                pub async fn read_register_with_error(
                    &mut self,
                    id: u8,
                    name: &str,
                ) -> $crate::Result<(i64, $crate::StatusError)> {
                    $crate::asynch::definition::read_register_with_error(&super::DEFINITION, &self.dph, &mut self.transport, id, name).await
                }

                /// Write `value` to register `name` of motor `id`, laid out through this
                /// servo's [`DEFINITION`](super::DEFINITION).
                pub async fn write_register(&mut self, id: u8, name: &str, value: i64) -> $crate::Result<()> {
                    $crate::asynch::definition::write_register(&super::DEFINITION, &self.dph, &mut self.transport, id, name, value).await
                }

                /// Same as [`write_register`](Self::write_register), plus the status packet's error field.
                pub async fn write_register_with_error(
                    &mut self,
                    id: u8,
                    name: &str,
                    value: i64,
                ) -> $crate::Result<$crate::StatusError> {
                    $crate::asynch::definition::write_register_with_error(&super::DEFINITION, &self.dph, &mut self.transport, id, name, value).await
                }

                /// Sync read register `name` from `ids`, decoded like [`read_register`](Self::read_register).
                pub async fn sync_read_register(&mut self, ids: &[u8], name: &str) -> $crate::Result<Vec<i64>> {
                    $crate::asynch::definition::sync_read_register(&self.dph, &mut self.transport, &super::DEFINITION.motors(ids), name).await
                }

                /// Same as [`sync_read_register`](Self::sync_read_register), plus each motor's error field.
                pub async fn sync_read_register_with_error(
                    &mut self,
                    ids: &[u8],
                    name: &str,
                ) -> $crate::Result<Vec<(i64, $crate::StatusError)>> {
                    $crate::asynch::definition::sync_read_register_with_error(&self.dph, &mut self.transport, &super::DEFINITION.motors(ids), name).await
                }

                /// Sync write `values` to register `name` of `ids`, one value per id.
                pub async fn sync_write_register(&mut self, ids: &[u8], name: &str, values: &[i64]) -> $crate::Result<()> {
                    $crate::asynch::definition::sync_write_register(&self.dph, &mut self.transport, &super::DEFINITION.motors(ids), name, values).await
                }

                /// Ping every motor at once (`baudrate` is the bus speed): the ids that answer.
                pub async fn broadcast_ping(&mut self, baudrate: u32) -> $crate::Result<Vec<u8>> {
                    self.dph.broadcast_ping(&mut self.transport, baudrate).await
                }

                /// Which of `ids` answer, with their model number, one read per id; see
                /// [`asynch::definition::scan`]($crate::asynch::definition::scan).
                pub async fn scan(&mut self, ids: &[u8], baudrate: u32) -> $crate::Result<alloc::collections::BTreeMap<u8, u16>> {
                    $crate::asynch::definition::scan(&super::DEFINITION, &self.dph, &mut self.transport, ids, baudrate).await
                }

                /// Which of `ids` answer, with their model number, from one broadcast ping.
                pub async fn broadcast_scan(&mut self, ids: &[u8], baudrate: u32) -> $crate::Result<alloc::collections::BTreeMap<u8, u16>> {
                    $crate::asynch::definition::broadcast_scan(&super::DEFINITION, &self.dph, &mut self.transport, ids, baudrate).await
                }

                /// Give motor `id` the id `new_id` (torque off and lock opened first).
                pub async fn change_id(&mut self, id: u8, new_id: u8) -> $crate::Result<()> {
                    $crate::asynch::definition::change_id(&super::DEFINITION, &self.dph, &mut self.transport, id, new_id).await
                }

                /// Set motor `id` to talk at `baudrate`; the link stays at the old rate.
                pub async fn change_baudrate(&mut self, id: u8, baudrate: u32) -> $crate::Result<()> {
                    $crate::asynch::definition::change_baudrate(&super::DEFINITION, &self.dph, &mut self.transport, id, baudrate).await
                }

                /// Write `data[i]` to address `addr` of motor `ids[i]`, in one instruction.
                pub async fn sync_write_raw_data(
                    &mut self,
                    ids: &[u8],
                    addr: u16,
                    data: &[Vec<u8>],
                ) -> $crate::Result<()> {
                    self.dph.sync_write(&mut self.transport, ids, addr, data).await
                }
            }
        }
    };
}

#[doc(hidden)]
#[macro_export]
macro_rules! generate_async_protocol_options {
    ($servo_name:ident, v1) => {};
    ($servo_name:ident, v2) => {
        paste::paste! {
            impl<T: $crate::asynch::AsyncTransport, const N: usize> [<$servo_name:camel Controller>]<T, N> {
                /// Answer every `sync_read_*` with a fast sync read (instruction 0x8A).
                /// Needs firmware new enough to implement it (XL330: v46+).
                pub fn with_fast_sync_read(mut self) -> Self {
                    self.protocol_handler_mut().set_fast_sync_read(true);
                    self
                }

                /// Turn the fast sync read routing of the `sync_read_*` methods on or off.
                pub fn set_fast_sync_read(&mut self, enabled: bool) {
                    self.protocol_handler_mut().set_fast_sync_read(enabled);
                }
            }
        }
    };
}

#[doc(hidden)]
#[macro_export]
macro_rules! generate_noalloc_controller {
    ($servo_name:ident) => {
        paste::paste! {
            #[doc = concat!("Blocking controller of ", stringify!($servo_name), " motors, without a heap: the async one, polled until it is done.")]
            pub struct [<$servo_name:camel Controller>]<T, const N: usize = DEFAULT_BUFFER>(
                asynch::[<$servo_name:camel Controller>]<T, N>,
            );

            impl<T: AsyncTransport> [<$servo_name:camel Controller>]<T> {
                /// A controller talking over `transport`, with this servo's protocol.
                pub fn new(transport: T) -> Self {
                    Self::with_buffer(transport)
                }
            }

            impl<T: AsyncTransport, const N: usize> [<$servo_name:camel Controller>]<T, N> {
                /// The same with a packet buffer of `N` bytes.
                pub fn with_buffer(transport: T) -> Self {
                    Self(asynch::[<$servo_name:camel Controller>]::with_buffer(transport))
                }

                /// The protocol handler, to change its settings: a post delay, fast sync
                /// read.
                pub fn protocol_handler_mut(&mut self) -> &mut $crate::asynch::DynamixelProtocolHandler {
                    self.0.protocol_handler_mut()
                }

                /// The link to the bus.
                pub fn transport_mut(&mut self) -> &mut T {
                    self.0.transport_mut()
                }

                /// The link to the bus, back.
                pub fn into_transport(self) -> T {
                    self.0.into_transport()
                }

                /// Ping motor `id`: whether it answered.
                pub fn ping(&mut self, id: u8) -> Result<bool, Error> {
                    block_on(self.0.ping(id))
                }

                /// Reboot motor `id`: whether it answered.
                pub fn reboot(&mut self, id: u8) -> Result<bool, Error> {
                    block_on(self.0.reboot(id))
                }

                /// Fill `data` from address `addr` of motor `id`, and return the status
                /// packet's error field.
                pub fn read_raw_data(&mut self, id: u8, addr: u16, data: &mut [u8]) -> Result<StatusError, Error> {
                    block_on(self.0.read_raw_data(id, addr, data))
                }

                /// Write `data` to address `addr` of motor `id`, and return the status
                /// packet's error field.
                pub fn write_raw_data(&mut self, id: u8, addr: u16, data: &[u8]) -> Result<StatusError, Error> {
                    block_on(self.0.write_raw_data(id, addr, data))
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
                    Ok(($from)(self.exchange().read_array(id, $addr).await?))
                }

                #[doc = concat!("Sync read register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ")")]
                pub async fn [<sync_read_ $reg_name>]<const K: usize>(&mut self, ids: &[u8; K]) -> Result<[$t; K], Error> {
                    self.exchange().sync_read_array(ids, $addr, $from).await
                }

                #[doc = concat!("Sync read register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ") into `values`, one per id")]
                pub async fn [<sync_read_ $reg_name _into>](&mut self, ids: &[u8], values: &mut [$t]) -> Result<(), Error> {
                    self.exchange().sync_read_into(ids, $addr, values, $from).await
                }
            }
        }
    };
    (asynch, $servo_name:ident, $reg_name:ident, w, $addr:expr, $t:ty, $from:expr, $to:expr) => {
        paste::paste! {
            impl<T: AsyncTransport, const N: usize> [<$servo_name:camel Controller>]<T, N> {
                #[doc = concat!("Write register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ")")]
                pub async fn [<write_ $reg_name>](&mut self, id: u8, value: $t) -> Result<(), Error> {
                    self.write_raw_data(id, $addr, &($to)(&value)).await.map(|_| ())
                }

                #[doc = concat!("Sync write register *", stringify!($reg_name), "* (addr: ", stringify!($addr), ")")]
                pub async fn [<sync_write_ $reg_name>](&mut self, ids: &[u8], values: &[$t]) -> Result<(), Error> {
                    self.exchange().sync_write_values(ids, $addr, values, $to).await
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
