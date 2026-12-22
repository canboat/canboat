// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! `gs_usb` adapters opened over USB, without a driver of the operating
//! system: a CANable, CANtact or other adapter with candleLight firmware
//! (see [`crate::engine::codec::gs_usb`]).
//!
//! Control requests set the bit rate and start the CAN channel; one pair of
//! bulk endpoints then carries a frame in each transfer. This module does
//! the first, and returns the endpoints as streams of
//! [`FRAME_LEN`]-byte records. It also keeps count of the frames the adapter
//! holds, so the streams' user need not.

use std::io::{self, Read, Write};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::time::Duration;

use nusb::transfer::{Buffer, Bulk, ControlIn, ControlOut, ControlType, In, Out, Recipient};
use nusb::{Endpoint, Interface, MaybeFuture};

use super::usb::{Selector, bulk_endpoints, transfer_error};
use crate::engine::codec::Refused;
use crate::engine::codec::gs_usb::{
    FRAME_LEN, LIMITS_LEN, Limits, RECEIVED, Record, address, channel, close_record, overflowed,
    parse,
};
use crate::engine::codec::raw::{Capabilities, Event, RawCodec};
use crate::engine::codec::raw_can::CanFrame;

/// The ids Linux's `gs_usb` driver knows.
const IDS: [(u16, u16); 6] = [
    (0x1D50, 0x606F), // candleLight and most others
    (0x1209, 0x2323), // candleLight
    (0x1CD2, 0x606F), // CES CANext FD
    (0x16D0, 0x10B8), // ABE CANdebugger FD
    (0x16D0, 0x0F30), // Xylanta SAINT3
    (0x1209, 0xCA01), // CANnectivity
];

/// The ids of the same boards with SLCAN firmware, which makes them serial
/// ports.
const SLCAN_IDS: [(u16, u16); 2] = [
    (0xAD50, 0x60C4), // CANable, CANtact
    (0x16D0, 0x117E), // CANable 2
];

const READ_TIMEOUT: Duration = Duration::from_millis(250);
const CONTROL_TIMEOUT: Duration = Duration::from_secs(1);
const WRITE_TIMEOUT: Duration = Duration::from_secs(2);

/// How long to wait for the adapter to send a frame, when it holds
/// [`IN_FLIGHT`] of them. As for SocketCAN.
const SEND_WAIT: Duration = Duration::from_secs(1);

/// Bulk IN transfers kept queued, as Linux does: a frame takes one.
const READ_TRANSFERS: usize = 30;

/// Frames the adapter is given at once at most, as Linux does.
const IN_FLIGHT: u32 = 10;

/// Restarts of the channel a frame's number tells apart: number `n` is
/// frame `n % IN_FLIGHT` since restart `n / IN_FLIGHT`. An adapter answers
/// with the number it was given, whatever it is.
///
/// As many as the 32-bit numbers below [`RECEIVED`] hold, so a late echo
/// can never be taken for a frame sent since: the writer restarts the
/// channel only after waiting [`SEND_WAIT`] in vain, so counting round
/// takes over 13 years of nothing but restarts, while an echo waits in a
/// transfer the reader has not taken yet, a moment.
const GENERATIONS: u32 = RECEIVED / IN_FLIGHT;
const _: () = assert!(GENERATIONS as u64 * IN_FLIGHT as u64 <= RECEIVED as u64);
const _: () = assert!(GENERATIONS as u64 * SEND_WAIT.as_secs() > 10 * 365 * 24 * 3600);

const HOST_FORMAT: u8 = 0;
const BITTIMING: u8 = 1;
const MODE: u8 = 2;
const BT_CONST: u8 = 4;
const DEVICE_CONFIG: u8 = 5;

const MODE_RESET: u32 = 0;
const MODE_START: u32 = 1;

/// The adapter needs each frame it is given to be a byte longer.
const FEATURE_LPC546XX: u32 = 1 << 9;

/// The control requests of one CAN channel.
#[derive(Clone)]
struct Control {
    interface: Interface,
    channel: u8,
}

impl Control {
    fn set(&self, request: u8, value: u8, words: &[u32]) -> io::Result<()> {
        let data: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        self.interface
            .control_out(
                ControlOut {
                    control_type: ControlType::Vendor,
                    recipient: Recipient::Interface,
                    request,
                    value: value.into(),
                    index: 0,
                    data: &data,
                },
                CONTROL_TIMEOUT,
            )
            .wait()
            .map_err(transfer_error)
    }

    fn get(&self, request: u8, value: u8, len: usize) -> io::Result<Vec<u8>> {
        let answer = self
            .interface
            .control_in(
                ControlIn {
                    control_type: ControlType::Vendor,
                    recipient: Recipient::Interface,
                    request,
                    value: value.into(),
                    index: 0,
                    length: len as u16,
                },
                CONTROL_TIMEOUT,
            )
            .wait()
            .map_err(transfer_error)?;
        if answer.len() < len {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("request {request} was answered with {} bytes", answer.len()),
            ));
        }
        Ok(answer)
    }

    fn stop(&self) -> io::Result<()> {
        self.set(MODE, self.channel, &[MODE_RESET, 0])
    }

    /// Start the channel as a normal node: no CAN FD, no timestamps.
    fn start(&self) -> io::Result<()> {
        self.set(MODE, self.channel, &[MODE_START, 0])
    }
}

/// The one attached adapter `selector` names.
fn find(selector: &Selector) -> io::Result<nusb::DeviceInfo> {
    let attached: Vec<nusb::DeviceInfo> = nusb::list_devices()
        .wait()
        .map_err(io::Error::other)?
        .collect();
    let slcan = attached
        .iter()
        .any(|d| SLCAN_IDS.contains(&(d.vendor_id(), d.product_id())));
    let mut matched: Vec<nusb::DeviceInfo> = attached
        .into_iter()
        .filter(|d| {
            let ids = (d.vendor_id(), d.product_id());
            selector.ids.map_or(IDS.contains(&ids), |want| want == ids)
                && selector
                    .serial
                    .as_deref()
                    .is_none_or(|want| d.serial_number() == Some(want))
        })
        .collect();
    match matched.len() {
        1 => Ok(matched.swap_remove(0)),
        0 => Err(io::Error::new(io::ErrorKind::NotFound, not_found(slcan))),
        n => {
            let serials: Vec<String> = matched
                .iter()
                .map(|d| {
                    d.serial_number()
                        .map_or("one without a serial number".into(), |s| format!("usb:{s}"))
                })
                .collect();
            Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "{n} adapters are attached; name the one to use: {}",
                    serials.join(", ")
                ),
            ))
        }
    }
}

/// Why there is no adapter; `slcan` if one with SLCAN firmware is attached.
fn not_found(slcan: bool) -> &'static str {
    if slcan {
        "the adapter attached has SLCAN firmware, not candleLight: \
         canboat needs candleLight on it"
    } else {
        "no such gs_usb (candleLight) adapter is attached"
    }
}

/// What to do about an adapter that cannot be claimed.
fn claim_hint() -> &'static str {
    if cfg!(target_os = "linux") {
        "if Linux's gs_usb driver has it, use --kind socketcan with its interface, can0"
    } else if cfg!(target_os = "windows") {
        "it needs the WinUSB driver, which Zadig, https://zadig.akeo.ie, can install"
    } else {
        "is another program using it?"
    }
}

/// Start CAN `channel` of the adapter `selector` names at `bitrate` and
/// return an independent `(reader, writer)` pair of [`FRAME_LEN`]-byte
/// records. A plain `usb` takes the one adapter with an id in [`IDS`].
pub fn open_rw(
    selector: &Selector,
    channel: u8,
    bitrate: u32,
) -> io::Result<(Box<dyn Read + Send>, Box<dyn Write + Send>)> {
    let invalid = |why: String| io::Error::new(io::ErrorKind::InvalidInput, why);
    let info = find(selector)?;
    let device = info.open().wait().map_err(|e| match e.kind() {
        nusb::ErrorKind::PermissionDenied if cfg!(target_os = "linux") => io::Error::new(
            io::ErrorKind::PermissionDenied,
            format!("{e} (this user needs write access to the USB device: see doc/gateways.md)"),
        ),
        _ => io::Error::other(format!("{e} ({})", claim_hint())),
    })?;
    let interface = device.claim_interface(0).wait().map_err(|e| {
        io::Error::other(format!(
            "claiming the USB interface: {e} ({})",
            claim_hint()
        ))
    })?;
    let control = Control {
        interface: interface.clone(),
        channel,
    };
    // Little-endian; candleLight knows nothing else.
    control.set(HOST_FORMAT, 1, &[0x0000_BEEF])?;
    // Three reserved bytes, the last channel, two versions.
    let config = control.get(DEVICE_CONFIG, 1, 12)?;
    if channel > config[3] {
        return Err(invalid(format!(
            "the adapter's last CAN channel is {}, not {channel}",
            config[3]
        )));
    }
    let limits =
        Limits::parse(&control.get(BT_CONST, channel, LIMITS_LEN)?).expect("get checks the length");
    let timing = limits
        .timing(bitrate)
        .ok_or_else(|| invalid(format!("the adapter does not do {bitrate} bit/s")))?;
    // The CANtact Pro needs it, and does not say so.
    let long =
        limits.features & FEATURE_LPC546XX != 0 || info.product_string() == Some("CANtact Pro");

    let (in_addr, out_addr) = bulk_endpoints(&interface)?;
    let room = Arc::new(Room::default());
    // It may still run, for a program that was killed.
    control.stop()?;
    control.set(BITTIMING, channel, &timing)?;
    let reader = RecordReader::new(&interface, in_addr, channel, room.clone())?;
    let endpoint = interface
        .endpoint::<Bulk, Out>(out_addr)
        .map_err(io::Error::other)?;
    control.start()?;
    log::info!(
        "{selector}: opened {} {} channel {channel} at {bitrate} bit/s",
        info.product_string().unwrap_or("gs_usb adapter"),
        info.serial_number().unwrap_or("")
    );
    let writer = RecordWriter {
        endpoint,
        control,
        room,
        long,
        pending: Vec::with_capacity(FRAME_LEN),
        state: State::Running,
    };
    Ok((Box::new(reader), Box::new(writer)))
}

/// The frames the adapter was given and has not sent yet, a bit for each of
/// the [`IN_FLIGHT`] numbers, and the restarts of the channel.
#[derive(Default)]
struct Room {
    state: Mutex<Taken>,
    freed: Condvar,
}

#[derive(Default)]
struct Taken {
    frames: u32,
    /// Restarts, counting round at [`GENERATIONS`].
    generation: u32,
}

impl Room {
    fn lock(&self) -> MutexGuard<'_, Taken> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// A free number, waiting for one at most `wait`.
    fn take(&self, wait: Duration) -> Option<u32> {
        let full = (1 << IN_FLIGHT) - 1;
        let (mut taken, _) = self
            .freed
            .wait_timeout_while(self.lock(), wait, |taken| taken.frames == full)
            .unwrap_or_else(PoisonError::into_inner);
        let slot = taken.frames.trailing_ones();
        (slot < IN_FLIGHT).then(|| {
            taken.frames |= 1 << slot;
            taken.generation * IN_FLIGHT + slot
        })
    }

    /// Free `number`, unless it was given before the last restart: a frame
    /// sent since then may have its slot.
    fn free(&self, number: u32) {
        let mut taken = self.lock();
        if number / IN_FLIGHT == taken.generation {
            taken.frames &= !(1 << (number % IN_FLIGHT));
            self.freed.notify_all();
        }
    }

    /// Forget the frames given, for a restarted channel.
    fn clear(&self) {
        let mut taken = self.lock();
        taken.frames = 0;
        taken.generation = (taken.generation + 1) % GENERATIONS;
        debug_assert!(taken.generation * IN_FLIGHT + IN_FLIGHT - 1 < RECEIVED);
        self.freed.notify_all();
    }

    /// Wait at most `wait` for the adapter to send every frame it was
    /// given; how many it has not.
    fn drain(&self, wait: Duration) -> u32 {
        let (taken, _) = self
            .freed
            .wait_timeout_while(self.lock(), wait, |taken| taken.frames != 0)
            .unwrap_or_else(PoisonError::into_inner);
        taken.frames.count_ones()
    }
}

/// The received frame in the USB transfer `bytes`, if it is one for
/// `channel`. A sent frame makes room for another.
fn received(bytes: &[u8], channel_no: u8, room: &Room) -> Option<[u8; FRAME_LEN]> {
    // Some firmware leaves out the data bytes a frame does not have.
    if bytes.len() < 12 {
        return None;
    }
    let mut record = [0; FRAME_LEN];
    let n = bytes.len().min(FRAME_LEN);
    record[..n].copy_from_slice(&bytes[..n]);
    if channel(&record) != channel_no {
        return None;
    }
    if overflowed(&record) {
        log::warn!("gs-usb: the adapter lost received frames");
    }
    match parse(&record) {
        Record::Frame(_) => Some(record),
        Record::Sent(number) => {
            room.free(number);
            None
        }
        Record::BusOff => {
            log::warn!("gs-usb: the adapter went off the bus because of errors");
            None
        }
        Record::Other => None,
    }
}

struct RecordReader {
    endpoint: Endpoint<Bulk, In>,
    channel: u8,
    room: Arc<Room>,
    /// The record being handed out, from `pos`.
    pending: [u8; FRAME_LEN],
    pos: usize,
    _interface: Interface,
}

impl RecordReader {
    fn new(interface: &Interface, address: u8, channel: u8, room: Arc<Room>) -> io::Result<Self> {
        let mut endpoint = interface
            .endpoint::<Bulk, In>(address)
            .map_err(io::Error::other)?;
        let len = endpoint.max_packet_size();
        for _ in 0..READ_TRANSFERS {
            let buf = endpoint.allocate(len);
            endpoint.submit(buf);
        }
        Ok(Self {
            endpoint,
            channel,
            room,
            pending: [0; FRAME_LEN],
            pos: FRAME_LEN,
            _interface: interface.clone(),
        })
    }
}

impl Read for RecordReader {
    fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
        let deadline = std::time::Instant::now() + READ_TIMEOUT;
        while self.pos == FRAME_LEN {
            let left = deadline.saturating_duration_since(std::time::Instant::now());
            let Some(done) = self.endpoint.wait_next_complete(left) else {
                return Err(io::ErrorKind::TimedOut.into());
            };
            let mut buf: Buffer = done.buffer;
            let status = done.status;
            if status.is_ok()
                && let Some(record) = received(&buf, self.channel, &self.room)
            {
                self.pending = record;
                self.pos = 0;
            }
            buf.clear();
            buf.set_requested_len(self.endpoint.max_packet_size());
            self.endpoint.submit(buf);
            status.map_err(transfer_error)?;
        }
        let n = out.len().min(FRAME_LEN - self.pos);
        out[..n].copy_from_slice(&self.pending[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }
}

struct RecordWriter {
    endpoint: Endpoint<Bulk, Out>,
    control: Control,
    room: Arc<Room>,
    /// Send [`FRAME_LEN`] + 1 bytes ([`FEATURE_LPC546XX`]).
    long: bool,
    /// The start of a record not yet whole.
    pending: Vec<u8>,
    state: State,
}

/// Where a [`RecordWriter`] is in closing its channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Running,
    /// A [`close_record`] came, but stopping the channel failed: it may
    /// still run. Frames are refused all the same.
    Closing,
    /// The channel is off the bus.
    Stopped,
}

/// Wait for the adapter to send what it holds, then take the channel off
/// the bus with `stop`: `Ok` only if both happened. The channel counts as
/// stopped only once `stop` succeeds.
fn close_channel(
    room: &Room,
    state: &mut State,
    stop: impl FnOnce() -> io::Result<()>,
) -> io::Result<()> {
    if *state == State::Running {
        *state = State::Closing;
    }
    let unsent = room.drain(SEND_WAIT);
    stop()?;
    *state = State::Stopped;
    if unsent > 0 {
        return Err(io::Error::new(
            io::ErrorKind::TimedOut,
            format!("the adapter did not send its last {unsent} frames"),
        ));
    }
    Ok(())
}

/// For a writer dropped: take the channel off the bus with `stop`, once
/// the last frames are sent, unless that was done. Best effort: the
/// adapter may be gone.
fn stop_on_drop(room: &Room, state: State, wait: Duration, stop: impl FnOnce() -> io::Result<()>) {
    if state != State::Stopped {
        room.drain(wait);
        let _ = stop();
    }
}

impl RecordWriter {
    fn send(&mut self, mut record: [u8; FRAME_LEN]) -> io::Result<()> {
        if self.state != State::Running {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "the CAN channel is closed",
            ));
        }
        let number = match self.room.take(SEND_WAIT) {
            Some(number) => number,
            None => {
                // Nobody acknowledges, or the adapter is off the bus.
                // Starting again drops what it holds, and brings it back;
                // this frame is then the first it is given.
                log::warn!(
                    "gs-usb: the adapter cannot send (is anything else on the bus?); \
                     restarting it, dropping {IN_FLIGHT} frames"
                );
                self.control.stop()?;
                self.room.clear();
                self.control.start()?;
                self.room.take(Duration::ZERO).ok_or_else(|| {
                    io::Error::other("the restarted channel has no room for a frame")
                })?
            }
        };
        address(&mut record, number, self.control.channel);
        let mut data = record.to_vec();
        if self.long {
            data.push(0);
        }
        let done = self
            .endpoint
            .transfer_blocking(Buffer::from(data), WRITE_TIMEOUT);
        done.status.map_err(transfer_error)
    }

    /// Wait for the adapter to send what it holds, then take the channel
    /// off the bus: `Ok` only if both happened.
    fn close(&mut self) -> io::Result<()> {
        let control = &self.control;
        close_channel(&self.room, &mut self.state, || control.stop())
    }
}

impl Write for RecordWriter {
    /// Records numbered [`RECEIVED`], which an adapter is never given,
    /// close the channel ([`close_record`]).
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        let n = data.len().min(FRAME_LEN - self.pending.len());
        self.pending.extend_from_slice(&data[..n]);
        if let Ok(record) = <[u8; FRAME_LEN]>::try_from(self.pending.as_slice()) {
            self.pending.clear();
            if record[..4] == RECEIVED.to_le_bytes() {
                self.close()?;
            } else {
                self.send(record)?;
            }
        }
        Ok(n)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Drop for RecordWriter {
    /// Take the channel off the bus, once the last frames are sent, if no
    /// [`close_record`] did. Best effort: the adapter may be gone.
    fn drop(&mut self) {
        stop_on_drop(&self.room, self.state, READ_TIMEOUT, || self.control.stop());
    }
}

/// A [`RawCodec`] that ends with [`close_record`], for the writer of
/// [`open_rw`].
pub(crate) struct Closing<C>(pub C);

impl<C: RawCodec> RawCodec for Closing<C> {
    fn capabilities(&self) -> Capabilities {
        self.0.capabilities()
    }

    fn open(&mut self) -> Vec<u8> {
        self.0.open()
    }

    fn receive(&mut self, bytes: &[u8], events: &mut Vec<Event>) {
        self.0.receive(bytes, events)
    }

    fn send(&mut self, frame: &CanFrame) -> Result<Vec<u8>, Refused> {
        self.0.send(frame)
    }

    fn write_gap(&self) -> Duration {
        self.0.write_gap()
    }

    fn close(&mut self) -> Vec<u8> {
        let mut bytes = self.0.close();
        bytes.extend_from_slice(&close_record());
        bytes
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::codec::gs_usb::encode_frame;

    fn record(number: u32, channel: u8) -> [u8; FRAME_LEN] {
        let mut r = encode_frame(&CanFrame::extended(0x09F5_0374, &[1, 2, 3]).unwrap());
        address(&mut r, number, channel);
        r
    }

    #[test]
    fn a_sent_frame_makes_room_for_another() {
        let room = Room::default();
        let none = Duration::ZERO;
        for want in 0..IN_FLIGHT {
            assert_eq!(room.take(none), Some(want));
        }
        assert_eq!(room.take(none), None);
        // Another channel's number says nothing about ours, nor does one
        // that was never given.
        assert_eq!(received(&record(4, 1), 0, &room), None);
        assert_eq!(received(&record(77, 0), 0, &room), None);
        assert_eq!(room.take(none), None);
        assert_eq!(received(&record(4, 0), 0, &room), None);
        assert_eq!(room.take(none), Some(4));
        room.clear();
        assert_eq!(room.take(none), Some(IN_FLIGHT));
    }

    #[test]
    fn a_frame_sent_before_a_restart_frees_nothing_after_it() {
        let room = Room::default();
        let none = Duration::ZERO;
        while room.take(none).is_some() {}
        room.clear();
        // Slot 0 again, under the next restart's number.
        assert_eq!(room.take(none), Some(IN_FLIGHT));
        // The echo of the old frame 0 arrives late: the new one keeps its
        // slot.
        assert_eq!(received(&record(0, 0), 0, &room), None);
        assert_eq!(room.take(none), Some(IN_FLIGHT + 1));
        assert_eq!(received(&record(IN_FLIGHT, 0), 0, &room), None);
        assert_eq!(room.take(none), Some(IN_FLIGHT));
    }

    #[test]
    fn an_echo_held_through_many_restarts_still_frees_nothing() {
        let room = Room::default();
        let none = Duration::ZERO;
        assert_eq!(room.take(none), Some(0));
        // The reader stalls with the echo of that frame 0 queued while
        // the writer restarts the channel, more often than a 4-bit count
        // holds.
        for _ in 0..100 {
            room.clear();
        }
        let now = 100 * IN_FLIGHT;
        assert_eq!(room.take(none), Some(now));
        assert_eq!(received(&record(0, 0), 0, &room), None);
        assert_eq!(room.take(none), Some(now + 1));
        assert_eq!(received(&record(now, 0), 0, &room), None);
        assert_eq!(room.take(none), Some(now));
    }

    #[test]
    fn the_numbers_count_round_below_the_received_marker() {
        let room = Room::default();
        let none = Duration::ZERO;
        room.lock().generation = GENERATIONS - 1;
        let mut last = 0;
        while let Some(number) = room.take(none) {
            last = number;
        }
        assert_eq!(last, GENERATIONS * IN_FLIGHT - 1);
        assert!(last < RECEIVED);
        room.clear();
        assert_eq!(room.take(none), Some(0));
    }

    #[test]
    fn a_failed_close_refuses_frames_and_leaves_the_stop_to_drop() {
        let room = Room::default();
        let mut state = State::Running;
        let stops = std::cell::Cell::new(0);
        let fail = || {
            stops.set(stops.get() + 1);
            Err(io::Error::other("the adapter is gone"))
        };
        assert!(close_channel(&room, &mut state, fail).is_err());
        assert_eq!(state, State::Closing);
        // Dropping the writer stops the channel after all.
        stop_on_drop(&room, state, Duration::ZERO, fail);
        assert_eq!(stops.get(), 2);

        // A close that stopped it leaves nothing for drop.
        let mut state = State::Running;
        let ok = || {
            stops.set(stops.get() + 1);
            Ok(())
        };
        assert!(close_channel(&room, &mut state, ok).is_ok());
        assert_eq!(state, State::Stopped);
        stop_on_drop(&room, state, Duration::ZERO, ok);
        assert_eq!(stops.get(), 3);

        // Nor does a channel that was stopped with frames unsent.
        let mut state = State::Running;
        room.take(Duration::ZERO);
        assert_eq!(
            close_channel(&room, &mut state, ok).unwrap_err().kind(),
            io::ErrorKind::TimedOut
        );
        assert_eq!(state, State::Stopped);
    }

    #[test]
    fn draining_waits_for_the_last_frames() {
        let room = Arc::new(Room::default());
        let none = Duration::ZERO;
        assert_eq!(room.drain(none), 0);
        room.take(none);
        room.take(none);
        assert_eq!(room.drain(none), 2);
        let other = room.clone();
        let drainer = std::thread::spawn(move || other.drain(Duration::from_secs(10)));
        room.free(0);
        room.free(1);
        assert_eq!(drainer.join().unwrap(), 0);
    }

    #[test]
    fn the_codec_for_the_writer_closes_the_channel() {
        let mut codec = Closing(crate::engine::codec::raw::GsUsb::new());
        let bytes = codec.close();
        assert_eq!(bytes, close_record());
        assert_eq!(bytes[..4], RECEIVED.to_le_bytes());
    }

    #[test]
    fn an_adapter_with_the_other_firmware_is_named() {
        assert!(not_found(true).contains("SLCAN"));
        assert!(!not_found(false).contains("SLCAN"));
        assert!(!IDS.iter().any(|ids| SLCAN_IDS.contains(ids)));
    }

    #[test]
    fn a_waiting_sender_wakes_when_a_frame_is_sent() {
        let room = Arc::new(Room::default());
        while room.take(Duration::ZERO).is_some() {}
        let other = room.clone();
        let sender = std::thread::spawn(move || other.take(Duration::from_secs(10)));
        room.free(3);
        assert_eq!(sender.join().unwrap(), Some(3));
    }

    #[test]
    fn only_frames_received_on_the_channel_are_handed_on() {
        let room = Room::default();
        let r = record(RECEIVED, 0);
        assert_eq!(received(&r, 0, &room), Some(r));
        assert_eq!(received(&r, 1, &room), None);
        // Without the data bytes it lacks, and padded to a whole packet.
        assert_eq!(received(&r[..15], 0, &room), Some(r));
        let mut padded = r.to_vec();
        padded.resize(64, 0);
        assert_eq!(received(&padded, 0, &room), Some(r));
        assert_eq!(received(&r[..11], 0, &room), None);
    }
}
