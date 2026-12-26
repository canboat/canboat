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
use std::time::{Duration, Instant};

use nusb::transfer::{Buffer, Bulk, ControlIn, ControlOut, ControlType, In, Out, Recipient};
use nusb::{Endpoint, Interface, MaybeFuture};

use super::usb::{Selector, bulk_endpoints, transfer_error, write_error};
use crate::engine::codec::Refused;
use crate::engine::codec::gs_usb::{
    FRAME_LEN, LIMITS_LEN, Limits, RECEIVED, Record, address, channel, close_record, overflowed,
    parse,
};
use crate::engine::codec::raw::{Capabilities, Event, RawCodec};
use crate::engine::codec::raw_can::CanFrame;

/// The ids Linux's `gs_usb` driver knows.
pub(crate) const IDS: [(u16, u16); 6] = [
    (0x1D50, 0x606F), // candleLight and most others
    (0x1209, 0x2323), // candleLight
    (0x1CD2, 0x606F), // CES CANext FD
    (0x16D0, 0x10B8), // ABE CANdebugger FD
    (0x16D0, 0x0F30), // Xylanta SAINT3
    (0x1209, 0xCA01), // CANnectivity
];

/// The ids of the same boards with SLCAN firmware, which makes them serial
/// ports.
pub(crate) const SLCAN_IDS: [(u16, u16); 2] = [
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

/// Restarts in a row that did not get a frame sent, after which the adapter
/// is opened again from the start instead: on the lab's SH-C31x, a session
/// after one that restarted sometimes sent nothing, however often it
/// restarted, while opening the adapter again mended it.
const REOPEN_AFTER: u32 = 3;

/// Frames an adapter that gets nothing onto the bus may still say it sent
/// after a restart: candleLight does so once a frame is in one of the CAN
/// controller's three mailboxes.
const MAILBOXES: u32 = 3;

/// The longest to leave an adapter that cannot send alone, before restarting
/// it once more. One wired wrong may disturb the bus at every restart.
const MAX_REST: Duration = Duration::from_secs(30);

/// How long the writer waits for the reader to let go of the adapter, so it
/// can open it again. The reader looks at least every [`READ_TIMEOUT`].
const RELEASE_WAIT: Duration = Duration::from_secs(2);
/// How long opening the adapter again is tried, and the pause between two
/// attempts. Windows refused a CANable for 1.8 s after it was let go of.
const REOPEN_WAIT: Duration = Duration::from_secs(5);
const REOPEN_PAUSE: Duration = Duration::from_millis(50);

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
                    // The ids stay, if it took them to find it.
                    let ids = selector
                        .ids
                        .map_or(String::new(), |(v, p)| format!("{v:04x}:{p:04x}:"));
                    d.serial_number()
                        .map_or("one without a serial number".into(), |s| {
                            format!("usb:{ids}{s}")
                        })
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
         use --kind slcan with its serial port"
    } else {
        "no such gs_usb (candleLight) adapter is attached"
    }
}

/// What to do about an adapter that cannot be claimed, given the system's
/// error code. Windows refuses a WinUSB device that is open already with
/// ERROR_ACCESS_DENIED; one without WinUSB fails otherwise.
fn claim_hint(os_error: Option<u32>) -> &'static str {
    const ERROR_ACCESS_DENIED: u32 = 5;
    if cfg!(target_os = "windows") && os_error == Some(ERROR_ACCESS_DENIED) {
        "another program is using it, or has only just stopped"
    } else if cfg!(target_os = "linux") {
        "if Linux's gs_usb driver has it, use --kind socketcan with its interface, can0"
    } else if cfg!(target_os = "windows") {
        "it needs the WinUSB driver, which Zadig, https://zadig.akeo.ie, can install"
    } else {
        "is another program using it?"
    }
}

/// An adapter opened, configured and started.
struct Opened {
    /// The adapter found, named so that opening it again finds this one.
    target: Selector,
    product: String,
    serial: String,
    control: Control,
    /// With its IN transfers queued, from before the channel started.
    input: Link,
    output: Endpoint<Bulk, Out>,
    /// Send [`FRAME_LEN`] + 1 bytes ([`FEATURE_LPC546XX`]).
    long: bool,
}

/// The reader's hold on the adapter: the IN endpoint and the interface it
/// belongs to.
type Link = (Endpoint<Bulk, In>, Interface);

/// End the transfers of `link`, waiting at most `wait` in all. Each holds
/// the claim on the interface, also after the link is dropped, and the
/// adapter cannot be claimed again before the last one is gone.
fn end_transfers(link: &mut Link, wait: Duration) {
    let deadline = Instant::now() + wait;
    let (endpoint, _) = link;
    endpoint.cancel_all();
    while endpoint.pending() > 0 {
        let left = deadline.saturating_duration_since(Instant::now());
        if endpoint.wait_next_complete(left).is_none() {
            log::debug!("gs-usb: {} transfers did not end", endpoint.pending());
            return;
        }
    }
}

/// Find the adapter `selector` names, claim it and start CAN `channel` at
/// `bitrate`.
fn connect(selector: &Selector, channel: u8, bitrate: u32) -> io::Result<Opened> {
    let invalid = |why: String| io::Error::new(io::ErrorKind::InvalidInput, why);
    let info = find(selector)?;
    let device = info.open().wait().map_err(|e| match e.kind() {
        nusb::ErrorKind::PermissionDenied if cfg!(target_os = "linux") => io::Error::new(
            io::ErrorKind::PermissionDenied,
            format!("{e} (this user needs write access to the USB device: see doc/gateways.md)"),
        ),
        _ => io::Error::other(format!("{e} ({})", claim_hint(e.os_error()))),
    })?;
    let interface = device.claim_interface(0).wait().map_err(|e| {
        io::Error::other(format!(
            "claiming the USB interface: {e} ({})",
            claim_hint(e.os_error())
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
    // It may still run, for a program that was killed.
    control.stop()?;
    control.set(BITTIMING, channel, &timing)?;
    let mut input = interface
        .endpoint::<Bulk, In>(in_addr)
        .map_err(io::Error::other)?;
    let len = input.max_packet_size();
    for _ in 0..READ_TRANSFERS {
        let buf = input.allocate(len);
        input.submit(buf);
    }
    let output = interface
        .endpoint::<Bulk, Out>(out_addr)
        .map_err(io::Error::other)?;
    control.start()?;
    Ok(Opened {
        target: Selector {
            ids: Some((info.vendor_id(), info.product_id())),
            serial: info.serial_number().map(String::from),
        },
        product: info
            .product_string()
            .unwrap_or("gs_usb adapter")
            .to_string(),
        serial: info.serial_number().unwrap_or("").to_string(),
        control,
        input: (input, interface),
        output,
        long,
    })
}

/// Start CAN `channel` of the adapter `selector` names at `bitrate` and
/// return an independent `(reader, writer)` pair of [`FRAME_LEN`]-byte
/// records. A plain `usb` takes the one adapter with an id in [`IDS`].
pub fn open_rw(
    selector: &Selector,
    channel: u8,
    bitrate: u32,
) -> io::Result<(Box<dyn Read + Send>, Box<dyn Write + Send>)> {
    let opened = connect(selector, channel, bitrate)?;
    log::info!(
        "{selector}: opened {} {} channel {channel} at {bitrate} bit/s",
        opened.product,
        opened.serial
    );
    let room = Arc::new(Room::default());
    let handover = Arc::new(Handover::default());
    let reader = RecordReader {
        link: Some(opened.input),
        handover: handover.clone(),
        channel,
        room: room.clone(),
        pending: [0; FRAME_LEN],
        pos: FRAME_LEN,
    };
    let writer = RecordWriter {
        conn: Some((opened.control, opened.output)),
        target: opened.target,
        channel,
        bitrate,
        handover,
        failed: 0,
        sent_then: None,
        restarts: Restarts::default(),
        dropped: 0,
        room,
        long: opened.long,
        pending: Vec::with_capacity(FRAME_LEN),
        state: State::Running,
    };
    Ok((Box::new(reader), Box::new(writer)))
}

/// Where the hand-over of the adapter between writer and reader is, when
/// the writer opens it again.
#[derive(Default)]
enum Swap<T> {
    #[default]
    Idle,
    /// The writer asks the reader to let go of its link.
    Release,
    /// The reader has: the writer may open the adapter again.
    Released,
    /// The new link, for the reader.
    Ready(T),
    /// Opening it again failed: the reader stops too.
    Failed,
    /// The writer is gone, for good: the stream ends for the reader.
    Closed,
}

/// The hand-over of the reader's [`Link`] (`T`) to an adapter opened again.
struct Handover<T = Link> {
    swap: Mutex<Swap<T>>,
    changed: Condvar,
}

impl<T> Default for Handover<T> {
    fn default() -> Self {
        Self {
            swap: Mutex::new(Swap::Idle),
            changed: Condvar::new(),
        }
    }
}

impl<T> Handover<T> {
    fn lock(&self) -> MutexGuard<'_, Swap<T>> {
        self.swap.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Whether a reader with a link has to [`exchange`](Self::exchange) it:
    /// the writer waits for it to let go, or gave up waiting.
    fn asked(&self) -> bool {
        matches!(*self.lock(), Swap::Release | Swap::Failed)
    }

    /// For the writer: it is done with the adapter.
    fn close(&self) {
        *self.lock() = Swap::Closed;
        self.changed.notify_all();
    }

    /// Whether the writer is gone.
    fn closed(&self) -> bool {
        matches!(*self.lock(), Swap::Closed)
    }

    /// For the reader: let go of `held` if the writer asks, then wait at
    /// most `wait` for the new link. `Ok(None)` while there is none yet.
    fn exchange(&self, held: Option<T>, wait: Duration) -> io::Result<Option<T>> {
        let mut swap = self.lock();
        if matches!(*swap, Swap::Release) {
            drop(held);
            *swap = Swap::Released;
            self.changed.notify_all();
        } else if held.is_some() && !matches!(*swap, Swap::Failed) {
            return Ok(held);
        }
        let (mut swap, _) = self
            .changed
            .wait_timeout_while(swap, wait, |s| {
                !matches!(s, Swap::Ready(_) | Swap::Failed | Swap::Closed)
            })
            .unwrap_or_else(PoisonError::into_inner);
        match std::mem::take(&mut *swap) {
            Swap::Ready(link) => Ok(Some(link)),
            Swap::Failed => Err(io::Error::other("gs-usb: opening the adapter again failed")),
            other => {
                *swap = other;
                Ok(None)
            }
        }
    }

    /// For the writer: ask the reader to let go, waiting at most `wait`;
    /// whether it did.
    fn release(&self, wait: Duration) -> bool {
        let mut swap = self.lock();
        *swap = Swap::Release;
        self.changed.notify_all();
        let (swap, _) = self
            .changed
            .wait_timeout_while(swap, wait, |s| matches!(s, Swap::Release))
            .unwrap_or_else(PoisonError::into_inner);
        matches!(*swap, Swap::Released)
    }

    /// For the writer: give the reader its new link, or `None` to stop it.
    fn deliver(&self, link: Option<T>) {
        *self.lock() = link.map_or(Swap::Failed, Swap::Ready);
        self.changed.notify_all();
    }
}

/// The waits in a row in which the adapter sent nothing, with another:
/// `failed` before it, when [`Room::sent`] was `then`; it is `now`.
fn failed_in_a_row(failed: u32, then: Option<u32>, now: u32) -> u32 {
    if then == Some(now) { failed + 1 } else { 1 }
}

/// After `failed` waits in a row in which the adapter sent nothing: whether
/// to open it again from the start, rather than restart its channel.
fn reopen_now(failed: u32) -> bool {
    failed.is_multiple_of(REOPEN_AFTER)
}

/// How long to leave the adapter alone after `useless` restarts in a row that
/// did not get frames onto the bus: not at all for the first
/// [`REOPEN_AFTER`], and then from 1 s, doubling, to [`MAX_REST`].
fn rest(useless: u32) -> Duration {
    match useless.checked_sub(REOPEN_AFTER) {
        None => Duration::ZERO,
        Some(more) => Duration::from_secs(1 << more.min(5)).min(MAX_REST),
    }
}

/// Which restarts of the adapter were of use, and when the next may be.
#[derive(Default)]
struct Restarts {
    /// Those in a row after which it sent no more than [`MAILBOXES`].
    useless: u32,
    /// [`Room::sent`] at the last one, `None` before the first.
    sent_then: Option<u32>,
    /// The adapter is left alone until then.
    until: Option<Instant>,
}

impl Restarts {
    /// Whether frames got out since the last restart, now that the adapter
    /// has sent `sent`.
    fn works(&self, sent: u32) -> bool {
        self.sent_then
            .is_none_or(|then| sent.wrapping_sub(then) > MAILBOXES)
    }

    /// Whether the adapter is being left alone at `now`.
    fn resting(&mut self, sent: u32, now: Instant) -> bool {
        if self.until.is_some() && self.works(sent) {
            *self = Self::default();
        }
        self.until.is_some_and(|until| now < until)
    }

    /// The adapter cannot send, at `now`: how long to leave it alone first,
    /// `None` to restart it now.
    fn stuck(&mut self, sent: u32, now: Instant) -> Option<Duration> {
        if self.works(sent) {
            self.useless = 0;
        } else if self.until.is_none() {
            self.useless += 1;
            let rest = rest(self.useless);
            if !rest.is_zero() {
                self.until = Some(now + rest);
                return Some(rest);
            }
        }
        self.until = None;
        self.sent_then = Some(sent);
        None
    }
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
    /// Frames the adapter said it sent, counting round.
    sent: u32,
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
            taken.sent = taken.sent.wrapping_add(1);
            self.freed.notify_all();
        }
    }

    /// How many frames the adapter said it sent, counting round.
    fn sent(&self) -> u32 {
        self.lock().sent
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
        // One cut short would get zeros for the data it lacks.
        Record::Frame(f) if bytes.len() < 12 + f.data.len() => {
            log::warn!("gs-usb: dropped a received frame that was cut short");
            None
        }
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
    /// `None` while the writer opens the adapter again.
    link: Option<Link>,
    handover: Arc<Handover>,
    channel: u8,
    room: Arc<Room>,
    /// The record being handed out, from `pos`.
    pending: [u8; FRAME_LEN],
    pos: usize,
}

impl Read for RecordReader {
    fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
        let deadline = Instant::now() + READ_TIMEOUT;
        while self.pos == FRAME_LEN {
            let left = deadline.saturating_duration_since(Instant::now());
            if self.handover.closed() {
                if let Some(mut link) = self.link.take() {
                    end_transfers(&mut link, READ_TIMEOUT);
                }
                return Ok(0);
            }
            if self.link.is_none() || self.handover.asked() {
                if let Some(link) = self.link.as_mut() {
                    end_transfers(link, READ_TIMEOUT);
                }
                self.link = self.handover.exchange(self.link.take(), left)?;
                if self.link.is_none() {
                    return Err(io::ErrorKind::TimedOut.into());
                }
                continue;
            }
            let (endpoint, _) = self.link.as_mut().expect("checked above");
            let Some(done) = endpoint.wait_next_complete(left) else {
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
            buf.set_requested_len(endpoint.max_packet_size());
            endpoint.submit(buf);
            status.map_err(transfer_error)?;
        }
        let n = out.len().min(FRAME_LEN - self.pos);
        out[..n].copy_from_slice(&self.pending[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }
}

struct RecordWriter {
    /// `None` once opening the adapter again failed.
    conn: Option<(Control, Endpoint<Bulk, Out>)>,
    /// What [`connect`] needs to open the adapter again.
    target: Selector,
    channel: u8,
    bitrate: u32,
    handover: Arc<Handover>,
    /// Waits in a row in which the adapter sent nothing.
    failed: u32,
    /// [`Room::sent`] at the last of them.
    sent_then: Option<u32>,
    restarts: Restarts,
    /// Frames dropped since the last the adapter took, while it rested.
    dropped: u32,
    room: Arc<Room>,
    /// Send [`FRAME_LEN`] + 1 bytes ([`FEATURE_LPC546XX`]).
    long: bool,
    /// The start of a record not yet whole.
    pending: Vec<u8>,
    state: State,
}

/// How long the channel stays on the bus after the adapter said it sent the
/// last frame. candleLight says so once the frame is in the CAN controller,
/// which drops what it still holds when the channel stops: a CANable 2 lost
/// frames when stopped within 2 ms, and none after 5. This leaves time for
/// all of [`IN_FLIGHT`] on a busy bus.
const SETTLE: Duration = Duration::from_millis(100);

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

/// Wait for the adapter to take what it was given, and [`SETTLE`] for that to
/// go out, then take the channel off the bus with `stop`: `Ok` only if the
/// adapter took all and `stop` succeeded, which is also when the channel
/// counts as stopped. That the last frames were acknowledged on the bus is
/// more than the adapter tells. `dropped` frames after the last one it took
/// were never given to it.
fn close_channel(
    room: &Room,
    dropped: u32,
    state: &mut State,
    stop: impl FnOnce() -> io::Result<()>,
) -> io::Result<()> {
    if *state == State::Running {
        *state = State::Closing;
    }
    let unsent = room.drain(SEND_WAIT) + dropped;
    std::thread::sleep(SETTLE);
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

/// The adapter is no longer open: opening it again failed.
fn gone() -> io::Error {
    io::Error::new(
        io::ErrorKind::NotConnected,
        "gs-usb: the adapter is not open",
    )
}

/// For a writer dropped: take the channel off the bus with `stop`, once
/// the last frames are sent, unless that was done. Best effort: the
/// adapter may be gone.
fn stop_on_drop(room: &Room, state: State, wait: Duration, stop: impl FnOnce() -> io::Result<()>) {
    if state != State::Stopped {
        room.drain(wait);
        std::thread::sleep(SETTLE);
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
        let resting = self.restarts.resting(self.room.sent(), Instant::now());
        let wait = if resting { Duration::ZERO } else { SEND_WAIT };
        let number = match self.room.take(wait) {
            Some(number) => number,
            // Dropped, as those are that a restart drops.
            None if resting => {
                self.dropped = self.dropped.saturating_add(1);
                return Ok(());
            }
            None => {
                // Nobody acknowledges, or the adapter is off the bus.
                // Starting again drops what it holds, and brings it back;
                // this frame is then the first it is given. The frames
                // taken after a restart do not count as sent: only those the
                // adapter says it sent do.
                let sent = self.room.sent();
                if let Some(rest) = self.restarts.stuck(sent, Instant::now()) {
                    log::warn!(
                        "gs-usb: the adapter cannot send: check that CAN_H and CAN_L are \
                         not swapped, the bit rate, and that another device is on the bus; \
                         dropping frames, and trying again in {rest:?}"
                    );
                    self.dropped = self.dropped.saturating_add(1);
                    return Ok(());
                }
                self.failed = failed_in_a_row(self.failed, self.sent_then, sent);
                self.sent_then = Some(sent);
                if reopen_now(self.failed) {
                    log::warn!(
                        "gs-usb: the adapter still cannot send after {} restarts; \
                         opening it again",
                        self.failed - 1
                    );
                    self.reopen()?;
                } else {
                    log::warn!(
                        "gs-usb: the adapter cannot send (is anything else on the bus?); \
                         restarting it, dropping {IN_FLIGHT} frames"
                    );
                    let control = self.control()?;
                    control.stop()?;
                    self.room.clear();
                    control.start()?;
                }
                self.room.take(Duration::ZERO).ok_or_else(|| {
                    io::Error::other("the restarted channel has no room for a frame")
                })?
            }
        };
        self.dropped = 0;
        address(&mut record, number, self.channel);
        let mut data = record.to_vec();
        if self.long {
            data.push(0);
        }
        let (_, endpoint) = self.conn.as_mut().ok_or_else(gone)?;
        let done = endpoint.transfer_blocking(Buffer::from(data), WRITE_TIMEOUT);
        done.status
            .map_err(|e| write_error(e, "the adapter takes no more frames"))
    }

    fn control(&self) -> io::Result<&Control> {
        self.conn
            .as_ref()
            .map(|(control, _)| control)
            .ok_or_else(gone)
    }

    /// Let go of the adapter, with the reader, and open it again from the
    /// start: what mends it when restarting its channel does not.
    fn reopen(&mut self) -> io::Result<()> {
        if let Some((control, _)) = self.conn.take() {
            let _ = control.stop();
        }
        self.room.clear();
        if !self.handover.release(RELEASE_WAIT) {
            self.handover.deliver(None);
            return Err(io::Error::other(
                "gs-usb: the reader did not let go of the adapter, to open it again",
            ));
        }
        // The system may be a while closing what was let go of, and refuses
        // the adapter until then.
        let since = Instant::now();
        let opened = loop {
            match connect(&self.target, self.channel, self.bitrate) {
                Err(e) if since.elapsed() < REOPEN_WAIT => {
                    log::debug!("gs-usb: not open yet: {e}");
                    std::thread::sleep(REOPEN_PAUSE);
                }
                result => break result,
            }
        };
        match opened {
            Ok(opened) => {
                log::info!(
                    "{}: opened {} {} again",
                    self.target,
                    opened.product,
                    opened.serial
                );
                self.long = opened.long;
                self.conn = Some((opened.control, opened.output));
                self.handover.deliver(Some(opened.input));
                Ok(())
            }
            Err(e) => {
                self.handover.deliver(None);
                Err(e)
            }
        }
    }

    /// Wait for the adapter to send what it holds, then take the channel
    /// off the bus: `Ok` only if both happened.
    fn close(&mut self) -> io::Result<()> {
        let conn = &self.conn;
        close_channel(&self.room, self.dropped, &mut self.state, || match conn {
            Some((control, _)) => control.stop(),
            None => Err(gone()),
        })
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
    /// [`close_record`] did. Best effort: the adapter may be gone. The
    /// reader, which had to see the last frames sent, then lets go of it.
    fn drop(&mut self) {
        if let Some((control, _)) = &self.conn {
            stop_on_drop(&self.room, self.state, READ_TIMEOUT, || control.stop());
        }
        self.handover.close();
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
        assert!(close_channel(&room, 0, &mut state, fail).is_err());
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
        assert!(close_channel(&room, 0, &mut state, ok).is_ok());
        assert_eq!(state, State::Stopped);
        stop_on_drop(&room, state, Duration::ZERO, ok);
        assert_eq!(stops.get(), 3);

        // Nor does a channel that was stopped with frames unsent.
        let mut state = State::Running;
        room.take(Duration::ZERO);
        assert_eq!(
            close_channel(&room, 0, &mut state, ok).unwrap_err().kind(),
            io::ErrorKind::TimedOut
        );
        assert_eq!(state, State::Stopped);

        // Frames the adapter was never given are unsent too.
        let (room, mut state) = (Room::default(), State::Running);
        let closed = close_channel(&room, 2, &mut state, ok);
        assert!(closed.unwrap_err().to_string().contains("last 2 frames"));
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
    fn only_frames_the_adapter_sent_end_a_run_of_failures() {
        let room = Room::default();
        while room.take(Duration::ZERO).is_some() {}
        let first = room.sent();
        assert_eq!(failed_in_a_row(0, None, first), 1);
        // Restarted: the free slots fill without anything sent.
        room.clear();
        while room.take(Duration::ZERO).is_some() {}
        assert_eq!(failed_in_a_row(1, Some(first), room.sent()), 2);
        // A late echo from before the restart is not a frame sent now.
        room.free(0);
        assert_eq!(room.sent(), first);
        room.free(IN_FLIGHT);
        assert_eq!(failed_in_a_row(2, Some(first), room.sent()), 1);
    }

    #[test]
    fn every_third_restart_in_a_row_opens_the_adapter_again() {
        let reopens: Vec<u32> = (1..=9).filter(|&n| reopen_now(n)).collect();
        assert_eq!(reopens, [3, 6, 9]);
    }

    /// Restarts `restarts` at every chance for `secs` seconds, with `echoes`
    /// frames said to be sent after each: when it did, in seconds.
    fn restarted_at(restarts: &mut Restarts, echoes: u32, secs: u64) -> Vec<u64> {
        let start = Instant::now();
        let mut sent = 0;
        let mut at = Vec::new();
        for s in 0..secs {
            let now = start + Duration::from_secs(s);
            if !restarts.resting(sent, now) && restarts.stuck(sent, now).is_none() {
                at.push(s);
                sent += echoes;
            }
        }
        at
    }

    /// #1209: also when it says it sent what is only in the controller.
    #[test]
    fn an_adapter_that_cannot_send_is_restarted_less_and_less() {
        for echoes in [0, MAILBOXES] {
            let at = restarted_at(&mut Restarts::default(), echoes, 170);
            assert_eq!(at[..3], [0, 1, 2], "at once, up to the reopening");
            let waits: Vec<u64> = at[2..].windows(2).map(|w| w[1] - w[0]).collect();
            assert_eq!(waits, [2, 3, 5, 9, 17, 31, 31, 31, 31]);
        }
    }

    #[test]
    fn an_adapter_that_sends_again_is_not_left_alone() {
        let mut restarts = Restarts::default();
        restarted_at(&mut restarts, 0, 60);
        let now = Instant::now() + Duration::from_secs(60);
        assert!(restarts.resting(MAILBOXES, now), "not on the bus yet");
        assert!(!restarts.resting(MAILBOXES + 1, now));
        // The next time it is stuck, it is restarted at once again.
        assert_eq!(restarts.stuck(100, now), None);
        assert_eq!(restarts.stuck(100, now), None);
    }

    #[test]
    fn the_reader_keeps_its_link_unless_asked() {
        let handover = Handover::<u8>::default();
        assert!(!handover.asked());
        assert_eq!(handover.exchange(Some(1), Duration::ZERO).unwrap(), Some(1));
        // Without one, it waits for one.
        assert_eq!(handover.exchange(None, Duration::ZERO).unwrap(), None);
    }

    #[test]
    fn the_reader_lets_go_and_takes_the_new_link() {
        let handover = Arc::new(Handover::<Arc<()>>::default());
        let old = Arc::new(());
        let other = handover.clone();
        let held = old.clone();
        let reader = std::thread::spawn(move || {
            while !other.asked() {
                std::thread::sleep(Duration::from_millis(1));
            }
            other.exchange(Some(held), Duration::from_secs(10))
        });
        assert!(handover.release(Duration::from_secs(10)));
        // Let go of before the writer opens the adapter again.
        assert_eq!(Arc::strong_count(&old), 1);
        let new = Arc::new(());
        handover.deliver(Some(new.clone()));
        let got = reader.join().unwrap().unwrap().unwrap();
        assert!(Arc::ptr_eq(&got, &new));
        assert!(!handover.asked());
    }

    #[test]
    fn a_writer_with_no_reader_gives_up() {
        let handover = Handover::<u8>::default();
        assert!(!handover.release(Duration::from_millis(10)));
    }

    #[test]
    fn a_failed_reopen_stops_the_reader() {
        let handover = Handover::<u8>::default();
        let _ = handover.release(Duration::ZERO);
        assert_eq!(handover.exchange(Some(1), Duration::ZERO).unwrap(), None);
        handover.deliver(None);
        assert!(handover.exchange(None, Duration::ZERO).is_err());
    }

    /// The writer gave up while the reader was away: the reader learns of it
    /// although it still has its link, and lets go of that.
    #[test]
    fn a_failed_reopen_stops_a_reader_that_was_not_asked_in_time() {
        let handover = Handover::<Arc<()>>::default();
        let link = Arc::new(());
        assert!(!handover.release(Duration::ZERO));
        handover.deliver(None);
        assert!(handover.asked());
        assert!(
            handover
                .exchange(Some(link.clone()), Duration::from_secs(10))
                .is_err()
        );
        assert_eq!(Arc::strong_count(&link), 1);
    }

    /// The writer goes: a reader that waits for a link does not wait on, and
    /// one that has its link learns of it, now and at every later read.
    #[test]
    fn the_reader_learns_that_the_writer_is_gone() {
        let handover = Arc::new(Handover::<u8>::default());
        assert!(!handover.closed());
        let other = handover.clone();
        let start = Instant::now();
        let reader = std::thread::spawn(move || other.exchange(None, Duration::from_secs(10)));
        std::thread::sleep(Duration::from_millis(20));
        handover.close();
        assert_eq!(reader.join().unwrap().unwrap(), None);
        assert!(start.elapsed() < Duration::from_secs(5));
        assert!(handover.closed() && handover.closed());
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
        // Two of its three data bytes.
        assert_eq!(received(&r[..14], 0, &room), None);
    }
}
