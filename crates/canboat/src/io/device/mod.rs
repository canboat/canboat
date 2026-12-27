// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Device-level read/write abstraction shared by the standalone
//! reader binaries (actisense-serial, ikonvert-serial, maretron-ipg)
//! and the integrated `n2kd-pipeline` binary.
//!
//! Each supported device speaks its own wire protocol (NGT-1 binary,
//! iKonvert ASCII, Maretron 0xA5 TCP), but the threading shape is
//! identical: a reader thread drains device bytes through a sans-I/O
//! decoder, and a writer thread drains a command channel back out to
//! the device. Both threads are owned by the runner here; the
//! per-device codec lives behind two small traits ([`DeviceDecoder`]
//! and [`DeviceEncoder`]) so the runner stays oblivious to the
//! protocol. The gateways with a public sans-I/O
//! [`Codec`](crate::engine::codec::Codec) (NGT-1, iKonvert, Maretron)
//! run through [`run_codec`], which shares the one codec between both
//! threads and supplies the clock.
//!
//! A typical use, through the public [`Device`](open::Device), which
//! opens the port and calls the runner:
//!
//! ```no_run
//! use canboat::bus::{BusProtocol, Device, Kind};
//! let handle = Device::new(Kind::NGT1, "/dev/ttyUSB0").open(BusProtocol::Nmea2000)?;
//! while let Ok(frame) = handle.frames_rx.recv() {
//!     println!("got pgn {}", frame.pgn);
//! }
//! # Ok::<(), std::io::Error>(())
//! ```

// The `raw` feature alone builds the runner here and the raw links; the
// rest, NMEA 2000 gateways and nodes, is the `io` feature's.
#[cfg(feature = "io")]
pub mod bst95;
#[cfg(feature = "io")]
pub mod bst_d0;
#[cfg(feature = "io")]
mod can_link;
#[cfg(feature = "io")]
pub mod canalyst;
#[cfg(feature = "io")]
pub mod canboat_csv;
#[cfg(feature = "io")]
pub mod candump;
#[cfg(feature = "io")]
pub mod ebyte;
#[cfg(feature = "io")]
pub mod gs_usb;
#[cfg(feature = "io")]
pub mod ikonvert;
#[cfg(feature = "io")]
mod iso11783_node;
pub mod kind;
#[cfg(feature = "io")]
pub mod line_gateway;
#[cfg(feature = "io")]
pub mod maretron;
#[cfg(feature = "io")]
pub mod ngt1;
#[cfg(feature = "io")]
mod node_numbers;
pub mod open;
#[cfg(feature = "io")]
mod pace;
pub mod raw;
#[cfg(feature = "io")]
pub mod replay;
#[cfg(feature = "io")]
pub mod slcan;
#[cfg(feature = "io")]
pub mod socketcan;
mod spaced;
pub mod supervisor;
#[cfg(feature = "io")]
pub mod usb_can_a;

pub use supervisor::DeviceFactory;

use std::io::{self, Read, Write};
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::engine::RawFrame;
use crate::engine::codec::{Codec, Event};

/// Events emitted by a [`DeviceDecoder`] as bytes are pumped in.
#[derive(Debug)]
pub enum DeviceEvent<F = RawFrame> {
    /// A complete N2K frame received from the bus (or, on a raw link, a
    /// single CAN frame).
    Frame(F),
    /// The codec needs the runner to write these bytes back to the
    /// device. Used by codecs whose handshake response depends on
    /// device output (e.g. Maretron `SET_MODE BINARY` after seeing
    /// `CONNECTED`).
    SendBytes(Vec<u8>),
    /// Decoded a framing or protocol error. The runner logs it.
    Error(String),
    /// The device is no use (see [`Codec::failure`]): the runner stops
    /// reading, the writer sends its shutdown bytes and stops, and
    /// [`DeviceHandle::failure`] tells why.
    Fatal(String),
}

/// Decoder half of a device codec: pushes received bytes and emits
/// [`DeviceEvent`]s.
pub trait DeviceDecoder<F = RawFrame>: Send + 'static {
    fn decode(&mut self, bytes: &[u8], events: &mut Vec<DeviceEvent<F>>);

    /// Called when a read times out with nothing received (a serial port
    /// does every 250 ms), so a decoder's own deadlines advance on a quiet
    /// line too. Nothing by default.
    fn tick(&mut self, _events: &mut Vec<DeviceEvent<F>>) {}

    /// Called once when the stream ends or fails, before the reader stops:
    /// the frames still held back for bytes that will not come now. Nothing
    /// by default.
    fn finish(&mut self, _events: &mut Vec<DeviceEvent<F>>) {}

    /// Why the device will send nothing more on this connection, once what
    /// it sent says so (an EByte gateway with no free client slot). The
    /// reader stops there and [`DeviceHandle::lost`] gives this reason, so
    /// a supervisor reconnects as after any other lost connection. `None`
    /// by default.
    fn ended(&self) -> Option<String> {
        None
    }
}

/// Encoder half: turns app-side [`RawFrame`]s into device bytes, plus
/// optional init / keepalive sequences.
pub trait DeviceEncoder<F = RawFrame>: Send + Sync + 'static {
    /// Bytes to write as soon as the connection opens (NGT-1 startup
    /// ping, iKonvert init handshake, Maretron CONNECT). Empty when
    /// the device needs no handshake.
    fn init_bytes(&self) -> Vec<u8> {
        Vec::new()
    }

    /// Optional periodic keepalive: `(interval, payload)`. `None`
    /// means the writer thread never wakes on a timer.
    fn keepalive(&self) -> Option<(Duration, Vec<u8>)> {
        None
    }

    /// Encode a [`RawFrame`] for transmission. `None` means "silently
    /// drop" — used to skip synthetic PGNs that never hit the bus.
    fn encode_frame(&self, frame: &F) -> Option<Vec<u8>>;

    /// Bytes to write when the application closes the device on purpose
    /// ([`DeviceHandle::close`]), e.g. to take a gateway off the bus.
    /// Empty when the device needs nothing.
    fn shutdown_bytes(&self) -> Vec<u8> {
        Vec::new()
    }

    /// The least time from one frame written to the next, for a device
    /// that loses frames written faster than it sends them. Zero by
    /// default.
    fn write_gap(&self) -> Duration {
        Duration::ZERO
    }

    /// Whether the device takes frames as fast as its serial port carries
    /// them. By default the writer lets the port finish each write first,
    /// which takes longer.
    fn takes_back_to_back(&self) -> bool {
        false
    }

    /// When [`Self::poll`] next has bytes to write, in Unix milliseconds
    /// (the host clock): the next packet of an ISO TP transfer. The
    /// writer wakes for it. `None` by default.
    fn next_deadline(&self) -> Option<u64> {
        None
    }

    /// The bytes due at `now_ms`.
    fn poll(&self, _now_ms: u64) -> Vec<u8> {
        Vec::new()
    }

    /// `bytes` are written, at `now_ms`: long after this returned them, for
    /// a gateway that gets them line by line.
    fn written(&self, _bytes: &[u8], _now_ms: u64) {}

    /// Whether something is still to be done for a message that it took: the
    /// receiver of an ISO TP transfer does not have all of that yet.
    fn unfinished(&self) -> bool {
        false
    }

    /// Writing failed: what is not written by now never will be.
    fn failed(&self) {}

    /// How many bytes at the start of `rest`, returned before and now next
    /// to be written, are of no use any more.
    fn skip(&self, _rest: &[u8]) -> usize {
        0
    }
}

/// Commands accepted by the writer thread.
pub(crate) enum WriterCmd<F = RawFrame> {
    Bytes(Vec<u8>),
    /// A frame to send, and when the application sent it.
    Frame(F, Instant),
    /// Write the encoder's [`DeviceEncoder::shutdown_bytes`] and stop,
    /// then tell the sender, if any, whether that succeeded.
    Shutdown(Option<mpsc::Sender<bool>>),
}

impl<F> WriterCmd<F> {
    /// `frame`, sent now.
    pub(crate) fn frame(frame: F) -> Self {
        Self::Frame(frame, Instant::now())
    }
}

/// Returned by [`run`]. Owns the reader/writer threads' join handles
/// and the channels used to talk to them. `F` is what goes in and out:
/// whole NMEA 2000 messages, or single CAN frames on a raw link.
pub struct DeviceHandle<F = RawFrame> {
    /// Frames received from the device. The reader thread drops the
    /// sender on EOF / fatal error, which closes this channel.
    pub frames_rx: mpsc::Receiver<F>,
    cmd_tx: mpsc::Sender<WriterCmd<F>>,
    joins: Vec<JoinHandle<()>>,
    /// The writer thread, joined apart from the others by [`Self::close`].
    /// `None` for a codec that has no separate writer (SocketCAN).
    writer: Option<JoinHandle<()>>,
    /// Writes the writer thread has completed, so a close can tell a
    /// writer still draining a backlog from a stuck one.
    progress: Arc<AtomicU64>,
    /// Why the device was given up on, when it was.
    failure: DeviceFailure,
    /// Why the device's frames stopped, when the device went away.
    lost: DeviceFailure,
    /// A supervised device's: set on close, join or drop, so that it stops
    /// reconnecting.
    stop: Option<StopOnDrop>,
    /// The address canboat's node on the device holds, [`CLAIM_UNCLAIMED`]
    /// while it has none; `None` where canboat runs no node.
    claim: Option<Arc<AtomicU8>>,
    /// A supervised device's sessions; `None` for a device that has only one.
    sessions: Option<Sessions>,
}

/// Which session a supervised device is in, for what must be done again
/// once the device has been away.
#[derive(Debug, Clone, Default)]
pub(crate) struct Sessions(Arc<AtomicU64>);

impl Sessions {
    /// A session opens or ends: the count is odd while one is open.
    pub(crate) fn turn(&self) {
        self.0.fetch_add(1, Ordering::AcqRel);
    }

    /// The open session's number, unlike any before it; `None` while the
    /// device is away.
    #[cfg_attr(not(feature = "bridge"), allow(dead_code))]
    pub(crate) fn current(&self) -> Option<u64> {
        let count = self.0.load(Ordering::Acquire);
        (count % 2 == 1).then_some(count)
    }
}

/// What [`DeviceHandle::claimed_address`] reads while canboat's node holds
/// no address.
pub(crate) const CLAIM_UNCLAIMED: u8 = 254;

/// Sets its flag when dropped: a supervised [`DeviceHandle`]'s, so that
/// letting go of the handle stops the reconnecting too.
struct StopOnDrop(Arc<AtomicBool>);

impl Drop for StopOnDrop {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Relaxed);
    }
}

/// Why a device stopped: see [`DeviceHandle::failure`] and
/// [`DeviceHandle::lost`]. Clone it out of a [`DeviceHandle`] to ask once
/// the frames have stopped.
#[derive(Debug, Clone, Default)]
pub struct DeviceFailure(Arc<std::sync::OnceLock<Reason>>);

#[derive(Debug)]
struct Reason {
    why: String,
    /// See [`DeviceFailure::cannot_send`].
    cannot_send: bool,
}

impl DeviceFailure {
    /// The reason, once there is one.
    pub fn get(&self) -> Option<&str> {
        self.0.get().map(|r| r.why.as_str())
    }

    /// Record `why`, unless a reason is already there.
    pub(crate) fn set(&self, why: &str) {
        let _ = self.0.set(Reason {
            why: why.to_owned(),
            cannot_send: false,
        });
    }

    /// Record `why` writing failed with `e`, unless a reason is already there.
    pub(crate) fn set_write_failed(&self, why: &str, e: &io::Error) {
        let _ = self.0.set(Reason {
            why: why.to_owned(),
            cannot_send: is_write_timeout(e),
        });
    }

    /// Whether the device was there but took nothing more to send. A CAN
    /// adapter does that when its frames do not get onto the bus, and may
    /// disturb the bus each time it tries.
    pub(crate) fn cannot_send(&self) -> bool {
        self.0.get().is_some_and(|r| r.cannot_send)
    }
}

/// Returned by [`DeviceHandle::send_frame`] / [`FrameSender::send_frame`]
/// when the writer thread has gone away (either the device closed or
/// the runner shut down).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeviceWriterGone;

impl std::fmt::Display for DeviceWriterGone {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("device writer is no longer accepting frames")
    }
}

impl std::error::Error for DeviceWriterGone {}

impl<F: Send + 'static> DeviceHandle<F> {
    /// Why the device was given up on, if it is: its frames stop then.
    /// Clone it to ask once they have.
    pub fn failure(&self) -> DeviceFailure {
        self.failure.clone()
    }

    /// Why the device's frames stopped, when the device went away without
    /// being closed: a read error (a gateway that reset the connection), its
    /// end of stream, or the device's own `--timeout`. Unlike a
    /// [`failure`](Self::failure), reconnecting may mend it.
    pub fn lost(&self) -> DeviceFailure {
        self.lost.clone()
    }

    /// The source address canboat's node on the device holds, if it runs
    /// one and has claimed an address.
    pub fn claimed_address(&self) -> Option<u8> {
        self.claim
            .as_ref()
            .map(|claim| claim.load(Ordering::Relaxed))
            .filter(|&address| address < CLAIM_UNCLAIMED)
    }

    /// The node's live claim address, for the parts of `canboat server`
    /// that stamp it on what they send.
    #[cfg_attr(not(feature = "bridge"), allow(dead_code))]
    pub(crate) fn claim_atom(&self) -> Option<Arc<AtomicU8>> {
        self.claim.clone()
    }

    /// The supervised device's sessions, `None` for one that has only one.
    #[cfg_attr(not(feature = "bridge"), allow(dead_code))]
    pub(crate) fn sessions(&self) -> Option<Sessions> {
        self.sessions.clone()
    }

    /// Have [`claimed_address`](Self::claimed_address) read `claim`.
    #[cfg_attr(not(feature = "io"), allow(dead_code))]
    pub(crate) fn with_claim(mut self, claim: Arc<AtomicU8>) -> Self {
        self.claim = Some(claim);
        self
    }

    /// Queue a frame to be encoded and written to the device.
    pub fn send_frame(&self, frame: F) -> Result<(), DeviceWriterGone> {
        self.cmd_tx
            .send(WriterCmd::frame(frame))
            .map_err(|_| DeviceWriterGone)
    }

    /// Clone-able sender, for handing off to a producer thread.
    pub fn frame_sender(&self) -> FrameSender<F> {
        FrameSender {
            cmd_tx: self.cmd_tx.clone(),
        }
    }

    /// Signal shutdown to the writer thread and wait for both threads
    /// to exit.
    pub fn join(self) {
        // A supervised device stops reconnecting.
        drop(self.stop);
        // Nothing receives any more: a reader that only stops when its
        // send fails (replay) must see that, or the join waits for ever.
        drop(self.frames_rx);
        drop(self.cmd_tx);
        for j in self.joins.into_iter().chain(self.writer) {
            let _ = j.join();
        }
    }

    /// Close the device on purpose: the writer finishes what is queued,
    /// sends the encoder's [`DeviceEncoder::shutdown_bytes`] (an iKonvert
    /// goes off the bus) and stops. See [`DeviceCloser::close`] for the
    /// wait; a writer that stops making progress is left behind rather
    /// than hanging shutdown. The reader thread is not joined: it may be
    /// blocked reading the device, and ends with it.
    pub fn close(self) -> Closed {
        let closed = self.closer().close(CLOSE_TIMEOUT);
        match closed {
            Closed::Confirmed | Closed::Gone => {
                if let Some(writer) = self.writer {
                    let _ = writer.join();
                }
            }
            Closed::Unconfirmed => {
                log::warn!("the device did not confirm closing; leaving it");
            }
        }
        closed
    }

    /// A handle another thread can [`close`](DeviceCloser::close) the
    /// device with — for a signal handler while this thread is busy
    /// reading.
    pub fn closer(&self) -> DeviceCloser<F> {
        DeviceCloser {
            cmd_tx: self.cmd_tx.clone(),
            progress: self.progress.clone(),
            stop: self.stop.as_ref().map(|stop| stop.0.clone()),
        }
    }
}

/// How long [`DeviceHandle::close`] waits for the device to confirm, or —
/// while it is still draining a backlog — for its next completed write.
pub const CLOSE_TIMEOUT: Duration = Duration::from_secs(2);

/// How a [`close`](DeviceHandle::close) went.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Closed {
    /// Everything queued and the goodbye (if any) were written and
    /// flushed. An ISO TP transfer that its receiver has not acknowledged
    /// by then is not waited for: a warning in the log tells.
    Confirmed,
    /// The device had already gone: its writer had stopped (the device
    /// was unplugged, or timed out), so there was nothing left to close.
    Gone,
    /// The goodbye could not be written, or the writer stopped making
    /// progress: a gateway may still be on the bus.
    Unconfirmed,
}

/// Closes a device from another thread; see [`DeviceHandle::closer`].
pub struct DeviceCloser<F = RawFrame> {
    cmd_tx: mpsc::Sender<WriterCmd<F>>,
    progress: Arc<AtomicU64>,
    /// A supervised device's stop flag.
    stop: Option<Arc<AtomicBool>>,
}

impl<F> Clone for DeviceCloser<F> {
    fn clone(&self) -> Self {
        Self {
            cmd_tx: self.cmd_tx.clone(),
            progress: self.progress.clone(),
            stop: self.stop.clone(),
        }
    }
}

impl<F> DeviceCloser<F> {
    /// [`DeviceHandle::close`] from elsewhere: the writer finishes what is
    /// queued, sends the encoder's shutdown bytes and stops. Waits for that
    /// as long as the writer keeps completing writes, giving up only after
    /// `timeout` without one — a long backlog still drains, a stuck writer
    /// does not hang the caller.
    pub fn close(&self, timeout: Duration) -> Closed {
        // A supervised device: no reconnecting after this.
        if let Some(stop) = &self.stop {
            stop.store(true, Ordering::Relaxed);
        }
        let (done_tx, done_rx) = mpsc::channel();
        if self
            .cmd_tx
            .send(WriterCmd::Shutdown(Some(done_tx)))
            .is_err()
        {
            return Closed::Gone;
        }
        loop {
            let before = self.progress.load(Ordering::Relaxed);
            match done_rx.recv_timeout(timeout) {
                Ok(true) => return Closed::Confirmed,
                Ok(false) => return Closed::Unconfirmed,
                // The writer ended without getting to the shutdown: it
                // stopped on a failed write, the device is gone.
                Err(mpsc::RecvTimeoutError::Disconnected) => return Closed::Gone,
                Err(mpsc::RecvTimeoutError::Timeout)
                    if self.progress.load(Ordering::Relaxed) != before => {}
                Err(mpsc::RecvTimeoutError::Timeout) => return Closed::Unconfirmed,
            }
        }
    }
}

/// Clone-able sender for [`DeviceHandle::send_frame`].
pub struct FrameSender<F = RawFrame> {
    cmd_tx: mpsc::Sender<WriterCmd<F>>,
}

impl<F> Clone for FrameSender<F> {
    fn clone(&self) -> Self {
        Self {
            cmd_tx: self.cmd_tx.clone(),
        }
    }
}

impl<F> FrameSender<F> {
    pub fn send_frame(&self, frame: F) -> Result<(), DeviceWriterGone> {
        self.cmd_tx
            .send(WriterCmd::frame(frame))
            .map_err(|_| DeviceWriterGone)
    }
}

#[cfg(test)]
impl<F> FrameSender<F> {
    /// A sender whose frames arrive on the receiver, with no device behind it.
    pub(crate) fn for_test() -> (Self, mpsc::Receiver<WriterCmd<F>>) {
        let (cmd_tx, cmd_rx) = mpsc::channel();
        (Self { cmd_tx }, cmd_rx)
    }
}

/// Whether a write failed because the device took nothing for too long. A
/// socket's timeout is WouldBlock on Unix.
pub(crate) fn is_write_timeout(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock
    )
}

/// Build a [`DeviceHandle`] from already-wired channels and thread
/// handles. Used by codecs whose I/O model isn't byte-stream-shaped
/// (e.g. `socketcan`) and can't use the generic [`run`] runner below.
#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
///
/// `progress` counts the device's completed writes, as the generic
/// writer's does, so a close can tell a draining backlog from a stuck one.
/// `failure` is the codec's to set when it gives the device up, `lost`
/// when the device goes away.
pub(crate) fn from_parts<F>(
    frames_rx: mpsc::Receiver<F>,
    cmd_tx: mpsc::Sender<WriterCmd<F>>,
    joins: Vec<JoinHandle<()>>,
    progress: Arc<AtomicU64>,
    failure: DeviceFailure,
    lost: DeviceFailure,
) -> DeviceHandle<F> {
    DeviceHandle {
        frames_rx,
        cmd_tx,
        joins,
        writer: None,
        progress,
        failure,
        lost,
        stop: None,
        claim: None,
        sessions: None,
    }
}

/// Generic two-thread runner. Each codec module wraps this with its
/// own [`DeviceDecoder`] / [`DeviceEncoder`] impls.
pub fn run<F: Send + 'static, D: DeviceDecoder<F>, E: DeviceEncoder<F>>(
    decoder: D,
    encoder: E,
    mut reader: Box<dyn Read + Send>,
    mut writer: Box<dyn Write + Send>,
) -> DeviceHandle<F> {
    let (frames_tx, frames_rx) = mpsc::channel::<F>();
    let (cmd_tx, cmd_rx) = mpsc::channel::<WriterCmd<F>>();
    let cmd_tx_for_reader = cmd_tx.clone();

    let init = encoder.init_bytes();
    let keepalive = encoder.keepalive();
    let progress = Arc::new(AtomicU64::new(0));
    let writer_progress = progress.clone();
    let closed = Arc::new(AtomicBool::new(false));
    let reader_closed = closed.clone();

    let lost = DeviceFailure::default();
    let writer_lost = lost.clone();
    let writer_join = thread::Builder::new()
        .name("device-writer".into())
        .spawn(move || {
            let on_purpose = writer_thread(
                &mut *writer,
                encoder,
                init,
                keepalive,
                cmd_rx,
                &writer_progress,
                &writer_lost,
            );
            // Before the writer is dropped, which may end the reader.
            closed.store(on_purpose, Ordering::Release);
        })
        .expect("spawn device writer");

    let failure = DeviceFailure::default();
    let reader_failure = failure.clone();
    let reader_lost = lost.clone();
    let reader_join = thread::Builder::new()
        .name("device-reader".into())
        .spawn(move || {
            reader_thread(
                &mut *reader,
                decoder,
                frames_tx,
                cmd_tx_for_reader,
                &reader_failure,
                &reader_lost,
                &reader_closed,
            )
        })
        .expect("spawn device reader");

    DeviceHandle {
        frames_rx,
        cmd_tx,
        joins: vec![reader_join],
        writer: Some(writer_join),
        progress,
        failure,
        lost,
        stop: None,
        claim: None,
        sessions: None,
    }
}

/// Run a sans-I/O [`Codec`] under [`run`]: the reader thread feeds it
/// the bytes it reads, the writer thread has it encode frames, and both
/// pass it the host clock. `fixtime`, when set, replaces the timestamp of
/// every frame it produces (canboat's `-fixtime`, for reproducible output).
pub fn run_codec<C: Codec + Send + 'static>(
    codec: C,
    fixtime: Option<String>,
    reader: Box<dyn Read + Send>,
    writer: Box<dyn Write + Send>,
) -> DeviceHandle {
    let codec = Arc::new(Mutex::new(codec));
    let stray = Arc::new(Mutex::new(Vec::new()));
    let decoder = CodecDecoder {
        codec: codec.clone(),
        fixtime,
        events: Vec::with_capacity(8),
        stray: stray.clone(),
    };
    run(decoder, CodecEncoder { codec, stray }, reader, writer)
}

/// The host clock in Unix milliseconds, as the codecs take it.
pub(crate) fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

/// The locked codec; a panic in the other thread does not lose it.
fn lock<C>(codec: &Mutex<C>) -> std::sync::MutexGuard<'_, C> {
    codec
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// The reader thread's view of a shared [`Codec`].
struct CodecDecoder<C> {
    codec: Arc<Mutex<C>>,
    fixtime: Option<String>,
    events: Vec<Event>,
    /// What a tick on the writer's deadline produced that is not bytes to
    /// write, for the reader to deliver.
    stray: Arc<Mutex<Vec<Event>>>,
}

impl<C> CodecDecoder<C> {
    fn deliver(&mut self, out: &mut Vec<DeviceEvent>) {
        let mut stray = std::mem::take(&mut *lock(&self.stray));
        stray.append(&mut self.events);
        out.extend(stray.into_iter().map(|ev| match ev {
            Event::Frame(mut f) => {
                if let Some(ts) = &self.fixtime {
                    f.timestamp = Some(ts.clone());
                }
                DeviceEvent::Frame(f)
            }
            Event::Send(b) => DeviceEvent::SendBytes(b),
            Event::Error(e) => DeviceEvent::Error(e),
        }));
    }
}

impl<C: Codec + Send + 'static> DeviceDecoder for CodecDecoder<C> {
    fn decode(&mut self, bytes: &[u8], events: &mut Vec<DeviceEvent>) {
        let failure = {
            let mut codec = lock(&self.codec);
            codec.receive(bytes, now_ms(), &mut self.events);
            codec.failure().map(str::to_owned)
        };
        self.deliver(events);
        events.extend(failure.map(DeviceEvent::Fatal));
    }

    fn tick(&mut self, events: &mut Vec<DeviceEvent>) {
        let failure = {
            let mut codec = lock(&self.codec);
            codec.tick(now_ms(), &mut self.events);
            codec.failure().map(str::to_owned)
        };
        self.deliver(events);
        events.extend(failure.map(DeviceEvent::Fatal));
    }
}

/// The writer thread's view of a shared [`Codec`].
struct CodecEncoder<C> {
    codec: Arc<Mutex<C>>,
    stray: Arc<Mutex<Vec<Event>>>,
}

impl<C: Codec + Send + 'static> DeviceEncoder for CodecEncoder<C> {
    fn init_bytes(&self) -> Vec<u8> {
        lock(&self.codec).open()
    }

    fn keepalive(&self) -> Option<(Duration, Vec<u8>)> {
        lock(&self.codec).keepalive()
    }

    fn encode_frame(&self, frame: &RawFrame) -> Option<Vec<u8>> {
        match lock(&self.codec).send_at(frame, now_ms()) {
            Ok(bytes) => Some(bytes),
            Err(why) => {
                log::debug!("not sending PGN {}: {why}", frame.pgn);
                None
            }
        }
    }

    fn shutdown_bytes(&self) -> Vec<u8> {
        lock(&self.codec).close()
    }

    fn takes_back_to_back(&self) -> bool {
        lock(&self.codec).takes_back_to_back()
    }

    fn next_deadline(&self) -> Option<u64> {
        lock(&self.codec).next_deadline()
    }

    /// Tick the codec at its deadline: the bytes it sends are written, and
    /// anything else it has is left for the reader.
    fn poll(&self, now_ms: u64) -> Vec<u8> {
        let mut events = Vec::new();
        lock(&self.codec).tick(now_ms, &mut events);
        let mut bytes = Vec::new();
        let mut stray = lock(&self.stray);
        for ev in events {
            match ev {
                Event::Send(b) => bytes.extend(b),
                ev => stray.push(ev),
            }
        }
        bytes
    }
}

fn reader_thread<F, D: DeviceDecoder<F>>(
    reader: &mut dyn Read,
    mut decoder: D,
    frames_tx: mpsc::Sender<F>,
    cmd_tx: mpsc::Sender<WriterCmd<F>>,
    failure: &DeviceFailure,
    lost: &DeviceFailure,
    closed: &AtomicBool,
) {
    let mut buf = [0u8; 4096];
    let mut events: Vec<DeviceEvent<F>> = Vec::with_capacity(8);
    // Hand the decoder's events on; `false` once a channel is gone.
    let deliver = |events: &mut Vec<DeviceEvent<F>>| -> bool {
        for ev in events.drain(..) {
            match ev {
                DeviceEvent::Frame(f) => {
                    if frames_tx.send(f).is_err() {
                        return false;
                    }
                }
                DeviceEvent::SendBytes(b) => {
                    if cmd_tx.send(WriterCmd::Bytes(b)).is_err() {
                        return false;
                    }
                }
                DeviceEvent::Error(e) => {
                    log::warn!("device decode error: {e}");
                }
                DeviceEvent::Fatal(e) => {
                    log::error!("{e}");
                    failure.set(&e);
                    // Nothing more goes to a device given up on: the writer
                    // sends the encoder's goodbye (an SLCAN close) and stops.
                    let _ = cmd_tx.send(WriterCmd::Shutdown(None));
                    return false;
                }
            }
        }
        true
    };
    loop {
        // The writer gave the device up.
        if lost.cannot_send() {
            decoder.finish(&mut events);
            deliver(&mut events);
            return;
        }
        match reader.read(&mut buf) {
            // The stream of a device that was closed ends too.
            Ok(0) => {
                decoder.finish(&mut events);
                deliver(&mut events);
                if !closed.load(Ordering::Acquire) {
                    lost.set("the device ended the connection");
                }
                return;
            }
            Ok(n) => {
                decoder.decode(&buf[..n], &mut events);
                if !deliver(&mut events) {
                    return;
                }
                if let Some(why) = decoder.ended() {
                    lost.set(&why);
                    return;
                }
            }
            Err(e) if is_read_timeout(&e) => {
                decoder.tick(&mut events);
                if !deliver(&mut events) {
                    return;
                }
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => {
                decoder.finish(&mut events);
                deliver(&mut events);
                let why = format!("device read error: {e}");
                log::error!("{why}");
                lost.set(&why);
                return;
            }
        }
    }
}

/// Whether a read error is only the read timing out, to read on after.
/// A serial port's timeout is TimedOut, made up by the serial2 crate;
/// a socket's read timeout is WouldBlock on Unix, TimedOut on Windows.
/// On Unix an ETIMEDOUT from the OS is the connection timing out instead:
/// its TCP keepalive got no answer from the gateway (canboat#1039).
fn is_read_timeout(e: &io::Error) -> bool {
    match e.kind() {
        io::ErrorKind::WouldBlock => true,
        io::ErrorKind::TimedOut => cfg!(windows) || e.raw_os_error().is_none(),
        _ => false,
    }
}

/// Write `bytes` that `encoder` returned. A writer may take them line by
/// line, over seconds: each write is progress, and `encoder` hears of the
/// whole lines that went out and may have second thoughts about the next.
fn write_batch<F, E: DeviceEncoder<F>>(
    writer: &mut dyn Write,
    encoder: &E,
    bytes: &[u8],
    progress: &AtomicU64,
) -> io::Result<()> {
    // Up to where they are written, and up to where `encoder` knows.
    let (mut done, mut told) = (0, 0);
    loop {
        if told == done {
            done += encoder.skip(&bytes[done..]);
            told = done;
        }
        if done == bytes.len() {
            return Ok(());
        }
        // The rest of a line that a write stopped in, on its own: there may be
        // second thoughts after it.
        let line = bytes[done..].iter().position(|&b| b == b'\n');
        let end = match line {
            Some(at) if told != done => done + at + 1,
            _ => bytes.len(),
        };
        match writer.write(&bytes[done..end]) {
            Ok(0) => return Err(io::ErrorKind::WriteZero.into()),
            Ok(n) => done += n,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
        progress.fetch_add(1, Ordering::Relaxed);
        let whole = if done == bytes.len() {
            done
        } else {
            let line = bytes[told..done].iter().rposition(|&b| b == b'\n');
            line.map_or(told, |at| told + at + 1)
        };
        encoder.written(&bytes[told..whole], now_ms());
        told = whole;
    }
}

/// Write what comes in on `rx`. True when that ended because the device was
/// closed, false when a write failed or nobody can send any more.
fn writer_thread<F, E: DeviceEncoder<F>>(
    writer: &mut dyn Write,
    encoder: E,
    init: Vec<u8>,
    keepalive: Option<(Duration, Vec<u8>)>,
    rx: mpsc::Receiver<WriterCmd<F>>,
    progress: &AtomicU64,
    lost: &DeviceFailure,
) -> bool {
    let gap = encoder.write_gap();
    let mut last_frame: Option<Instant> = None;
    if !init.is_empty() {
        if let Err(e) = writer.write_all(&init) {
            let why = format!("device init write failed: {e}");
            log::error!("{why}");
            lost.set_write_failed(&why, &e);
            return false;
        }
        let _ = writer.flush();
    }

    let back_to_back = encoder.takes_back_to_back();
    // Written, but perhaps still on its way out of a serial port.
    let mut unflushed = false;
    let mut next_keepalive = keepalive.as_ref().map(|(d, _)| Instant::now() + *d);

    loop {
        let now = Instant::now();
        // The encoder's own deadline (ISO TP pacing), on the host clock.
        let due = encoder
            .next_deadline()
            .map(|at| now + Duration::from_millis(at.saturating_sub(now_ms())));
        let wake = match (due, next_keepalive) {
            (Some(d), Some(k)) => Some(d.min(k)),
            (d, k) => d.or(k),
        };
        let waiting = rx.try_recv().ok();
        if (waiting.is_none() || !back_to_back) && unflushed && writer.flush().is_ok() {
            unflushed = false;
        }
        let cmd = match (waiting, wake) {
            (Some(cmd), _) => cmd,
            (None, Some(wake)) => {
                match rx.recv_timeout(wake.saturating_duration_since(Instant::now())) {
                    Ok(cmd) => cmd,
                    Err(mpsc::RecvTimeoutError::Timeout) if due == Some(wake) => {
                        match encoder.poll(now_ms()) {
                            b if b.is_empty() => continue,
                            b => WriterCmd::Bytes(b),
                        }
                    }
                    Err(mpsc::RecvTimeoutError::Timeout) => {
                        let Some((interval, payload)) = &keepalive else {
                            continue;
                        };
                        if let Err(e) = writer.write_all(payload) {
                            let why = format!("device keepalive failed: {e}");
                            log::warn!("{why}");
                            lost.set_write_failed(&why, &e);
                            return false;
                        }
                        let _ = writer.flush();
                        next_keepalive = Some(Instant::now() + *interval);
                        continue;
                    }
                    Err(mpsc::RecvTimeoutError::Disconnected) => return false,
                }
            }
            (None, None) => match rx.recv() {
                Ok(cmd) => cmd,
                Err(_) => return false,
            },
        };

        let bytes = match cmd {
            WriterCmd::Bytes(b) => b,
            WriterCmd::Frame(f, _) => match encoder.encode_frame(&f) {
                Some(b) => {
                    // Space frames for a device that loses them otherwise.
                    if let Some(last) = last_frame {
                        let wait = (last + gap).saturating_duration_since(Instant::now());
                        if !wait.is_zero() {
                            thread::sleep(wait);
                        }
                    }
                    if !gap.is_zero() {
                        last_frame = Some(Instant::now());
                    }
                    b
                }
                None => continue,
            },
            WriterCmd::Shutdown(done) => {
                // What the encoder has ready still goes, and counts.
                let last = encoder.poll(now_ms());
                if !last.is_empty() {
                    if let Err(e) = write_batch(writer, &encoder, &last, progress) {
                        encoder.failed();
                        log::warn!("device write failed: {e}");
                        if let Some(done) = done {
                            let _ = done.send(false);
                        }
                        return true;
                    }
                    unflushed = true;
                }
                let bytes = encoder.shutdown_bytes();
                let sent = bytes.is_empty() && !unflushed
                    || match writer.write_all(&bytes).and_then(|()| writer.flush()) {
                        Ok(()) => true,
                        Err(e) => {
                            log::warn!("device shutdown write failed: {e}");
                            false
                        }
                    };
                if encoder.unfinished() {
                    log::warn!("closing with an ISO TP transfer unfinished");
                }
                if let Some(done) = done {
                    let _ = done.send(sent);
                }
                return true;
            }
        };
        if let Err(e) = write_batch(writer, &encoder, &bytes, progress) {
            encoder.failed();
            let why = format!("device write failed: {e}");
            log::error!("{why}");
            // After a timeout the device is still there, and its reader would
            // go on with nothing sent ever again: this ends the session. After
            // another error the reader meets the end of the device itself.
            lost.set_write_failed(&why, &e);
            return false;
        }
        unflushed = true;
        // Push the keepalive deadline forward — every real write
        // counts as activity.
        if let Some((interval, _)) = keepalive.as_ref() {
            next_keepalive = Some(Instant::now() + *interval);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A line that stays quiet: every read times out, then it closes.
    struct QuietThenEof(u32);
    impl Read for QuietThenEof {
        fn read(&mut self, _buf: &mut [u8]) -> io::Result<usize> {
            if self.0 == 0 {
                return Ok(0);
            }
            self.0 -= 1;
            // Both kinds of read timeout: a serial port's, and a TCP
            // socket's on Unix.
            if self.0.is_multiple_of(2) {
                Err(io::ErrorKind::WouldBlock.into())
            } else {
                Err(io::ErrorKind::TimedOut.into())
            }
        }
    }

    /// Emits one frame per tick.
    struct Ticker;
    impl DeviceDecoder for Ticker {
        fn decode(&mut self, _bytes: &[u8], _events: &mut Vec<DeviceEvent>) {}
        fn tick(&mut self, events: &mut Vec<DeviceEvent>) {
            events.push(DeviceEvent::Frame(RawFrame::new(
                None,
                0,
                1,
                0,
                0,
                std::iter::empty(),
            )));
        }
    }

    struct NoEncoder;
    impl DeviceEncoder for NoEncoder {
        fn encode_frame(&self, _frame: &RawFrame) -> Option<Vec<u8>> {
            None
        }
    }

    /// Collects what the writer thread writes.
    #[derive(Clone, Default)]
    struct Sink(Arc<Mutex<Vec<u8>>>);
    impl Write for Sink {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    /// A codec under the threaded runner: `open` goes out first, the
    /// handshake reply it asks for reaches the writer, frames come out
    /// with `fixtime` stamped on, sends are encoded by the same codec, and
    /// closing writes its goodbye.
    #[test]
    fn run_codec_drives_a_codec_on_threads() {
        use crate::engine::codec::maretron::{Config, Maretron};
        use crate::engine::format::maretron_ipg::{
            F1_SYNC_BIT, FRAME_SYNC, build_connect, build_frame, build_set_mode_binary,
        };

        let mut input = b"CONNECTED\t1234567\0".to_vec();
        input.extend([
            FRAME_SYNC,
            F1_SYNC_BIT | (6 << 4) | (1 << 1),
            0xF1,
            0x01,
            0x17,
            1,
            0x42,
        ]);
        let sink = Sink::default();
        let handle = run_codec(
            Maretron::new(Config {
                password: "pw".into(),
            }),
            Some("fixed".into()),
            Box::new(io::Cursor::new(input)),
            Box::new(sink.clone()),
        );

        let frame = handle.frames_rx.recv().expect("a frame");
        assert_eq!(frame.pgn, 0xF101);
        assert_eq!(frame.timestamp.as_deref(), Some("fixed"));

        let out = RawFrame::new(None, 3, 127508, 17, 255, [1u8, 2, 3, 4, 5, 6, 7, 8]);
        handle.send_frame(out.clone()).unwrap();
        assert_eq!(handle.close(), Closed::Confirmed);

        let mut expected = build_connect("pw");
        expected.extend(build_set_mode_binary());
        expected.extend(build_frame(out.pgn, out.prio, out.dst, &out.data).unwrap());
        assert_eq!(*sink.0.lock().unwrap(), expected);
    }

    /// A BAM's data packets go out at the codec's deadlines, 50 ms apart,
    /// though the reader only ticks every 250 ms of a quiet line.
    #[test]
    fn the_writer_sends_at_the_codecs_deadlines() {
        use crate::engine::BusProtocol;
        use crate::engine::codec::bst95::Bst95;
        use crate::engine::format::bst::{BdtpDecoder, bst95_message};

        /// A quiet line, for a second.
        struct Quiet(u32);
        impl Read for Quiet {
            fn read(&mut self, _buf: &mut [u8]) -> io::Result<usize> {
                if self.0 == 0 {
                    return Ok(0);
                }
                self.0 -= 1;
                thread::sleep(Duration::from_millis(250));
                Err(io::ErrorKind::WouldBlock.into())
            }
        }
        let sink = Sink::default();
        let handle = run_codec(
            Bst95::new(BusProtocol::J1939),
            None,
            Box::new(Quiet(4)),
            Box::new(sink.clone()),
        );
        let started = Instant::now();
        let bam = RawFrame::new(None, 6, 65260, 0x21, 255, [7u8; 20]);
        handle.send_frame(bam).unwrap();
        let packets = |sink: &Sink| {
            let mut d = BdtpDecoder::default();
            sink.0
                .lock()
                .unwrap()
                .iter()
                .filter_map(|&b| d.push_byte(b))
                .filter_map(|m| bst95_message(&m))
                .count()
        };
        while packets(&sink) < 4 && started.elapsed() < Duration::from_secs(2) {
            thread::sleep(Duration::from_millis(5));
        }
        let took = started.elapsed();
        assert_eq!(packets(&sink), 4, "the announcement and three packets");
        assert!(took >= Duration::from_millis(150), "{took:?}");
        assert!(
            took < Duration::from_millis(600),
            "not paced by the tick: {took:?}"
        );
        handle.close();
    }

    /// A codec that finds the device is the wrong one stops the reader:
    /// the frames end, and the handle says why. The bytes after the one
    /// that told it are not read.
    #[test]
    fn a_codec_failure_ends_the_device() {
        struct Picky(bool);
        impl Codec for Picky {
            fn receive(&mut self, bytes: &[u8], _now_ms: u64, events: &mut Vec<Event>) {
                for &b in bytes {
                    if b == b'!' {
                        self.0 = true;
                    } else if !self.0 {
                        events.push(Event::Frame(RawFrame::new(None, 6, 127508, 1, 255, [b])));
                    }
                }
            }
            fn send(
                &mut self,
                _frame: &RawFrame,
            ) -> Result<Vec<u8>, crate::engine::codec::Refused> {
                Ok(Vec::new())
            }
            fn failure(&self) -> Option<&str> {
                self.0.then_some("not the device")
            }
        }
        let handle = run_codec(
            Picky(false),
            None,
            Box::new(io::Cursor::new(b"a!".to_vec())),
            Box::new(Sink::default()),
        );
        let failure = handle.failure();
        let frames: Vec<RawFrame> = handle.frames_rx.iter().collect();
        assert_eq!(frames.len(), 1);
        assert_eq!(failure.get(), Some("not the device"));
    }

    /// A device given up on gets nothing more: the writer sends its
    /// goodbye and stops, so later frames are refused, not written.
    #[test]
    fn a_fatal_event_shuts_the_writer_down() {
        struct Refuses;
        impl DeviceDecoder for Refuses {
            fn decode(&mut self, _bytes: &[u8], events: &mut Vec<DeviceEvent>) {
                events.push(DeviceEvent::Fatal("refused".into()));
            }
        }
        struct Says;
        impl DeviceEncoder for Says {
            fn encode_frame(&self, _frame: &RawFrame) -> Option<Vec<u8>> {
                Some(b"frame".to_vec())
            }
            fn shutdown_bytes(&self) -> Vec<u8> {
                b"bye".to_vec()
            }
        }
        let sink = Sink::default();
        let handle = run(
            Refuses,
            Says,
            Box::new(io::Cursor::new(b"!".to_vec())),
            Box::new(sink.clone()),
        );
        let failure = handle.failure();
        assert_eq!(handle.frames_rx.iter().count(), 0);
        assert_eq!(failure.get(), Some("refused"));
        let frame = RawFrame::new(None, 6, 127508, 1, 255, [1u8]);
        let deadline = Instant::now() + Duration::from_secs(2);
        while handle.send_frame(frame.clone()).is_ok() {
            assert!(
                Instant::now() < deadline,
                "the writer is still taking frames"
            );
            thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(*sink.0.lock().unwrap(), b"bye");
        assert_eq!(handle.close(), Closed::Gone);
    }

    /// A decoder's deadlines advance on a quiet line: each read timeout
    /// ticks it, and what the tick produces is delivered.
    #[test]
    fn read_timeouts_tick_the_decoder() {
        let handle = run(
            Ticker,
            NoEncoder,
            Box::new(QuietThenEof(3)),
            Box::new(io::sink()),
        );
        let ticks = handle.frames_rx.iter().count();
        assert_eq!(ticks, 3);
    }

    /// A gateway that reboots resets the connection: the frames end and
    /// the handle says why, so `interface` can exit with an error.
    #[test]
    fn a_read_error_loses_the_device() {
        struct Reset;
        impl Read for Reset {
            fn read(&mut self, _buf: &mut [u8]) -> io::Result<usize> {
                Err(io::ErrorKind::ConnectionReset.into())
            }
        }
        let handle = run(Ticker, NoEncoder, Box::new(Reset), Box::new(io::sink()));
        let (failure, lost) = (handle.failure(), handle.lost());
        assert_eq!(handle.frames_rx.iter().count(), 0);
        assert_eq!(failure.get(), None);
        assert_eq!(lost.get(), Some("device read error: connection reset"));
    }

    /// A TCP keepalive that got no answer ends the read with ETIMEDOUT:
    /// the gateway is gone, though the error is TimedOut like a serial
    /// port's read timeout (canboat#1039).
    #[cfg(all(unix, feature = "io"))]
    #[test]
    fn a_connection_timing_out_loses_the_device() {
        struct KeepaliveGaveUp;
        impl Read for KeepaliveGaveUp {
            fn read(&mut self, _buf: &mut [u8]) -> io::Result<usize> {
                Err(io::Error::from_raw_os_error(libc::ETIMEDOUT))
            }
        }
        let handle = run(
            Ticker,
            NoEncoder,
            Box::new(KeepaliveGaveUp),
            Box::new(io::sink()),
        );
        let lost = handle.lost();
        assert_eq!(handle.frames_rx.iter().count(), 0);
        let why = lost.get().expect("the device is lost");
        assert!(why.starts_with("device read error: "), "{why}");
        assert_ne!(why, "the device ended the connection");
    }

    #[test]
    fn only_a_read_timeout_is_read_on_after() {
        assert!(is_read_timeout(&io::ErrorKind::WouldBlock.into()));
        // The serial2 crate's: no OS error.
        assert!(is_read_timeout(&io::Error::new(
            io::ErrorKind::TimedOut,
            "Operation timed out"
        )));
        assert!(!is_read_timeout(&io::ErrorKind::ConnectionReset.into()));
        #[cfg(all(unix, feature = "io"))]
        assert!(!is_read_timeout(&io::Error::from_raw_os_error(
            libc::ETIMEDOUT
        )));
    }

    /// A stream that ends because the device was closed is no loss; one that
    /// ends because a write failed is.
    #[test]
    fn a_closed_device_is_not_lost() {
        /// Ends when the writer is dropped.
        struct UntilGone(mpsc::Receiver<()>);
        impl Read for UntilGone {
            fn read(&mut self, _buf: &mut [u8]) -> io::Result<usize> {
                let _ = self.0.recv();
                Ok(0)
            }
        }
        struct Holding(bool, #[allow(dead_code)] mpsc::Sender<()>);
        impl Write for Holding {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                if self.0 {
                    return Err(io::ErrorKind::BrokenPipe.into());
                }
                Ok(buf.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        struct OneByte;
        impl DeviceEncoder for OneByte {
            fn encode_frame(&self, _frame: &RawFrame) -> Option<Vec<u8>> {
                Some(vec![1])
            }
        }
        for fails in [false, true] {
            let (tx, rx) = mpsc::channel();
            let writer = Box::new(Holding(fails, tx));
            let mut handle = run(Ticker, OneByte, Box::new(UntilGone(rx)), writer);
            let lost = handle.lost();
            let reader = handle.joins.remove(0);
            let frame = RawFrame::new(None, 0, 1, 0, 0, std::iter::empty());
            handle.send_frame(frame).unwrap();
            handle.close();
            reader.join().unwrap();
            assert_eq!(lost.get().is_some(), fails);
        }
    }

    /// A device that takes frames back to back is only waited for when
    /// nothing follows, any other after each frame; both before a close is
    /// confirmed.
    #[test]
    fn the_port_is_waited_for_after_each_frame_or_after_the_last() {
        struct OneByte(bool);
        impl DeviceEncoder for OneByte {
            fn encode_frame(&self, frame: &RawFrame) -> Option<Vec<u8>> {
                Some(vec![frame.src])
            }
            fn takes_back_to_back(&self) -> bool {
                self.0
            }
        }
        /// What was written, and a 0 for each wait.
        #[derive(Default)]
        struct Port(Vec<u8>);
        impl Write for Port {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                self.0.extend_from_slice(buf);
                Ok(buf.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                self.0.push(0);
                Ok(())
            }
        }
        for (back_to_back, expected) in [(true, vec![1, 2, 3, 0]), (false, vec![1, 0, 2, 0, 3, 0])]
        {
            let (tx, rx) = mpsc::channel();
            for src in 1..=3 {
                let frame = RawFrame::new(None, 0, 1, src, 0, std::iter::empty());
                tx.send(WriterCmd::frame(frame)).unwrap();
            }
            let (done, closed) = mpsc::channel();
            tx.send(WriterCmd::Shutdown(Some(done))).unwrap();
            let mut port = Port::default();
            let progress = AtomicU64::new(0);
            let encoder = OneByte(back_to_back);
            assert!(writer_thread(
                &mut port,
                encoder,
                Vec::new(),
                None,
                rx,
                &progress,
                &DeviceFailure::default(),
            ));
            assert_eq!(port.0, expected);
            assert_eq!(closed.recv(), Ok(true));
        }
    }

    /// What the encoder has ready goes out before the end. A transfer that
    /// still waits for its receiver does not make the close fail.
    #[test]
    fn a_close_sends_what_is_ready() {
        struct Ready(Mutex<Vec<u8>>, bool);
        impl DeviceEncoder for Ready {
            fn encode_frame(&self, _: &RawFrame) -> Option<Vec<u8>> {
                None
            }
            fn poll(&self, _: u64) -> Vec<u8> {
                std::mem::take(&mut self.0.lock().unwrap())
            }
            fn unfinished(&self) -> bool {
                self.1 || !self.0.lock().unwrap().is_empty()
            }
            fn shutdown_bytes(&self) -> Vec<u8> {
                b"bye".to_vec()
            }
        }
        for unfinished in [false, true] {
            let (tx, rx) = mpsc::channel();
            let (done, closed) = mpsc::channel();
            tx.send(WriterCmd::Shutdown(Some(done))).unwrap();
            let encoder = Ready(Mutex::new(b"last\n".to_vec()), unfinished);
            let mut out = Vec::new();
            let progress = AtomicU64::new(0);
            assert!(writer_thread(
                &mut out,
                encoder,
                Vec::new(),
                None,
                rx,
                &progress,
                &DeviceFailure::default(),
            ));
            assert_eq!(out, b"last\nbye");
            assert_eq!(closed.recv(), Ok(true));
        }
    }

    /// Nothing after a line that a write stopped in goes out before the
    /// encoder is asked about it.
    #[test]
    fn a_batch_can_be_cut_short_at_every_line() {
        /// Takes four bytes at first, then all.
        struct Short(Vec<Vec<u8>>);
        impl Write for Short {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                let n = if self.0.is_empty() { 4 } else { buf.len() };
                self.0.push(buf[..n].to_vec());
                Ok(n)
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        /// Has no use for the third line.
        struct Picky;
        impl DeviceEncoder for Picky {
            fn encode_frame(&self, _: &RawFrame) -> Option<Vec<u8>> {
                None
            }
            fn skip(&self, rest: &[u8]) -> usize {
                if rest.starts_with(b"c") { 2 } else { 0 }
            }
        }
        let mut writer = Short(Vec::new());
        let progress = AtomicU64::new(0);
        write_batch(&mut writer, &Picky, b"a\nbbbb\nc\nd\ne\n", &progress).unwrap();
        let expected: [&[u8]; 3] = [b"a\nbb", b"bb\n", b"d\ne\n"];
        assert_eq!(writer.0, expected);
    }

    /// A device that ends its stream is gone too.
    #[test]
    fn the_end_of_the_stream_loses_the_device() {
        let handle = run(
            Ticker,
            NoEncoder,
            Box::new(QuietThenEof(0)),
            Box::new(io::sink()),
        );
        let lost = handle.lost();
        assert_eq!(handle.frames_rx.iter().count(), 0);
        assert_eq!(lost.get(), Some("the device ended the connection"));
    }

    /// A device that takes nothing more ends the session, though it still
    /// answers reads: it would never be sent anything again (#1209). Any
    /// other write error is left to the reader to meet.
    #[test]
    fn a_device_that_takes_nothing_ends_the_session() {
        struct Quiet;
        impl Read for Quiet {
            fn read(&mut self, _buf: &mut [u8]) -> io::Result<usize> {
                thread::sleep(Duration::from_millis(5));
                Err(io::ErrorKind::TimedOut.into())
            }
        }
        struct Full(io::ErrorKind);
        impl Write for Full {
            fn write(&mut self, _data: &[u8]) -> io::Result<usize> {
                Err(self.0.into())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        struct Plain;
        impl DeviceDecoder for Plain {
            fn decode(&mut self, _bytes: &[u8], _events: &mut Vec<DeviceEvent>) {}
        }
        impl DeviceEncoder for Plain {
            fn encode_frame(&self, _frame: &RawFrame) -> Option<Vec<u8>> {
                Some(vec![1])
            }
        }
        for kind in [io::ErrorKind::TimedOut, io::ErrorKind::WouldBlock] {
            let handle = run(Plain, Plain, Box::new(Quiet), Box::new(Full(kind)));
            handle
                .send_frame(RawFrame::new(None, 0, 1, 0, 0, std::iter::empty()))
                .unwrap();
            assert!(matches!(
                handle.frames_rx.recv_timeout(Duration::from_secs(5)),
                Err(mpsc::RecvTimeoutError::Disconnected)
            ));
            assert!(handle.lost().cannot_send());
        }
        // So does one that does not take what it is opened with.
        struct Opens;
        impl DeviceEncoder for Opens {
            fn encode_frame(&self, _frame: &RawFrame) -> Option<Vec<u8>> {
                None
            }
            fn init_bytes(&self) -> Vec<u8> {
                vec![1]
            }
        }
        let full = Full(io::ErrorKind::TimedOut);
        let handle = run(Plain, Opens, Box::new(Quiet), Box::new(full));
        assert!(matches!(
            handle.frames_rx.recv_timeout(Duration::from_secs(5)),
            Err(mpsc::RecvTimeoutError::Disconnected)
        ));
        assert!(handle.lost().cannot_send());

        let other = Full(io::ErrorKind::PermissionDenied);
        let handle = run(Plain, Plain, Box::new(Quiet), Box::new(other));
        handle
            .send_frame(RawFrame::new(None, 0, 1, 0, 0, std::iter::empty()))
            .unwrap();
        assert!(matches!(
            handle.frames_rx.recv_timeout(Duration::from_millis(100)),
            Err(mpsc::RecvTimeoutError::Timeout)
        ));
        // Why is known all the same.
        assert!(handle.lost().get().is_some() && !handle.lost().cannot_send());

        // Also when that was the write it is opened with, and the reader then
        // ends as it cannot send a reply.
        struct Replies;
        impl DeviceDecoder for Replies {
            fn decode(&mut self, _bytes: &[u8], _events: &mut Vec<DeviceEvent>) {}
            fn tick(&mut self, events: &mut Vec<DeviceEvent>) {
                events.push(DeviceEvent::SendBytes(vec![1]));
            }
        }
        let broken = Full(io::ErrorKind::BrokenPipe);
        let handle = run(Replies, Opens, Box::new(Quiet), Box::new(broken));
        assert!(matches!(
            handle.frames_rx.recv_timeout(Duration::from_secs(5)),
            Err(mpsc::RecvTimeoutError::Disconnected)
        ));
        let lost = handle.lost();
        assert!(
            lost.get()
                .is_some_and(|why| why.contains("init write failed"))
        );
    }
}
