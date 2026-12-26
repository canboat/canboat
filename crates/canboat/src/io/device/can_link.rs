// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! A full NMEA 2000 or J1939 node on a CAN adapter that passes single CAN
//! frames, like [`super::socketcan`]: it claims an address, answers ISO
//! Requests, sends the Heartbeat and Product Information, and frames what
//! the application sends. The node itself is [`super::iso11783_node`];
//! this module moves its frames over the adapter's [`Link`]: the CANalyst-II
//! ([`super::canalyst`]), the Waveshare USB-CAN-A ([`super::usb_can_a`]),
//! the SLCAN adapters ([`super::slcan`]), those with candleLight firmware
//! ([`super::gs_usb`]) and the EByte ECAN gateways ([`super::ebyte`]).
//!
//! A reader thread turns packets into CAN frames; a worker thread owns
//! the node and the writer, and takes both the received frames and the
//! application's commands from one queue, so it sleeps until there is
//! something to do or a timer is due.

use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::sync::{Arc, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use crate::engine::codec::raw_can::CanFrame;
use crate::engine::format::iso11783_decompose;
use crate::engine::frame::RawFrame;
use crate::engine::iso_tp::{PGN_TP_CM, PGN_TP_DT};
use crate::engine::{ADDR_GLOBAL, BusProtocol, Reassembler};
use crate::io::address_claim::ClaimState;

use super::iso11783_node::{
    Bus, Config, LinkStats, LoadSample, MAX_POLL_MS, NmeaDevice, TxBuffer, dispatch_cmd,
    format_iso, handle_frame, now_ms,
};
use super::pace::{Pace, bits};
use super::socketcan::CLAIM_UNCLAIMED;
use super::{DeviceFailure, DeviceHandle, WriterCmd, from_parts};

/// How an adapter carries CAN frames over its byte streams.
pub(crate) trait Link: Send + 'static {
    /// For log lines and thread names.
    const NAME: &'static str;
    /// Frames written at once at most.
    const FRAMES_PER_WRITE: usize;
    /// For an adapter that loses frames written faster than it sends them,
    /// how much time on the bus it may hold: see [`Pace`].
    const AHEAD: Option<Duration> = None;
    /// The least time such an adapter needs for a frame, however short its
    /// time on the bus.
    const LEAST: Duration = Duration::ZERO;
    /// The time the adapter needs for a frame besides that on the bus.
    const OWN_TIME: Duration = Duration::ZERO;
    /// Bytes read at once.
    const READ_LEN: usize;

    /// The state of the reading side between reads.
    type Decoder: Default + Send + 'static;

    /// The state to start with on a bus that carries `protocol`.
    fn decoder(_protocol: BusProtocol) -> Self::Decoder {
        Self::Decoder::default()
    }

    /// Add the frames `bytes` complete to `frames`.
    fn decode(decoder: &mut Self::Decoder, bytes: &[u8], frames: &mut Vec<CanFrame>);

    /// The adapter has gone quiet (a read timed out): add the frames the
    /// decoder still holds back, waiting on bytes that have not come, to
    /// `frames`. Nothing by default.
    fn idle(decoder: &mut Self::Decoder, frames: &mut Vec<CanFrame>) {
        let _ = (decoder, frames);
    }

    /// The stream ended: add the frames the decoder still holds back, with
    /// no more bytes to wait for. The same as [`idle`](Self::idle) by
    /// default.
    fn end(decoder: &mut Self::Decoder, frames: &mut Vec<CanFrame>) {
        Self::idle(decoder, frames)
    }

    /// Why the adapter cannot be used, if it refused to start: the device is
    /// then given up on, for opening it again gives the same.
    fn refused(decoder: &Self::Decoder) -> Option<String> {
        let _ = decoder;
        None
    }

    /// How many frames the adapter has refused to send so far, where it
    /// tells.
    fn rejected(decoder: &Self::Decoder) -> u64 {
        let _ = decoder;
        0
    }

    /// Why the decoder has given up on the stream, if it has: a gateway that
    /// answered instead of passing frames on. The link counts as lost, and
    /// may work when opened again.
    fn ended(decoder: &Self::Decoder) -> Option<String> {
        let _ = decoder;
        None
    }

    /// Written when the device stops, whatever stops it.
    const CLOSE: &'static [u8] = &[];

    /// Written before [`CLOSE`](Self::CLOSE), at once with it, after a write
    /// that may have stopped in the middle of a frame: ends that frame
    /// without completing it to another one.
    const END_TORN: &'static [u8] = &[];

    /// Append the bytes that carry `frames`.
    fn encode(frames: &[CanFrame], out: &mut Vec<u8>);

    /// Bytes to write last when closing on purpose; their write failing
    /// means output was left behind. Empty for most.
    fn shutdown_bytes() -> Vec<u8> {
        Vec::new()
    }
}

/// What wakes the worker.
enum Input {
    /// Frames from one read, received at `when` (Unix ms).
    Rx(Vec<CanFrame>, u64),
    Cmd(WriterCmd),
    /// Every command sender is gone.
    CmdClosed,
    /// The adapter went away.
    Gone(io::Error),
    /// The adapter refused to start ([`Link::refused`]): opening it again
    /// would only be refused again.
    Ended(String),
}

/// Why the worker stopped, when it was not closed.
enum Stop {
    /// The adapter went away, or went quiet; reconnecting may mend it.
    Lost(String),
    /// Writing to the adapter failed.
    WriteFailed(io::Error),
    /// The adapter refused to start: the device is given up on.
    Failed(String),
}

/// Frames and data bytes each way, counted as they pass, for the
/// network-status PGN.
#[derive(Debug, Default)]
struct Counters {
    rx_bytes: AtomicU64,
    rx_packets: AtomicU64,
    tx_bytes: AtomicU64,
    tx_packets: AtomicU64,
    /// The time all of them took on the bus, in bits.
    bits: AtomicU64,
    /// Frames the adapter refused to send.
    rejected: AtomicU64,
}

impl Counters {
    fn received(&self, frame: &CanFrame) {
        self.count(&self.rx_bytes, &self.rx_packets, frame);
    }

    fn sent(&self, frame: &CanFrame) {
        self.count(&self.tx_bytes, &self.tx_packets, frame);
    }

    fn count(&self, bytes: &AtomicU64, packets: &AtomicU64, frame: &CanFrame) {
        bytes.fetch_add(frame.data.len() as u64, Ordering::Relaxed);
        packets.fetch_add(1, Ordering::Relaxed);
        self.bits.fetch_add(bits(frame).into(), Ordering::Relaxed);
    }
}

struct CountedStats {
    counters: Arc<Counters>,
    bitrate: u32,
}

impl LinkStats for CountedStats {
    fn bitrate(&self) -> Option<u32> {
        Some(self.bitrate)
    }

    fn rejected_tx(&self) -> Option<u32> {
        let rejected = self.counters.rejected.load(Ordering::Relaxed);
        Some(rejected.try_into().unwrap_or(u32::MAX))
    }

    fn load_sample(&self, now_ms: u64) -> Option<LoadSample> {
        let c = &self.counters;
        Some(LoadSample {
            rx_bytes: c.rx_bytes.load(Ordering::Relaxed),
            tx_bytes: c.tx_bytes.load(Ordering::Relaxed),
            rx_packets: c.rx_packets.load(Ordering::Relaxed),
            tx_packets: c.tx_packets.load(Ordering::Relaxed),
            bits: Some(c.bits.load(Ordering::Relaxed)),
            at_ms: now_ms,
        })
    }
}

/// Run the node over an open adapter's byte streams. `claim_addr` follows
/// the address the node holds, [`CLAIM_UNCLAIMED`] while it has none, as
/// for SocketCAN.
pub(crate) fn run<L: Link>(
    reader: Box<dyn Read + Send>,
    writer: Box<dyn Write + Send>,
    config: Config,
    claim_addr: Arc<AtomicU8>,
) -> io::Result<DeviceHandle> {
    let (frames_tx, frames_rx) = mpsc::channel::<RawFrame>();
    let (cmd_tx, cmd_rx) = mpsc::channel::<WriterCmd>();
    let (input_tx, input_rx) = mpsc::channel::<Input>();
    let stop = Arc::new(AtomicBool::new(false));
    let progress = Arc::new(AtomicU64::new(0));
    let lost = DeviceFailure::default();
    let failure = DeviceFailure::default();
    let protocol = config.protocol;
    // From here on, whatever fails, the adapter is closed and the reader
    // stops.
    let writer = Output::<L>::new(writer, stop.clone());
    let counters = Arc::new(Counters::default());

    let reader_join = {
        let (input_tx, stop) = (input_tx.clone(), stop.clone());
        let counters = counters.clone();
        thread::Builder::new()
            .name(format!("{}-reader", L::NAME))
            .spawn(move || read_frames::<L>(reader, protocol, &input_tx, &counters, &stop))?
    };
    // Not joined: it ends when the last command sender goes, or with the
    // worker at the next command.
    thread::Builder::new()
        .name(format!("{}-commands", L::NAME))
        .spawn(move || {
            for cmd in cmd_rx {
                if input_tx.send(Input::Cmd(cmd)).is_err() {
                    return;
                }
            }
            let _ = input_tx.send(Input::CmdClosed);
        })?;
    let worker_join = {
        let (progress, lost, failure) = (progress.clone(), lost.clone(), failure.clone());
        thread::Builder::new()
            .name(format!("{}-worker", L::NAME))
            .spawn(move || {
                let mut worker = Worker::<L>::new(writer, &config, frames_tx, counters, progress);
                let ended = worker.run(&config, &input_rx, &claim_addr);
                // The next session has to claim an address of its own.
                claim_addr.store(CLAIM_UNCLAIMED, Ordering::Relaxed);
                match ended {
                    Ok(()) => {}
                    Err(Stop::Lost(why)) => {
                        log::error!("{why}");
                        lost.set(&why);
                    }
                    Err(Stop::WriteFailed(e)) => {
                        let why = format!("{}: writing to the adapter: {e}", L::NAME);
                        log::error!("{why}");
                        lost.set_write_failed(&why, &e);
                    }
                    Err(Stop::Failed(why)) => {
                        log::error!("{why}");
                        failure.set(&why);
                    }
                }
            })?
    };
    Ok(from_parts(
        frames_rx,
        cmd_tx,
        vec![worker_join, reader_join],
        progress,
        failure,
        lost,
    ))
}

/// The reader thread: bytes in, frames out to the worker, until the
/// adapter goes, the worker stops, or `stop` is set (checked at every
/// read timeout, so a quiet bus still lets go of the adapter).
fn read_frames<L: Link>(
    mut reader: Box<dyn Read + Send>,
    protocol: BusProtocol,
    input: &mpsc::Sender<Input>,
    counters: &Counters,
    stop: &AtomicBool,
) {
    let mut decoder = L::decoder(protocol);
    // When the last bytes came, and with them the frames held back.
    let mut when = now_ms();
    let mut buf = vec![0u8; L::READ_LEN];
    // The frames the decoder held back for bytes that did not come;
    // `false` once the worker is gone.
    let idle = |decoder: &mut L::Decoder, when: u64| -> bool {
        let mut frames = Vec::new();
        L::idle(decoder, &mut frames);
        frames.is_empty() || input.send(Input::Rx(frames, when)).is_ok()
    };
    let end = |decoder: &mut L::Decoder, when: u64| {
        let mut frames = Vec::new();
        L::end(decoder, &mut frames);
        if !frames.is_empty() {
            let _ = input.send(Input::Rx(frames, when));
        }
    };
    while !stop.load(Ordering::Relaxed) {
        let n = match reader.read(&mut buf) {
            Ok(0) => {
                end(&mut decoder, when);
                let _ = input.send(Input::Gone(io::ErrorKind::UnexpectedEof.into()));
                return;
            }
            Ok(n) => n,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) if super::is_read_timeout(&e) => {
                if !idle(&mut decoder, when) {
                    return;
                }
                continue;
            }
            Err(e) => {
                end(&mut decoder, when);
                let _ = input.send(Input::Gone(e));
                return;
            }
        };
        when = now_ms();
        let mut frames = Vec::new();
        L::decode(&mut decoder, &buf[..n], &mut frames);
        counters
            .rejected
            .store(L::rejected(&decoder), Ordering::Relaxed);
        // First: nothing that came with a refusal is worth passing on.
        if let Some(why) = L::refused(&decoder) {
            let _ = input.send(Input::Ended(why));
            return;
        }
        if !frames.is_empty() && input.send(Input::Rx(frames, when)).is_err() {
            return;
        }
        if let Some(why) = L::ended(&decoder) {
            let _ = input.send(Input::Gone(io::Error::other(why)));
            return;
        }
    }
}

/// The writing side of an adapter that runs. Dropping it closes the
/// adapter, unless that was done, and stops the reader.
struct Output<L: Link> {
    writer: Box<dyn Write + Send>,
    /// A write failed, and may have stopped in the middle of a frame.
    torn: bool,
    closed: bool,
    stop: Arc<AtomicBool>,
    link: std::marker::PhantomData<L>,
}

impl<L: Link> Output<L> {
    fn new(writer: Box<dyn Write + Send>, stop: Arc<AtomicBool>) -> Self {
        Self {
            writer,
            torn: false,
            closed: false,
            stop,
            link: std::marker::PhantomData,
        }
    }

    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        let written = self.writer.write_all(bytes);
        self.torn |= written.is_err();
        written
    }

    /// Write [`Link::CLOSE`], once.
    fn close(&mut self) -> io::Result<()> {
        if self.closed || L::CLOSE.is_empty() {
            return Ok(());
        }
        let end: &[u8] = if self.torn { L::END_TORN } else { &[] };
        self.writer.write_all(&[end, L::CLOSE].concat())?;
        self.writer.flush()?;
        self.closed = true;
        Ok(())
    }
}

impl<L: Link> Drop for Output<L> {
    fn drop(&mut self) {
        // The adapter may be gone.
        let _ = self.close();
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// The most inputs taken before the next write.
const MAX_INPUTS: usize = 1000;

/// The most commands that wait to be sent: some 10 s of a full bus at 250
/// kbit/s. An application that keeps sending more than the bus takes loses
/// the rest, rather than have it arrive ever later.
const MAX_PENDING: usize = 16_384;

/// The next input, or a timeout once a write may be `due`, but at most 2 ms:
/// what comes in is not kept waiting. A sleep, as the timeout of a channel
/// lasts up to 16 ms on Windows.
fn next_or_sleep(
    input: &mpsc::Receiver<Input>,
    due: Duration,
) -> Result<Input, mpsc::RecvTimeoutError> {
    input.try_recv().map_err(|e| match e {
        mpsc::TryRecvError::Disconnected => mpsc::RecvTimeoutError::Disconnected,
        mpsc::TryRecvError::Empty => {
            if !due.is_zero() {
                thread::sleep(due.min(Duration::from_millis(2)));
            }
            mpsc::RecvTimeoutError::Timeout
        }
    })
}

struct Worker<L: Link> {
    writer: Output<L>,
    pace: Pace,
    node: NmeaDevice,
    tx_buf: TxBuffer,
    /// Commands that wait until `tx_buf`, which drops what does not fit, is
    /// empty.
    pending: VecDeque<WriterCmd>,
    /// How many did not fit there either since it was last half empty.
    refused: u64,
    /// The source of the ISO TP broadcast that the last frame written is of,
    /// while the adapter may still hold that frame.
    broadcast: Option<u8>,
    /// Who else asked to close while the last frames were written.
    closers: Vec<mpsc::Sender<bool>>,
    reasm: Reassembler,
    frames_tx: mpsc::Sender<RawFrame>,
    counters: Arc<Counters>,
    progress: Arc<AtomicU64>,
}

impl<L: Link> Worker<L> {
    fn new(
        writer: Output<L>,
        config: &Config,
        frames_tx: mpsc::Sender<RawFrame>,
        counters: Arc<Counters>,
        progress: Arc<AtomicU64>,
    ) -> Self {
        let stats = CountedStats {
            counters: counters.clone(),
            bitrate: config.bitrate,
        };
        Self {
            writer,
            pace: Pace::new(config.bitrate, L::AHEAD.unwrap_or_default())
                .a_frame_takes(L::LEAST, L::OWN_TIME),
            node: NmeaDevice::new(config, Box::new(stats)),
            tx_buf: TxBuffer::with_protocol(config.protocol),
            pending: VecDeque::new(),
            refused: 0,
            broadcast: None,
            closers: Vec::new(),
            reasm: Reassembler::new(),
            frames_tx,
            counters,
            progress,
        }
    }

    fn bus(&mut self) -> (Bus<'_>, &mut NmeaDevice) {
        (
            Bus {
                tx_buf: &mut self.tx_buf,
                frames_tx: &self.frames_tx,
            },
            &mut self.node,
        )
    }

    /// Run until closed or until every sender is gone; `Err` with why when
    /// the adapter went away or refused to start instead.
    fn run(
        &mut self,
        config: &Config,
        input: &mpsc::Receiver<Input>,
        claim_addr: &AtomicU8,
    ) -> Result<(), Stop> {
        claim_addr.store(CLAIM_UNCLAIMED, Ordering::Relaxed);
        let mut published = CLAIM_UNCLAIMED;
        let timeout_ms = config.timeout_secs.saturating_mul(1000);
        let mut last_frame = now_ms();
        if self.node.claim.state() != ClaimState::Disabled {
            let (mut bus, node) = self.bus();
            node.start(&mut bus);
        }
        loop {
            let now = now_ms();
            self.follow_broadcast(now, Instant::now());
            self.tx_buf.poll_tp(now);
            let due = self.write_due().map_err(Stop::WriteFailed)?;
            let claim = &self.node.claim;
            let mut wait = if claim.is_timing() && claim.deadline() > now {
                claim.deadline() - now
            } else if claim.is_claimed() && self.node.heartbeat_interval > 0 {
                self.node.next_heartbeat.saturating_sub(now)
            } else {
                MAX_POLL_MS
            };
            if let Some(at) = self.tx_buf.next_tp_deadline() {
                wait = wait.min(at.saturating_sub(now));
            }
            let mut got = match due {
                None => input.recv_timeout(Duration::from_millis(wait.min(MAX_POLL_MS))),
                Some(due) => next_or_sleep(input, due),
            };
            // All that waits, before the next write: frames of others among
            // the commands of a burst count for when that may be.
            for taken in 1.. {
                match got {
                    Ok(Input::Rx(frames, when)) => {
                        last_frame = now_ms();
                        self.receive(config, frames, when);
                    }
                    Ok(Input::Cmd(WriterCmd::Shutdown(done))) => {
                        let flushed = self.shutdown(input);
                        // Those that came with the last write, too.
                        while let Ok(next) = input.try_recv() {
                            if let Input::Cmd(WriterCmd::Shutdown(done)) = next {
                                self.closers.extend(done);
                            }
                        }
                        for done in done.into_iter().chain(self.closers.drain(..)) {
                            let _ = done.send(flushed);
                        }
                        return Ok(());
                    }
                    Ok(Input::Cmd(cmd)) => self.hold(cmd),
                    Ok(Input::Gone(e)) => {
                        return Err(Stop::Lost(format!(
                            "{}: the adapter went away: {e}",
                            L::NAME
                        )));
                    }
                    Ok(Input::Ended(why)) => {
                        return Err(Stop::Failed(format!("{}: {why}", L::NAME)));
                    }
                    Ok(Input::CmdClosed) | Err(mpsc::RecvTimeoutError::Disconnected) => {
                        // The adapter is closed after this.
                        return self
                            .write_all_queued(input)
                            .and_then(|()| self.wait_until_sent(input))
                            .map_err(Stop::WriteFailed);
                    }
                    Err(mpsc::RecvTimeoutError::Timeout) => {}
                }
                // Not after taking the next one: that would be lost.
                if taken == MAX_INPUTS {
                    break;
                }
                match input.try_recv() {
                    Ok(next) => got = Ok(next),
                    Err(_) => break,
                }
            }
            if timeout_ms > 0 && now_ms().saturating_sub(last_frame) >= timeout_ms {
                return Err(Stop::Lost(format!(
                    "no data received for {} seconds",
                    config.timeout_secs
                )));
            }
            let (mut bus, node) = self.bus();
            node.tick(&mut bus, now_ms());
            self.reasm.tick(now_ms());
            let live = self.node.claim.send_address().unwrap_or(CLAIM_UNCLAIMED);
            if live != published {
                claim_addr.store(live, Ordering::Relaxed);
                published = live;
            }
        }
    }

    fn receive(&mut self, config: &Config, frames: Vec<CanFrame>, when: u64) {
        self.pace.others(&frames, Instant::now());
        for f in frames {
            self.counters.received(&f);
            // NMEA 2000 and J1939 are 29-bit, Quick 11-bit: skip the
            // other kind rather than reinterpret its identifier.
            if f.extended == config.protocol.standard_frames() {
                continue;
            }
            if !f.extended {
                let _ = self.frames_tx.send(RawFrame::new(
                    Some(format_iso(when)),
                    0,
                    f.id,
                    0,
                    ADDR_GLOBAL,
                    f.data.iter().copied(),
                ));
                continue;
            }
            let mut bus = Bus {
                tx_buf: &mut self.tx_buf,
                frames_tx: &self.frames_tx,
            };
            handle_frame(
                &mut bus,
                &mut self.node,
                &mut self.reasm,
                f.id,
                &f.data,
                when,
            );
        }
    }

    /// Let `cmd` wait for its turn, if there is room.
    fn hold(&mut self, mut cmd: WriterCmd) {
        // From our address is from us, whatever that is when it goes out.
        if let WriterCmd::Frame(f, _) = &mut cmd
            && self.node.claim.send_address() == Some(f.src)
        {
            f.src = 0;
        }
        if self.refused > 0 && self.pending.len() <= MAX_PENDING / 2 {
            log::warn!(
                "{}: sending all again; {} messages were dropped",
                L::NAME,
                self.refused
            );
            self.refused = 0;
        }
        // Once full, until half of it has gone: one gap rather than many.
        if self.refused == 0 && self.pending.len() < MAX_PENDING {
            self.pending.push_back(cmd);
            return;
        }
        if self.refused == 0 {
            log::error!(
                "{}: {MAX_PENDING} messages wait for the bus, dropping what comes next",
                L::NAME
            );
        }
        self.refused += 1;
        if let WriterCmd::Frame(f, _) = &cmd {
            self.tx_buf.reject(f);
        }
    }

    /// Write the next [`Link::FRAMES_PER_WRITE`] of the frames queued, unless
    /// it is too early for them by [`Link::AHEAD`]. How long to wait before
    /// the next call, `None` when nothing is queued.
    fn write_due(&mut self) -> io::Result<Option<Duration>> {
        while self.tx_buf.is_empty() {
            let Some(cmd) = self.pending.pop_front() else {
                return Ok(None);
            };
            let (mut bus, node) = self.bus();
            dispatch_cmd(&mut bus, node, cmd);
        }
        let n = self.tx_buf.queue.len().min(L::FRAMES_PER_WRITE);
        let batch: Vec<CanFrame> = self
            .tx_buf
            .queue
            .iter()
            .take(n)
            .map(|f| CanFrame {
                id: f.id,
                extended: !f.standard,
                data: f.data.iter().copied().collect(),
            })
            .collect();
        if L::AHEAD.is_some() {
            let wait = self.pace.wait(Instant::now());
            if !wait.is_zero() {
                return Ok(Some(wait));
            }
        }
        let mut out = Vec::new();
        L::encode(&batch, &mut out);
        self.writer.write(&out)?;
        if L::AHEAD.is_some() {
            // From now: a pause before the write gave the adapter no time.
            self.pace.wrote(&batch, Instant::now());
        }
        let left = self.pace.left(Instant::now()).as_micros().div_ceil(1000);
        let sent = now_ms() + left as u64;
        for frame in &batch {
            self.counters.sent(frame);
            self.tx_buf.pop_sent(sent);
        }
        self.broadcast = batch.last().and_then(|f| match iso11783_decompose(f.id) {
            (_, PGN_TP_CM | PGN_TP_DT, src, ADDR_GLOBAL) if f.extended => Some(src),
            _ => None,
        });
        self.progress.fetch_add(n as u64, Ordering::Relaxed);
        Ok(Some(Duration::ZERO))
    }

    /// Frames of others may hold up the last packet of an ISO TP broadcast
    /// in the adapter: the gap to the next one runs from when it is out.
    /// `at` is `now`, on the clock of the pace.
    fn follow_broadcast(&mut self, now: u64, at: Instant) {
        let Some(src) = self.broadcast else { return };
        let left = self.pace.left(at);
        if left.is_zero() {
            self.broadcast = None;
        } else {
            let out = now + left.as_micros().div_ceil(1000) as u64;
            self.tx_buf.tp.sent(out, src, ADDR_GLOBAL);
        }
    }

    /// Write everything queued.
    fn write_all_queued(&mut self, input: &mpsc::Receiver<Input>) -> io::Result<()> {
        while let Some(due) = self.write_due()? {
            self.pass_closing(input, due)?;
        }
        Ok(())
    }

    /// Wait until the adapter has sent all that was written.
    fn wait_until_sent(&mut self, input: &mpsc::Receiver<Input>) -> io::Result<()> {
        loop {
            // First what has come in: it may take longer for that.
            self.pass_closing(input, Duration::ZERO)?;
            let left = self.pace.left(Instant::now());
            if left.is_zero() {
                return Ok(());
            }
            self.pass_closing(input, left)?;
        }
    }

    /// Wait for `due`, or less, while closing. What comes in only counts for
    /// the pace.
    fn pass_closing(&mut self, input: &mpsc::Receiver<Input>, due: Duration) -> io::Result<()> {
        for taken in 0..MAX_INPUTS {
            // What else waits is taken without waiting again.
            let wait = if taken == 0 { due } else { Duration::ZERO };
            match next_or_sleep(input, wait) {
                Ok(Input::Rx(frames, _)) => self.pace.others(&frames, Instant::now()),
                Ok(Input::Gone(e)) => return Err(e),
                Ok(Input::Ended(why)) => return Err(io::Error::other(why)),
                Ok(Input::Cmd(WriterCmd::Shutdown(done))) => self.closers.extend(done),
                Ok(_) => {}
                Err(mpsc::RecvTimeoutError::Timeout) => break,
                Err(mpsc::RecvTimeoutError::Disconnected) => {
                    thread::sleep(wait);
                    break;
                }
            }
        }
        Ok(())
    }

    /// Send what is queued and leave the bus (with the link's
    /// [`Link::shutdown_bytes`], or else by dropping the writer). Whether
    /// nothing was left behind.
    fn shutdown(&mut self, input: &mpsc::Receiver<Input>) -> bool {
        let mut queued = self.write_all_queued(input);
        // An ISO TP transfer still running, perhaps begun just now, is not
        // waited for; abort the RTS/CTS ones so their receivers know.
        let tp_unfinished = !self.tx_buf.tp.is_idle();
        if tp_unfinished {
            log::warn!("{}: leaving with an ISO TP transfer unfinished", L::NAME);
            for f in self.tx_buf.tp.abort_all() {
                self.tx_buf.push_frame(&f);
            }
            queued = queued.and_then(|()| self.write_all_queued(input));
        }
        if L::AHEAD.is_some() {
            // An slcan adapter told to close drops what it still holds.
            queued = queued.and_then(|()| self.wait_until_sent(input));
        }
        let last = L::shutdown_bytes();
        let closed = if last.is_empty() {
            self.writer.close()
        } else {
            self.writer.write(&last)
        }
        .map_err(|e| log::warn!("{}: closing: {e}", L::NAME))
        .is_ok();
        queued.is_ok() && closed && !tp_unfinished
    }
}

#[cfg(test)]
mod tests {
    use super::super::iso11783_node::compute_load_pct;
    use super::*;
    use smallvec::SmallVec;

    /// A link whose decoder holds every byte back until the adapter goes
    /// quiet: one frame per byte, its data that byte.
    struct Held;

    impl Link for Held {
        const NAME: &'static str = "held";
        const FRAMES_PER_WRITE: usize = 1;
        const READ_LEN: usize = 16;
        type Decoder = Vec<u8>;

        fn decode(decoder: &mut Vec<u8>, bytes: &[u8], _frames: &mut Vec<CanFrame>) {
            decoder.extend_from_slice(bytes);
        }

        fn idle(decoder: &mut Vec<u8>, frames: &mut Vec<CanFrame>) {
            frames.extend(decoder.drain(..).map(|b| CanFrame {
                id: 1,
                extended: true,
                data: SmallVec::from_slice(&[b]),
            }));
        }

        fn encode(_frames: &[CanFrame], _out: &mut Vec<u8>) {}
    }

    /// Reads that hand out `reads` one by one, then `last` for ever.
    struct Script(
        std::collections::VecDeque<io::Result<Vec<u8>>>,
        io::ErrorKind,
    );

    impl Read for Script {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            match self.0.pop_front() {
                Some(Ok(b)) => {
                    buf[..b.len()].copy_from_slice(&b);
                    Ok(b.len())
                }
                Some(Err(e)) => Err(e),
                None => {
                    thread::sleep(Duration::from_millis(5));
                    Err(self.1.into())
                }
            }
        }
    }

    /// #1209: an adapter that takes nothing more cannot send, which the
    /// supervisor has to know. One that went away is another matter.
    #[test]
    fn a_write_that_times_out_says_the_adapter_cannot_send() {
        struct Fails(io::ErrorKind);
        impl Write for Fails {
            fn write(&mut self, _data: &[u8]) -> io::Result<usize> {
                Err(self.0.into())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        for (kind, cannot_send) in [
            (io::ErrorKind::TimedOut, true),
            (io::ErrorKind::NotConnected, false),
        ] {
            // Its first frame is its address claim.
            let handle = run::<Paced>(
                Box::new(Script(Default::default(), io::ErrorKind::TimedOut)),
                Box::new(Fails(kind)),
                Config::default(),
                Arc::default(),
            )
            .unwrap();
            let until = Instant::now() + Duration::from_secs(10);
            while handle.lost().get().is_none() && Instant::now() < until {
                thread::sleep(Duration::from_millis(5));
            }
            let lost = handle.lost();
            let why = lost.get().expect("the session ended");
            assert!(why.starts_with("paced: writing to the adapter"), "{why}");
            assert_eq!(lost.cannot_send(), cannot_send, "{kind:?}");
        }
    }

    /// Nobody may go on sending from the address of a session that ended.
    #[test]
    fn a_session_that_ends_gives_up_its_address() {
        /// Quiet until an address is claimed, and then gone.
        struct UntilClaimed(Arc<AtomicU8>, mpsc::Sender<u8>);
        impl Read for UntilClaimed {
            fn read(&mut self, _buf: &mut [u8]) -> io::Result<usize> {
                thread::sleep(Duration::from_millis(5));
                match self.0.load(Ordering::Relaxed) {
                    CLAIM_UNCLAIMED => Err(io::ErrorKind::TimedOut.into()),
                    address => {
                        let _ = self.1.send(address);
                        Err(io::ErrorKind::NotConnected.into())
                    }
                }
            }
        }
        let claim = Arc::new(AtomicU8::new(CLAIM_UNCLAIMED));
        let (tx, claimed) = mpsc::channel();
        let handle = run::<Paced>(
            Box::new(UntilClaimed(claim.clone(), tx)),
            Box::new(io::sink()),
            Config::default(),
            claim.clone(),
        )
        .unwrap();
        claimed
            .recv_timeout(Duration::from_secs(10))
            .expect("an address was claimed");
        handle.join();
        assert_eq!(claim.load(Ordering::Relaxed), CLAIM_UNCLAIMED);
    }

    /// A link that is written to by the time, and closed with a 0.
    struct Paced;

    impl Link for Paced {
        const NAME: &'static str = "paced";
        const FRAMES_PER_WRITE: usize = 1;
        const AHEAD: Option<Duration> = Some(Duration::from_millis(2));
        const READ_LEN: usize = 16;
        const CLOSE: &'static [u8] = &[0];
        type Decoder = ();

        fn decode(_: &mut (), _bytes: &[u8], _frames: &mut Vec<CanFrame>) {}

        fn encode(frames: &[CanFrame], out: &mut Vec<u8>) {
            out.extend(frames.iter().map(|f| f.data[0]));
        }
    }

    /// The gap to the next packet of a broadcast runs from when the adapter
    /// has sent the one before, also when others hold that up.
    #[test]
    fn a_broadcast_waits_for_a_packet_that_is_held_up() {
        let config = Config {
            bitrate: 10_000,
            protocol: BusProtocol::J1939,
            ..Config::default()
        };
        let (frames_tx, _frames_rx) = mpsc::channel();
        let writer = Output::<Paced>::new(Box::new(io::sink()), Arc::default());
        let mut worker = Worker::new(writer, &config, frames_tx, Arc::default(), Arc::default());
        let long = RawFrame::new(None, 6, 65280, 7, ADDR_GLOBAL, [1; 20]);
        let (mut bus, node) = worker.bus();
        dispatch_cmd(&mut bus, node, WriterCmd::frame(long));
        // Some 14 ms each.
        let frame = CanFrame {
            id: 1,
            extended: true,
            data: SmallVec::from_slice(&[0x55; 8]),
        };
        let (begin, now) = (Instant::now(), now_ms());
        worker.pace.wrote(std::slice::from_ref(&frame), begin);
        worker.tx_buf.pop_sent(now);
        worker.broadcast = Some(7);
        let before = worker.tx_buf.next_tp_deadline().unwrap();
        let later = begin + Duration::from_millis(12);
        worker.pace.others(&[frame], later);
        worker.follow_broadcast(now + 12, later);
        let after = worker.tx_buf.next_tp_deadline().unwrap();
        assert!(after >= before + 20, "{before} {after}");
        // Once it is out the gap stays as it is.
        worker.follow_broadcast(now + 1000, begin + Duration::from_secs(1));
        assert_eq!(worker.broadcast, None);
        assert_eq!(worker.tx_buf.next_tp_deadline(), Some(after));
    }

    /// The application may name the node's address as the source: a message
    /// that waits goes out as the node, wherever that has moved to.
    #[test]
    fn a_waiting_message_of_the_node_moves_with_it() {
        let config = Config::default();
        let (frames_tx, _frames_rx) = mpsc::channel();
        let writer = Output::<Paced>::new(Box::new(io::sink()), Arc::default());
        let mut worker = Worker::new(writer, &config, frames_tx, Arc::default(), Arc::default());
        let (mut bus, node) = worker.bus();
        node.start(&mut bus);
        for _ in 0..2 {
            while !bus.tx_buf.is_empty() {
                bus.tx_buf.pop_sent(now_ms());
            }
            // The claim's time starts with the first of these.
            node.tick(&mut bus, now_ms());
            let deadline = node.claim.deadline();
            node.tick(&mut bus, deadline);
        }
        let own = worker.node.claim.send_address().unwrap();
        for src in [own, own + 1] {
            worker.hold(WriterCmd::frame(RawFrame::new(
                None, 6, 61184, src, 40, [1; 8],
            )));
        }
        let sources: Vec<u8> = worker
            .pending
            .iter()
            .map(|cmd| match cmd {
                WriterCmd::Frame(f, _) => f.src,
                _ => unreachable!(),
            })
            .collect();
        assert_eq!(sources, [0, own + 1]);
    }

    /// The load is the time the frames took on the bus, stuff bits
    /// included, both ways.
    #[test]
    fn the_load_counts_the_stuff_bits() {
        let counters = Arc::new(Counters::default());
        let stats = CountedStats {
            counters: counters.clone(),
            bitrate: 250_000,
        };
        let frame = CanFrame {
            id: 0,
            extended: true,
            data: SmallVec::from_slice(&[0; 8]),
        };
        let begin = stats.load_sample(0).unwrap();
        // A tenth of a second's worth, half of it each way.
        for _ in 0..12_500 / bits(&frame) {
            counters.sent(&frame);
            counters.received(&frame);
        }
        let end = stats.load_sample(1000).unwrap();
        let load = |begin, end| compute_load_pct(begin, end, 250_000).unwrap();
        assert!((9..=10).contains(&load(begin, end)));
        counters.rejected.store(3, Ordering::Relaxed);
        assert_eq!(stats.rejected_tx(), Some(3));
    }

    /// More than the bus takes does not pile up for ever, and sending starts
    /// again once there is room.
    #[test]
    fn a_backlog_has_an_end() {
        let config = Config::default();
        let (frames_tx, _frames_rx) = mpsc::channel();
        let writer = Output::<Paced>::new(Box::new(io::sink()), Arc::default());
        let mut worker = Worker::new(writer, &config, frames_tx, Arc::default(), Arc::default());
        let cmd = || WriterCmd::frame(RawFrame::new(None, 6, 61184, 7, 200, [1; 8]));
        for _ in 0..MAX_PENDING + 10 {
            worker.hold(cmd());
        }
        assert_eq!((worker.pending.len(), worker.refused), (MAX_PENDING, 10));
        assert_eq!(worker.tx_buf.rejected, 10);
        worker.pending.pop_front();
        worker.hold(cmd());
        assert_eq!(worker.refused, 11, "not until half of it has gone");
        worker.pending.truncate(MAX_PENDING / 2);
        worker.hold(cmd());
        assert_eq!(worker.pending.len(), MAX_PENDING / 2 + 1);
        assert_eq!(worker.refused, 0);
    }

    /// The adapter still sends the last frame when the close begins: one
    /// that goes away then has not sent it, and frames of others hold it up.
    #[test]
    fn the_last_frame_is_waited_for_with_an_ear_to_the_bus() {
        let config = Config {
            bitrate: 10_000,
            protocol: BusProtocol::J1939,
            ..Config::default()
        };
        let other = CanFrame {
            id: 1,
            extended: true,
            data: SmallVec::from_slice(&[0x55; 8]),
        };
        // A full frame takes some 14 ms at this bit rate.
        let wait = |meanwhile: Option<Input>| {
            let (frames_tx, _frames_rx) = mpsc::channel();
            let writer = Output::<Paced>::new(Box::new(io::sink()), Arc::default());
            let mut worker =
                Worker::new(writer, &config, frames_tx, Arc::default(), Arc::default());
            worker
                .tx_buf
                .push_frame(&RawFrame::new(None, 6, 61184, 7, 200, [1; 8]));
            let (tx, rx) = mpsc::channel();
            let begin = Instant::now();
            worker.write_all_queued(&rx).unwrap();
            thread::sleep(Duration::from_millis(5));
            if let Some(input) = meanwhile {
                tx.send(input).unwrap();
            }
            (worker.wait_until_sent(&rx).is_ok(), begin.elapsed())
        };
        let (sent, alone) = wait(None);
        assert!(sent && alone >= Duration::from_millis(12), "{alone:?}");
        // The other's frame counts for the time since the write, at most.
        let (sent, shared) = wait(Some(Input::Rx(vec![other], 0)));
        assert!(sent && shared >= Duration::from_millis(17), "{shared:?}");
        let gone = Input::Gone(io::ErrorKind::BrokenPipe.into());
        assert!(!wait(Some(gone)).0);
    }

    /// So it is when nobody can send any more, and nobody asked to close.
    #[test]
    fn the_last_frame_is_waited_for_without_senders() {
        let config = Config {
            bitrate: 10_000,
            protocol: BusProtocol::J1939,
            no_claim: true,
            ..Config::default()
        };
        let (frames_tx, _frames_rx) = mpsc::channel();
        let writer = Output::<Paced>::new(Box::new(io::sink()), Arc::default());
        let mut worker = Worker::new(writer, &config, frames_tx, Arc::default(), Arc::default());
        let frame = RawFrame::new(None, 6, 61184, 7, 200, [1; 8]);
        let (tx, rx) = mpsc::channel();
        tx.send(Input::Cmd(WriterCmd::frame(frame))).unwrap();
        tx.send(Input::CmdClosed).unwrap();
        let begin = Instant::now();
        assert!(worker.run(&config, &rx, &AtomicU8::new(0)).is_ok());
        let took = begin.elapsed();
        assert!(took >= Duration::from_millis(12), "{took:?}");
    }

    fn rx_data(input: &Input) -> Option<Vec<u8>> {
        match input {
            Input::Rx(frames, _) => Some(frames.iter().map(|f| f.data[0]).collect()),
            _ => None,
        }
    }

    /// What the decoder holds back comes out when a read times out, so a
    /// quiet bus does not keep the last frame until the next one.
    #[test]
    fn a_read_timeout_lets_held_frames_out() {
        let (tx, rx) = mpsc::channel();
        let stop = Arc::new(AtomicBool::new(false));
        let reader = Script(vec![Ok(vec![7, 8])].into(), io::ErrorKind::WouldBlock);
        let thread = {
            let stop = stop.clone();
            thread::spawn(move || {
                read_frames::<Held>(
                    Box::new(reader),
                    BusProtocol::Nmea2000,
                    &tx,
                    &Counters::default(),
                    &stop,
                )
            })
        };
        let got = rx.recv_timeout(Duration::from_secs(2)).unwrap();
        assert_eq!(rx_data(&got), Some(vec![7, 8]));
        stop.store(true, Ordering::Relaxed);
        thread.join().unwrap();
    }

    /// Held frames keep the time they came at.
    #[test]
    fn held_frames_keep_their_receive_time() {
        let (tx, rx) = mpsc::channel();
        // The second read fails after 5 ms.
        let reader = Script(vec![Ok(vec![7])].into(), io::ErrorKind::ConnectionReset);
        read_frames::<Held>(
            Box::new(reader),
            BusProtocol::Nmea2000,
            &tx,
            &Counters::default(),
            &AtomicBool::new(false),
        );
        let Input::Rx(_, when) = rx.try_recv().unwrap() else {
            panic!("no frame");
        };
        assert!(when + 5 <= now_ms());
    }

    /// A TCP connection given up on is no quiet bus (canboat#1039).
    #[cfg(unix)]
    #[test]
    fn a_dead_connection_is_not_a_read_timeout() {
        let (tx, rx) = mpsc::channel();
        let dead = Err(io::Error::from_raw_os_error(libc::ETIMEDOUT));
        let reader = Script(vec![dead].into(), io::ErrorKind::ConnectionReset);
        read_frames::<Held>(
            Box::new(reader),
            BusProtocol::Nmea2000,
            &tx,
            &Counters::default(),
            &AtomicBool::new(false),
        );
        let got = rx.try_recv().unwrap();
        assert!(matches!(got, Input::Gone(e) if e.raw_os_error() == Some(libc::ETIMEDOUT)));
    }

    /// And when the stream ends or fails: before the adapter is gone.
    #[test]
    fn the_end_of_the_stream_lets_held_frames_out() {
        for end in [Ok(vec![]), Err(io::ErrorKind::ConnectionReset.into())] {
            let (tx, rx) = mpsc::channel();
            let reader = Script(vec![Ok(vec![9]), end].into(), io::ErrorKind::WouldBlock);
            read_frames::<Held>(
                Box::new(reader),
                BusProtocol::Nmea2000,
                &tx,
                &Counters::default(),
                &AtomicBool::new(false),
            );
            let got: Vec<Input> = rx.try_iter().collect();
            assert_eq!(got.len(), 2);
            assert_eq!(rx_data(&got[0]), Some(vec![9]));
            assert!(matches!(got[1], Input::Gone(_)));
        }
    }
}
