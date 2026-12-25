// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Fast-packet reassembly state machine (sans-I/O).
//!
//! NMEA 2000 fast-packet PGNs are split across up to 32 CAN frames.
//! The first byte of each frame's CAN payload is a header:
//!
//! ```text
//!   bits 7..5 : 3-bit sequence counter (rotates 0..7 per PGN/src)
//!   bits 4..0 : 5-bit frame index (0..31 within this sequence)
//! ```
//!
//! Frame 0 then carries one byte of total payload length and 6 bytes of
//! payload. Subsequent frames carry 7 bytes of payload each.
//!
//! The caller feeds raw CAN-sized frames (≤8 data bytes) along with
//! whether the PGN is fast-packet (looked up from the PGN database).
//! Single-frame PGNs and already-coalesced frames (`data.len() > 8`)
//! pass straight through.
//!
//! An incomplete message is dropped once two other sequence counters have
//! been seen for its PGN and source, or its frames would still be there
//! when the counter comes round again; see [`Reassembler::push`].
//!
//! Slot eviction follows canboat: 64 slots, FIFO oldest-out on overflow.

use std::sync::{Arc, Mutex, MutexGuard, PoisonError, Weak};

use crate::engine::frame::{FASTPACKET_MAX_SIZE, RawFrame};

const REASSEMBLY_BUFFER_SIZE: usize = 64;
const BUCKET_0_SIZE: usize = 6;
const BUCKET_N_SIZE: usize = 7;
const BUCKET_0_OFFSET: usize = 2;
const BUCKET_N_OFFSET: usize = 1;
const FASTPACKET_MAX_INDEX: u32 = 0x1f;
/// How often a reassembler with a clock sums up its incomplete
/// fast-packets; see [`Reassembler::tick`].
const INCOMPLETE_SUMMARY_MS: u64 = 60_000;
/// The PGN and source pairs a summary names; the rest it only counts.
const INCOMPLETE_SUMMARY_TOP: usize = 5;
/// How many other sequence counters, seen for the same PGN and source since
/// an incomplete message's last frame, mean that its missing frames are lost
/// rather than late. One is not enough: a gateway that delivers frames out
/// of order can mix the end of a message with the start of the next.
const STALE_AFTER_SEQUENCES: u32 = 2;

/// ISO Transport Protocol carries messages that don't fit in a
/// single CAN frame OR in fast-packet framing (223-byte ceiling).
/// Newer devices (Neon GPS is the trigger for this code) wrap PGN
/// 129540 (Satellites in View) in ISO TP when the sat list is
/// large enough to exceed fast-packet's 223 bytes.
///
/// Two PGNs are involved:
///
/// * **PGN 60416 (`0xEC00`) — TP.CM (Connection Management).** One
///   frame that announces the transfer. The Group Function Code in
///   byte 0 says what kind:
///     * `32` (0x20) BAM — Broadcast Announce, no ACK expected.
///     * `16` (0x10) RTS — Request To Send, addressed, with CTS
///       handshake.
///     * `17` / `19` / `255` — CTS / EOM / Abort, only meaningful
///       to the peers of an RTS session.
///
///   Layout of a BAM / RTS CM frame:
///
///   ```text
///     B0        control (32 or 16)
///     B1..B2    total message size, little-endian
///     B3        packet count
///     B4        reserved / max-packets — we don't send CTS so it's
///               ignored on the receive side
///     B5..B7    target PGN, little-endian (24 bits)
///   ```
///
/// * **PGN 60160 (`0xEB00`) — TP.DT (Data Transfer).** The actual
///   payload, split into 7-byte chunks with a 1-based sequence
///   number:
///
///   ```text
///     B0        sequence (1-based)
///     B1..B7    payload chunk (7 bytes; last frame padded)
///   ```
///
/// Both PGN wire frames are single-frame PGNs on the bus, but for
/// a monitoring tool they're plumbing, not data — so the
/// reassembler swallows them and emits a synthesized [`RawFrame`]
/// for the target PGN once all `TP.DT` sequence numbers are in.
const PGN_ISO_TP_CM: u32 = 60416;
const PGN_ISO_TP_DT: u32 = 60160;
const TP_CM_BAM: u8 = 32;
const TP_CM_RTS: u8 = 16;
const TP_CM_EOMA: u8 = 19;
const TP_CM_ABORT: u8 = 255;
/// Max slots for in-flight ISO TP sessions — one per source and
/// destination, so 64 covers a very active bus.
const ISO_TP_SLOTS: usize = 64;
/// Absolute upper bound on a TP payload — 255 packets × 7 bytes.
/// Real-world PGN 129540 with many sats is well under 500 bytes.
const ISO_TP_MAX_SIZE: usize = 255 * BUCKET_N_SIZE;

/// Whether `frame` is part of an ISO TP transfer, whose message has a PGN
/// of its own. One with more than a CAN frame's 8 bytes is not.
pub(crate) fn is_iso_tp(frame: &RawFrame) -> bool {
    matches!(frame.pgn, PGN_ISO_TP_CM | PGN_ISO_TP_DT) && frame.data.len() <= 8
}

/// Whether `frame` only ends an ISO TP transfer: an abort, or the end of
/// message from its receiver. It goes the other way than the transfer it
/// ends, so a source or destination filter must not keep it from
/// [`Reassembler::push`], which never returns it.
pub(crate) fn ends_iso_tp_transfer(frame: &RawFrame) -> bool {
    frame.pgn == PGN_ISO_TP_CM && matches!(frame.data.first(), Some(&(TP_CM_EOMA | TP_CM_ABORT)))
}

/// What the reassembler emitted in response to a `push` call.
#[derive(Debug, PartialEq, Eq)]
pub enum Reassembled {
    /// PGN is not fast-packet, or the frame was already coalesced. The
    /// frame is returned unchanged.
    PassThrough(RawFrame),
    /// Fast-packet reassembly is complete; the coalesced payload is
    /// ready for decoding.
    Complete(RawFrame),
    /// More frames needed. The reassembler holds state internally.
    Partial,
    /// A protocol error was detected (sequence drift, missing frame 0,
    /// buffer overflow). The frame is dropped from the in-flight slot.
    Error(ReassemblyError),
}

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
#[non_exhaustive]
pub enum ReassemblyError {
    #[error("fast-packet frame received with empty data")]
    EmptyData,
    #[error("no reassembly slot available; dropped pgn {pgn} src {src}")]
    #[non_exhaustive]
    OutOfSlots { pgn: u32, src: u8 },
}

/// Bare minimum slice of PGN-database state the reassembler needs.
/// Kept narrow so the reassembler doesn't link to the full database
/// and the caller can mock it freely in tests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FramePacketType {
    /// Single-frame PGN — pass through unchanged.
    Single,
    /// Fast-packet PGN — reassemble across frames.
    Fast,
    /// Unknown PGN or anything else — pass through.
    Other,
}

#[derive(Debug, Clone)]
struct Slot {
    used: bool,
    pgn: u32,
    src: u8,
    seq: u8,
    /// Bitmask of frame indices received so far.
    frames: u32,
    /// Bitmask of frame indices required to complete.
    all_frames: u32,
    /// Total payload size from frame 0's length byte.
    size: usize,
    /// Sequence number in which the slot was claimed (monotonic). Used
    /// to evict the oldest slot when all slots are in use.
    age: u64,
    /// The other sequence counters (bit `n` = counter `n`) seen for this
    /// PGN and source since this slot's last frame.
    other_seqs: u8,
    data: [u8; FASTPACKET_MAX_SIZE],
}

impl Default for Slot {
    fn default() -> Self {
        Self {
            used: false,
            pgn: 0,
            src: 0,
            seq: 0,
            frames: 0,
            all_frames: 0,
            size: 0,
            age: 0,
            other_seqs: 0,
            data: [0u8; FASTPACKET_MAX_SIZE],
        }
    }
}

/// Render `bits` as a comma-separated list of set bit positions
/// (e.g. `0b00101101` → `"0,2,3,5"`). Used to make the
/// incomplete-fast-packet warning legible.
fn describe_frames(bits: u32) -> String {
    let mut out = String::new();
    let mut first = true;
    for i in 0..=FASTPACKET_MAX_INDEX {
        if bits & (1u32 << i) != 0 {
            if !first {
                out.push(',');
            }
            out.push_str(&i.to_string());
            first = false;
        }
    }
    if out.is_empty() {
        out.push_str("none");
    }
    out
}

/// Format the "what was expected but missing" half of the
/// incomplete-fast-packet warning. `all_frames=0` means we never saw
/// frame 0, so the total count is still unknown.
fn describe_expectation(all_frames: u32, size: usize, frames: u32) -> String {
    if all_frames == 0 {
        return ", declared total size unknown (frame 0 not yet received)".to_string();
    }
    let missing = all_frames & !frames;
    let total = all_frames.count_ones();
    if missing == 0 {
        format!(
            ", expected {} frame{} (declared size {} bytes), all of them present",
            total,
            if total == 1 { "" } else { "s" },
            size,
        )
    } else {
        format!(
            ", expected {} frame{} (declared size {} bytes), still missing {{{}}}",
            total,
            if total == 1 { "" } else { "s" },
            size,
            describe_frames(missing),
        )
    }
}

/// Report the incomplete fast-packet in `slot`: `why` it is given up and
/// what happens `next`. With a clock it is counted for the summary and
/// logged at `debug`, without one it is a warning.
fn log_incomplete(
    incomplete: &Mutex<Incomplete>,
    slot: &Slot,
    why: std::fmt::Arguments<'_>,
    next: &str,
) {
    let mut inc = lock(incomplete);
    let level = if inc.since_ms.is_some() {
        *inc.counts.entry((slot.pgn, slot.src)).or_default() += 1;
        log::Level::Debug
    } else {
        log::Level::Warn
    };
    log::log!(
        level,
        "Incomplete fast packet pgn={} src={} seq=0x{:02x}: {}. \
         Already received frame{} {{{}}}{}.{}",
        slot.pgn,
        slot.src,
        slot.seq,
        why,
        if slot.frames.count_ones() == 1 {
            ""
        } else {
            "s"
        },
        describe_frames(slot.frames),
        describe_expectation(slot.all_frames, slot.size, slot.frames),
        next,
    );
}

/// One in-flight ISO TP session (BAM or RTS). Keyed on source and
/// destination address: a source can broadcast one while it sends
/// another to a single device.
#[derive(Debug, Clone, Default)]
struct TpSlot {
    used: bool,
    src: u8,
    dst: u8,
    prio: u8,
    target_pgn: u32,
    /// Bytes declared by the CM frame; final payload is truncated to
    /// this when we emit the reassembled `RawFrame`.
    total_size: usize,
    /// Packet count declared by the CM frame.
    packets: u8,
    /// A broadcast (BAM) rather than an addressed transfer (RTS).
    broadcast: bool,
    /// The highest sequence number received.
    highest: u8,
    /// Bitmask of received sequence numbers, bit `n` = seq `n+1`.
    received: [u64; 4],
    /// ISO timestamp of the CM frame — reused on the synthesized
    /// reassembled frame so downstream ordering is stable.
    timestamp: Option<String>,
    /// Payload buffer sized to the spec's ceiling. Vec so a stalled
    /// session doesn't cost 1.7 kB per unused slot.
    data: Vec<u8>,
    /// Monotonic age for oldest-out eviction, same convention as
    /// the fast-packet slots.
    age: u64,
}

/// Fast-packet + ISO Transport Protocol reassembler.
pub struct Reassembler {
    slots: Vec<Slot>,
    tp_slots: Vec<TpSlot>,
    next_age: u64,
    tp_next_age: u64,
    /// Shared with [`LIVE`] once there is a clock.
    incomplete: Arc<Mutex<Incomplete>>,
}

/// The incomplete fast-packet counts of the reassemblers with a clock, so
/// [`summarize_incomplete`] can still sum them up when a signal ends the
/// process, which drops none of them (canboat#1039).
static LIVE: Mutex<Vec<Weak<Mutex<Incomplete>>>> = Mutex::new(Vec::new());

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Sum up, as a warning, the incomplete fast-packets of each live source
/// since its last summary: for a process about to exit without dropping
/// its reassemblers, as on SIGTERM.
pub fn summarize_incomplete() {
    // Not holding LIVE while locking a reassembler's counts, which
    // `tick` holds while it adds to LIVE.
    let live: Vec<_> = lock(&LIVE).iter().filter_map(Weak::upgrade).collect();
    for incomplete in live {
        lock(&incomplete).flush();
    }
}

/// The incomplete fast-packets since the last summary, per PGN and source.
#[derive(Default)]
struct Incomplete {
    counts: std::collections::BTreeMap<(u32, u8), u32>,
    /// When the last summary was given, once [`Reassembler::tick`] has
    /// given a time; until then each incomplete fast-packet is a warning.
    since_ms: Option<u64>,
}

impl Incomplete {
    /// The summary of what was counted since the last one, if anything was.
    fn flush(&mut self) {
        if self.since_ms.is_some() && !self.counts.is_empty() {
            log::warn!("{}", self.summary("since the last summary"));
            self.counts.clear();
        }
    }

    /// `n incomplete fast packets <when> (pgn 129029 src 3: 120, …)`.
    fn summary(&self, when: &str) -> String {
        let total: u32 = self.counts.values().sum();
        let mut by_count: Vec<_> = self.counts.iter().collect();
        by_count.sort_by(|a, b| b.1.cmp(a.1).then(a.0.cmp(b.0)));
        let mut named: Vec<String> = by_count
            .iter()
            .take(INCOMPLETE_SUMMARY_TOP)
            .map(|((pgn, src), n)| format!("pgn {pgn} src {src}: {n}"))
            .collect();
        if by_count.len() > INCOMPLETE_SUMMARY_TOP {
            named.push("…".into());
        }
        format!(
            "{total} incomplete fast packet{} {when} ({}); \
             RUST_LOG=canboat::engine::reassembly=debug shows each",
            if total == 1 { "" } else { "s" },
            named.join(", ")
        )
    }
}

impl Drop for Reassembler {
    fn drop(&mut self) {
        lock(&self.incomplete).flush();
    }
}

impl Default for Reassembler {
    fn default() -> Self {
        Self::new()
    }
}

impl Reassembler {
    pub fn new() -> Self {
        Self {
            slots: vec![Slot::default(); REASSEMBLY_BUFFER_SIZE],
            tp_slots: vec![TpSlot::default(); ISO_TP_SLOTS],
            next_age: 0,
            tp_next_age: 0,
            incomplete: Arc::default(),
        }
    }

    /// Pass the time, in Unix milliseconds, for a live source. From the
    /// first call each incomplete fast-packet is logged at `debug`, and a
    /// warning sums them up once a minute: a gateway that loses frames
    /// loses them all day. Without it, as for a capture being converted,
    /// each one is a warning of its own.
    pub fn tick(&mut self, now_ms: u64) {
        let mut inc = lock(&self.incomplete);
        if inc.since_ms.is_none() {
            let mut live = lock(&LIVE);
            live.retain(|w| w.strong_count() > 0);
            live.push(Arc::downgrade(&self.incomplete));
        }
        let mut since = *inc.since_ms.get_or_insert(now_ms);
        // A host clock set back starts the minute over, keeping the count.
        if now_ms < since {
            since = now_ms;
            inc.since_ms = Some(now_ms);
        }
        let elapsed = now_ms.saturating_sub(since);
        if elapsed >= INCOMPLETE_SUMMARY_MS {
            if !inc.counts.is_empty() {
                log::warn!(
                    "{}",
                    inc.summary(&format!("in the last {} s", elapsed / 1000))
                );
                inc.counts.clear();
            }
            inc.since_ms = Some(now_ms);
        }
    }

    /// Push one CAN frame.
    ///
    /// `packet_type` should come from the PGN database. For unknown
    /// PGNs pass `FramePacketType::Other` — the frame will pass through
    /// untouched.
    ///
    /// A fast-packet message that is still incomplete when two other
    /// sequence counters have been seen for its PGN and source is dropped:
    /// the counter has only eight values, so its frames would otherwise be
    /// joined to a later message.
    pub fn push(&mut self, frame: RawFrame, packet_type: FramePacketType) -> Reassembled {
        // ISO Transport Protocol frames are single-frame PGNs on the
        // wire but they're plumbing for a larger virtual payload.
        // Swallow them: hand back `Partial` while accumulating, and
        // `Complete` with a synthesized target-PGN frame on the
        // last TP.DT of a session.
        if frame.pgn == PGN_ISO_TP_CM {
            return self.handle_tp_cm(frame);
        }
        if frame.pgn == PGN_ISO_TP_DT {
            return self.handle_tp_dt(frame);
        }

        // Coalesced payloads (len > 8) and non-fast-packet PGNs are
        // returned verbatim. This matches the C analyzer's gate.
        if frame.data.len() > 8 || packet_type != FramePacketType::Fast {
            return Reassembled::PassThrough(frame);
        }
        if frame.data.is_empty() {
            return Reassembled::Error(ReassemblyError::EmptyData);
        }

        let header = frame.data[0];
        let frame_index = (header & 0x1f) as u32;
        let seq = header & 0xe0;

        self.drop_stale(frame.pgn, frame.src, seq);

        // Find an existing slot for (pgn, src, seq) — or claim a new one.
        let slot_idx = match self.find_slot(frame.pgn, frame.src, seq) {
            Some(i) => i,
            None => match self.claim_slot(frame.pgn, frame.src, seq) {
                Some(i) => i,
                None => {
                    return Reassembled::Error(ReassemblyError::OutOfSlots {
                        pgn: frame.pgn,
                        src: frame.src,
                    });
                }
            },
        };

        // Two situations mean the assembly in the slot belongs to an
        // earlier message and must be restarted with this frame:
        //
        // * **A duplicate frame index.** The wrapped sequence counter
        //   reused this (pgn, src, seq) after the previous burst lost
        //   frames (analyzer.c:811-815 logs and resets the bitmask the
        //   same way). Keeping `size` / `all_frames` is harmless:
        //   completion requires frame 0's bit, and frame 0 always
        //   refreshes them (below) before setting it.
        //
        // * **Frame 0 that would complete instantly off held bits.**
        //   Frame 0 with earlier indices already in the slot is
        //   ambiguous: an out-of-order retransmission (YDWG delivers
        //   frames reordered; canboat's recombine-frames fixture
        //   requires those to survive) looks exactly like the body of
        //   a previous burst whose frame 0 was lost. The tell is
        //   completion: a genuinely reordered burst still has frames
        //   in flight, so it completes on a later index, while stale
        //   leftovers satisfy the mask the moment frame 0 lands —
        //   emitting a payload gluing this frame 0 onto the previous
        //   message's body, and (when the sizes differ) wedging the
        //   slot with `frames ⊋ all_frames` so nothing ever completes
        //   again. So: if the held bits plus frame 0 would satisfy the
        //   mask this frame declares, discard them as stale; otherwise
        //   keep them. (`all_frames == 1` is exempt — a ≤6-byte
        //   payload legitimately completes on frame 0 alone, and uses
        //   no held data.)
        let stale = self.slots[slot_idx].frames;
        let duplicate = stale & (1u32 << frame_index) != 0;

        // Frame 0 carries the total payload size in data[1]; compute
        // the mask of frame indices it declares as required.
        let new_all_frames = (frame_index == 0).then(|| {
            let declared = frame.data.get(1).copied().unwrap_or(0) as usize;
            let size = declared.min(FASTPACKET_MAX_SIZE);
            // canboat: number of frames needed = 1 + size/7 (integer
            // division). Frame 0 holds 6 bytes; each later frame holds
            // 7. The integer-truncated formula gives the right count
            // because frame 0's extra byte effectively borrows from the
            // first chunk of 7.
            let needed = (1 + size / BUCKET_N_SIZE).min((FASTPACKET_MAX_INDEX as usize) + 1);
            let all_frames = match needed {
                0 => 0,
                n if n >= 32 => u32::MAX,
                n => (1u32 << n) - 1,
            };
            (size, all_frames)
        });
        let completes_instantly = new_all_frames.is_some_and(|(_, mask)| {
            !duplicate && stale != 0 && mask != 1 && (stale | 1) & mask == mask
        });

        if duplicate || completes_instantly {
            log_incomplete(
                &self.incomplete,
                &self.slots[slot_idx],
                format_args!(
                    "frame index {} {} before the sequence completed",
                    frame_index,
                    if duplicate {
                        "arrived again"
                    } else {
                        "started a new message"
                    },
                ),
                " Restarting assembly with this frame.",
            );
            self.slots[slot_idx].frames = 0;
        }

        if let Some((size, all_frames)) = new_all_frames {
            self.slots[slot_idx].size = size;
            self.slots[slot_idx].all_frames = all_frames;
        }

        // Copy this frame's payload into the assembled buffer at the
        // correct offset. Missing trailing bytes are padded with 0xFF
        // to match what canboat does when a frame is truncated.
        let (dst_off, src_off, bucket_len) = if frame_index == 0 {
            (0usize, BUCKET_0_OFFSET, BUCKET_0_SIZE)
        } else {
            let idx = BUCKET_0_SIZE + (frame_index as usize - 1) * BUCKET_N_SIZE;
            (idx, BUCKET_N_OFFSET, BUCKET_N_SIZE)
        };

        let slot = &mut self.slots[slot_idx];
        // The bucket may run off the end of FASTPACKET_MAX_SIZE for
        // pathological inputs (frame index 31 on a small declared size).
        let end = (dst_off + bucket_len).min(FASTPACKET_MAX_SIZE);
        let bucket_capacity = end.saturating_sub(dst_off);

        let available = frame.data.len().saturating_sub(src_off);
        let copy_len = available.min(bucket_capacity);
        if copy_len > 0 {
            slot.data[dst_off..dst_off + copy_len]
                .copy_from_slice(&frame.data[src_off..src_off + copy_len]);
        }
        if copy_len < bucket_capacity {
            for byte in &mut slot.data[dst_off + copy_len..end] {
                *byte = 0xff;
            }
        }
        slot.frames |= 1u32 << frame_index;

        // Complete?
        if slot.all_frames != 0 && slot.frames == slot.all_frames {
            let size = slot.size;
            let mut data: smallvec::SmallVec<[u8; 8]> = smallvec::SmallVec::with_capacity(size);
            data.extend_from_slice(&slot.data[..size]);
            let reassembled = RawFrame {
                timestamp: frame.timestamp,
                prio: frame.prio,
                pgn: frame.pgn,
                src: frame.src,
                dst: frame.dst,
                data,
            };
            // Free the slot.
            slot.used = false;
            slot.frames = 0;
            slot.size = 0;
            return Reassembled::Complete(reassembled);
        }

        Reassembled::Partial
    }

    /// Handle a PGN 60416 TP.CM frame. `BAM` and `RTS` open a fresh
    /// TP session for this source and destination; `Abort` closes one
    /// down, as does the receiver's end of message (EOMA). CTS is a
    /// peer response to an RTS session we, as a monitor, don't
    /// participate in and is swallowed too.
    ///
    /// Never emits `PassThrough` — a CM frame is plumbing, never
    /// user-facing.
    fn handle_tp_cm(&mut self, frame: RawFrame) -> Reassembled {
        if frame.data.is_empty() {
            return Reassembled::Error(ReassemblyError::EmptyData);
        }
        let control = frame.data[0];
        match control {
            TP_CM_BAM | TP_CM_RTS => {}
            TP_CM_EOMA | TP_CM_ABORT => {}
            _ => return Reassembled::Partial,
        }
        // Need 8 CM bytes to decode. A short frame is malformed; log
        // and swallow rather than surface an error variant — the
        // reassembler's `Error` is reserved for out-of-slot / empty.
        if frame.data.len() < 8 {
            log::warn!(
                "ISO TP CM frame from src={} has {} bytes (need 8); dropping",
                frame.src,
                frame.data.len()
            );
            return Reassembled::Partial;
        }
        let total_size = u16::from_le_bytes([frame.data[1], frame.data[2]]) as usize;
        let packets = frame.data[3];
        let target_pgn =
            (frame.data[5] as u32) | ((frame.data[6] as u32) << 8) | ((frame.data[7] as u32) << 16);
        if control == TP_CM_ABORT {
            // Either side can abort. The PGN tells the transfer from one the
            // other way between the same two devices.
            self.close_tp_slot(frame.src, frame.dst, target_pgn);
            self.close_tp_slot(frame.dst, frame.src, target_pgn);
            return Reassembled::Partial;
        }
        if control == TP_CM_EOMA {
            // The receiver has it all, so nothing more will come: what we
            // still miss must not be filled in by a later transfer. A sender
            // ignores one with another size, so that ends nothing.
            if let Some(i) = self.find_tp_slot(frame.dst, frame.src)
                && self.tp_slots[i].total_size == total_size
                && self.tp_slots[i].packets == packets
            {
                self.close_tp_slot(frame.dst, frame.src, target_pgn);
            }
            return Reassembled::Partial;
        }
        if packets == 0 || total_size == 0 || total_size > ISO_TP_MAX_SIZE {
            log::warn!(
                "ISO TP CM from src={} declares implausible size={} packets={}; dropping",
                frame.src,
                total_size,
                packets
            );
            return Reassembled::Partial;
        }
        let slot_idx = match self.claim_tp_slot(frame.src, frame.dst) {
            Some(i) => i,
            None => {
                return Reassembled::Error(ReassemblyError::OutOfSlots {
                    pgn: target_pgn,
                    src: frame.src,
                });
            }
        };
        let slot = &mut self.tp_slots[slot_idx];
        slot.dst = frame.dst;
        slot.prio = frame.prio;
        slot.target_pgn = target_pgn;
        slot.total_size = total_size;
        slot.packets = packets;
        slot.broadcast = control == TP_CM_BAM;
        slot.highest = 0;
        slot.received = [0; 4];
        slot.timestamp = frame.timestamp;
        slot.data.clear();
        slot.data.resize(total_size, 0xff);
        Reassembled::Partial
    }

    /// Handle a PGN 60160 TP.DT frame. Copies the 7-byte chunk into
    /// the matching session's buffer at offset `(seq - 1) * 7`;
    /// emits `Complete` with a synthesized target-PGN frame the
    /// moment every declared sequence has been seen.
    ///
    /// A DT frame with no matching open session is silently swallowed
    /// (we may have missed the CM) — better than surfacing a
    /// misleading pass-through for a frame the user never wants to
    /// see anyway.
    fn handle_tp_dt(&mut self, frame: RawFrame) -> Reassembled {
        if frame.data.is_empty() {
            return Reassembled::Error(ReassemblyError::EmptyData);
        }
        let Some(slot_idx) = self.find_tp_slot(frame.src, frame.dst) else {
            log::debug!(
                "ISO TP DT from src={} with no open session; dropping",
                frame.src
            );
            return Reassembled::Partial;
        };
        let slot = &mut self.tp_slots[slot_idx];
        let sequence = frame.data[0];
        if sequence == 0 || sequence > slot.packets {
            log::warn!(
                "ISO TP DT src={} seq={} out of range 1..={}; dropping",
                frame.src,
                sequence,
                slot.packets
            );
            return Reassembled::Partial;
        }
        // A broadcast sends each packet once and in order, so a sequence
        // number that doesn't go up is from a later transfer whose
        // announcement was lost: it must not fill this one's gaps. (An
        // addressed transfer can send packets again when asked to.)
        if slot.broadcast && sequence <= slot.highest {
            log::debug!(
                "ISO TP broadcast of pgn={} from src={} is incomplete: \
                 packet {} came after {}; dropping it",
                slot.target_pgn,
                frame.src,
                sequence,
                slot.highest
            );
            slot.used = false;
            return Reassembled::Partial;
        }
        slot.highest = slot.highest.max(sequence);
        // 1-based sequence → 0-based bit position → chunk offset.
        let seq_zero_based = (sequence - 1) as usize;
        let bit_word = seq_zero_based / 64;
        let bit_slot = seq_zero_based % 64;
        slot.received[bit_word] |= 1u64 << bit_slot;
        let offset = seq_zero_based * BUCKET_N_SIZE;
        let end = (offset + BUCKET_N_SIZE).min(slot.total_size);
        let copy_len = end.saturating_sub(offset);
        let avail = frame.data.len().saturating_sub(1);
        let n = copy_len.min(avail);
        if n > 0 {
            slot.data[offset..offset + n].copy_from_slice(&frame.data[1..1 + n]);
        }

        // Complete iff every declared sequence has arrived.
        let packets = slot.packets as usize;
        let full_words = packets / 64;
        let partial_bits = packets % 64;
        let all_full = slot.received[..full_words].iter().all(|w| *w == u64::MAX);
        let last_ok = if partial_bits == 0 {
            true
        } else {
            let mask = (1u64 << partial_bits) - 1;
            slot.received[full_words] & mask == mask
        };
        if !(all_full && last_ok) {
            return Reassembled::Partial;
        }

        let mut data: smallvec::SmallVec<[u8; 8]> =
            smallvec::SmallVec::with_capacity(slot.total_size);
        data.extend_from_slice(&slot.data[..slot.total_size]);
        let reassembled = RawFrame {
            timestamp: slot.timestamp.take(),
            prio: slot.prio,
            pgn: slot.target_pgn,
            src: frame.src,
            dst: slot.dst,
            data,
        };
        slot.used = false;
        Reassembled::Complete(reassembled)
    }

    fn find_tp_slot(&self, src: u8, dst: u8) -> Option<usize> {
        self.tp_slots
            .iter()
            .position(|s| s.used && s.src == src && s.dst == dst)
    }

    /// Close the session from `src` to `dst`, if it is for `pgn`.
    fn close_tp_slot(&mut self, src: u8, dst: u8, pgn: u32) {
        if let Some(i) = self.find_tp_slot(src, dst)
            && self.tp_slots[i].target_pgn == pgn
        {
            self.tp_slots[i].used = false;
        }
    }

    /// Reuse or reset a slot for `src` and `dst`. Prefers an existing
    /// slot for them (they have one session at a time);
    /// otherwise picks a free slot, else evicts the oldest.
    fn claim_tp_slot(&mut self, src: u8, dst: u8) -> Option<usize> {
        if let Some(existing) = self.find_tp_slot(src, dst) {
            self.tp_next_age = self.tp_next_age.wrapping_add(1);
            let age = self.tp_next_age;
            self.tp_slots[existing].src = src;
            self.tp_slots[existing].age = age;
            self.tp_slots[existing].used = true;
            return Some(existing);
        }
        let free = self.tp_slots.iter().position(|s| !s.used);
        let idx = match free {
            Some(i) => i,
            None => self
                .tp_slots
                .iter()
                .enumerate()
                .min_by_key(|(_, s)| s.age)
                .map(|(i, _)| i)?,
        };
        self.tp_next_age = self.tp_next_age.wrapping_add(1);
        let age = self.tp_next_age;
        self.tp_slots[idx] = TpSlot {
            used: true,
            src,
            dst,
            age,
            ..TpSlot::default()
        };
        Some(idx)
    }

    /// A frame with sequence counter `seq` arrived: drop the incomplete
    /// messages of this PGN and source that it leaves too far behind, so
    /// their frames can't end up in a later message that reuses their
    /// counter (canboat#1278).
    fn drop_stale(&mut self, pgn: u32, src: u8, seq: u8) {
        for slot in &mut self.slots {
            if !slot.used || slot.pgn != pgn || slot.src != src {
                continue;
            }
            if slot.seq == seq {
                slot.other_seqs = 0;
                continue;
            }
            slot.other_seqs |= 1 << (seq >> 5);
            if slot.other_seqs.count_ones() >= STALE_AFTER_SEQUENCES {
                log_incomplete(
                    &self.incomplete,
                    slot,
                    format_args!("later messages arrived before the sequence completed"),
                    " Dropping it.",
                );
                slot.used = false;
            }
        }
    }

    fn find_slot(&self, pgn: u32, src: u8, seq: u8) -> Option<usize> {
        self.slots
            .iter()
            .position(|s| s.used && s.pgn == pgn && s.src == src && s.seq == seq)
    }

    fn claim_slot(&mut self, pgn: u32, src: u8, seq: u8) -> Option<usize> {
        // Prefer an unused slot.
        let free = self.slots.iter().position(|s| !s.used);
        let idx = match free {
            Some(i) => i,
            None => {
                // Evict the oldest in-use slot. (canboat just drops the
                // frame; we make best effort to keep going by reusing
                // the slot least-recently claimed.)
                self.slots
                    .iter()
                    .enumerate()
                    .min_by_key(|(_, s)| s.age)
                    .map(|(i, _)| i)?
            }
        };
        let age = self.next_age;
        self.next_age = self.next_age.wrapping_add(1);
        self.slots[idx] = Slot {
            used: true,
            pgn,
            src,
            seq,
            frames: 0,
            all_frames: 0,
            size: 0,
            age,
            other_seqs: 0,
            data: [0u8; FASTPACKET_MAX_SIZE],
        };
        Some(idx)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use smallvec::smallvec;

    #[test]
    fn describe_frames_renders_set_bits_in_order() {
        assert_eq!(describe_frames(0), "none");
        assert_eq!(describe_frames(0b1), "0");
        assert_eq!(describe_frames(0b101101), "0,2,3,5");
        assert_eq!(describe_frames(0b111111), "0,1,2,3,4,5");
    }

    #[test]
    fn describe_expectation_says_unknown_before_frame0() {
        let s = describe_expectation(0, 0, 0);
        assert!(s.contains("unknown"), "got: {s}");
    }

    #[test]
    fn describe_expectation_lists_missing_indices() {
        // all_frames = 0..5, seen = 0,1,2,3,5 → missing {4}, size 35
        let s = describe_expectation(0b111111, 35, 0b101111);
        assert!(s.contains("expected 6 frames"), "got: {s}");
        assert!(s.contains("declared size 35"), "got: {s}");
        assert!(s.contains("missing {4}"), "got: {s}");
    }

    fn frame(pgn: u32, src: u8, data: Vec<u8>) -> RawFrame {
        RawFrame {
            timestamp: None,
            prio: 3,
            pgn,
            src,
            dst: 255,
            data: data.into(),
        }
    }

    #[test]
    fn passes_through_single_frame_pgn() {
        let mut r = Reassembler::new();
        let f = frame(60928, 0, vec![1, 2, 3, 4, 5, 6, 7, 8]);
        match r.push(f.clone(), FramePacketType::Single) {
            Reassembled::PassThrough(g) => assert_eq!(g, f),
            other => panic!("expected pass-through, got {other:?}"),
        }
    }

    #[test]
    fn passes_through_coalesced_payload() {
        let mut r = Reassembler::new();
        // Already-coalesced 14-byte payload: should pass through even
        // if the PGN is fast-packet.
        let f = frame(129029, 0, (0..14u8).collect());
        match r.push(f.clone(), FramePacketType::Fast) {
            Reassembled::PassThrough(g) => assert_eq!(g, f),
            other => panic!("expected pass-through, got {other:?}"),
        }
    }

    #[test]
    fn reassembles_two_frame_fast_packet() {
        let mut r = Reassembler::new();
        // Total payload 9 bytes: frame 0 carries 6, frame 1 carries 3.
        // Frame 0 header: seq=0, index=0 → 0x00; size byte = 9; then 6 payload bytes.
        let f0 = frame(129029, 0, vec![0x00, 9, 0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5]);
        match r.push(f0, FramePacketType::Fast) {
            Reassembled::Partial => (),
            other => panic!("expected partial, got {other:?}"),
        }
        // Frame 1 header: seq=0, index=1 → 0x01; then 7 payload bytes (last 4 padded FF).
        let f1 = frame(
            129029,
            0,
            vec![0x01, 0xa6, 0xa7, 0xa8, 0xff, 0xff, 0xff, 0xff],
        );
        let expected_payload: smallvec::SmallVec<[u8; 8]> =
            smallvec![0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8];
        match r.push(f1, FramePacketType::Fast) {
            Reassembled::Complete(g) => {
                assert_eq!(g.pgn, 129029);
                assert_eq!(g.data, expected_payload);
            }
            other => panic!("expected complete, got {other:?}"),
        }
    }

    #[test]
    fn separates_sequences_per_pgn_src_seq() {
        let mut r = Reassembler::new();
        // Two interleaved sequences with different seq numbers should
        // not corrupt each other.
        // Sequence A: seq=0x00
        let a0 = frame(129029, 0, vec![0x00, 7, 0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5]);
        // Sequence B: seq=0x20
        let b0 = frame(129029, 0, vec![0x20, 7, 0xb0, 0xb1, 0xb2, 0xb3, 0xb4, 0xb5]);
        assert_eq!(r.push(a0, FramePacketType::Fast), Reassembled::Partial);
        assert_eq!(r.push(b0, FramePacketType::Fast), Reassembled::Partial);
        let a1 = frame(
            129029,
            0,
            vec![0x01, 0xa6, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff],
        );
        let b1 = frame(
            129029,
            0,
            vec![0x21, 0xb6, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff],
        );
        let a = match r.push(a1, FramePacketType::Fast) {
            Reassembled::Complete(g) => g,
            other => panic!("a: expected complete, got {other:?}"),
        };
        let b = match r.push(b1, FramePacketType::Fast) {
            Reassembled::Complete(g) => g,
            other => panic!("b: expected complete, got {other:?}"),
        };
        assert_eq!(&a.data[..], &[0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6]);
        assert_eq!(&b.data[..], &[0xb0, 0xb1, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6]);
    }

    /// Build the CAN frames of one fast-packet burst: `seq` in the
    /// top three bits, declared payload size `size`, every payload
    /// byte set to `fill` so tests can tell bursts apart.
    fn burst(pgn: u32, src: u8, seq: u8, size: usize, fill: u8) -> Vec<RawFrame> {
        let n = 1 + size / BUCKET_N_SIZE;
        (0..n)
            .map(|i| {
                let mut d = vec![seq | i as u8];
                if i == 0 {
                    d.push(size as u8);
                    d.extend(std::iter::repeat_n(fill, 6));
                } else {
                    d.extend(std::iter::repeat_n(fill, 7));
                }
                frame(pgn, src, d)
            })
            .collect()
    }

    /// Push all frames, asserting none of them completes a message.
    fn push_partial(r: &mut Reassembler, frames: &[RawFrame]) {
        for f in frames {
            assert_eq!(
                r.push(f.clone(), FramePacketType::Fast),
                Reassembled::Partial,
                "unexpected result for frame {:02x}",
                f.data[0],
            );
        }
    }

    /// The SCX-20 wedge: a burst whose frame 0 was lost leaves stale
    /// index bits in the slot; when the wrapped sequence counter
    /// reuses the slot, the next message must still come out intact.
    /// (Previously the stale bits made `frames` a strict superset of
    /// `all_frames`, so nothing ever completed and every following
    /// frame logged an "Incomplete fast packet" warning.)
    #[test]
    fn recovers_when_previous_burst_lost_frame_zero() {
        let mut r = Reassembler::new();
        // Burst A: 115 bytes → 17 frames, but frame 0 never arrives.
        let a = burst(130845, 52, 0xe0, 115, 0xaa);
        push_partial(&mut r, &a[1..]);
        // Burst B: 103 bytes → 15 frames, same (pgn, src, seq), complete.
        let b = burst(130845, 52, 0xe0, 103, 0xbb);
        push_partial(&mut r, &b[..14]);
        match r.push(b[14].clone(), FramePacketType::Fast) {
            Reassembled::Complete(g) => {
                assert_eq!(g.data.len(), 103);
                assert!(g.data.iter().all(|&x| x == 0xbb), "payload mixes bursts");
            }
            other => panic!("expected complete, got {other:?}"),
        }
    }

    /// A lost tail frame must cost exactly one message: the next
    /// frame 0 on the same (pgn, src, seq) restarts the slot.
    #[test]
    fn recovers_when_previous_burst_lost_tail_frame() {
        let mut r = Reassembler::new();
        // Burst A: 17 frames, last one lost.
        let a = burst(130845, 52, 0xe0, 115, 0xaa);
        push_partial(&mut r, &a[..16]);
        // Burst B: complete 15-frame message.
        let b = burst(130845, 52, 0xe0, 103, 0xbb);
        push_partial(&mut r, &b[..14]);
        match r.push(b[14].clone(), FramePacketType::Fast) {
            Reassembled::Complete(g) => {
                assert_eq!(g.data.len(), 103);
                assert!(g.data.iter().all(|&x| x == 0xbb), "payload mixes bursts");
            }
            other => panic!("expected complete, got {other:?}"),
        }
    }

    /// Frame 0 always starts a fresh message — it must never combine
    /// with buckets left over from an earlier burst. (Previously,
    /// when burst B lost its frame 0, burst C's frame 0 completed
    /// immediately against B's buckets and emitted a payload mixing
    /// the two.)
    #[test]
    fn never_emits_payload_mixing_two_bursts() {
        let mut r = Reassembler::new();
        // Burst A: 15 frames, tail frame lost.
        let a = burst(130845, 52, 0xe0, 103, 0xaa);
        push_partial(&mut r, &a[..14]);
        // Burst B: same shape, frame 0 lost.
        let b = burst(130845, 52, 0xe0, 103, 0xbb);
        push_partial(&mut r, &b[1..]);
        // Burst C: complete. Its frame 0 lands on a slot holding B's
        // buckets 1..=14 — completing here would emit C's first six
        // bytes glued to B's ninety-seven.
        let c = burst(130845, 52, 0xe0, 103, 0xcc);
        push_partial(&mut r, &c[..14]);
        match r.push(c[14].clone(), FramePacketType::Fast) {
            Reassembled::Complete(g) => {
                assert_eq!(g.data.len(), 103);
                assert!(g.data.iter().all(|&x| x == 0xcc), "payload mixes bursts");
            }
            other => panic!("expected complete, got {other:?}"),
        }
    }

    /// A message that lost some frames, seven complete ones, then one
    /// that reuses the first one's counter. Returns what the last one
    /// gives, pushing only its frames from `skip` on.
    fn reuse_counter_after(kept: &[usize], skip: usize) -> Vec<RawFrame> {
        let mut r = Reassembler::new();
        let old = burst(129029, 45, 4 << 5, 43, 0x11);
        for &i in kept {
            push_partial(&mut r, &old[i..=i]);
        }
        for seq in [5u8, 6, 7, 0, 1, 2, 3] {
            let b = burst(129029, 45, seq << 5, 43, 0x33);
            push_partial(&mut r, &b[..6]);
            assert!(matches!(
                r.push(b[6].clone(), FramePacketType::Fast),
                Reassembled::Complete(_)
            ));
        }
        burst(129029, 45, 4 << 5, 43, 0x22)[skip..]
            .iter()
            .filter_map(|f| match r.push(f.clone(), FramePacketType::Fast) {
                Reassembled::Complete(g) => Some(g),
                _ => None,
            })
            .collect()
    }

    /// canboat#1278: the first two frames were lost, so the new frame 0
    /// is no duplicate and doesn't complete the old ones at once.
    #[test]
    fn frames_of_a_lost_message_do_not_survive_a_counter_wrap() {
        let done = reuse_counter_after(&[2, 3, 4, 5, 6], 0);
        assert_eq!(done.len(), 1);
        assert_eq!(done[0].data.as_slice(), [0x22; 43]);
    }

    /// The old message has its frame 0 and lacks frame 1; the new one lost
    /// its frame 0, so its frame 1 would complete the old one.
    #[test]
    fn a_later_message_does_not_fill_the_gap_of_an_earlier_one() {
        assert_eq!(reuse_counter_after(&[0, 2, 3, 4, 5, 6], 1), []);
    }

    /// Late frames of a message still count after the next one started,
    /// but not after the one after that.
    #[test]
    fn a_message_may_end_after_the_next_one_started() {
        let a = burst(129029, 45, 0, 43, 0xaa);
        let b = burst(129029, 45, 1 << 5, 43, 0xbb);
        let c = burst(129029, 45, 2 << 5, 43, 0xcc);

        let mut r = Reassembler::new();
        push_partial(&mut r, &a[..6]);
        push_partial(&mut r, &b[..3]);
        assert!(matches!(
            r.push(a[6].clone(), FramePacketType::Fast),
            Reassembled::Complete(g) if g.data.as_slice() == [0xaa; 43]
        ));

        let mut r = Reassembler::new();
        push_partial(&mut r, &a[..6]);
        push_partial(&mut r, &b[..3]);
        push_partial(&mut r, &c[..1]);
        push_partial(&mut r, &a[6..]);
        // Another source, or another PGN, doesn't count.
        let mut r = Reassembler::new();
        push_partial(&mut r, &a[..6]);
        push_partial(&mut r, &burst(129029, 46, 1 << 5, 43, 0xbb)[..3]);
        push_partial(&mut r, &burst(129540, 45, 2 << 5, 43, 0xcc)[..3]);
        assert!(matches!(
            r.push(a[6].clone(), FramePacketType::Fast),
            Reassembled::Complete(g) if g.data.as_slice() == [0xaa; 43]
        ));
    }

    #[test]
    fn a_dropped_message_is_counted_once() {
        let _clocked = lock(&CLOCKED);
        let mut r = Reassembler::new();
        r.tick(1_000);
        push_partial(&mut r, &burst(129029, 45, 0, 43, 0xaa)[..6]);
        for seq in 1..=4u8 {
            for f in burst(129029, 45, seq << 5, 43, 0xbb) {
                r.push(f, FramePacketType::Fast);
            }
        }
        assert_eq!(lock(&r.incomplete).counts.get(&(129029, 45)), Some(&1));
    }

    /// Mirror of canboat's `recombine-frames.in` fourth group: an
    /// out-of-order burst missing one frame, followed by a full
    /// out-of-order retransmission whose frame 0 arrives *after* one
    /// of its body frames. The held pre-frame-0 frame must survive
    /// the frame 0 restart logic so the retransmission completes.
    #[test]
    fn keeps_reordered_frames_that_precede_frame_zero() {
        let mut r = Reassembler::new();
        let b = burst(129029, 0, 0x00, 43, 0xbb); // 7 frames
        // First transmission, out of order, frame 1 never arrives.
        for i in [0usize, 2, 6, 3, 4, 5] {
            assert_eq!(
                r.push(b[i].clone(), FramePacketType::Fast),
                Reassembled::Partial
            );
        }
        // Retransmission, out of order: frame 2 lands before frame 0
        // (frame 2 is a duplicate → restart; frame 0 must then keep it).
        for i in [2usize, 0, 6, 3, 4, 5] {
            assert_eq!(
                r.push(b[i].clone(), FramePacketType::Fast),
                Reassembled::Partial,
                "frame {i} should not complete yet"
            );
        }
        match r.push(b[1].clone(), FramePacketType::Fast) {
            Reassembled::Complete(g) => {
                assert_eq!(g.data.len(), 43);
                assert!(g.data.iter().all(|&x| x == 0xbb));
            }
            other => panic!("expected complete, got {other:?}"),
        }
    }

    /// Parse one PLAIN-format line `<ts>,<prio>,<pgn>,<src>,<dst>,
    /// <len>,<hex>,...` into a `RawFrame`. Convenience for exercising
    /// the reassembler with real captures.
    fn parse_plain(line: &str) -> RawFrame {
        let parts: Vec<&str> = line.split(',').collect();
        let prio: u8 = parts[1].parse().unwrap();
        let pgn: u32 = parts[2].parse().unwrap();
        let src: u8 = parts[3].parse().unwrap();
        let dst: u8 = parts[4].parse().unwrap();
        let len: usize = parts[5].parse().unwrap();
        let data: smallvec::SmallVec<[u8; 8]> = parts[6..6 + len]
            .iter()
            .map(|b| u8::from_str_radix(b, 16).unwrap())
            .collect();
        RawFrame {
            timestamp: Some(parts[0].to_string()),
            prio,
            pgn,
            src,
            dst,
            data,
        }
    }

    /// A real 32-packet BAM sequence captured off a Navico NAC-3
    /// broadcasting PGN 129540 — `~/src/rev/navico/nac3_nav_mode.raw`
    /// (larger payload than fast-packet's 223-byte ceiling, so the
    /// device falls back to ISO Transport Protocol).
    const NAC3_TP_CM: &str = "2026-06-30T23:30:33.151Z,6,60416,23,255,8,20,db,00,20,ff,04,fa,01";
    const NAC3_TP_DT: &[&str] = &[
        "2026-06-30T23:30:33.216Z,6,60160,23,255,8,01,aa,ff,12,08,39,0a,7e",
        "2026-06-30T23:30:33.291Z,6,60160,23,255,8,02,61,1c,0c,00,00,00,00",
        "2026-06-30T23:30:33.369Z,6,60160,23,255,8,03,02,09,dc,17,5a,79,1c",
        "2026-06-30T23:30:33.450Z,6,60160,23,255,8,04,0c,00,00,00,00,02,0e",
        "2026-06-30T23:30:33.514Z,6,60160,23,255,8,05,22,15,08,a7,f0,0a,00",
        "2026-06-30T23:30:33.601Z,6,60160,23,255,8,06,00,00,00,00,42,73,23",
        "2026-06-30T23:30:33.667Z,6,60160,23,255,8,07,72,7d,fc,08,00,00,00",
        "2026-06-30T23:30:33.744Z,6,60160,23,255,8,08,00,10,01,e8,19,7f,25",
        "2026-06-30T23:30:33.815Z,6,60160,23,255,8,09,98,08,00,00,00,00,00",
        "2026-06-30T23:30:33.890Z,6,60160,23,255,8,0a,02,5c,10,e7,37,98,08",
        "2026-06-30T23:30:33.968Z,6,60160,23,255,8,0b,00,00,00,00,00,13,f4",
        "2026-06-30T23:30:34.044Z,6,60160,23,255,8,0c,0c,87,db,98,08,00,00",
        "2026-06-30T23:30:34.114Z,6,60160,23,255,8,0d,00,00,00,16,d1,15,65",
        "2026-06-30T23:30:34.198Z,6,60160,23,255,8,0e,b7,34,08,00,00,00,00",
        "2026-06-30T23:30:34.271Z,6,60160,23,255,8,0f,00,11,22,24,e4,dc,d0",
        "2026-06-30T23:30:34.344Z,6,60160,23,255,8,10,07,00,00,00,00,00,04",
        "2026-06-30T23:30:34.416Z,6,60160,23,255,8,11,73,23,ac,5a,d0,07,00",
        "2026-06-30T23:30:34.495Z,6,60160,23,255,8,12,00,00,00,02,4e,2e,08",
        "2026-06-30T23:30:34.569Z,6,60160,23,255,8,13,65,a8,d0,07,00,00,00",
        "2026-06-30T23:30:34.661Z,6,60160,23,255,8,14,00,10,03,16,22,45,0c",
        "2026-06-30T23:30:34.721Z,6,60160,23,255,8,15,6c,07,00,00,00,00,02",
        "2026-06-30T23:30:34.791Z,6,60160,23,255,8,16,06,7f,07,2a,cb,08,07",
        "2026-06-30T23:30:34.868Z,6,60160,23,255,8,17,00,00,00,00,00,41,ad",
        "2026-06-30T23:30:34.941Z,6,60160,23,255,8,18,2d,73,23,40,06,00,00",
        "2026-06-30T23:30:35.022Z,6,60160,23,255,8,19,00,00,10,58,5c,1f,dc",
        "2026-06-30T23:30:35.090Z,6,60160,23,255,8,1a,08,40,06,00,00,00,00",
        "2026-06-30T23:30:35.170Z,6,60160,23,255,8,1b,10,48,e8,0a,16,13,00",
        "2026-06-30T23:30:35.252Z,6,60160,23,255,8,1c,00,00,00,00,00,10,4f",
        "2026-06-30T23:30:35.316Z,6,60160,23,255,8,1d,74,05,1f,c9,00,00,00",
        "2026-06-30T23:30:35.391Z,6,60160,23,255,8,1e,00,00,00,10,51,dc,08",
        "2026-06-30T23:30:35.464Z,6,60160,23,255,8,1f,87,db,00,00,00,00,00",
        "2026-06-30T23:30:35.539Z,6,60160,23,255,8,20,00,10,ff,ff,ff,ff,ff",
    ];

    #[test]
    fn iso_tp_bam_reassembles_nac3_pgn_129540() {
        let mut r = Reassembler::new();
        // CM frame is single-frame PGN 60416; packet_type is
        // `Single` from the schema perspective, but the reassembler
        // intercepts it before the pass-through gate.
        let cm = parse_plain(NAC3_TP_CM);
        assert_eq!(
            r.push(cm, FramePacketType::Single),
            Reassembled::Partial,
            "CM frame must never emit pass-through — it's plumbing"
        );

        // 31 partial DTs, then Complete on the 32nd.
        for (i, line) in NAC3_TP_DT.iter().enumerate() {
            let dt = parse_plain(line);
            let got = r.push(dt, FramePacketType::Single);
            if i + 1 < NAC3_TP_DT.len() {
                assert_eq!(
                    got,
                    Reassembled::Partial,
                    "DT seq {} expected Partial",
                    i + 1
                );
            } else {
                match got {
                    Reassembled::Complete(frame) => {
                        assert_eq!(frame.pgn, 129540, "target PGN");
                        assert_eq!(frame.src, 23);
                        assert_eq!(frame.dst, 255);
                        assert_eq!(frame.data.len(), 0xdb, "declared 219 bytes");
                        // First byte of the assembled payload is
                        // seq-1's B1 (offset 0). Sanity check.
                        assert_eq!(frame.data[0], 0xaa);
                        // Last valid byte is at offset 218; frame's
                        // final chunk is `00,10,ff,ff,ff,ff,ff` so
                        // offset 217 = 0x00, 218 = 0x10.
                        assert_eq!(frame.data[218], 0x10);
                    }
                    other => panic!("last DT expected Complete, got {other:?}"),
                }
            }
        }
    }

    #[test]
    fn iso_tp_abort_cm_frees_slot() {
        let mut r = Reassembler::new();
        let cm = parse_plain(NAC3_TP_CM);
        assert_eq!(r.push(cm, FramePacketType::Single), Reassembled::Partial);
        // A subsequent CM with control=255 (Abort) drops the slot.
        // Force one by hand.
        let abort = RawFrame {
            timestamp: Some("2026-06-30T23:30:33.500Z".to_string()),
            prio: 6,
            pgn: 60416,
            src: 23,
            dst: 255,
            data: smallvec![255, 1, 0xff, 0xff, 0xff, 0x04, 0xfa, 0x01],
        };
        assert_eq!(r.push(abort, FramePacketType::Single), Reassembled::Partial);
        // A DT arriving after the abort must not resurrect the slot
        // (we no longer have an open session for src 23).
        for dt in NAC3_TP_DT {
            assert_eq!(
                r.push(parse_plain(dt), FramePacketType::Single),
                Reassembled::Partial
            );
        }
    }

    /// PGN 129540, 28 bytes in 4 packets, from source 5.
    const TP_PGN: [u8; 3] = [0x04, 0xfa, 0x01];

    fn tp_cm(src: u8, dst: u8, control: u8) -> RawFrame {
        let mut d = vec![control, 28, 0, 4, 0xff];
        d.extend(TP_PGN);
        RawFrame {
            dst,
            ..frame(PGN_ISO_TP_CM, src, d)
        }
    }

    fn tp_dt(dst: u8, sequence: u8, fill: u8) -> RawFrame {
        let mut d = vec![sequence];
        d.extend([fill; 7]);
        RawFrame {
            dst,
            ..frame(PGN_ISO_TP_DT, 5, d)
        }
    }

    /// Push the frames; the destination and payload of what completes.
    fn tp_run(r: &mut Reassembler, frames: &[RawFrame]) -> Vec<(u8, Vec<u8>)> {
        frames
            .iter()
            .filter_map(|f| match r.push(f.clone(), FramePacketType::Single) {
                Reassembled::Complete(g) => Some((g.dst, g.data.to_vec())),
                _ => None,
            })
            .collect()
    }

    #[test]
    fn iso_tp_broadcast_and_addressed_transfers_of_one_source_do_not_mix() {
        let mut frames = vec![tp_cm(5, 255, TP_CM_BAM), tp_cm(5, 16, TP_CM_RTS)];
        for n in 1..=4 {
            frames.extend([tp_dt(255, n, 0x11), tp_dt(16, n, 0x22)]);
        }
        assert_eq!(
            tp_run(&mut Reassembler::new(), &frames),
            [(255, vec![0x11; 28]), (16, vec![0x22; 28])]
        );
    }

    /// The next broadcast's announcement was lost: its packets must not
    /// fill the gap in this one, whichever packet is missing.
    #[test]
    fn iso_tp_broadcast_is_not_completed_by_the_next_one() {
        for missing in 1..=4u8 {
            let mut r = Reassembler::new();
            let mut frames = vec![tp_cm(5, 255, TP_CM_BAM)];
            frames.extend(
                (1..=4)
                    .filter(|n| *n != missing)
                    .map(|n| tp_dt(255, n, 0x11)),
            );
            frames.extend((1..=4).map(|n| tp_dt(255, n, 0x22)));
            assert_eq!(tp_run(&mut r, &frames), [], "packet {missing} missing");
            // The one after that is whole.
            let mut frames = vec![tp_cm(5, 255, TP_CM_BAM)];
            frames.extend((1..=4).map(|n| tp_dt(255, n, 0x33)));
            assert_eq!(tp_run(&mut r, &frames), [(255, vec![0x33; 28])]);
        }
    }

    /// The receiver of an addressed transfer can have packets sent again,
    /// and its end of message closes the transfer, complete here or not.
    #[test]
    fn iso_tp_addressed_transfer_can_repeat_packets_until_its_end_of_message() {
        let mut r = Reassembler::new();
        let frames = [
            tp_cm(5, 16, TP_CM_RTS),
            tp_dt(16, 1, 0x11),
            tp_dt(16, 3, 0x11),
            tp_dt(16, 2, 0x11),
            tp_dt(16, 3, 0x11),
            tp_dt(16, 4, 0x11),
        ];
        assert_eq!(tp_run(&mut r, &frames), [(16, vec![0x11; 28])]);
        let frames = [
            tp_cm(5, 16, TP_CM_RTS),
            tp_dt(16, 1, 0x11),
            tp_dt(16, 3, 0x11),
            tp_dt(16, 4, 0x11),
            tp_cm(16, 5, TP_CM_EOMA),
            tp_dt(16, 1, 0x22),
            tp_dt(16, 2, 0x22),
        ];
        assert_eq!(tp_run(&mut r, &frames), []);
    }

    /// An end of message with another size is not this transfer's.
    #[test]
    fn iso_tp_end_of_message_must_match_the_transfer() {
        for (byte, value) in [(1, 27), (3, 5), (5, 0x05)] {
            let mut eoma = tp_cm(16, 5, TP_CM_EOMA);
            eoma.data[byte] = value;
            let mut frames = vec![tp_cm(5, 16, TP_CM_RTS), tp_dt(16, 1, 0x11), eoma];
            frames.extend((2..=4).map(|n| tp_dt(16, n, 0x11)));
            assert_eq!(tp_run(&mut Reassembler::new(), &frames).len(), 1);
        }
    }

    /// Either side can abort, and only the transfer of the PGN it names:
    /// there can be one the other way between the same two devices.
    #[test]
    fn iso_tp_abort_closes_the_transfer_it_names() {
        for (src, dst) in [(5, 16), (16, 5)] {
            for (pgn, done) in [(TP_PGN[0], 0), (0x05, 1)] {
                let mut abort = tp_cm(src, dst, TP_CM_ABORT);
                abort.data[5] = pgn;
                let mut frames = vec![tp_cm(5, 16, TP_CM_RTS), tp_dt(16, 1, 0x11), abort];
                frames.extend((2..=4).map(|n| tp_dt(16, n, 0x11)));
                assert_eq!(tp_run(&mut Reassembler::new(), &frames).len(), done);
            }
        }
    }

    #[test]
    fn iso_tp_dt_without_open_session_is_swallowed() {
        let mut r = Reassembler::new();
        // No prior CM — DT with no matching session must not blow
        // up and must not surface as PassThrough.
        let dt = parse_plain(NAC3_TP_DT[0]);
        assert_eq!(r.push(dt, FramePacketType::Single), Reassembled::Partial);
    }

    #[test]
    fn duplicate_frame_resets_slot_and_keeps_processing() {
        // Canboat treats a duplicate frame index as "the previous
        // partial was lost"; it logs an incomplete-fast-packet warning,
        // zeroes the bitmask and treats the new frame as the start of
        // a fresh attempt within the same slot. Verify the new frame
        // ends up placed (i.e., the slot still says it's partial, not
        // an error variant).
        let mut r = Reassembler::new();
        let f0 = frame(
            129029,
            0,
            vec![0x00, 14, 0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5],
        );
        assert_eq!(
            r.push(f0.clone(), FramePacketType::Fast),
            Reassembled::Partial
        );
        // Duplicate frame index — must not return an Error variant.
        assert_eq!(r.push(f0, FramePacketType::Fast), Reassembled::Partial);
    }

    /// Push frame 0 of a 129029 from `src` twice: one incomplete fast-packet.
    fn lose_one(r: &mut Reassembler, src: u8) {
        let f0 = frame(
            129029,
            src,
            vec![0x00, 14, 0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5],
        );
        r.push(f0.clone(), FramePacketType::Fast);
        r.push(f0, FramePacketType::Fast);
    }

    #[test]
    fn without_a_clock_incomplete_fast_packets_are_not_counted() {
        // Each is a warning of its own then, as when converting a capture.
        let mut r = Reassembler::new();
        lose_one(&mut r, 3);
        assert!(lock(&r.incomplete).counts.is_empty());
    }

    /// [`summarize_incomplete`] flushes every reassembler with a clock, so
    /// the tests that give one a clock and count take turns.
    static CLOCKED: Mutex<()> = Mutex::new(());

    #[test]
    fn with_a_clock_incomplete_fast_packets_are_summed_up_each_minute() {
        let _clocked = lock(&CLOCKED);
        let mut r = Reassembler::new();
        r.tick(1_000);
        lose_one(&mut r, 3);
        lose_one(&mut r, 7);
        // Frame 0 again restarts the one left in the slot: two more.
        lose_one(&mut r, 3);
        assert_eq!(lock(&r.incomplete).counts.get(&(129029, 3)), Some(&3));
        assert_eq!(
            lock(&r.incomplete).summary("in the last 60 s"),
            "4 incomplete fast packets in the last 60 s \
             (pgn 129029 src 3: 3, pgn 129029 src 7: 1); \
             RUST_LOG=canboat::engine::reassembly=debug shows each"
        );
        // Not yet a minute: still counting.
        r.tick(60_999);
        assert_eq!(lock(&r.incomplete).counts.len(), 2);
        // A minute: summed up, and counting starts over.
        r.tick(61_000);
        assert!(lock(&r.incomplete).counts.is_empty());
        assert_eq!(lock(&r.incomplete).since_ms, Some(61_000));
    }

    #[test]
    fn a_stop_sums_up_what_was_counted_since_the_last_summary() {
        let _clocked = lock(&CLOCKED);
        // As on SIGTERM: summed up, though the reassembler is not dropped.
        let mut r = Reassembler::new();
        r.tick(1_000);
        lose_one(&mut r, 3);
        assert_eq!(lock(&r.incomplete).counts.len(), 1);
        summarize_incomplete();
        assert!(lock(&r.incomplete).counts.is_empty());
    }

    #[test]
    fn a_clock_set_back_starts_the_minute_over() {
        let _clocked = lock(&CLOCKED);
        const NOW: u64 = 1_780_082_164_826;
        const HOUR: u64 = 3_600_000;
        let mut r = Reassembler::new();
        r.tick(NOW);
        lose_one(&mut r, 3);
        // Set back an hour: the count stays, its minute starts now.
        r.tick(NOW - HOUR);
        assert_eq!(lock(&r.incomplete).since_ms, Some(NOW - HOUR));
        assert_eq!(lock(&r.incomplete).counts.len(), 1);
        r.tick(NOW - HOUR + 60_000);
        assert!(lock(&r.incomplete).counts.is_empty());
    }

    #[test]
    fn a_summary_names_the_most_frequent() {
        let mut inc = Incomplete::default();
        for src in 0..7u8 {
            inc.counts.insert((129029, src), u32::from(src) + 1);
        }
        let s = inc.summary("in the last 60 s");
        assert!(
            s.starts_with(
                "28 incomplete fast packets in the last 60 s (pgn 129029 src 6: 7, \
                 pgn 129029 src 5: 6, pgn 129029 src 4: 5, pgn 129029 src 3: 4, \
                 pgn 129029 src 2: 3, …)"
            ),
            "{s}"
        );
    }
}
