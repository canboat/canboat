// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! EByte ECAN-E01 / ECAN-W01 CAN-to-Ethernet gateways, raw CAN frames over TCP.
//!
//! The gateway speaks a line of fixed 13-byte records over TCP (port 8881 for
//! CAN1 on an E01/E01S, and the same on the W01/W01S):
//!
//!   88 1c ff 00 09 3f 9f dc ff ff ff ff ff
//!
//!   b0   frame info: bit 7 extended, bit 6 remote, bits 3-0 the data length;
//!        bits 5-4 are reserved and must be zero (they select the bit rate
//!        command on a W01, which this codec never sends)
//!   b1-4 identifier, big-endian
//!   b5-12 the eight data bytes, always eight: the length says how many count
//!
//! There is no sync word and no checksum, so a record can only be recognised by
//! its shape: the reserved bits must be zero, the length at most eight and the
//! identifier no wider than the kind allows. A record that fails those checks is
//! skipped one byte at a time until the next one lines up. Records may be split
//! across TCP segments and several may arrive together; until two records are
//! found in a row, a record only counts once the start of the next one is seen
//! to be plausible too (or the stream ends), so how the reads split the stream
//! never changes what comes out. Data bytes of zeros line up as empty standard
//! frames (an identifier of 0, or of the next record's first byte) as well as
//! the real records do, so while not in line a standard record gives way to an
//! extended one that starts inside it: NMEA 2000 and J1939 only use extended
//! frames, and a standard one still counts when nothing else lines up. On a
//! Quick bus, which only uses standard frames, and for raw frames, whatever
//! the protocol, it is not so.
//!
//! A live reader calls [`Records::flush`] when the gateway goes quiet, so a
//! record still waiting on what follows it comes out then rather than with the
//! next frame on the bus. Bytes that may be the start of the reply below still
//! wait at a pause, with the record they would end: a pause never decides
//! something the bytes after it could change.
//!
//! When the gateway has more TCP clients than it allows it drops the connection
//! and answers with the 13 ASCII bytes `Sorry,Limited`, which is reported as an
//! error rather than decoded as a frame.
//!
//! Protocol from the EByte manual (E01/E01S §4.1.3, W01/W01S §4.2.7),
//! cross-checked against pmarches/ecan-bridge and kolyag87/UDP_CAN.
//!
//! Every record is one CAN frame, so the codec joins fast-packets on the way in
//! and splits a message into frames on the way out, as [`super::usb_can_a`] does.
//! Frames are stamped with the time they are received.

use crate::engine::BusProtocol;
use smallvec::SmallVec;

use super::raw_can::CanFrame;

/// Bytes in a record.
pub const FRAME_LEN: usize = 13;

/// The gateway's answer when it has no free TCP client slot: 13 ASCII
/// bytes, sent instead of records.
pub const LIMITED: &[u8; 13] = b"Sorry,Limited";

/// What [`LIMITED`] means, for the user.
pub(crate) const SATURATED: &str = "the EByte gateway has no free TCP client slot (it answered \"Sorry,Limited\"): \
     disconnect another client, or raise its limit";

/// Append the record that carries `frame`.
pub(crate) fn encode_frame(frame: &CanFrame, out: &mut Vec<u8>) {
    debug_assert!(frame.data.len() <= 8);
    let start = out.len();
    out.resize(start + FRAME_LEN, 0);
    let rec = &mut out[start..];
    rec[0] = (u8::from(frame.extended) << 7) | (frame.data.len() as u8);
    rec[1..5].copy_from_slice(&frame.id.to_be_bytes());
    rec[5..5 + frame.data.len()].copy_from_slice(&frame.data);
}

/// What a record holds.
enum Record {
    Data(CanFrame),
    /// A remote frame: skipped.
    Other,
}

/// The record at the start of `r`, or `None` when that is no record.
fn record(r: &[u8; FRAME_LEN]) -> Option<Record> {
    let info = r[0];
    // Bits 5-4 select the bit rate command on a W01; a data record never sets
    // them. The length is the low nibble.
    if info & 0x30 != 0 {
        return None;
    }
    let extended = info & 0x80 != 0;
    let remote = info & 0x40 != 0;
    let len = usize::from(info & 0x0f);
    if len > 8 {
        return None;
    }
    let id = u32::from_be_bytes([r[1], r[2], r[3], r[4]]);
    let id_mask = if extended { 0x1fff_ffff } else { 0x7ff };
    // An identifier outside the kind's width means the bytes are not a record.
    if id & !id_mask != 0 {
        return None;
    }
    if remote {
        return Some(Record::Other);
    }
    Some(Record::Data(CanFrame {
        id,
        extended,
        data: SmallVec::from_slice(&r[5..5 + len]),
    }))
}

/// Whether `bytes`, the first of a connection, start with two records of
/// extended frames; `None` when they may, but are not both whole.
#[cfg(feature = "cli")]
pub(crate) fn is_stream(bytes: &[u8]) -> Option<bool> {
    let extended = |r: &[u8; FRAME_LEN]| !standard(r) && matches!(record(r), Some(Record::Data(_)));
    let mut start = [0x80; 2 * FRAME_LEN];
    let len = bytes.len().min(start.len());
    // Zeros are good for all of a record after its first byte.
    start[1..FRAME_LEN].fill(0);
    start[FRAME_LEN + 1..].fill(0);
    start[..len].copy_from_slice(&bytes[..len]);
    if !start.as_chunks().0.iter().all(extended) {
        return Some(false);
    }
    (len == start.len()).then_some(true)
}

/// Bytes of the next record that [`plausible`] looks at.
const LOOK_AHEAD: usize = 3;

/// Whether the record at the start of `r` is a standard frame's: one that
/// data bytes of zeros look like.
fn standard(r: &[u8]) -> bool {
    r[0] & 0x80 == 0
}

/// Bytes from the start of a [`standard`] record that decide whether an
/// extended one starts inside it: the last such start, its record and the
/// start of the one after that.
const INSIDE_WINDOW: usize = 2 * FRAME_LEN - 1 + LOOK_AHEAD;

/// Whether an extended record that another can [`follow`](follows) starts
/// inside the record at the start of `d`.
fn extended_inside(d: &[u8], last: bool) -> bool {
    (1..FRAME_LEN).any(|k| {
        let Some(r) = d.get(k..k + FRAME_LEN) else {
            return false;
        };
        !standard(r)
            && record(r.try_into().expect("13 bytes")).is_some()
            && follows(&d[k + FRAME_LEN..], last)
    })
}

/// Whether an extended record that `d` ends in the middle of may start
/// inside the record at the start of `d`.
fn cut_inside(d: &[u8]) -> bool {
    (1..FRAME_LEN).filter_map(|k| d.get(k..)).any(|r| {
        r.len() < FRAME_LEN
            && !r.is_empty()
            && !standard(r)
            && plausible(&r[..r.len().min(LOOK_AHEAD)])
    })
}

/// Whether `rest` can follow a record: the start of another, or, when
/// nothing more will come (`last`), of [`LIMITED`] cut short.
fn follows(rest: &[u8], last: bool) -> bool {
    plausible(&rest[..rest.len().min(LOOK_AHEAD)]) || last && LIMITED.starts_with(rest)
}

/// Whether `b`, however few bytes of it there are, can start a record.
fn plausible(b: &[u8]) -> bool {
    let Some((&info, id)) = b.split_first() else {
        return true;
    };
    // The largest identifier, byte by byte from the high end.
    let max: [u8; 2] = if info & 0x80 != 0 {
        [0x1f, 0xff]
    } else {
        [0, 0]
    };
    info & 0x30 == 0 && info & 0x0f <= 8 && id.iter().zip(max).all(|(&b, max)| b <= max)
}

/// How many bytes at the end of `b` are the start of [`LIMITED`], which
/// the next read may complete. Its first byte occurs nowhere else in it,
/// so only the last such byte can start it.
fn limited_start(b: &[u8]) -> usize {
    let tail = &b[b.len().saturating_sub(LIMITED.len() - 1)..];
    match tail.iter().rposition(|&c| c == LIMITED[0]) {
        Some(i) if LIMITED.starts_with(&tail[i..]) => tail.len() - i,
        _ => 0,
    }
}

/// The records in a byte stream that may split them, or lose a byte.
///
/// Whatever the reads, the same stream gives the same frames: a record is
/// only decided once the bytes that decide it are there, so bytes that may
/// still turn out to be the start of [`LIMITED`], or the start of the next
/// record that a record not yet in line needs, wait for the next read, or
/// for [`flush`](Self::flush) when no read comes.
#[derive(Debug, Default)]
pub struct Records {
    /// Bytes not decided yet.
    buf: Vec<u8>,
    /// Whether the last record was followed by another, so that the next one
    /// starts where that ended.
    aligned: bool,
    /// Whether the bus may carry standard frames, so that one does not give
    /// way to an extended one inside it.
    keep_standard: bool,
    /// Bytes skipped to find the next record.
    pub skipped: u64,
    /// Set when the gateway answered that it is out of TCP client slots.
    /// Nothing after that is read.
    pub saturated: bool,
}

impl Records {
    /// The records of a bus that carries `protocol`.
    pub fn with_protocol(protocol: BusProtocol) -> Self {
        Self {
            keep_standard: protocol.standard_frames(),
            ..Self::default()
        }
    }

    /// The records of a bus that may carry frames of both kinds. Data cut
    /// from a record at the start can then come out as a standard frame.
    pub fn of_both_kinds() -> Self {
        Self {
            keep_standard: true,
            ..Self::default()
        }
    }

    /// Call `each` for every data record `bytes` completes.
    pub fn push(&mut self, bytes: &[u8], each: impl FnMut(CanFrame)) {
        if self.saturated {
            return;
        }
        self.buf.extend_from_slice(bytes);
        self.decode(Until::More, each);
    }

    /// The gateway has gone quiet: call `each` for the whole records that
    /// wait on bytes that may follow, as if the stream ended here, but keep
    /// the start of a record cut short for the next read. A live reader
    /// calls this when a read times out, so the last frame before a pause
    /// is not held until the next one arrives.
    ///
    /// Unlike the reads, a pause decides a record not yet in line: the
    /// gateway sends whole records, so a pause falls between them. Except
    /// when the stream ends in what may be the start of [`LIMITED`]: the
    /// next read decides whether that is the reply, which ends the records
    /// where it starts, so those bytes and the records they may end wait
    /// for it as without the pause.
    pub fn flush(&mut self, each: impl FnMut(CanFrame)) {
        if self.saturated {
            return;
        }
        self.decode(Until::Pause, each);
    }

    /// The stream has ended: call `each` for the records still waiting on
    /// bytes that will not come. A capture of a single record is one.
    pub fn finish(&mut self, each: impl FnMut(CanFrame)) {
        if self.saturated {
            return;
        }
        self.decode(Until::End, each);
    }

    fn decode(&mut self, until: Until, mut each: impl FnMut(CanFrame)) {
        // The reply ends the records where it starts, even inside one cut
        // short; bytes that may be its start are no record's yet.
        let reply = self.buf.windows(LIMITED.len()).position(|w| w == LIMITED);
        let (end, last) = match reply {
            Some(at) => {
                self.saturated = true;
                (at, true)
            }
            None if until == Until::End => (self.buf.len(), true),
            // A pause decides only when nothing may be the start of the
            // reply; otherwise the bytes after it do, as for a read.
            None => {
                let held = limited_start(&self.buf);
                (self.buf.len() - held, until == Until::Pause && held == 0)
            }
        };
        let data = &self.buf[..end];
        let mut at = 0;
        while data.len() - at >= FRAME_LEN {
            let (r, rest) = data[at..].split_at(FRAME_LEN);
            let gives_way = !self.keep_standard && standard(r);
            let r: &[u8; FRAME_LEN] = r.try_into().expect("13 bytes");
            // With no sync word, data bytes can look like a record (eight
            // zeros do). Until two records are found in a row, one counts
            // only when the start of the next can be a record too, so it
            // waits for that unless nothing more will come.
            let found = match record(r) {
                Some(found) if self.aligned => Some(found),
                Some(_) if rest.len() < LOOK_AHEAD && !last => break,
                // Data zeros look like empty standard records. Not in line,
                // an extended record that starts inside one wins, which
                // needs the bytes that may hold it.
                Some(_) if gives_way && data.len() - at < INSIDE_WINDOW && !last => break,
                Some(_) if gives_way && extended_inside(&data[at..], last) => None,
                // A pause in the middle of an extended record.
                Some(_) if gives_way && until == Until::Pause && cut_inside(&data[at..]) => {
                    break;
                }
                Some(found) => follows(rest, last).then_some(found),
                None => None,
            };
            let Some(found) = found else {
                self.aligned = false;
                self.skipped += 1;
                at += 1;
                continue;
            };
            self.aligned = true;
            at += FRAME_LEN;
            if let Record::Data(frame) = found {
                each(frame);
            }
        }
        if self.saturated || until == Until::End {
            self.buf.clear();
        } else {
            self.buf.drain(..at);
        }
    }
}

/// How far [`Records::decode`] may decide.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Until {
    /// More bytes will come: wait for those that decide.
    More,
    /// The gateway paused: decide the whole records, keep a cut one, and
    /// what may be the start of the reply.
    Pause,
    /// The stream ended.
    End,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        s.split_whitespace()
            .map(|b| u8::from_str_radix(b, 16).unwrap())
            .collect()
    }

    fn frames(wire: &[u8]) -> Vec<CanFrame> {
        read(&[wire]).0
    }

    /// The frames and the saturation flag of `reads`, one after another,
    /// to the end of the stream.
    fn read(reads: &[&[u8]]) -> (Vec<CanFrame>, bool) {
        let mut records = Records::default();
        let mut out = Vec::new();
        for bytes in reads {
            records.push(bytes, |f| out.push(f));
        }
        records.finish(|f| out.push(f));
        (out, records.saturated)
    }

    /// `wire` gives the same frames and the same saturation however reads
    /// split it: at every offset, at every pair of offsets, and one byte at
    /// a time. Returns the one-read result.
    fn split_anywhere(wire: &[u8]) -> (Vec<CanFrame>, bool) {
        let whole = read(&[wire]);
        for a in 0..=wire.len() {
            let got = read(&[&wire[..a], &wire[a..]]);
            assert_eq!(got, whole, "split at {a}");
            for b in a..=wire.len() {
                let got = read(&[&wire[..a], &wire[a..b], &wire[b..]]);
                assert_eq!(got, whole, "split at {a} and {b}");
            }
        }
        let bytes: Vec<&[u8]> = wire.chunks(1).collect();
        assert_eq!(read(&bytes), whole, "one byte at a time");
        whole
    }

    /// The golden record from the issue's implementation prep: a Furuno
    /// Heave (PGN 65280) from source 0x09.
    #[test]
    fn the_golden_record() {
        let got = frames(&hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff"));
        assert_eq!(got.len(), 1);
        assert_eq!((got[0].id, got[0].extended), (0x1cff0009, true));
        assert_eq!(
            got[0].data.as_slice(),
            &[0x3f, 0x9f, 0xdc, 0xff, 0xff, 0xff, 0xff, 0xff]
        );
    }

    #[test]
    fn an_encoded_record_has_the_issue_layout() {
        let mut out = Vec::new();
        encode_frame(
            &CanFrame {
                id: 0x1cff0009,
                extended: true,
                data: SmallVec::from_slice(&[0x3f, 0x9f, 0xdc, 0xff, 0xff, 0xff, 0xff, 0xff]),
            },
            &mut out,
        );
        assert_eq!(out, hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff"));
    }

    /// A short frame is padded to the always-eight data bytes.
    #[test]
    fn a_short_frame_is_padded_to_thirteen() {
        let mut out = Vec::new();
        encode_frame(
            &CanFrame {
                id: 0x123,
                extended: false,
                data: SmallVec::from_slice(&[0x11, 0x22]),
            },
            &mut out,
        );
        assert_eq!(out.len(), FRAME_LEN);
        assert_eq!(out, hex("02 00 00 01 23 11 22 00 00 00 00 00 00"));
        let got = frames(&out);
        assert_eq!(got[0].data.as_slice(), &[0x11, 0x22]);
    }

    #[test]
    fn a_record_split_across_reads_is_joined() {
        let wire = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let mut records = Records::default();
        let mut got = Vec::new();
        records.push(&wire[..7], |f| got.push(f));
        assert!(got.is_empty());
        records.push(&wire[7..], |f| got.push(f));
        // Not in line yet: it waits to see the next record start, or the
        // end of the stream.
        assert!(got.is_empty());
        records.finish(|f| got.push(f));
        assert_eq!(got.len(), 1);
    }

    #[test]
    fn several_records_in_one_read_all_come_out() {
        let mut wire = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        wire.extend(hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff"));
        assert_eq!(frames(&wire).len(), 2);
    }

    /// The saturation reply is 13 bytes, which is exactly a record long: it
    /// must be recognised, whole or split across reads, and yield no frame.
    #[test]
    fn the_saturation_reply_is_recognised_however_it_is_split() {
        for split in 1..LIMITED.len() {
            let mut records = Records::default();
            let mut got = Vec::new();
            records.push(&LIMITED[..split], |f| got.push(f));
            records.push(&LIMITED[split..], |f| got.push(f));
            assert!(got.is_empty(), "split at {split}: {got:?}");
            assert!(records.saturated, "split at {split}");
        }
        // And whole, in one read.
        let mut records = Records::default();
        let mut got = Vec::new();
        records.push(LIMITED, |f| got.push(f));
        assert!(got.is_empty());
        assert!(records.saturated);
    }

    /// A record that arrives before the reply still comes out: the reply
    /// only ends the stream from the point it is seen.
    #[test]
    fn records_before_the_saturation_reply_still_come_out() {
        let mut wire = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        wire.extend_from_slice(LIMITED);
        let mut records = Records::default();
        let mut got = Vec::new();
        records.push(&wire, |f| got.push(f));
        assert_eq!(got.len(), 1);
        assert!(records.saturated);
    }

    /// A lost byte, the reserved bits set, a length above eight and noise
    /// before the first record: only whole, good records come out.
    #[test]
    fn a_reader_finds_the_records_again() {
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");

        let mut lost = good.clone();
        lost.remove(6);
        assert!(frames(&lost).is_empty());

        // Reserved bits 5-4 set: the W01 bit rate command, not a record.
        let mut reserved = good.clone();
        reserved[0] |= 0x30;
        assert!(frames(&reserved).is_empty());

        // Length above eight.
        let mut long = good.clone();
        long[0] = (long[0] & 0xf0) | 0x09;
        assert!(frames(&long).is_empty());

        // Noise before a good record: it is found.
        let mut wire = vec![0xaa, 0x55, 0x00];
        wire.extend(&good);
        assert_eq!(frames(&wire).len(), 1);
    }

    /// A stream cut inside a record leaves data bytes first. Eight zeros
    /// look like an empty standard frame, which must not swallow the start
    /// of the real record behind it.
    #[test]
    fn data_that_looks_like_a_record_does_not_hide_the_next_one() {
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let mut wire = vec![0; 8];
        wire.extend(good.repeat(2));
        let got = frames(&wire);
        assert_eq!(got.len(), 2, "{got:?}");
        assert!(got.iter().all(|f| f.id == 0x1cff0009));
    }

    /// The reply behind a record that was cut short: found wherever the
    /// reads split it, also when its first bytes would complete that
    /// record, and no frame is made of them.
    #[test]
    fn the_reply_is_found_behind_a_cut_record() {
        let mut wire = hex("88 1c ff 00 09");
        wire.extend_from_slice(LIMITED);
        assert_eq!(split_anywhere(&wire), (vec![], true));

        // Aligned by the records before it, the start of the reply must
        // still not be read as the cut record's data.
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let mut wire = good.repeat(2);
        wire.extend(hex("88 1c ff 00 09"));
        wire.extend_from_slice(LIMITED);
        let (got, saturated) = split_anywhere(&wire);
        assert_eq!(got.len(), 2, "{got:?}");
        assert!(saturated);
    }

    /// A record right before the reply comes out however the reads split
    /// the two, even when only the reply's first byte follows the record.
    #[test]
    fn a_record_before_a_split_reply_is_kept() {
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let mut wire = good.clone();
        wire.extend_from_slice(LIMITED);
        let (got, saturated) = read(&[&wire[..FRAME_LEN + 1], &wire[FRAME_LEN + 1..]]);
        assert_eq!(got, frames(&good));
        assert!(saturated);
        assert_eq!(split_anywhere(&wire), (frames(&good), true));
    }

    /// The eight zeros of a cut record, then the start of the real one, in
    /// one read: they wait for the rest instead of becoming an empty frame
    /// that eats the real record's header.
    #[test]
    fn a_record_is_not_confirmed_by_nothing_after_it() {
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let mut wire = vec![0; 8];
        wire.extend(good.repeat(2));
        let (got, _) = read(&[&wire[..13], &wire[13..]]);
        assert_eq!(got.len(), 2, "{got:?}");
        assert!(got.iter().all(|f| f.id == 0x1cff0009));
        assert_eq!(split_anywhere(&wire).0, got);
    }

    /// On a Quick bus, and for raw frames, data that looks like an extended
    /// record is data.
    #[test]
    fn standard_frames_keep_their_data_on_a_quick_bus() {
        let wire = hex("08 00 00 01 23 88 01 00 00 01 00 00 00 \
                        08 00 00 00 02 00 00 00 00 00 00 00 00");
        for (pause, raw) in [(false, false), (true, false), (false, true), (true, true)] {
            let mut records = if raw {
                Records::of_both_kinds()
            } else {
                Records::with_protocol(BusProtocol::Quick)
            };
            let mut got = Vec::new();
            records.push(&wire, |f| got.push(f));
            if pause {
                records.flush(|f| got.push(f));
            }
            records.finish(|f| got.push(f));
            let ids: Vec<_> = got.iter().map(|f| (f.id, f.extended)).collect();
            assert_eq!(ids, [(0x123, false), (2, false)]);
            assert_eq!(got[0].data.as_slice(), &wire[5..13]);
        }
    }

    /// A pause in the middle of the first record in line does not make a
    /// standard frame of the zeros before it.
    #[test]
    fn a_pause_inside_a_record_after_zeros_loses_nothing() {
        let g = hex("88 1C FF 00 09 3F 9F DC FF FF FF FF FF");
        let wire = [&[0; 8][..], &g, &g].concat();
        let whole = frames(&wire);
        assert_eq!(whole.len(), 2);
        for at in 9..8 + FRAME_LEN {
            let mut records = Records::default();
            let mut out = Vec::new();
            records.push(&wire[..at], |f| out.push(f));
            records.flush(|f| out.push(f));
            records.push(&wire[at..], |f| out.push(f));
            records.finish(|f| out.push(f));
            assert_eq!(out, whole, "a pause at {at}");
        }
    }

    /// The reply cut short by the end of a capture does not cost the record
    /// before it, in line or not.
    #[test]
    fn a_reply_cut_short_at_the_end_keeps_the_record_before_it() {
        let g = hex("88 09 F1 12 21 01 02 03 04 05 06 07 08");
        let want = frames(&g);
        assert_eq!(want.len(), 1);
        for n in 0..LIMITED.len() {
            let wire = [&g[..], &LIMITED[..n]].concat();
            assert_eq!(split_anywhere(&wire), (want.clone(), false), "{n} bytes");
        }
    }

    /// A lone record waits for what follows it, but the end of the stream
    /// decides it: a capture of one record has that record.
    #[test]
    fn a_single_record_capture_comes_out_at_the_end() {
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let mut records = Records::default();
        let mut got = Vec::new();
        records.push(&good, |f| got.push(f));
        assert!(got.is_empty());
        records.finish(|f| got.push(f));
        assert_eq!(got.len(), 1);
        assert_eq!(split_anywhere(&good).0, got);
    }

    /// Data bytes that start like the reply but are not it are released
    /// as data once they stop matching, and the records stay in line.
    #[test]
    fn data_that_starts_like_the_reply_is_still_data() {
        let mut wire = Vec::new();
        for data in [
            b"Sorry,Li".as_slice(),
            b"xxxxxSor",
            b"ry,Limit",
            b"S\0\0\0\0\0\0S",
        ] {
            wire.extend(hex("88 1c ff 00 09"));
            wire.extend_from_slice(data);
        }
        let (got, saturated) = split_anywhere(&wire);
        assert!(!saturated);
        assert_eq!(got.len(), 4, "{got:?}");
        assert_eq!(got[0].data.as_slice(), b"Sorry,Li");
        assert_eq!(got[3].data.as_slice(), b"S\0\0\0\0\0\0S");
    }

    /// Every stream the other tests use, split every way: the reads never
    /// change what comes out.
    #[test]
    fn the_reads_never_change_the_frames() {
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let short = hex("02 00 00 01 23 11 22 00 00 00 00 00 00");
        let remote = hex("c0 00 00 01 23 00 00 00 00 00 00 00 00");
        let mut lost = good.clone();
        lost.remove(6);
        let streams: Vec<Vec<u8>> = vec![
            good.clone(),
            good.repeat(3),
            [good.clone(), short.clone(), remote, good.clone()].concat(),
            [vec![0xaa, 0x55, 0x00], good.clone(), short].concat(),
            [lost, good.clone(), good.clone()].concat(),
            [vec![0; 8], good.repeat(2)].concat(),
            [
                vec![0; 8],
                hex("88 1c ff 00 09 00 00 00 00 00 00 00 00").repeat(2),
            ]
            .concat(),
            [vec![0; FRAME_LEN], good.clone()].concat(),
            [good.clone(), LIMITED.to_vec(), good.clone()].concat(),
            [hex("88 1c ff"), LIMITED.to_vec()].concat(),
            LIMITED.to_vec(),
        ];
        for wire in streams {
            split_anywhere(&wire);
        }
    }

    /// Eight zeros, then two records whose data is zero too: the records
    /// at 8 and 21, not two empty id-0 frames at 0 and 13, though both
    /// line up. However the reads split it.
    #[test]
    fn zeros_before_records_of_zeros_do_not_take_their_place() {
        let zero = hex("88 1c ff 00 09 00 00 00 00 00 00 00 00");
        let wire = [vec![0; 8], zero.repeat(2)].concat();
        assert_eq!(wire.len(), 34);
        let (got, _) = split_anywhere(&wire);
        assert_eq!(got.len(), 2, "{got:?}");
        assert!(got.iter().all(|f| f.id == 0x1cff0009 && f.extended));
    }

    /// Standard frames are still frames when nothing extended lines up
    /// inside them: empty id-0 ones on their own, and standard ones in front
    /// of an extended record.
    #[test]
    fn empty_id_zero_frames_still_come_out() {
        let empty = vec![0; FRAME_LEN];
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let (got, _) = split_anywhere(&empty.repeat(2));
        assert_eq!(got.len(), 2, "{got:?}");
        assert!(
            got.iter()
                .all(|f| f.id == 0 && !f.extended && f.data.is_empty())
        );

        let (got, _) = split_anywhere(&[empty, good.clone()].concat());
        assert_eq!(got.len(), 2, "{got:?}");
        assert_eq!((got[0].id, got[1].id), (0, 0x1cff0009));

        let short = hex("02 00 00 01 23 11 22 00 00 00 00 00 00");
        let (got, _) = split_anywhere(&[short, good].concat());
        assert_eq!(got.len(), 2, "{got:?}");
        assert_eq!((got[0].id, got[1].id), (0x123, 0x1cff0009));
    }

    /// The reads, then a pause, then the end: what [`Records::flush`] gives
    /// at the pause, and what comes after.
    fn paused(before: &[u8], after: &[u8]) -> (Vec<CanFrame>, Vec<CanFrame>) {
        let mut records = Records::default();
        let mut at_pause = Vec::new();
        records.push(before, |f| at_pause.push(f));
        records.flush(|f| at_pause.push(f));
        let mut rest = Vec::new();
        records.push(after, |f| rest.push(f));
        records.finish(|f| rest.push(f));
        (at_pause, rest)
    }

    /// `wire` gives the same frames and the same saturation whatever
    /// pauses fall in it: one at every offset, and two at every pair of
    /// offsets. Returns the result without a pause.
    fn pause_anywhere(wire: &[u8]) -> (Vec<CanFrame>, bool) {
        let whole = read(&[wire]);
        for a in 0..=wire.len() {
            for b in a..=wire.len() {
                let mut records = Records::default();
                let mut got = Vec::new();
                for part in [&wire[..a], &wire[a..b]] {
                    records.push(part, |f| got.push(f));
                    records.flush(|f| got.push(f));
                }
                records.push(&wire[b..], |f| got.push(f));
                records.finish(|f| got.push(f));
                assert_eq!((got, records.saturated), whole, "pauses at {a} and {b}");
            }
        }
        whole
    }

    /// On a quiet bus the frame before the pause comes out at the pause,
    /// not with the next frame: the first one of a connection, and the
    /// last of several.
    #[test]
    fn a_pause_lets_the_last_frame_out() {
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let (now, later) = paused(&good, &[]);
        assert_eq!((now.len(), later.len()), (1, 0));
        let (now, later) = paused(&good.repeat(3), &[]);
        assert_eq!((now.len(), later.len()), (3, 0));
    }

    /// A frame that ends in an `S`, which may start the reply, waits at a
    /// pause for the next read: the reply there would end the records at
    /// its `S`, and the frame with them. The next frame, or the end of the
    /// stream, lets it out.
    #[test]
    fn a_pause_keeps_a_frame_that_may_end_in_the_reply() {
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let mut s = good.clone();
        s[12] = b'S';
        let wire = [good.clone(), s.clone()].concat();
        let (now, later) = paused(&wire, &good);
        assert_eq!((now.len(), later.len()), (1, 2));
        assert_eq!(later[0].data[7], b'S');
        // Its `S` was the start of the reply.
        let (now, later) = paused(&wire, &LIMITED[1..]);
        assert_eq!((now.len(), later.len()), (1, 0));
        let (now, later) = paused(&wire, &[]);
        assert_eq!((now.len(), later.len()), (1, 1));
    }

    /// The two streams of the review: the first byte of the reply right
    /// after a record, and the start of the reply where a cut record's data
    /// would be. A pause inside the reply changes neither: the record before
    /// it comes out, and no frame is made of the reply.
    #[test]
    fn a_pause_inside_the_reply_changes_nothing() {
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let wire = [good.clone(), LIMITED.to_vec()].concat();
        let (now, later) = paused(&wire[..FRAME_LEN + 1], &wire[FRAME_LEN + 1..]);
        assert_eq!([now, later].concat(), frames(&good));
        assert_eq!(pause_anywhere(&wire), (frames(&good), true));

        let wire = [hex("88 1c ff 00 09"), LIMITED.to_vec()].concat();
        let (now, later) = paused(&wire[..13], &wire[13..]);
        assert!(now.is_empty() && later.is_empty(), "{now:?} {later:?}");
        assert_eq!(pause_anywhere(&wire), (vec![], true));
    }

    /// A pause inside a record keeps the part that came, and the rest of
    /// the stream comes out as without the pause: for every pause in a
    /// stream of records.
    #[test]
    fn a_pause_anywhere_in_records_changes_nothing() {
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let short = hex("02 00 00 01 23 11 22 00 00 00 00 00 00");
        let mut s = good.clone();
        s[12] = b'S';
        for wire in [
            good.repeat(3),
            [good.clone(), short.clone(), s.clone(), good.clone()].concat(),
            [short, s].concat(),
        ] {
            let whole = frames(&wire);
            for a in 0..=wire.len() {
                let (now, later) = paused(&wire[..a], &wire[a..]);
                // Out at the pause: every whole record, unless the bytes
                // there may start the reply. Then the next read decides the
                // records it may end, as without the pause.
                if limited_start(&wire[..a]) == 0 {
                    assert_eq!(now.len(), a / FRAME_LEN, "pause at {a}");
                } else {
                    assert!(now.len() < a / FRAME_LEN, "pause at {a}");
                }
                assert_eq!([now, later].concat(), whole, "pause at {a}");
            }
            pause_anywhere(&wire);
        }
    }

    /// Every stream with the reply in it that the other tests use, paused
    /// every way: the pauses never change what comes out.
    #[test]
    fn pauses_never_change_the_frames() {
        let good = hex("88 1c ff 00 09 3f 9f dc ff ff ff ff ff");
        let mut s = good.clone();
        s[12] = b'S';
        let mut like_reply = Vec::new();
        for data in [b"Sorry,Li".as_slice(), b"xxxxxSor", b"ry,Limit"] {
            like_reply.extend(hex("88 1c ff 00 09"));
            like_reply.extend_from_slice(data);
        }
        for wire in [
            LIMITED.to_vec(),
            [good.clone(), LIMITED.to_vec()].concat(),
            [good.clone(), s.clone(), LIMITED.to_vec()].concat(),
            [good.clone(), s.clone(), good.clone()].concat(),
            [good.repeat(2), hex("88 1c ff 00 09"), LIMITED.to_vec()].concat(),
            [hex("88 1c ff"), LIMITED.to_vec()].concat(),
            like_reply.clone(),
            [like_reply, LIMITED.to_vec()].concat(),
        ] {
            pause_anywhere(&wire);
        }
    }

    /// The reply split by a pause is still the reply.
    #[test]
    fn the_reply_split_by_a_pause_is_still_found() {
        for split in 0..=LIMITED.len() {
            let (now, later) = paused(&LIMITED[..split], &LIMITED[split..]);
            assert!(now.is_empty() && later.is_empty());
        }
        let mut records = Records::default();
        records.push(&LIMITED[..5], |_| panic!());
        records.flush(|_| panic!());
        records.push(&LIMITED[5..], |_| panic!());
        assert!(records.saturated);
    }

    #[test]
    fn the_reply_starts_with_a_byte_it_has_nowhere_else() {
        assert!(!LIMITED[1..].contains(&LIMITED[0]));
        assert_eq!(limited_start(b"xxSorry"), 5);
        assert_eq!(limited_start(b"Sorry,Limite"), 12);
        assert_eq!(limited_start(b"Sorry,x"), 0);
        assert_eq!(limited_start(b""), 0);
    }
}
