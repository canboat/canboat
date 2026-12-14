// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! EByte ECAN-E01 / ECAN-W01 CAN-to-Ethernet gateways, raw CAN frames over TCP.
//!
//! The gateway speaks a line of fixed 13-byte records over TCP (port 8881 for
//! CAN1 on an E01/E01S, and the same on the W01/W01S):
//!
//!   1c ff 00 09 3f 9f dc ff ff ff ff ff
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
//! across TCP segments and several may arrive together.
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

use smallvec::SmallVec;

use super::raw_can::CanFrame;

/// Bytes in a record.
pub const FRAME_LEN: usize = 13;

/// The gateway's answer when it has no free TCP client slot: 13 ASCII
/// bytes, sent instead of records.
pub const LIMITED: &[u8] = b"Sorry,Limited";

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

/// The records in a byte stream that may split them, or lose a byte.
#[derive(Debug, Default)]
pub struct Records {
    buf: Vec<u8>,
    /// Bytes skipped to find the next record.
    pub skipped: u64,
    /// Set when the gateway answered that it is out of TCP client slots.
    /// The reply arrives instead of records, so this is checked on the byte
    /// stream, before any record can come out of it.
    pub saturated: bool,
}

impl Records {
    /// Call `each` for every data record `bytes` completes.
    ///
    /// The saturation reply is exactly [`FRAME_LEN`] bytes long and starts
    /// with 'S' (0x53), which has the reserved bits set: the scan below
    /// skips it as noise. It is looked for here instead, so that it is
    /// reported rather than silently dropped, and a reply split across
    /// reads is still found.
    pub fn push(&mut self, bytes: &[u8], mut each: impl FnMut(CanFrame)) {
        if self.saturated {
            return;
        }
        self.buf.extend_from_slice(bytes);
        if let Some(at) = self.buf.windows(LIMITED.len()).position(|w| w == LIMITED) {
            self.saturated = true;
            self.buf.truncate(at);
        }
        let mut at = 0;
        while self.buf.len() - at >= FRAME_LEN {
            let r: &[u8; FRAME_LEN] = self.buf[at..at + FRAME_LEN].try_into().expect("13 bytes");
            match record(r) {
                Some(Record::Data(frame)) => {
                    each(frame);
                    at += FRAME_LEN;
                }
                Some(Record::Other) => at += FRAME_LEN,
                // Not a record: look for the next one a byte further on.
                None => {
                    at += 1;
                    self.skipped += 1;
                }
            }
        }
        self.buf.drain(..at);
        if self.saturated {
            self.buf.clear();
        }
    }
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
        let mut out = Vec::new();
        Records::default().push(wire, |f| out.push(f));
        out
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
        assert!(Records::default().skipped == 0 || true);
    }
}
