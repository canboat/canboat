// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! `gs_usb` adapters: raw CAN frames in the USB protocol of the candleLight
//! firmware, which most CANable, CANtact and similar adapters run, and of
//! the Geschwister Schneider adapters it comes from. Linux's `gs_usb` driver
//! speaks it too.
//!
//! Each USB transfer carries one frame, little-endian:
//!
//! | Bytes | |
//! |---|---|
//! | 0-3 | `FFFFFFFF`: received; else the number a sent frame was given |
//! | 4-7 | the identifier; bit 31 extended, bit 30 remote, bit 29 an error |
//! | 8 | data length |
//! | 9 | CAN channel |
//! | 10 | flags: bit 0 frames were lost before this one, bit 1 CAN FD |
//! | 11 | reserved |
//! | 12-19 | the data, zero-filled |
//!
//! The adapter returns each frame it was given once it is on the bus, with
//! its number, which is how the sender knows there is room for more.

use smallvec::SmallVec;

use super::raw_can::CanFrame;

/// Bytes in the record of one frame.
pub const FRAME_LEN: usize = 20;

/// The number of a received frame.
pub(crate) const RECEIVED: u32 = 0xFFFF_FFFF;

const EXTENDED: u32 = 1 << 31;
const REMOTE: u32 = 1 << 30;
const ERROR: u32 = 1 << 29;
const BUS_OFF: u32 = 0x40;
/// In an error record: a frame did not get out in time.
const TX_TIMEOUT: u32 = 1;
/// In an error record: data bytes 6 and 7 are the transmit and receive error
/// counters.
const COUNTERS: u32 = 0x200;
/// The transmit error counter from which the controller is error passive. It
/// gets there when nobody acknowledges, and no higher.
const PASSIVE: u8 = 128;
const OVERFLOW: u8 = 1;
const FD: u8 = 1 << 1;

/// What one record says.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Record {
    Frame(CanFrame),
    /// The adapter has given the frame sent with this number to its CAN
    /// controller; it may still have to go out.
    Sent(u32),
    /// The adapter went off the bus because of errors.
    BusOff,
    /// The adapter dropped the frames it held, as none got out in time. Some
    /// firmware does so (ElmueSoft's Candlelight after half a second), after
    /// it reported them as [`Record::Sent`].
    NotSent,
    /// The adapter counts few errors when it sends.
    SendsWell,
    /// A remote, CAN FD or other error frame.
    Other,
}

fn word(record: &[u8; FRAME_LEN], at: usize) -> u32 {
    u32::from_le_bytes([record[at], record[at + 1], record[at + 2], record[at + 3]])
}

/// The CAN channel of `record`.
pub(crate) fn channel(record: &[u8; FRAME_LEN]) -> u8 {
    record[9]
}

/// Whether the adapter lost frames before `record`.
pub(crate) fn overflowed(record: &[u8; FRAME_LEN]) -> bool {
    record[10] & OVERFLOW != 0
}

pub(crate) fn parse(record: &[u8; FRAME_LEN]) -> Record {
    let number = word(record, 0);
    if number != RECEIVED {
        return Record::Sent(number);
    }
    let id = word(record, 4);
    if id & ERROR != 0 {
        return if id & BUS_OFF != 0 {
            Record::BusOff
        } else if id & TX_TIMEOUT != 0 {
            Record::NotSent
        } else if id & COUNTERS != 0 && record[18] < PASSIVE {
            Record::SendsWell
        } else {
            Record::Other
        };
    }
    if id & REMOTE != 0 || record[10] & FD != 0 {
        return Record::Other;
    }
    let extended = id & EXTENDED != 0;
    // A length above 8 is allowed on the wire, and means 8.
    let len = usize::from(record[8]).min(8);
    let frame = CanFrame {
        id: id & !EXTENDED,
        extended,
        data: SmallVec::from_slice(&record[12..12 + len]),
    };
    if frame.is_valid() {
        Record::Frame(frame)
    } else {
        Record::Other
    }
}

/// The record that sends `frame`, as number 0 on channel 0
/// ([`address`] changes both).
pub(crate) fn encode_frame(frame: &CanFrame) -> [u8; FRAME_LEN] {
    debug_assert!(frame.data.len() <= 8);
    let mut out = [0; FRAME_LEN];
    let id = frame.id | if frame.extended { EXTENDED } else { 0 };
    out[4..8].copy_from_slice(&id.to_le_bytes());
    out[8] = frame.data.len() as u8;
    out[12..12 + frame.data.len()].copy_from_slice(&frame.data);
    out
}

/// The record that closes the channel when written to the writer
/// `io::gs_usb::open_rw` returns: that waits for the adapter to report the
/// frames it holds as sent, then stops the channel, and fails if either did
/// not happen. An adapter is never given a record numbered [`RECEIVED`].
#[cfg_attr(not(feature = "io"), allow(dead_code))]
pub(crate) fn close_record() -> [u8; FRAME_LEN] {
    let mut record = [0; FRAME_LEN];
    record[..4].copy_from_slice(&RECEIVED.to_le_bytes());
    record
}

/// Number `record`, and direct it to `channel`.
#[cfg_attr(not(feature = "raw-usb"), allow(dead_code))]
pub(crate) fn address(record: &mut [u8; FRAME_LEN], number: u32, channel: u8) {
    record[..4].copy_from_slice(&number.to_le_bytes());
    record[9] = channel;
}

/// The records in a byte stream that may split them.
#[derive(Debug, Default)]
pub(crate) struct Records {
    buf: Vec<u8>,
}

impl Records {
    pub fn push(&mut self, bytes: &[u8], mut each: impl FnMut(&[u8; FRAME_LEN])) {
        self.buf.extend_from_slice(bytes);
        let (records, rest) = self.buf.as_chunks::<FRAME_LEN>();
        records.iter().for_each(&mut each);
        let done = self.buf.len() - rest.len();
        self.buf.drain(..done);
    }
}

/// What an adapter's CAN controller can be set to: the answer to `BT_CONST`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(not(feature = "raw-usb"), allow(dead_code))]
pub(crate) struct Limits {
    pub features: u32,
    clock: u32,
    tseg1: (u32, u32),
    tseg2: (u32, u32),
    sjw_max: u32,
    brp: (u32, u32),
    brp_step: u32,
}

/// Bytes in the answer to `BT_CONST`.
#[cfg_attr(not(feature = "raw-usb"), allow(dead_code))]
pub(crate) const LIMITS_LEN: usize = 40;

#[cfg_attr(not(feature = "raw-usb"), allow(dead_code))]
impl Limits {
    pub fn parse(answer: &[u8]) -> Option<Self> {
        let words = answer.get(..LIMITS_LEN)?.as_chunks::<4>().0;
        let w = |i: usize| u32::from_le_bytes(words[i]);
        Some(Self {
            features: w(0),
            clock: w(1),
            tseg1: (w(2), w(3)),
            tseg2: (w(4), w(5)),
            sjw_max: w(6),
            brp: (w(7), w(8)),
            brp_step: w(9),
        })
    }

    /// The bit timing for exactly `bitrate`, sampled as near 87.5% of the
    /// bit as it can be (80% above 500 kbit/s, 75% above 800), as Linux
    /// does: the five words of `BITTIMING`. `None` if the clock does not
    /// divide into it.
    pub fn timing(&self, bitrate: u32) -> Option<[u32; 5]> {
        let sample = match bitrate {
            0 => return None,
            800_001.. => 750,
            500_001.. => 800,
            _ => 875,
        };
        // How far the sample point is off, in thousandths; then the
        // prescaler, the smallest being the finest.
        let mut best: Option<(u32, u32, u32, u32)> = None;
        let (low, high) = (self.brp.0.max(1), self.brp.1.min(4096));
        for brp in (low..=high).step_by(self.brp_step.max(1) as usize) {
            let Some(divisor) = brp.checked_mul(bitrate) else {
                break;
            };
            if !self.clock.is_multiple_of(divisor) {
                continue;
            }
            let quanta = self.clock / divisor;
            for tseg2 in self.tseg2.0.max(1)..=self.tseg2.1.min(quanta) {
                let Some(tseg1) = quanta.checked_sub(1 + tseg2) else {
                    break;
                };
                if tseg1 < self.tseg1.0.max(1) || tseg1 > self.tseg1.1 {
                    continue;
                }
                let at = u64::from(1 + tseg1) * 1000 / u64::from(quanta);
                let off = (at as u32).abs_diff(sample);
                if best.is_none_or(|b| (off, brp) < (b.0, b.1)) {
                    best = Some((off, brp, tseg1, tseg2));
                }
            }
        }
        let (_, brp, tseg1, tseg2) = best?;
        let prop = tseg1 / 2;
        let phase1 = tseg1 - prop;
        let sjw = phase1.min(tseg2 / 2).clamp(1, self.sjw_max.max(1));
        Some([prop, phase1, tseg2, sjw, brp])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_frame_has_the_documented_layout() {
        let f = CanFrame::extended(0x09F5_0374, &[1, 2, 3]).unwrap();
        let mut r = encode_frame(&f);
        address(&mut r, 7, 1);
        assert_eq!(
            r,
            [
                7, 0, 0, 0, 0x74, 0x03, 0xF5, 0x89, 3, 1, 0, 0, 1, 2, 3, 0, 0, 0, 0, 0
            ]
        );
        // The same record is what comes back once it is sent.
        assert_eq!(parse(&r), Record::Sent(7));
        address(&mut r, RECEIVED, 0);
        assert_eq!(parse(&r), Record::Frame(f));
        let f = CanFrame::standard(0x123, &[]).unwrap();
        let mut r = encode_frame(&f);
        address(&mut r, RECEIVED, 0);
        assert_eq!(parse(&r), Record::Frame(f));
    }

    #[test]
    fn what_is_no_data_frame_is_told_apart() {
        let received = |id: u32, flags: u8| {
            let mut r = [0; FRAME_LEN];
            address(&mut r, RECEIVED, 0);
            r[4..8].copy_from_slice(&id.to_le_bytes());
            r[10] = flags;
            r
        };
        assert_eq!(parse(&received(ERROR | BUS_OFF, 0)), Record::BusOff);
        for (id, flags) in [(ERROR | 4, 0), (REMOTE | 1, 0), (1, FD), (0x800, 0)] {
            assert_eq!(parse(&received(id, flags)), Record::Other, "{id:x}");
        }
        assert!(overflowed(&received(1, OVERFLOW)));
        assert!(!overflowed(&received(1, 0)));
    }

    /// What a CANable 2 with Candlelight 2.5 says with nothing else on its bus.
    #[test]
    fn an_adapter_nobody_acknowledges_says_what_it_did_not_send() {
        let error = |id: u8, state: u8, errors: u8| {
            let mut r = [0; FRAME_LEN];
            r[..4].fill(0xFF);
            r[4..9].copy_from_slice(&[id, 2, 0, 0x20, 8]);
            r[13] = state;
            r[18] = errors;
            r
        };
        assert_eq!(parse(&error(0x00, 0, 8)), Record::SendsWell);
        assert_eq!(parse(&error(0x24, 0x20, 128)), Record::Other);
        assert_eq!(parse(&error(0x25, 0x20, 128)), Record::NotSent);
        assert_eq!(parse(&error(0x04, 0x20, 128)), Record::Other);
    }

    #[test]
    fn split_records_are_joined() {
        let r = encode_frame(&CanFrame::standard(1, &[9]).unwrap());
        let wire = r.repeat(3);
        let mut records = Records::default();
        let mut got = Vec::new();
        for part in wire.chunks(7) {
            records.push(part, |r| got.push(*r));
        }
        assert_eq!(got, [r; 3]);
    }

    /// The limits candleLight reports: an STM32F0 (bxCAN, 48 MHz), an
    /// STM32F4 (bxCAN, 42 MHz) and an STM32G0 (FDCAN, 40 MHz).
    fn limits(clock: u32, tseg1: u32, tseg2: u32, sjw: u32, brp: u32) -> Limits {
        let mut answer = Vec::new();
        for w in [0u32, clock, 1, tseg1, 1, tseg2, sjw, 1, brp, 1] {
            answer.extend_from_slice(&w.to_le_bytes());
        }
        Limits::parse(&answer).unwrap()
    }

    #[test]
    fn the_timing_gives_the_bit_rate_and_a_late_sample_point() {
        let f0 = limits(48_000_000, 16, 8, 4, 1024);
        // 48 MHz / 12 / 16 quanta, sampled after 14.
        assert_eq!(f0.timing(250_000), Some([6, 7, 2, 1, 12]));
        for l in [
            f0,
            limits(42_000_000, 16, 8, 4, 1024),
            limits(40_000_000, 256, 128, 128, 512),
        ] {
            for rate in [125_000, 250_000, 500_000, 1_000_000] {
                let [prop, phase1, phase2, sjw, brp] = l.timing(rate).expect("a timing");
                let quanta = 1 + prop + phase1 + phase2;
                assert_eq!(l.clock, brp * quanta * rate);
                assert!((l.tseg1.0..=l.tseg1.1).contains(&(prop + phase1)));
                assert!((l.tseg2.0..=l.tseg2.1).contains(&phase2));
                assert!(sjw >= 1 && sjw <= l.sjw_max && sjw <= phase2);
                let at = (1 + prop + phase1) * 1000 / quanta;
                assert!((700..=900).contains(&at), "{rate}: sampled at {at}");
            }
        }
    }

    #[test]
    fn a_bit_rate_the_clock_does_not_divide_into_has_no_timing() {
        let f0 = limits(48_000_000, 16, 8, 4, 1024);
        assert_eq!(f0.timing(0), None);
        assert_eq!(f0.timing(333_333), None);
        assert_eq!(f0.timing(u32::MAX), None);
        assert!(Limits::parse(&[0; 39]).is_none());
    }
}
