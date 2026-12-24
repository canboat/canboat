// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Writing to an adapter no faster than its bus takes the frames, for
//! adapters that drop what does not fit and do not say so.
//!
//! [`Pace`] keeps the time at which the adapter will have sent all it was
//! given: every frame written adds its time on the bus, and so does every
//! frame another node sent meanwhile. A write waits until the adapter holds
//! no more than `ahead`. That is a few frames, so a sleep that takes longer
//! than asked, as sleeps do, costs no bus time.

use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

use crate::engine::codec::raw_can::CanFrame;

/// The bits `frame` takes on the bus, stuff bits and the space to the next
/// frame included.
fn bits(frame: &CanFrame) -> u32 {
    let mut stuffed = Stuffed::default();
    stuffed.push(0, 1);
    if frame.extended {
        stuffed.push(frame.id >> 18 & 0x7ff, 11);
        stuffed.push(0b11, 2);
        stuffed.push(frame.id & 0x3_ffff, 18);
    } else {
        stuffed.push(frame.id & 0x7ff, 11);
    }
    // RTR (or RTR and IDE) and the reserved bits.
    stuffed.push(0, 3);
    stuffed.push(frame.data.len() as u32, 4);
    for &b in &frame.data {
        stuffed.push(b.into(), 8);
    }
    stuffed.push(stuffed.crc, 15);
    // The CRC's delimiter, the acknowledgement, the end of the frame and the
    // space after it: never stuffed.
    stuffed.bits + 13
}

/// Counts bits as they go on the bus: after five the same, one more.
#[derive(Default)]
struct Stuffed {
    bits: u32,
    last: Option<bool>,
    run: u32,
    crc: u32,
}

impl Stuffed {
    /// The low `n` bits of `value`, high bit first.
    fn push(&mut self, value: u32, n: u32) {
        for i in (0..n).rev() {
            let bit = value >> i & 1 != 0;
            let feedback = bit != (self.crc & 0x4000 != 0);
            self.crc = (self.crc << 1) & 0x7fff;
            if feedback {
                self.crc ^= 0x4599;
            }
            self.bits += 1;
            self.run = if self.last == Some(bit) {
                self.run + 1
            } else {
                1
            };
            self.last = Some(bit);
            if self.run == 5 {
                // The opposite bit, which starts a run itself.
                self.bits += 1;
                self.last = Some(!bit);
                self.run = 1;
            }
        }
    }
}

/// The time on the bus of the frames other nodes sent, added up by the
/// reader.
#[derive(Clone, Default)]
pub(crate) struct Others(Arc<AtomicU64>);

impl Others {
    pub fn add(&self, frames: &[CanFrame], bitrate: u32) {
        let sum: u64 = frames.iter().map(|f| nanos(f, bitrate)).sum();
        self.0.fetch_add(sum, Ordering::Relaxed);
    }
}

fn nanos(frame: &CanFrame, bitrate: u32) -> u64 {
    u64::from(bits(frame)) * 1_000_000_000 / u64::from(bitrate.max(1))
}

/// A frame counts for a tenth more than its time on the bus. A CANUSB on a
/// bus of 250 kbit/s sends at most 1,690 full frames a second, 4% less than
/// the bus takes, and refused some at a margin of 6% but none at 8. A
/// USB-CAN-A given no frame ahead lost 3 of 60,000 at 2%, and none of 20,000
/// at 10.
const MARGIN: u64 = 10;

/// See the module.
pub(crate) struct Pace {
    bitrate: u32,
    ahead: Duration,
    /// The least time a frame counts for.
    least: Duration,
    others: Others,
    /// How much of `others` is in `clear`.
    counted: u64,
    /// When the adapter has sent all it holds.
    clear: Option<Instant>,
}

impl Pace {
    pub fn new(bitrate: u32, ahead: Duration, least: Duration, others: Others) -> Self {
        Self {
            bitrate,
            ahead,
            least,
            others,
            counted: 0,
            clear: None,
        }
    }

    /// How long to wait at `now` before the next write; zero to write.
    pub fn wait(&mut self, now: Instant) -> Duration {
        let seen = self.others.0.load(Ordering::Relaxed);
        let new = Duration::from_nanos(seen.wrapping_sub(self.counted));
        self.counted = seen;
        // Time on the bus the others took since `clear` was set is time the
        // adapter did not have, also when it is reported after that passed.
        // It never makes up for more than the time gone by, so what they
        // sent while the adapter had nothing delays nothing.
        let Some(clear) = &mut self.clear else {
            return Duration::ZERO;
        };
        *clear += new;
        clear
            .saturating_duration_since(now)
            .saturating_sub(self.ahead)
    }

    /// `frames` are written at `now`.
    pub fn wrote(&mut self, frames: &[CanFrame], now: Instant) {
        let time: Duration = frames
            .iter()
            .map(|f| nanos(f, self.bitrate))
            .map(|n| Duration::from_nanos(n + n / MARGIN).max(self.least))
            .sum();
        self.clear = Some(self.clear.map_or(now, |clear| clear.max(now)) + time);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ext(id: u32, data: &[u8]) -> CanFrame {
        CanFrame::extended(id, data).unwrap()
    }

    #[test]
    fn a_frame_takes_its_bits_and_the_stuff_bits() {
        assert_eq!(bits(&ext(0x18EFC832, &[85; 8])), 133);
        assert_eq!(bits(&ext(0x18EFC832, &[0; 8])), 146);
        assert_eq!(bits(&ext(0x09F80102, &[255; 8])), 147);
        assert_eq!(bits(&ext(0x18EAFF00, &[20, 240, 1])), 97);
        assert_eq!(bits(&ext(0x00000000, &[0; 8])), 150);
        assert_eq!(bits(&CanFrame::standard(0x7e6, &[9]).unwrap()), 57);
        assert_eq!(bits(&CanFrame::standard(0x0, &[]).unwrap()), 53);
    }

    #[test]
    fn a_write_waits_until_the_adapter_holds_little_enough() {
        let frame = [ext(0x18EF_C832, &[0x55; 8])];
        let time = Duration::from_nanos(nanos(&frame[0], 250_000) * 11 / 10);
        let ahead = Duration::from_millis(2);
        let start = Instant::now();
        let mut pace = Pace::new(250_000, ahead, Duration::ZERO, Others::default());
        let mut held = Duration::ZERO;
        while pace.wait(start).is_zero() {
            pace.wrote(&frame, start);
            held += time;
        }
        assert!(held > ahead && held <= ahead + time, "{held:?}");
        let wait = pace.wait(start);
        assert_eq!(wait, held - ahead);
        assert!(pace.wait(start + wait).is_zero());
        // A sleep too long is made up for: the time still adds up.
        let late = start + wait + time / 2;
        pace.wrote(&frame, late);
        assert_eq!(pace.wait(late), time / 2);
        // But an adapter idle for long does not get more than it can hold.
        let later = start + Duration::from_secs(1);
        pace.wrote(&frame, later);
        assert_eq!(pace.clear, Some(later + time));
    }

    #[test]
    fn a_short_frame_takes_the_least_time() {
        let least = Duration::from_micros(500);
        let mut pace = Pace::new(1_000_000, Duration::ZERO, least, Others::default());
        let start = Instant::now();
        let frame = ext(0x18EF_C832, &[1]);
        pace.wrote(&[frame.clone(), frame], start);
        assert_eq!(pace.wait(start), least * 2);
    }

    #[test]
    fn frames_of_others_delay_what_the_adapter_holds() {
        let frame = [ext(0x18EF_C832, &[0x55; 8])];
        let others = Others::default();
        let mut pace = Pace::new(250_000, Duration::ZERO, Duration::ZERO, others.clone());
        let start = Instant::now();
        // It holds nothing.
        others.add(&frame, 250_000);
        assert!(pace.wait(start).is_zero());
        pace.wrote(&frame, start);
        let alone = pace.wait(start);
        others.add(&frame, 250_000);
        let on_bus = Duration::from_nanos(nanos(&frame[0], 250_000));
        assert_eq!(pace.wait(start), alone + on_bus);
        assert_eq!(pace.wait(start), alone + on_bus);
        // Reported only once the adapter should have been done.
        others.add(&frame, 250_000);
        assert_eq!(pace.wait(start + alone + on_bus), on_bus);
        // Sent while the adapter had nothing.
        others.add(&frame, 250_000);
        assert!(pace.wait(start + Duration::from_secs(1)).is_zero());
    }
}
