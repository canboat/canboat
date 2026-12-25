// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Writing to an adapter no faster than its bus takes the frames, for
//! adapters that drop what does not fit and do not say so.
//!
//! [`Pace`] keeps the time at which the adapter will have sent all it was
//! given: every frame written adds its time on the bus, and so does every
//! frame another node sent meanwhile. A write waits until the adapter holds
//! no more than `ahead`. That is a few frames, so a sleep that takes longer
//! than asked, as sleeps do, costs no bus time.

use std::time::{Duration, Instant};

use crate::engine::codec::raw_can::CanFrame;

/// The bits `frame` takes on the bus, stuff bits and the space to the next
/// frame included.
pub(super) fn bits(frame: &CanFrame) -> u32 {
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

fn nanos(frame: &CanFrame, bitrate: u32) -> u64 {
    u64::from(bits(frame)) * 1_000_000_000 / u64::from(bitrate.max(1))
}

/// A frame counts for a tenth more than its time on the bus. A CANUSB on a
/// bus of 250 kbit/s sends at most 1,690 full frames a second, 4% less than
/// the bus takes, and refused some at a margin of 6% but none at 8. A
/// USB-CAN-A given no frame ahead lost 3 of 60,000 at 2%, and none of 20,000
/// at 10.
const MARGIN: u64 = 10;

/// The most that frames of others hold up one write. On a bus that is full
/// for longer the adapter sends nothing either, but a wrong count must not
/// keep canboat from sending.
const MAX_HELD_UP: Duration = Duration::from_millis(100);

/// How late adapters report the frames of others: a CANUSB does every 16 ms.
/// Writes closer together than this are one burst.
const REPORTED_LATE: Duration = Duration::from_millis(20);

/// See the module.
pub(crate) struct Pace {
    bitrate: u32,
    ahead: Duration,
    /// The least time a frame counts for.
    least: Duration,
    /// The least that is added to its time on the bus.
    own_time: Duration,
    holds: Option<Holds>,
}

/// What the adapter was given.
struct Holds {
    /// When the burst of writes began.
    since: Instant,
    /// When it has sent all.
    clear: Instant,
    /// How much of the time since `since` the frames of others took.
    others: Duration,
    /// And how much of that came after the last write.
    held_up: Duration,
}

impl Pace {
    pub fn new(bitrate: u32, ahead: Duration) -> Self {
        Self {
            bitrate,
            ahead,
            least: Duration::ZERO,
            own_time: Duration::ZERO,
            holds: None,
        }
    }

    /// A frame counts for `least` at least, and for `own_time` more than its
    /// time on the bus.
    pub fn a_frame_takes(self, least: Duration, own_time: Duration) -> Self {
        Self {
            least,
            own_time,
            ..self
        }
    }

    /// How long to wait at `now` before the next write; zero to write.
    pub fn wait(&self, now: Instant) -> Duration {
        self.left(now).saturating_sub(self.ahead)
    }

    /// How long from `now` the adapter needs to send what it holds.
    pub fn left(&self, now: Instant) -> Duration {
        self.holds
            .as_ref()
            .map_or(Duration::ZERO, |h| h.clear.saturating_duration_since(now))
    }

    /// `frames` of other nodes are reported at `now`: time the adapter did
    /// not have, also when `clear` has passed. They may have been sent
    /// before the adapter had anything, so together they never count for
    /// more than the time since the burst began.
    pub fn others(&mut self, frames: &[CanFrame], now: Instant) {
        let Some(h) = &mut self.holds else { return };
        let sum = frames.iter().map(|f| nanos(f, self.bitrate)).sum();
        let time = Duration::from_nanos(sum)
            .min(
                now.saturating_duration_since(h.since)
                    .saturating_sub(h.others),
            )
            .min(MAX_HELD_UP.saturating_sub(h.held_up));
        h.clear += time;
        h.others += time;
        h.held_up += time;
    }

    /// `frames` are written at `now`.
    pub fn wrote(&mut self, frames: &[CanFrame], now: Instant) {
        let time: Duration = frames
            .iter()
            .map(|f| nanos(f, self.bitrate))
            .map(|n| {
                let more = Duration::from_nanos(n / MARGIN).max(self.own_time);
                (Duration::from_nanos(n) + more).max(self.least)
            })
            .sum();
        // `clear` passing does not end the burst: what others sent during it
        // may still be reported.
        let holds = self.holds.take();
        let holds = holds.filter(|h| h.clear + REPORTED_LATE > now);
        let mut holds = holds.unwrap_or(Holds {
            since: now,
            clear: now,
            others: Duration::ZERO,
            held_up: Duration::ZERO,
        });
        holds.clear = holds.clear.max(now) + time;
        holds.held_up = Duration::ZERO;
        self.holds = Some(holds);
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
        let mut pace = Pace::new(250_000, ahead);
        let mut held = Duration::ZERO;
        while pace.wait(start).is_zero() {
            pace.wrote(&frame, start);
            held += time;
        }
        assert!(held > ahead && held <= ahead + time, "{held:?}");
        let wait = pace.wait(start);
        assert_eq!(wait, held - ahead);
        assert!(pace.wait(start + wait).is_zero());
        assert_eq!(pace.left(start + wait), ahead);
        // A sleep too long is made up for: the time still adds up.
        let late = start + wait + time / 2;
        pace.wrote(&frame, late);
        assert_eq!(pace.wait(late), time / 2);
        // But an adapter idle for long does not get more than it can hold.
        let later = start + Duration::from_secs(1);
        pace.wrote(&frame, later);
        assert_eq!(pace.holds.unwrap().clear, later + time);
    }

    #[test]
    fn a_short_frame_takes_the_least_time() {
        let least = Duration::from_micros(500);
        let mut pace = Pace::new(1_000_000, Duration::ZERO).a_frame_takes(least, Duration::ZERO);
        let start = Instant::now();
        let frame = ext(0x18EF_C832, &[1]);
        pace.wrote(&[frame.clone(), frame], start);
        assert_eq!(pace.wait(start), least * 2);
    }

    #[test]
    fn a_short_frame_takes_the_adapters_own_time_too() {
        let own_time = Duration::from_micros(55);
        for (len, more_than_own) in [(1, false), (8, true)] {
            let mut pace =
                Pace::new(200_000, Duration::ZERO).a_frame_takes(Duration::ZERO, own_time);
            let start = Instant::now();
            let frame = ext(0x18EF_C832, &[0x55; 8][..len]);
            let on_bus = Duration::from_nanos(nanos(&frame, 200_000));
            pace.wrote(&[frame], start);
            let more = pace.wait(start) - on_bus;
            assert_eq!(more > own_time, more_than_own, "{len}: {more:?}");
            assert!(more >= own_time);
        }
    }

    #[test]
    fn frames_of_others_delay_what_the_adapter_holds() {
        let frame = [ext(0x18EF_C832, &[0x55; 8])];
        let on_bus = Duration::from_nanos(nanos(&frame[0], 250_000));
        let mut pace = Pace::new(250_000, Duration::ZERO);
        let start = Instant::now();
        // It holds nothing.
        pace.others(&frame, start);
        assert!(pace.wait(start).is_zero());
        pace.wrote(&frame, start);
        let alone = pace.wait(start);
        pace.others(&frame, start + on_bus);
        assert_eq!(pace.wait(start + on_bus), alone);
        // Reported only once the adapter should have been done.
        let late = start + alone + on_bus;
        pace.others(&frame, late);
        assert_eq!(pace.wait(late), alone.min(on_bus));
        // Sent while the adapter had nothing.
        let later = start + Duration::from_secs(1);
        pace.others(&frame, later);
        assert!(pace.wait(later).is_zero());
    }

    #[test]
    fn frames_sent_before_the_write_delay_little() {
        let frame = ext(0x18EF_C832, &[0x55; 8]);
        let mut pace = Pace::new(250_000, Duration::ZERO);
        let start = Instant::now();
        pace.wrote(std::slice::from_ref(&frame), start);
        let alone = pace.wait(start);
        // 26 ms of them, reported right after it.
        let soon = start + Duration::from_micros(100);
        pace.others(&vec![frame; 50], soon);
        assert_eq!(pace.wait(soon), alone);
    }

    #[test]
    fn a_full_bus_does_not_hold_up_a_write_for_good() {
        let frame = [ext(0x18EF_C832, &[0x55; 8])];
        let on_bus = Duration::from_nanos(nanos(&frame[0], 250_000));
        let mut pace = Pace::new(250_000, Duration::ZERO);
        let start = Instant::now();
        pace.wrote(&frame, start);
        let mut now = start;
        while !pace.wait(now).is_zero() {
            now += on_bus;
            pace.others(&frame, now);
            assert!(now < start + MAX_HELD_UP * 2);
        }
        assert!(now > start + MAX_HELD_UP);
    }

    /// A CANUSB reports what it received every 16 ms: 13 frames at 800 a
    /// second. canboat then may only use the time that is left, also when
    /// the adapter is given nothing ahead.
    #[test]
    fn frames_reported_late_still_count() {
        let frame = ext(0x18EF_C832, &[0x55; 8]);
        let on_bus = nanos(&frame, 250_000) as f64 / 1e9;
        for ahead in [0, 2] {
            let mut pace = Pace::new(250_000, Duration::from_millis(ahead));
            let start = Instant::now();
            let (mut now, mut report, mut wrote) = (start, start, 0);
            while now < start + Duration::from_secs(1) {
                if now >= report {
                    pace.others(&vec![frame.clone(); 13], now);
                    report += Duration::from_millis(16);
                }
                let wait = pace.wait(now);
                if wait.is_zero() {
                    pace.wrote(std::slice::from_ref(&frame), now);
                    wrote += 1;
                } else {
                    now += wait.min(Duration::from_millis(2)) + Duration::from_micros(50);
                }
            }
            let used = (13.0 / 0.016 + f64::from(wrote)) * on_bus;
            assert!(
                (0.85..1.0).contains(&used),
                "ahead {ahead}: {wrote} written, bus {used:.2}"
            );
        }
    }
}
