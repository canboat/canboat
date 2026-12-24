// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! SLCAN ("serial line CAN") adapters: raw CAN frames as ASCII lines over a
//! serial port, the protocol of the Lawicel CAN232 and CANUSB, which the
//! CANable, CANtact, WeAct and USBtin adapters speak too.
//!
//! Every line ends in a carriage return:
//!
//! | Line | |
//! |---|---|
//! | `C` | close the channel |
//! | `V` | ask for the version, answered `V1011` |
//! | `S5` | set the bit rate, here 250 kbit/s ([`bitrates`]) |
//! | `O` | open the channel |
//! | `Tiiiiiiiildd…` | extended frame: identifier, length, data, all in hex |
//! | `tiiildd…` | standard frame |
//! | `R…`, `r…` | remote frames, which are skipped |
//!
//! What the adapters differ in:
//!
//! - A Lawicel adapter answers each command, with a carriage return or, when
//!   it refuses, a BEL, and each frame it is given with `Z` or `z`. A CANable
//!   answers nothing, so an answer cannot be waited for. A refusal is still
//!   acted on when it comes. An adapter that was left open still has frames
//!   and answers on their way, and one that is closed may refuse to close, so
//!   the version is asked for next: only what follows it answers the bit
//!   rate and the opening.
//! - A Lawicel adapter can add a timestamp of four hex digits to each frame,
//!   and keeps that setting across power cycles.
//! - `S7` is 800 kbit/s on a Lawicel and 750 kbit/s on a CANable, so it is not
//!   offered: at the wrong rate an adapter disturbs the bus.
//! - A CANable 2 repeats the last frame it was given when it gets an empty
//!   line, so none is sent.
//!
//! The line's length must be exactly what its fields say, so a line that lost
//! a character is dropped, not read as another frame.
//!
//! Frames are stamped with the time they are received.

use smallvec::SmallVec;

use super::raw_can::CanFrame;

/// The serial speed used unless another is given. An adapter that is a USB
/// serial device itself (CANable, CANtact, USBtin) ignores it.
pub const BAUD: u32 = 115_200;

/// The CAN bit rates all adapters agree on, and their `S` codes.
const BITRATES: [(u32, u8); 8] = [
    (10_000, b'0'),
    (20_000, b'1'),
    (50_000, b'2'),
    (100_000, b'3'),
    (125_000, b'4'),
    (250_000, b'5'),
    (500_000, b'6'),
    (1_000_000, b'8'),
];

/// [`BITRATES`]' rates alone, for the gateway's capabilities.
pub(crate) const RATES: [u32; BITRATES.len()] = {
    let mut rates = [0; BITRATES.len()];
    let mut i = 0;
    while i < rates.len() {
        rates[i] = BITRATES[i].0;
        i += 1;
    }
    rates
};

/// The CAN bit rates the adapters run at.
pub fn bitrates() -> impl Iterator<Item = u32> {
    RATES.into_iter()
}

/// Closes the channel.
pub(crate) const CLOSE: &[u8] = b"C\r";

/// The commands that close the channel, set the bit rate and open the channel
/// again, or `None` for a bit rate not all adapters have.
pub(crate) fn open_commands(bitrate: u32) -> Option<Vec<u8>> {
    let code = BITRATES.iter().find(|&&(rate, _)| rate == bitrate)?.1;
    // The first `C` may only end a line that was cut short.
    Some([CLOSE, CLOSE, b"V\r", &[b'S', code, b'\r'], b"O\r"].concat())
}

/// Append the line that carries `frame`.
pub(crate) fn encode_frame(frame: &CanFrame, out: &mut Vec<u8>) {
    use std::io::Write;
    debug_assert!(frame.data.len() <= 8);
    // Writing to a Vec cannot fail.
    let _ = if frame.extended {
        write!(out, "T{:08X}{}", frame.id, frame.data.len())
    } else {
        write!(out, "t{:03X}{}", frame.id, frame.data.len())
    };
    for b in &frame.data {
        let _ = write!(out, "{b:02X}");
    }
    out.push(b'\r');
}

/// The number `digits`, all of them hex, stand for.
fn hex(digits: &[u8]) -> Option<u32> {
    digits
        .iter()
        .try_fold(0, |n, &d| Some(n << 4 | char::from(d).to_digit(16)?))
}

/// The data frame in `line`, without its carriage return.
fn data_frame(line: &[u8]) -> Option<CanFrame> {
    let (&kind, rest) = line.split_first()?;
    let extended = kind == b'T';
    let (id, rest) = rest.split_at_checked(if extended { 8 } else { 3 })?;
    let (&len, rest) = rest.split_first()?;
    let len = usize::try_from(hex(&[len])?).ok().filter(|&n| n <= 8)?;
    let (digits, stamp) = rest.split_at_checked(2 * len)?;
    if !stamp.is_empty() && (stamp.len() != 4 || hex(stamp).is_none()) {
        return None;
    }
    let mut data = SmallVec::new();
    for pair in digits.as_chunks::<2>().0 {
        data.push(hex(pair)? as u8);
    }
    let frame = CanFrame {
        id: hex(id)?,
        extended,
        data,
    };
    frame.is_valid().then_some(frame)
}

/// The longest line kept: far more than a frame with its timestamp has.
const MAX_LINE: usize = 64;

/// The frames in a byte stream that may split its lines, or lose a byte.
#[derive(Debug, Default)]
pub(crate) struct Lines {
    buf: Vec<u8>,
    /// Commands and frames answered, either way, since the version: `None`
    /// until that comes.
    answered: Option<u64>,
    /// Lines dropped because they are not SLCAN, or damaged.
    pub skipped: u64,
    /// Commands and frames the adapter refused, since the version.
    pub refused: u64,
    /// Whether it refused the bit rate, or to open the channel.
    pub open_failed: bool,
}

impl Lines {
    /// Call `each` for every data frame `bytes` completes.
    pub fn push(&mut self, bytes: &[u8], mut each: impl FnMut(CanFrame)) {
        for &b in bytes {
            match b {
                b'\r' => {
                    self.line(&mut each);
                    self.buf.clear();
                }
                0x07 => {
                    self.skipped += u64::from(!self.buf.is_empty());
                    self.buf.clear();
                    if let Some(answered) = &mut self.answered {
                        *answered += 1;
                        self.refused += 1;
                        self.open_failed |= *answered <= 2;
                    }
                }
                b'\n' => {}
                // A longer line is cut, and dropped for its length.
                _ if self.buf.len() < MAX_LINE => self.buf.push(b),
                _ => {}
            }
        }
    }

    /// The adapter did what it was told.
    fn accepted(&mut self) {
        if let Some(answered) = &mut self.answered {
            *answered += 1;
        }
    }

    fn line(&mut self, each: &mut impl FnMut(CanFrame)) {
        match self.buf.first() {
            None => self.accepted(),
            Some(b'z' | b'Z') if self.buf.len() == 1 => self.accepted(),
            Some(b'V') if self.buf.len() > 1 => self.answered = Some(0),
            Some(b't' | b'T') => match data_frame(&self.buf) {
                Some(frame) => each(frame),
                None => self.skipped += 1,
            },
            Some(b'r' | b'R') => {}
            Some(_) => self.skipped += 1,
        }
    }
}

/// What [`Lines::open_failed`] means, for the user.
pub(crate) const OPEN_FAILED: &str =
    "the SLCAN adapter refused the bit rate, or to open its CAN channel";

#[cfg(test)]
mod tests {
    use super::*;

    fn read(wire: &[u8]) -> (Vec<CanFrame>, Lines) {
        let mut lines = Lines::default();
        let mut out = Vec::new();
        lines.push(wire, |f| out.push(f));
        (out, lines)
    }

    #[test]
    fn frames_have_the_documented_layout() {
        for (frame, line) in [
            (
                CanFrame::extended(0x09F5_0374, &[0x00, 0x0A, 0x00, 0xFF]),
                &b"T09F503744000A00FF\r"[..],
            ),
            (CanFrame::standard(0x123, &[1, 2]), b"t12320102\r"),
            (CanFrame::standard(0x7FF, &[]), b"t7FF0\r"),
        ] {
            let frame = frame.unwrap();
            let mut out = Vec::new();
            encode_frame(&frame, &mut out);
            assert_eq!(out, line);
            assert_eq!(read(line).0, [frame]);
        }
    }

    #[test]
    fn a_line_split_over_reads_and_in_lower_case_is_read() {
        let mut lines = Lines::default();
        let mut got = Vec::new();
        lines.push(b"T09f503", |f| got.push(f));
        lines.push(b"744000a00ff\rT09F5", |f| got.push(f));
        assert_eq!(
            got,
            [CanFrame::extended(0x09F5_0374, &[0x00, 0x0A, 0x00, 0xFF]).unwrap()]
        );
        assert_eq!(lines.skipped, 0);
    }

    #[test]
    fn a_lawicel_timestamp_is_left_out() {
        let (got, lines) = read(b"T09F503742AABB1F3C\r");
        assert_eq!(got[0].data.as_slice(), [0xAA, 0xBB]);
        assert_eq!(lines.skipped, 0);
    }

    /// A lost character, a lost carriage return, an identifier too large, a
    /// length above eight, no hex, and noise: none is read as a frame, and
    /// the next line is.
    #[test]
    fn damaged_lines_are_dropped() {
        for bad in [
            &b"T9F503744000A00FF"[..],
            b"T09F503744000A00F",
            b"T09F503744000A00FFT09F503744000A00FF",
            b"T29F503744000A00FF",
            b"t9230",
            b"t1239010203040506070809",
            b"t1232 1 2",
            b"t12",
            b"hello",
            &[b'T'; 500],
        ] {
            let mut wire = bad.to_vec();
            wire.extend_from_slice(b"\rt12311A\r");
            let (got, lines) = read(&wire);
            let text = String::from_utf8_lossy(bad);
            assert_eq!(got, [CanFrame::standard(0x123, &[0x1A]).unwrap()], "{text}");
            assert_eq!(lines.skipped, 1, "{text}");
        }
    }

    #[test]
    fn remote_frames_and_answers_are_no_frames() {
        let (got, lines) = read(b"r1230\rR09F503748\rZ\rz\r\r");
        assert!(got.is_empty());
        assert_eq!((lines.skipped, lines.refused), (0, 0));
    }

    #[test]
    fn the_channel_is_closed_before_the_rate_is_set() {
        assert_eq!(open_commands(250_000).unwrap(), b"C\rC\rV\rS5\rO\r");
        assert_eq!(open_commands(500_000).unwrap(), b"C\rC\rV\rS6\rO\r");
        assert_eq!(open_commands(1_000_000).unwrap(), b"C\rC\rV\rS8\rO\r");
        // 800 kbit/s on one adapter, 750 on another.
        assert_eq!(open_commands(800_000), None);
        assert_eq!(open_commands(750_000), None);
    }

    /// An adapter that is closed may refuse to close, and one that was left
    /// open has answers and part of a line on their way; refusing the bit
    /// rate or to open is a failure, and refusing a frame later is counted.
    #[test]
    fn a_refusal_counts_after_the_version() {
        for before in [
            &b"\x07\x07"[..],
            b"\r\x07",
            b"A5\rZ\r\r\x07",
            b"\r\r\x07",
            b"\x07\x07\x07",
        ] {
            let (_, lines) = read(&[before, b"V1011\r\r\r"].concat());
            assert_eq!((lines.refused, lines.open_failed), (0, false));
        }
        let (_, lines) = read(b"\r\x07V1011\r\r\rZ\r\x07");
        assert_eq!((lines.refused, lines.open_failed), (1, false));
        for refused in [&b"\r\x07V1011\r\x07\r"[..], b"\r\r\rV1011\r\r\x07"] {
            let (_, lines) = read(refused);
            assert_eq!((lines.refused, lines.open_failed), (1, true));
        }
    }
}
