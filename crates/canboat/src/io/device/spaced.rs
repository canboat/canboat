// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Writing to a network gateway with some time between the messages, for one
//! that takes them faster than it sends them on, and drops the rest without
//! a word.

use std::io::{self, Write};
use std::thread;
use std::time::{Duration, Instant};

/// How long a gateway needs between two messages.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Spacing {
    /// Whether each line is a message, or what is written at once.
    lines: bool,
    gap: Duration,
    /// The gap once messages have waited for each other for [`PATIENCE`].
    behind: Duration,
}

/// After this long without a pause the application sends more than `gap`
/// allows.
const PATIENCE: Duration = Duration::from_secs(1);

impl Spacing {
    /// A Yacht Devices gateway, one CAN frame per line. A YDEN-03 ignores
    /// what comes during a few milliseconds of every second: at gaps of 3 to
    /// 8 ms it lost 0.5% of the frames, at 10 ms 0.08%. A message of many
    /// frames is lost with one of them. At 2.5 ms it lost up to a quarter,
    /// and half without a gap.
    pub const YACHT_DEVICES: Self = Self {
        lines: true,
        gap: Duration::from_millis(10),
        behind: Duration::from_millis(5),
    };

    /// An Actisense gateway that takes N2K ASCII, one message per line. A
    /// W2K-2 lost none at a gap of 7 ms and a third at 5.
    pub const N2K_ASCII: Self = Self {
        lines: true,
        gap: Duration::from_millis(7),
        behind: Duration::from_millis(7),
    };

    /// The same gateways with one BST-D0 message per write, which the W2K-2
    /// loses as well.
    pub const N2K_ACTISENSE: Self = Self {
        lines: false,
        ..Self::N2K_ASCII
    };

    /// `writer`, with the messages that go through it this far apart.
    pub fn over(self, writer: Box<dyn Write + Send>) -> Box<dyn Write + Send> {
        Box::new(Spaced {
            writer,
            spacing: self,
            last: None,
        })
    }

    /// The gap at `now` after messages without a pause since `since`.
    fn at(self, now: Instant, since: Instant) -> Duration {
        if now.saturating_duration_since(since) < PATIENCE {
            self.gap
        } else {
            self.behind
        }
    }
}

struct Spaced {
    writer: Box<dyn Write + Send>,
    spacing: Spacing,
    /// Since when messages followed each other without a pause, and when the
    /// last one was written.
    last: Option<(Instant, Instant)>,
}

impl Write for Spaced {
    /// Writes the first message of `bytes` only, as a write may.
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        let end = bytes.iter().position(|&b| self.spacing.lines && b == b'\n');
        let message = end.map_or(bytes, |at| &bytes[..=at]);
        if message.is_empty() {
            return Ok(0);
        }
        let now = Instant::now();
        let since = match self.last {
            None => now,
            Some((since, last)) => {
                let next = last + self.spacing.at(now, since);
                if next > now {
                    thread::sleep(next - now);
                    since
                } else {
                    now
                }
            }
        };
        self.writer.write_all(message)?;
        self.last = Some((since, Instant::now()));
        Ok(message.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        self.writer.flush()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Mutex};

    /// What was written at once, and when.
    type Writes = Vec<(Vec<u8>, Instant)>;

    #[derive(Clone, Default)]
    struct Written(Arc<Mutex<Writes>>);

    impl Write for Written {
        fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
            let write = (bytes.to_vec(), Instant::now());
            self.0.lock().unwrap().push(write);
            Ok(bytes.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    /// The lines of a message go out one by one, with the gap between them
    /// and before those of the next message.
    #[test]
    fn lines_are_written_apart() {
        let written = Written::default();
        let mut out = Spacing::YACHT_DEVICES.over(Box::new(written.clone()));
        out.write_all(b"1\r\n2\r\n").unwrap();
        out.write_all(b"3\r\n").unwrap();
        let written = written.0.lock().unwrap();
        let lines: Vec<&[u8]> = written.iter().map(|(line, _)| &line[..]).collect();
        assert_eq!(lines, [b"1\r\n", b"2\r\n", b"3\r\n"]);
        for pair in written.windows(2) {
            assert!(pair[1].1 - pair[0].1 >= Duration::from_millis(10));
        }
    }

    /// A binary message is not cut at a byte that would end a line.
    #[test]
    fn a_binary_message_stays_whole() {
        let written = Written::default();
        let mut out = Spacing::N2K_ACTISENSE.over(Box::new(written.clone()));
        out.write_all(b"1\n2").unwrap();
        out.write_all(b"3").unwrap();
        let written = written.0.lock().unwrap();
        assert_eq!(written[0].0, b"1\n2");
        assert!(written[1].1 - written[0].1 >= Duration::from_millis(7));
    }

    /// Who sends more than that for a while gets the shorter gap.
    #[test]
    fn a_backlog_shortens_the_gap() {
        let spacing = Spacing::YACHT_DEVICES;
        let since = Instant::now();
        assert_eq!(spacing.at(since + PATIENCE / 2, since), spacing.gap);
        assert_eq!(spacing.at(since + PATIENCE, since), spacing.behind);
    }
}
