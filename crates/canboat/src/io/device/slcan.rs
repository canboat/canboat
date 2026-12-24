// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! SLCAN device: a full NMEA 2000 or J1939 node on the adapter
//! ([`super::can_link`]), as on a CANalyst-II, its frames in the ASCII lines
//! of [`crate::engine::codec::slcan`] over the adapter's serial port.

use std::io::{self, Read, Write};
use std::sync::Arc;
use std::sync::atomic::AtomicU8;
use std::time::Duration;

use crate::engine::codec::raw_can::CanFrame;
use crate::engine::codec::slcan::{
    CLOSE, Lines, OPEN_FAILED, bitrates, encode_frame, open_commands,
};

use super::DeviceHandle;
use super::can_link::{self, Link};
use super::iso11783_node::Config;

struct Slcan;

impl Link for Slcan {
    const NAME: &'static str = "slcan";
    const FRAMES_PER_WRITE: usize = 1;
    const READ_LEN: usize = 4096;
    const CLOSE: &'static [u8] = CLOSE;
    /// The `C` of a close alone could complete the frame, being a hex digit,
    /// and a CANable repeats its last frame on an empty line. It sends any
    /// line that starts as a frame, though, whatever is in it or missing;
    /// what stops it is the close that follows at once.
    const END_TORN: &'static [u8] = b"~\r";
    type Decoder = Lines;

    /// A CANUSB holds eight frames. A CANable holds a few dozen, and drops
    /// what does not fit without saying so.
    const AHEAD: Option<Duration> = Some(Duration::from_millis(2));
    /// A CANUSB sends at most 2,335 frames of 3 bytes a second at 250 kbit/s,
    /// 40 us apart, and refuses what comes faster.
    const OWN_TIME: Duration = Duration::from_micros(55);

    fn refused(decoder: &Lines) -> Option<String> {
        decoder.open_failed.then(|| OPEN_FAILED.into())
    }

    fn rejected(decoder: &Lines) -> u64 {
        decoder.refused
    }

    fn decode(decoder: &mut Lines, bytes: &[u8], frames: &mut Vec<CanFrame>) {
        let (skipped, refused) = (decoder.skipped, decoder.refused);
        decoder.push(bytes, |f| frames.push(f));
        if decoder.skipped != skipped {
            log::debug!("slcan: dropped {} damaged lines", decoder.skipped - skipped);
        }
        // Once for the first, then less and less often.
        if decoder.refused != refused && decoder.refused.ilog2() != refused.max(1).ilog2()
            || refused == 0 && decoder.refused > 0
        {
            log::warn!(
                "slcan: the adapter refused {} frames so far; is anything else on the bus?",
                decoder.refused
            );
        }
    }

    fn encode(frames: &[CanFrame], out: &mut Vec<u8>) {
        for f in frames {
            encode_frame(f, out);
        }
    }
}

/// Open the adapter's CAN channel at `config.bitrate`, and run the node on
/// it. `claim_addr` follows the address the node holds, as for SocketCAN.
pub fn run(
    reader: Box<dyn Read + Send>,
    mut writer: Box<dyn Write + Send>,
    config: Config,
    claim_addr: Arc<AtomicU8>,
) -> io::Result<DeviceHandle> {
    let commands = open_commands(config.bitrate).ok_or_else(|| {
        let rates: Vec<String> = bitrates().map(|r| r.to_string()).collect();
        io::Error::new(
            io::ErrorKind::InvalidInput,
            format!(
                "an SLCAN adapter runs at {}, not {} bit/s",
                rates.join(", "),
                config.bitrate
            ),
        )
    })?;
    if let Err(e) = writer.write_all(&commands).and_then(|()| writer.flush()) {
        // The channel may be open already. The first close may only end a
        // command cut short (`O` without its `\r` becomes `OC\r`); the
        // second is then a whole one.
        let _ = writer
            .write_all(CLOSE)
            .and_then(|()| writer.write_all(CLOSE))
            .and_then(|()| writer.flush());
        return Err(e);
    }
    can_link::run::<Slcan>(reader, writer, config, claim_addr)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    use std::sync::Mutex;
    use std::sync::atomic::Ordering;
    use std::thread;

    use crate::engine::format::{iso11783_compose, iso11783_decompose};
    use crate::engine::frame::RawFrame;
    use crate::io::device::socketcan::CLAIM_UNCLAIMED;

    /// An adapter: it answers as a Lawicel does, or not at all as a CANable,
    /// and passes `bus` on once its channel is open.
    #[derive(Default)]
    struct State {
        answers: bool,
        refuses_rate: bool,
        open: bool,
        line: Vec<u8>,
        commands: Vec<String>,
        sent: Vec<CanFrame>,
        bus: Vec<u8>,
        out: VecDeque<u8>,
        /// Bytes taken before one write fails, as a port unplugged midway.
        fails_after: Option<usize>,
        /// The port is gone: reads end.
        unplugged: bool,
    }

    #[derive(Clone, Default)]
    struct Adapter(Arc<Mutex<State>>);

    impl Adapter {
        fn new(answers: bool, bus: &[u8]) -> Self {
            Self(Arc::new(Mutex::new(State {
                answers,
                bus: bus.to_vec(),
                ..State::default()
            })))
        }

        fn run(&self, config: Config, claim: &Arc<AtomicU8>) -> DeviceHandle {
            run(
                Box::new(self.clone()),
                Box::new(self.clone()),
                config,
                claim.clone(),
            )
            .unwrap()
        }
    }

    impl Write for Adapter {
        fn write(&mut self, mut data: &[u8]) -> io::Result<usize> {
            let s = &mut *self.0.lock().unwrap();
            if let Some(left) = s.fails_after {
                if left == 0 {
                    s.fails_after = None;
                    return Err(io::ErrorKind::BrokenPipe.into());
                }
                data = &data[..left.min(data.len())];
                s.fails_after = Some(left - data.len());
            }
            for &b in data {
                if b != b'\r' {
                    s.line.push(b);
                    continue;
                }
                let line = String::from_utf8(std::mem::take(&mut s.line)).unwrap();
                let ok = match line.as_bytes()[0] {
                    b'V' => {
                        if s.answers {
                            s.out.extend(b"V1011\r");
                        }
                        continue;
                    }
                    b'C' => std::mem::replace(&mut s.open, false),
                    b'S' => !s.open && !s.refuses_rate,
                    b'O' => {
                        s.open = true;
                        let bus = std::mem::take(&mut s.bus);
                        s.out.extend(bus);
                        true
                    }
                    _ => {
                        let mut wire = line.clone().into_bytes();
                        wire.push(b'\r');
                        Lines::default().push(&wire, |f| s.sent.push(f));
                        continue;
                    }
                };
                if s.answers {
                    s.out.push_back(if ok { b'\r' } else { 0x07 });
                }
                s.commands.push(line);
            }
            Ok(data.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    impl Read for Adapter {
        fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
            let (n, unplugged) = {
                let s = &mut *self.0.lock().unwrap();
                (s.out.read(out)?, s.unplugged)
            };
            if n == 0 && unplugged {
                return Ok(0);
            }
            if n == 0 {
                // Not holding the lock: the writer must get through.
                thread::sleep(Duration::from_millis(5));
                return Err(io::ErrorKind::TimedOut.into());
            }
            Ok(n)
        }
    }

    fn unclaimed() -> Arc<AtomicU8> {
        Arc::new(AtomicU8::new(CLAIM_UNCLAIMED))
    }

    #[test]
    fn received_frames_reach_the_application() {
        let mut bus = Vec::new();
        encode_frame(
            &CanFrame::extended(iso11783_compose(2, 127250, 0x21, 255), &[1; 8]).unwrap(),
            &mut bus,
        );
        for answers in [true, false] {
            let config = Config {
                no_claim: true,
                ..Config::default()
            };
            let handle = Adapter::new(answers, &bus).run(config, &unclaimed());
            let f = handle
                .frames_rx
                .recv_timeout(Duration::from_secs(2))
                .unwrap();
            assert_eq!(
                (f.pgn, f.src, f.data.as_slice()),
                (127250, 0x21, &[1; 8][..])
            );
            handle.join();
        }
    }

    /// The channel is opened first; the node then claims its address and
    /// sends from it, fast-packets split, and closes the channel at the end.
    #[test]
    fn the_node_opens_claims_sends_and_closes() {
        let adapter = Adapter::new(true, &[]);
        let claim = unclaimed();
        let config = Config {
            address: 77,
            unique: 1234,
            heartbeat_ms: 0,
            ..Config::default()
        };
        let handle = adapter.run(config, &claim);
        let deadline = std::time::Instant::now() + Duration::from_secs(5);
        while claim.load(Ordering::Relaxed) != 77 {
            assert!(std::time::Instant::now() < deadline, "never claimed");
            thread::sleep(Duration::from_millis(20));
        }
        let data: Vec<u8> = (0..20).collect();
        handle
            .send_frame(RawFrame::new(None, 3, 129029, 0, 255, data.iter().copied()))
            .unwrap();
        assert_eq!(handle.close(), super::super::Closed::Confirmed);

        let s = adapter.0.lock().unwrap();
        assert_eq!(s.commands, ["C", "C", "S5", "O", "C"]);
        assert!(!s.open);
        let of = |pgn| {
            s.sent
                .iter()
                .map(|f| iso11783_decompose(f.id))
                .filter(|&(_, p, src, _)| p == pgn && src == 77)
                .count()
        };
        assert!(of(60928) > 0, "claimed");
        assert_eq!(of(129029), 3, "20 bytes: 3 fast-packet frames");
    }

    /// An adapter that will not take the bit rate must not stay on the bus.
    #[test]
    fn a_refused_bit_rate_ends_the_device_and_closes_the_channel() {
        let adapter = Adapter::new(true, &[]);
        adapter.0.lock().unwrap().refuses_rate = true;
        let config = Config {
            no_claim: true,
            ..Config::default()
        };
        let handle = adapter.run(config, &unclaimed());
        let (failure, lost) = (handle.failure(), handle.lost());
        assert!(
            handle
                .frames_rx
                .recv_timeout(Duration::from_secs(2))
                .is_err()
        );
        handle.join();
        assert_eq!(
            failure.get(),
            Some(format!("slcan: {OPEN_FAILED}").as_str())
        );
        assert_eq!(lost.get(), None);
        let s = adapter.0.lock().unwrap();
        assert_eq!(s.commands.last().unwrap(), "C");
        assert!(!s.open);
    }

    /// Supervised, as by `canboat server`: an adapter that went away is
    /// opened again, one that refused the bit rate is not.
    #[test]
    fn a_refused_bit_rate_is_not_reopened_a_lost_adapter_is() {
        use super::super::supervisor::supervise;
        use std::sync::atomic::AtomicU32;
        use std::sync::mpsc;

        for refuses in [true, false] {
            let opened = Arc::new(AtomicU32::new(0));
            let count = opened.clone();
            let sup = supervise(move || {
                count.fetch_add(1, Ordering::Relaxed);
                let adapter = Adapter::new(true, &[]);
                {
                    let mut s = adapter.0.lock().unwrap();
                    s.refuses_rate = refuses;
                    s.unplugged = !refuses;
                }
                let config = Config {
                    no_claim: true,
                    ..Config::default()
                };
                Ok(adapter.run(config, &unclaimed()))
            });
            let failure = sup.failure();
            if refuses {
                assert!(matches!(
                    sup.frames_rx.recv_timeout(Duration::from_secs(5)),
                    Err(mpsc::RecvTimeoutError::Disconnected)
                ));
                assert_eq!(
                    failure.get(),
                    Some(format!("slcan: {OPEN_FAILED}").as_str())
                );
                assert_eq!(opened.load(Ordering::Relaxed), 1);
            } else {
                let deadline = std::time::Instant::now() + Duration::from_secs(5);
                while opened.load(Ordering::Relaxed) < 2 {
                    assert!(std::time::Instant::now() < deadline, "never reopened");
                    thread::sleep(Duration::from_millis(20));
                }
                assert_eq!(failure.get(), None);
            }
            sup.join();
        }
    }

    /// A write that fails after the `O` but before its `\r` leaves the
    /// channel closed all the same, and the error is the write's.
    #[test]
    fn a_startup_write_cut_short_still_closes_the_channel() {
        let adapter = Adapter::new(true, &[]);
        let commands = open_commands(250_000).unwrap();
        adapter.0.lock().unwrap().fails_after = Some(commands.len() - 1);
        let Err(e) = run(
            Box::new(adapter.clone()),
            Box::new(adapter.clone()),
            Config::default(),
            unclaimed(),
        ) else {
            panic!("ran on a broken port");
        };
        assert_eq!(e.kind(), io::ErrorKind::BrokenPipe);
        let s = adapter.0.lock().unwrap();
        assert_eq!(s.commands[s.commands.len() - 2..], ["OC", "C"]);
        assert!(!s.open);
    }

    /// A frame write cut short, before its first byte, right after its `T` or
    /// one digit before its end, still leaves the channel closed, and puts no other frame on the
    /// bus: the `C` of the close is a hex digit.
    #[test]
    fn a_frame_write_cut_short_still_closes_the_channel() {
        // `T`, 8 digits of identifier, the length and 16 of data.
        for taken in [0, 1, 25] {
            let adapter = Adapter::new(true, &[]);
            let config = Config {
                no_claim: true,
                ..Config::default()
            };
            let handle = adapter.run(config, &unclaimed());
            let lost = handle.lost();
            adapter.0.lock().unwrap().fails_after = Some(taken);
            handle
                .send_frame(RawFrame::new(None, 3, 127250, 0x21, 255, [1u8; 8]))
                .unwrap();
            handle.join();
            assert!(lost.get().is_some_and(|why| why.contains("writing")));
            let s = adapter.0.lock().unwrap();
            assert!(s.sent.is_empty(), "{:?}", s.sent);
            assert_eq!(s.commands, ["C", "C", "S5", "O", "C"]);
            assert!(!s.open);
        }
    }

    #[test]
    fn a_bit_rate_the_adapters_disagree_on_is_refused() {
        let config = Config {
            bitrate: 800_000,
            ..Config::default()
        };
        let adapter = Adapter::default();
        let Err(e) = run(
            Box::new(adapter.clone()),
            Box::new(adapter.clone()),
            config,
            unclaimed(),
        ) else {
            panic!("ran at 800 kbit/s");
        };
        assert_eq!(e.kind(), io::ErrorKind::InvalidInput);
        assert!(adapter.0.lock().unwrap().commands.is_empty());
    }
}
