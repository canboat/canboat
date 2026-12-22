// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Sync `std::io` adapters for the [`engine`](crate::engine).
//!
//! These types are thin wrappers around `BufRead` / `Read` /
//! `serialport`. They exist so the CLI can read from stdin, files, TCP
//! sockets, or serial ports without each command re-implementing
//! buffering and EOF handling.
//!
//! No tokio. No async. The sans-I/O decoder in the engine is driven
//! directly from these synchronous reads; only the [`device`] runners
//! spawn threads.
//!
//! Feature gating: the `io` feature enables all of this; the `raw`
//! feature alone just the [`device`] runner, the raw links and what opens
//! their ports; the `node` feature alone just the transport-free ISO
//! 11783-5 node pieces ([`address_claim`], [`name`], [`nmea_responder`]).

pub mod address_claim;
#[cfg(feature = "io")]
pub mod analyze;
#[cfg(feature = "raw-usb")]
pub mod canalyst;
#[cfg(feature = "raw-usb")]
pub mod ch34x;
#[cfg(feature = "io")]
pub mod container;
#[cfg(feature = "raw")]
pub mod device;
#[cfg(feature = "raw-usb")]
pub mod gs_usb;
pub mod name;
#[cfg(feature = "raw")]
pub(crate) mod net;
pub mod nmea_responder;
#[cfg(feature = "io")]
pub mod stream;
#[cfg(feature = "raw-usb")]
pub mod usb;

#[cfg(feature = "io")]
pub use stream::{
    BstD0Reader, BstReader, EblReader, EblWriter, FrameReader, FrameWriter, LineFrameReader,
    MxpgnWriter, PlainWriter, TextLineWriter, UsbCanAReader, copy,
};

#[cfg(feature = "io")]
use std::io::BufRead;
#[cfg(feature = "raw")]
use std::io::{self, Read, Write};
#[cfg(feature = "raw")]
use std::time::Duration;

/// Read lines one at a time from a [`BufRead`] source.
///
/// Mirrors what the analyzer binary needs from stdin (or a `.in` test
/// file): a line-by-line iterator that hands out borrowed `&str`s and
/// reuses its internal buffer so per-line allocation stays out of the
/// hot path.
///
/// Lines are returned with any trailing `\r` / `\n` stripped.
///
/// ```text
/// let stdin = std::io::stdin();
/// let mut lr = LineReader::new(stdin.lock());
/// while let Some(line) = lr.next_line().expect("read") {
///     println!("got: {}", line);
/// }
/// ```
#[cfg(feature = "io")]
pub struct LineReader<R: BufRead> {
    reader: R,
    buf: String,
}

#[cfg(feature = "io")]
impl<R: BufRead> LineReader<R> {
    pub fn new(reader: R) -> Self {
        Self {
            reader,
            buf: String::with_capacity(1024),
        }
    }

    /// Read the next line. Returns `Ok(None)` on EOF.
    pub fn next_line(&mut self) -> io::Result<Option<&str>> {
        self.buf.clear();
        let n = self.reader.read_line(&mut self.buf)?;
        if n == 0 {
            return Ok(None);
        }
        // Strip trailing newline / CRLF.
        let trimmed = self.buf.trim_end_matches(['\r', '\n']).len();
        self.buf.truncate(trimmed);
        Ok(Some(&self.buf))
    }
}

/// How long a read of a serial port waits for a byte before it times out,
/// so a reader can poll.
#[cfg(feature = "raw")]
const SERIAL_READ_TIMEOUT: Duration = Duration::from_millis(250);

/// Open a serial port with canboat-typical defaults (8N1, no flow
/// control, a small read timeout so callers can poll without blocking
/// forever).
///
/// `baud` is in bits per second. The Actisense NGT-1 uses 115200;
/// iKonvert uses 230400.
#[cfg(feature = "raw")]
pub fn open_serial(path: &str, baud: u32) -> io::Result<Box<dyn serialport::SerialPort>> {
    serialport::new(path, baud)
        .data_bits(serialport::DataBits::Eight)
        .parity(serialport::Parity::None)
        .stop_bits(serialport::StopBits::One)
        .flow_control(serialport::FlowControl::None)
        .timeout(SERIAL_READ_TIMEOUT)
        .open()
        .map_err(|e| io::Error::other(e.to_string()))
}

/// Have the OS probe an idle TCP connection to a gateway, so one that
/// went away without closing it (rebooted, or lost power) ends the read
/// with an error instead of blocking it for good (canboat#1039): about
/// 25 s after the last byte where the OS lets the probes be tuned.
#[cfg(feature = "raw")]
pub(crate) fn set_tcp_keepalive(stream: &std::net::TcpStream) -> io::Result<()> {
    let keepalive = socket2::TcpKeepalive::new().with_time(Duration::from_secs(10));
    #[cfg(any(
        target_os = "linux",
        target_os = "android",
        target_os = "macos",
        target_os = "ios",
        target_os = "freebsd",
        target_os = "netbsd",
        target_os = "windows",
    ))]
    let keepalive = keepalive
        .with_interval(Duration::from_secs(5))
        .with_retries(3);
    socket2::SockRef::from(stream).set_tcp_keepalive(&keepalive)
}

/// Open a serial port and return an independent `(reader, writer)`
/// pair as `Read`/`Write` trait objects. Mirrors what the
/// `actisense-serial` / `ikonvert-serial` binaries do: open the port
/// once, then `try_clone` the handle so the read and write threads
/// each own an fd-sharing handle without a mutex. Hides
/// `serialport::SerialPort` from callers that just want byte streams.
///
/// With the `usb` feature, a `path` of `usb[:SERIAL]` or
/// `usb:VVVV:PPPP[:SERIAL]` opens an FTDI-based gateway directly over
/// USB instead — see [`usb`].
#[cfg(feature = "raw")]
pub fn open_serial_rw(
    path: &str,
    baud: u32,
) -> io::Result<(Box<dyn Read + Send>, Box<dyn Write + Send>)> {
    #[cfg(feature = "usb")]
    if let Some(selector) = usb::Selector::parse(path) {
        return usb::open_rw(&selector?, baud);
    }
    let read_port = open_serial(path, baud)?;
    let write_port = read_port
        .try_clone()
        .map_err(|e| io::Error::other(format!("cloning serial handle for {path}: {e}")))?;
    Ok((
        Box::new(SerialIo(read_port)),
        Box::new(SerialIo(write_port)),
    ))
}

/// Internal wrapper that adapts `Box<dyn SerialPort>` to a concrete
/// type implementing both `Read` and `Write`.
#[cfg(feature = "raw")]
struct SerialIo(Box<dyn serialport::SerialPort>);

#[cfg(all(feature = "raw", not(windows)))]
impl Read for SerialIo {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.0.read(buf)
    }
}

/// On Windows the reader and the writer share one synchronous handle (the
/// writer's is a duplicate), and Windows runs one request at a time on it:
/// a write waits until the read in progress returns. With a reader that
/// waited in the driver for bytes, a USB-CAN-A behind WCH's CH340 driver
/// sent nothing on a quiet bus: the node could not even claim an address.
/// So the reader only asks the driver for bytes that are already there,
/// and otherwise sleeps a moment with the handle free. (Overlapped I/O,
/// which lets a read and a write be pending at once, would do without the
/// polling; `serialport` does not offer it.)
#[cfg(all(feature = "raw", windows))]
impl Read for SerialIo {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        const POLL: Duration = Duration::from_millis(1);
        if buf.is_empty() {
            return Ok(0);
        }
        let start = std::time::Instant::now();
        loop {
            let waiting = self.0.bytes_to_read().map_err(io::Error::other)? as usize;
            if waiting > 0 {
                let n = buf.len().min(waiting);
                return self.0.read(&mut buf[..n]);
            }
            if start.elapsed() >= SERIAL_READ_TIMEOUT {
                return Err(io::ErrorKind::TimedOut.into());
            }
            std::thread::sleep(POLL);
        }
    }
}

#[cfg(feature = "raw")]
impl Write for SerialIo {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.write(buf)
    }
    fn flush(&mut self) -> io::Result<()> {
        self.0.flush()
    }
}

#[cfg(all(test, feature = "io"))]
mod tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn line_reader_handles_crlf_and_eof() {
        let data = b"first\r\nsecond\nthird".to_vec();
        let mut lr = LineReader::new(Cursor::new(data));
        assert_eq!(lr.next_line().unwrap(), Some("first"));
        assert_eq!(lr.next_line().unwrap(), Some("second"));
        assert_eq!(lr.next_line().unwrap(), Some("third"));
        assert_eq!(lr.next_line().unwrap(), None);
    }
}
