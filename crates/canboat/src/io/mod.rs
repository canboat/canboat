// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Sync `std::io` adapters for the [`engine`](crate::engine).
//!
//! These types are thin wrappers around `BufRead` / `Read` /
//! `serial2`. They exist so the CLI can read from stdin, files, TCP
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
    BstD0Reader, BstReader, EblReader, EblWriter, EbyteReader, FrameReader, FrameWriter,
    LineFrameReader, MxpgnWriter, PlainWriter, TextLineWriter, UsbCanAReader, copy,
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

/// How long a read or a write of a serial port waits before it times out,
/// so a reader can poll.
#[cfg(feature = "raw")]
const SERIAL_TIMEOUT: Duration = Duration::from_millis(250);

/// Open a serial port with canboat-typical defaults (8N1, no flow
/// control, a small read timeout so callers can poll without blocking
/// forever).
///
/// `baud` is in bits per second. The Actisense NGT-1 uses 115200;
/// iKonvert uses 230400.
///
/// The port is this program's alone: a second open fails, so two programs
/// do not each get half of the bytes.
#[cfg(feature = "raw")]
pub fn open_serial(path: &str, baud: u32) -> io::Result<serial2::SerialPort> {
    // Not with serial2's own open, which writes the settings: the port may
    // be in use with others.
    #[cfg(unix)]
    let mut port = claim_serial(path)?;
    // `serial2` adds the prefix itself.
    #[cfg(windows)]
    let mut port = serial2::SerialPort::open(
        path.strip_prefix(r"\\.\").unwrap_or(path),
        serial2::KeepSettings,
    )?;
    let configured = configure_serial(&mut port, baud);
    #[cfg(unix)]
    if configured.is_err() {
        release_serial(&port);
    }
    configured?;
    Ok(port)
}

#[cfg(feature = "raw")]
fn configure_serial(port: &mut serial2::SerialPort, baud: u32) -> io::Result<()> {
    let mut settings = port.get_configuration()?;
    settings.set_raw();
    settings.set_baud_rate(baud)?;
    settings.set_char_size(serial2::CharSize::Bits8);
    settings.set_parity(serial2::Parity::None);
    settings.set_stop_bits(serial2::StopBits::One);
    settings.set_flow_control(serial2::FlowControl::None);
    // Raw mode leaves these as another program set them: receive, and
    // ignore the modem lines, which most gateways do not drive.
    #[cfg(unix)]
    {
        settings.as_termios_mut().c_cflag |= libc::CREAD | libc::CLOCAL;
    }
    // And this one: with fAbortOnError a single damaged byte stops all
    // reads and writes.
    #[cfg(windows)]
    {
        const F_ABORT_ON_ERROR: u32 = 1 << 14;
        settings.as_raw_dbc_mut()._bitfield &= !F_ABORT_ON_ERROR;
    }
    port.set_configuration(&settings)?;
    port.set_read_timeout(SERIAL_TIMEOUT)?;
    port.set_write_timeout(SERIAL_TIMEOUT)?;
    Ok(())
}

/// Open the port, as it is set, and keep others from it. `flock` also stops
/// root, and a program that opened the port at the same moment, if that
/// locks it too.
#[cfg(all(unix, feature = "raw"))]
fn claim_serial(path: &str) -> io::Result<serial2::SerialPort> {
    use std::os::fd::{AsRawFd, OwnedFd};
    use std::os::unix::fs::OpenOptionsExt;
    let file = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NONBLOCK | libc::O_NOCTTY)
        .open(path)?;
    // SAFETY: the fd is open for as long as `file` is.
    if unsafe { libc::flock(file.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } != 0 {
        let e = io::Error::last_os_error();
        return Err(if e.kind() == io::ErrorKind::WouldBlock {
            io::Error::new(
                io::ErrorKind::ResourceBusy,
                "another program has the serial port open",
            )
        } else {
            e
        });
    }
    // SAFETY: as above; TIOCEXCL takes no argument.
    if unsafe { libc::ioctl(file.as_raw_fd(), libc::TIOCEXCL as _) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(OwnedFd::from(file).into())
}

/// Let others open the port again: closing it does not, while another
/// program still has it open.
#[cfg(all(unix, feature = "raw"))]
fn release_serial(port: &serial2::SerialPort) {
    use std::os::fd::AsRawFd;
    // SAFETY: the fd is open for as long as `port` is; TIOCNXCL takes no argument.
    unsafe { libc::ioctl(port.as_raw_fd(), libc::TIOCNXCL as _) };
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
/// pair as `Read`/`Write` trait objects, for a read thread and a write
/// thread. Both share the one port: `serial2` reads and writes through a
/// shared reference, and on Windows it opens the port for overlapped I/O,
/// so a write goes out while a read waits for bytes. (With a synchronous
/// handle Windows runs one request at a time, and a write waited for the
/// read in progress: on a quiet bus, nothing was sent.)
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
    let port = std::sync::Arc::new(SharedPort(open_serial(path, baud)?));
    Ok((Box::new(SerialIo(port.clone())), Box::new(SerialIo(port))))
}

/// A serial port, released once both ends are done with it.
#[cfg(feature = "raw")]
struct SharedPort(serial2::SerialPort);

#[cfg(all(unix, feature = "raw"))]
impl Drop for SharedPort {
    fn drop(&mut self) {
        release_serial(&self.0);
    }
}

/// One end, the reading or the writing one, of a shared serial port.
#[cfg(feature = "raw")]
struct SerialIo(std::sync::Arc<SharedPort>);

#[cfg(feature = "raw")]
impl Read for SerialIo {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.0.0.read(buf)
    }
}

#[cfg(feature = "raw")]
impl Write for SerialIo {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.0.write(buf)
    }
    fn flush(&mut self) -> io::Result<()> {
        self.0.0.flush()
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

    /// A pseudo-terminal: its controlling end, its device end and that one's path.
    #[cfg(all(unix, feature = "raw"))]
    fn pty() -> (std::fs::File, std::fs::File, String) {
        use std::os::fd::FromRawFd;

        let (controller, device) = {
            let (mut c, mut d) = (0, 0);
            // SAFETY: openpty fills in two fds; null name/termios/winsize are allowed.
            let rc = unsafe {
                libc::openpty(
                    &mut c,
                    &mut d,
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                )
            };
            assert_eq!(rc, 0, "openpty: {}", io::Error::last_os_error());
            // SAFETY: both fds are fresh and owned from here on.
            unsafe { (std::fs::File::from_raw_fd(c), std::fs::File::from_raw_fd(d)) }
        };
        let path = std::fs::read_link(format!("/dev/fd/{}", {
            use std::os::fd::AsRawFd;
            device.as_raw_fd()
        }))
        .or_else(|_| {
            // macOS has no /dev/fd links: ask the tty name.
            use std::os::fd::AsRawFd;
            // SAFETY: ttyname returns a static buffer or null.
            let name = unsafe { libc::ttyname(device.as_raw_fd()) };
            assert!(!name.is_null(), "ttyname: {}", io::Error::last_os_error());
            // SAFETY: a NUL-terminated string from ttyname.
            let name = unsafe { std::ffi::CStr::from_ptr(name) };
            Ok::<_, io::Error>(std::path::PathBuf::from(name.to_str().unwrap()))
        })
        .unwrap();
        let path = path.to_str().unwrap().to_owned();
        (controller, device, path)
    }

    /// Two readers would each get part of the bytes.
    #[cfg(all(unix, feature = "raw"))]
    #[test]
    fn a_serial_port_opens_once_at_a_time() {
        let (_controller, _device, path) = pty();
        let (reader, writer) = open_serial_rw(&path, 115_200).unwrap();
        assert!(open_serial_rw(&path, 115_200).is_err());
        drop(reader);
        assert!(open_serial_rw(&path, 115_200).is_err());
        drop(writer);
        open_serial_rw(&path, 115_200).unwrap();
    }

    /// The reader waits for bytes while the writer sends: the write must go
    /// out without waiting for the read (on Windows it did not, canboat#1282).
    #[cfg(all(unix, feature = "raw"))]
    #[test]
    fn a_serial_write_goes_out_while_a_read_waits() {
        use std::time::Instant;

        let (mut controller, device, path) = pty();
        let (mut reader, mut writer) = open_serial_rw(&path, 115_200).unwrap();
        let (timed_out_tx, timed_out) = std::sync::mpsc::channel();
        let reading = std::thread::spawn(move || {
            let mut buf = [0u8; 16];
            loop {
                match reader.read(&mut buf) {
                    Ok(n) => return buf[..n].to_vec(),
                    Err(e) if e.kind() == io::ErrorKind::TimedOut => {
                        let _ = timed_out_tx.send(());
                    }
                    Err(e) => panic!("read: {e}"),
                }
            }
        });
        // One read has waited in vain, so the reader runs and is on its way
        // into the next, which lasts five times this pause.
        timed_out.recv_timeout(Duration::from_secs(5)).unwrap();
        std::thread::sleep(Duration::from_millis(50));
        let start = Instant::now();
        // No flush: on Unix that is tcdrain, which waits for the other end
        // to take the bytes.
        writer.write_all(b"ping").unwrap();
        assert!(
            start.elapsed() < Duration::from_millis(100),
            "the write waited {:?} for the read",
            start.elapsed()
        );
        let mut got = [0u8; 4];
        controller.read_exact(&mut got).unwrap();
        assert_eq!(&got, b"ping");
        controller.write_all(b"pong").unwrap();
        assert_eq!(reading.join().unwrap(), b"pong");
        drop(device);
    }
}
