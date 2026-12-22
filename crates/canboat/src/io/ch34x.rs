// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! WCH CH340 and CH341 USB serial chips opened directly over USB, without
//! an OS serial driver.
//!
//! The Waveshare USB-CAN-A is a CH340 (`1a86:7523`) in front of a CAN
//! controller. Windows and macOS need WCH's driver, or an Apple one that
//! may not work, to give it a serial port. The UART protocol on top of the
//! chip is small: a few vendor control requests set the line up, then plain
//! bytes travel over two bulk endpoints. This module speaks it through
//! `nusb`, sharing the streams of [`super::usb`].
//!
//! It works wherever no driver has the chip in use: on macOS while nothing
//! has its serial port open, on Windows with the WinUSB driver bound to it.
//! Linux's `ch341` driver keeps it; use `/dev/ttyUSB0` there.

use std::io::{self, Read, Write};
use std::time::Duration;

use nusb::MaybeFuture;
use nusb::transfer::{ControlIn, ControlOut, ControlType, Recipient};

use super::usb::{self, Selector};

/// The ids of a CH340 and of the USB-CAN-A.
pub const CH340_IDS: (u16, u16) = (0x1A86, 0x7523);

/// Every chip this module can drive: the CH340 and CH341 as serial chips.
const KNOWN_IDS: [(u16, u16); 3] = [CH340_IDS, (0x1A86, 0x7522), (0x1A86, 0x5523)];

const CONTROL_TIMEOUT: Duration = Duration::from_millis(500);

/// Bulk IN transfers kept queued. The chip has little room of its own: at
/// 2 Mbaud its 32-byte packets come every 0.16 ms.
const READ_TRANSFERS: usize = 32;

// Vendor requests, and the register pairs written with WRITE_REG.
const READ_VERSION: u8 = 0x5F;
const WRITE_REG: u8 = 0x9A;
const SERIAL_INIT: u8 = 0xA1;
const MODEM_CTRL: u8 = 0xA4;
/// Divisor and prescaler.
const REG_BAUD: u16 = 0x1312;
/// Line control.
const REG_LINE: u16 = 0x2518;
/// How long the chip waits for more before it passes on a part-filled
/// packet. One register, so it is named twice.
const REG_WAIT: u16 = 0x2C2C;

/// Receiver and transmitter on, 8 data bits, no parity, 1 stop bit.
const LINE_8N1: u16 = 0xC3;
/// The shortest wait, which WCH's macOS driver sets too. SERIAL_INIT leaves
/// it at 0x0B, where the chip now and then loses a byte that arrives as the
/// wait ends: at 2 Mbaud, 1 USB-CAN-A frame in about 300 was damaged at 0x0B
/// and none of 8800 at 0x01.
const SHORT_WAIT: u16 = 0x0101;
/// DTR and RTS on; the chip takes them inverted.
const DTR_RTS_ON: u16 = !0x60;
/// In the prescaler: pass bytes on at once, not in packets of 32. Chips
/// up to version 0x27 lack it.
const NO_WAIT: u16 = 0x80;

/// The [`REG_BAUD`] value whose speed is nearest to `baud`, and that speed.
///
/// The chip divides 48 MHz by `2^(12 - 3 * prescaler - fine)` and then by a
/// divisor of 2 to 256, or of 9 to 256 when `fine` is set.
fn baud_register(baud: u32) -> io::Result<(u16, u32)> {
    const CLOCK: u32 = 48_000_000;
    check_baud(baud)?;
    // The best so far: register value, its speed as CLOCK / `per`, and how
    // far that is from `baud` as `miss / per`. Comparing the exact
    // fractions, not truncated speeds, keeps the choice right at low speeds
    // where one divisor step is a fraction of a baud.
    let mut best: Option<(u16, u64, u64)> = None;
    for prescaler in (0..=3u16).rev() {
        for fine in 0..=1u16 {
            let shift = 12 - 3 * u32::from(prescaler) - u32::from(fine);
            let least = if fine == 1 { 9 } else { 2 };
            let near = u64::from(CLOCK) / (u64::from(baud) << shift);
            for divisor in [near, near + 1] {
                let divisor = divisor.clamp(least, 256) as u32;
                let per = u64::from(divisor) << shift;
                let miss = u64::from(CLOCK).abs_diff(u64::from(baud) * per);
                if best.is_none_or(|(_, b_per, b_miss)| {
                    u128::from(miss) * u128::from(b_per) < u128::from(b_miss) * u128::from(per)
                }) {
                    let value = ((256 - divisor) as u16) << 8 | fine << 2 | prescaler;
                    best = Some((value, per, miss));
                }
            }
        }
    }
    let (value, per, _) = best.expect("every prescaler gives a speed");
    Ok((value, (u64::from(CLOCK) / per) as u32))
}

/// Refuse a `baud` the chip has no speed near, before anything is opened.
pub fn check_baud(baud: u32) -> io::Result<()> {
    if (46..=3_000_000).contains(&baud) {
        Ok(())
    } else {
        Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("baud rate {baud} is out of range for a CH340"),
        ))
    }
}

/// Refuse a `selector` that names a chip this module cannot drive, without
/// looking at what is attached: that does not change on a retry.
pub fn check(selector: &Selector) -> io::Result<()> {
    let (vid, pid) = selector.ids.unwrap_or(CH340_IDS);
    if KNOWN_IDS.contains(&(vid, pid)) {
        Ok(())
    } else {
        Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("{vid:04x}:{pid:04x} is no CH340 serial chip"),
        ))
    }
}

/// The one attached adapter `selector` names: a plain `usb` is any CH340.
fn find(selector: &Selector) -> io::Result<nusb::DeviceInfo> {
    check(selector)?;
    let (vid, pid) = selector.ids.unwrap_or(CH340_IDS);
    let mut matched: Vec<nusb::DeviceInfo> = nusb::list_devices()
        .wait()
        .map_err(io::Error::other)?
        .filter(|d| (d.vendor_id(), d.product_id()) == (vid, pid))
        .filter(|d| {
            selector
                .serial
                .as_deref()
                .is_none_or(|want| d.serial_number() == Some(want))
        })
        .collect();
    match matched.len() {
        1 => Ok(matched.swap_remove(0)),
        0 => Err(io::Error::new(
            io::ErrorKind::NotFound,
            format!(
                "no CH340 serial chip ({vid:04x}:{pid:04x}) that matches is attached{}",
                usb::NO_DRIVER_HINT
            ),
        )),
        // Most carry no serial number, so nothing tells two apart.
        n => Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("{n} CH340 serial chips match; use the adapter's serial port instead"),
        )),
    }
}

/// What usually has an adapter that cannot be claimed.
fn claim_hint() -> &'static str {
    if cfg!(target_os = "linux") {
        "the ch341 driver has it; use its serial port, such as /dev/ttyUSB0"
    } else {
        "is another program using it or its serial port?"
    }
}

/// Open the CH340 `selector` names at `baud` 8N1 and return an independent
/// `(reader, writer)` pair, like [`super::open_serial_rw`].
pub fn open_rw(
    selector: &Selector,
    baud: u32,
) -> io::Result<(Box<dyn Read + Send>, Box<dyn Write + Send>)> {
    let (speed, actual) = baud_register(baud)?;
    if actual.abs_diff(baud) * 100 > baud * 3 {
        log::warn!("{selector}: {baud} baud is {actual} on the wire");
    }
    let info = find(selector)?;
    usb::check_winusb(&info, "the adapter")?;
    let device = info.open().wait().map_err(io::Error::other)?;
    let interface = device.claim_interface(0).wait().map_err(|e| {
        io::Error::other(format!(
            "claiming the USB interface: {e} ({})",
            claim_hint()
        ))
    })?;

    let failed = |request: u8, e| io::Error::other(format!("CH340 request {request:#04x}: {e}"));
    let version = interface
        .control_in(
            ControlIn {
                control_type: ControlType::Vendor,
                recipient: Recipient::Device,
                request: READ_VERSION,
                value: 0,
                index: 0,
                length: 2,
            },
            CONTROL_TIMEOUT,
        )
        .wait()
        .map_err(|e| failed(READ_VERSION, e))?
        .first()
        .copied()
        .unwrap_or(0);
    let control = |request, value, index| {
        interface
            .control_out(
                ControlOut {
                    control_type: ControlType::Vendor,
                    recipient: Recipient::Device,
                    request,
                    value,
                    index,
                    data: &[],
                },
                CONTROL_TIMEOUT,
            )
            .wait()
            .map_err(|e| failed(request, e))
    };
    let no_wait = if version > 0x27 { NO_WAIT } else { 0 };
    control(SERIAL_INIT, 0, 0)?;
    control(WRITE_REG, REG_BAUD, speed | no_wait)?;
    // Chips before version 0x30 keep line control in other registers, and
    // are 8N1 after SERIAL_INIT; Linux's ch341 driver leaves REG_LINE alone
    // on them too.
    if version >= 0x30 {
        control(WRITE_REG, REG_LINE, LINE_8N1)?;
    }
    control(WRITE_REG, REG_WAIT, SHORT_WAIT)?;
    control(MODEM_CTRL, DTR_RTS_ON, 0)?;

    let pair = usb::streams(interface, 0, READ_TRANSFERS)?;
    log::info!("{selector}: opened a CH340 (version {version:#04x}) at {baud} baud");
    Ok(pair)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn baud_registers() {
        // 48 MHz / 8 / 3, the USB-CAN-A's speed.
        assert_eq!(baud_register(2_000_000).unwrap(), (0xFD03, 2_000_000));
        assert_eq!(baud_register(3_000_000).unwrap(), (0xFE03, 3_000_000));
        assert_eq!(baud_register(115_200).unwrap(), (0xCC03, 115_384));
        // Only the fine clock comes near: 12 MHz / 13.
        assert_eq!(baud_register(921_600).unwrap(), (0xF307, 923_076));
        // Between two divisors, the nearer speed and not the nearer divisor.
        assert_eq!(baud_register(2_450_000).unwrap(), (0xFD03, 2_000_000));
        // Compared before truncation: 48 MHz / 4096 / 255 is 45.96 baud and
        // nearer 46 than / 254, 46.14, though the latter truncates to 46.
        assert_eq!(baud_register(46).unwrap(), (0x0100, 45));
        assert_eq!(baud_register(50).unwrap(), (0x1600, 50));
        assert_eq!(baud_register(300).unwrap(), (0xD900, 300));
        assert!(baud_register(0).is_err());
        assert!(baud_register(3_000_001).is_err());
    }

    #[test]
    fn no_register_value_comes_nearer() {
        // The speed of a register value, as the doc comment describes it.
        let speed = |value: u16| {
            let (prescaler, fine) = (u32::from(value & 3), u32::from(value >> 2 & 1));
            let divisor = 256 - u32::from(value >> 8);
            48e6 / f64::from(divisor << (12 - 3 * prescaler - fine))
        };
        let mut baud = 46;
        while baud <= 3_000_000 {
            let (value, _) = baud_register(baud).unwrap();
            let miss = (speed(value) - f64::from(baud)).abs();
            for prescaler in 0..=3u16 {
                for fine in 0..=1u16 {
                    for divisor in if fine == 1 { 9..=256u16 } else { 2..=256 } {
                        let other = (256 - divisor) << 8 | fine << 2 | prescaler;
                        let other_miss = (speed(other) - f64::from(baud)).abs();
                        assert!(
                            miss <= other_miss + 1e-9,
                            "{baud}: {value:#06x} vs {other:#06x}"
                        );
                    }
                }
            }
            baud += baud / 7 + 1;
        }
    }

    #[test]
    fn another_vendors_device_is_refused() {
        let selector = Selector::parse("usb:0403:6001").unwrap().unwrap();
        let why = find(&selector).unwrap_err();
        assert_eq!(why.kind(), io::ErrorKind::InvalidInput);
    }

    #[test]
    fn every_usual_speed_is_within_one_percent() {
        for baud in [
            1200, 2400, 4800, 9600, 19_200, 38_400, 57_600, 115_200, 230_400, 460_800, 921_600,
            1_000_000, 1_500_000, 2_000_000,
        ] {
            let (_, actual) = baud_register(baud).unwrap();
            assert!(actual.abs_diff(baud) * 100 <= baud, "{baud}: {actual}");
        }
    }
}
