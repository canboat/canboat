// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! The adapters attached to this computer, known by their USB ids and names.

use std::path::PathBuf;

use nusb::MaybeFuture;

use super::Found;
use crate::io::canalyst::CANALYST_IDS;
use crate::io::ch34x::CH340_IDS;
use crate::io::device::kind::Kind;
use crate::io::gs_usb;
use crate::io::usb::{ACTISENSE_PIDS, FTDI_VID, Selector};

/// An attached USB device.
#[derive(Debug, Clone, Default)]
struct Device {
    ids: (u16, u16),
    manufacturer: String,
    product: String,
    serial: Option<String>,
    /// Where Linux describes it.
    sysfs: Option<PathBuf>,
}

/// A serial port or a network interface, and the USB device it belongs to,
/// where the system tells.
#[derive(Debug, Clone, Default)]
struct Port {
    name: String,
    sysfs: Option<PathBuf>,
}

/// How canboat reaches a USB device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Way {
    /// By its serial port.
    Port,
    /// Directly, as `usb`; by its serial port where there is one.
    PortOrUsb,
    /// Directly only.
    Usb,
}

/// What a USB device is, if canboat knows it.
fn identify(d: &Device) -> Option<(Kind, &'static str, Way)> {
    let named = |name: &str| {
        let name = name.to_ascii_lowercase();
        d.product.to_ascii_lowercase().contains(&name)
            || d.manufacturer.to_ascii_lowercase().contains(&name)
    };
    Some(match d.ids {
        // LAWICEL's id on FTDI's.
        (FTDI_VID, 0xFFA8) => (Kind::Slcan, "LAWICEL CANUSB", Way::PortOrUsb),
        // The others in this range speak NMEA 0183.
        (FTDI_VID, 0xD9AA) => (Kind::NGT1, "Actisense NGT-1", Way::PortOrUsb),
        (FTDI_VID, 0xD9AE) => (Kind::NGT1, "Actisense NGX", Way::PortOrUsb),
        _ if named("NGT-1") => (Kind::NGT1, "Actisense NGT-1", Way::PortOrUsb),
        CANALYST_IDS => (Kind::Canalyst, Kind::Canalyst.describe(), Way::Usb),
        ids if gs_usb::IDS.contains(&ids) => (
            Kind::GsUsb,
            "CAN adapter with candleLight firmware (gs_usb)",
            Way::Usb,
        ),
        ids if gs_usb::SLCAN_IDS.contains(&ids) => (
            Kind::Slcan,
            "CANable or CANtact with SLCAN firmware",
            Way::Port,
        ),
        _ if named("iKonvert") => (Kind::Ikonvert, "Digital Yacht iKonvert", Way::Port),
        _ if named("YDNU") => (Kind::YachtDevices, "Yacht Devices YDNU-02", Way::Port),
        _ if named("MiniPlex") => (Kind::Miniplex, "ShipModul MiniPlex", Way::Port),
        CH340_IDS => (Kind::UsbCanA, "CH340 serial chip", Way::PortOrUsb),
        _ => return None,
    })
}

/// What to know about a kind before opening it.
fn note(kind: Kind) -> Option<&'static str> {
    match kind {
        Kind::UsbCanA => Some(
            "Perhaps a Waveshare USB-CAN-A: the same chip is in many other devices, \
             and canboat did not try.",
        ),
        Kind::Slcan | Kind::GsUsb | Kind::Canalyst => {
            Some("Only connect it to a bus of 250 kbit/s, or give its --bitrate.")
        }
        _ => None,
    }
}

/// The serial ports `d` may be at, and whether the system or its name tells
/// that it is.
fn ports_of<'a>(d: &Device, all: &[Device], ports: &'a [Port]) -> (Vec<&'a str>, bool) {
    let name = |p: &'a Port| p.name.as_str();
    if let Some(at) = &d.sysfs {
        let its = ports.iter().filter(|p| p.sysfs.as_ref() == Some(at));
        return (its.map(name).collect(), true);
    }
    // macOS names a port after the serial number, if there is one.
    let serial = d.serial.as_deref().filter(|s| s.len() > 2);
    let by_serial: Vec<_> = ports
        .iter()
        .map(name)
        .filter(|p| serial.is_some_and(|s| p.contains(s)))
        .collect();
    // Another's serial number may be in the same name.
    let named = |port: &str| {
        let serials = all.iter().filter_map(|o| o.serial.as_deref());
        serials.filter(|s| s.len() > 2 && port.contains(s)).count()
    };
    match &by_serial[..] {
        [] => (ports.iter().map(name).collect(), false),
        [port] if named(port) == 1 => (by_serial, true),
        _ => (by_serial, false),
    }
}

/// How to name `d` over USB among all that is attached; `None` when nothing
/// tells it from another.
fn usb_address(d: &Device, kind: Kind, devices: &[Device]) -> Option<String> {
    let ids = |o: &&Device| o.ids == d.ids;
    // Those that a plain `usb` may mean.
    let candidate = |o: &&Device| match kind {
        Kind::NGT1 => {
            o.ids.0 == FTDI_VID
                && (ACTISENSE_PIDS.contains(&o.ids.1)
                    || o.manufacturer.to_ascii_lowercase().contains("actisense"))
        }
        _ => identify(o).is_some_and(|(k, _, way)| k == kind && way != Way::Port),
    };
    let same_ids: Vec<_> = devices.iter().filter(ids).collect();
    let named = |d: &Device| format!("usb:{:04x}:{:04x}", d.ids.0, d.ids.1);
    if devices.iter().filter(candidate).count() == 1 && candidate(&d) {
        return Some("usb".into());
    }
    if same_ids.len() == 1 {
        return Some(named(d));
    }
    let serial = d.serial.as_ref()?;
    let alike = same_ids.iter().filter(|o| o.serial == d.serial).count();
    let address = format!("{}:{serial}", named(d));
    // A serial number may have what an address cannot.
    let usable = matches!(Selector::parse(&address), Some(Ok(_)));
    (alike == 1 && usable).then_some(address)
}

/// What there is to say about `devices`, of `all` that are attached: those
/// that are not a network interface. With `usb_first` one
/// that canboat can open without its port is, when it is unclear which it has.
fn describe(devices: &[Device], all: &[Device], ports: &[Port], usb_first: bool) -> Vec<Found> {
    let known: Vec<_> = devices
        .iter()
        .filter_map(|d| identify(d).map(|k| (d, k)))
        .collect();
    known
        .iter()
        .map(|&(d, (kind, what, way))| {
            let what = match &d.serial {
                Some(serial) => format!("{what}, serial number {serial}"),
                None => what.to_string(),
            };
            let (ports, sure) = match way {
                Way::Usb => (Vec::new(), true),
                Way::Port | Way::PortOrUsb => ports_of(d, all, ports),
            };
            let (address, unsure) = match (&ports[..], way) {
                ([port, ..], _) if sure => (port.to_string(), None),
                (ports, _)
                    if way == Way::Usb
                        || (way == Way::PortOrUsb && (ports.is_empty() || usb_first)) =>
                {
                    let Some(usb) = usb_address(d, kind, all) else {
                        return Found::unusable(
                            what,
                            "There is another like it, and no serial number to tell them \
                             apart: unplug one.",
                        );
                    };
                    (usb, None)
                }
                ([], _) => {
                    return Found::unusable(what, "It has no serial port: is its driver missing?");
                }
                ([only], _) => (
                    only.to_string(),
                    Some("Its serial port is probably this one, the only one there is.".into()),
                ),
                ([first, ..], _) => (
                    first.to_string(),
                    Some(format!("Its serial port is one of {}.", ports.join(", "))),
                ),
            };
            let notes = [unsure, note(kind).map(String::from)];
            let note = notes.into_iter().flatten().collect::<Vec<_>>().join(" ");
            let found = Found::new(what, kind, address);
            if note.is_empty() {
                found
            } else {
                found.note(note)
            }
        })
        .collect()
}

/// The USB device that the `device` link at `path` belongs to.
#[cfg(target_os = "linux")]
fn usb_device(path: PathBuf) -> Option<PathBuf> {
    let at = path.canonicalize().ok()?;
    at.ancestors()
        .find(|p| p.join("idVendor").is_file())
        .map(PathBuf::from)
}

fn devices() -> Vec<Device> {
    let list = match nusb::list_devices().wait() {
        Ok(list) => list,
        Err(e) => {
            log::warn!("listing USB devices: {e}");
            return Vec::new();
        }
    };
    list.map(|d| {
        log::debug!("USB device {d:?}");
        Device {
            ids: (d.vendor_id(), d.product_id()),
            manufacturer: d.manufacturer_string().unwrap_or_default().into(),
            product: d.product_string().unwrap_or_default().into(),
            serial: d
                .serial_number()
                .filter(|s| !s.is_empty())
                .map(String::from),
            #[cfg(target_os = "linux")]
            sysfs: d.sysfs_path().canonicalize().ok(),
            #[cfg(not(target_os = "linux"))]
            sysfs: None,
        }
    })
    .collect()
}

fn serial_ports() -> Vec<Port> {
    let ports = match serial2::SerialPort::available_ports() {
        Ok(ports) => ports,
        Err(e) => {
            log::warn!("listing serial ports: {e}");
            return Vec::new();
        }
    };
    let mut ports: Vec<Port> = ports
        .into_iter()
        .filter_map(|p| {
            let name = p.to_str()?.to_string();
            // macOS has each port twice; the `tty.` one waits for a modem.
            // And ports that are no device's.
            let other = cfg!(target_os = "macos")
                && (!name.contains("/cu.usb") && !name.contains("/cu.wch"));
            if other {
                return None;
            }
            #[cfg(target_os = "linux")]
            let sysfs = usb_device(
                PathBuf::from("/sys/class/tty")
                    .join(p.file_name()?)
                    .join("device"),
            );
            #[cfg(not(target_os = "linux"))]
            let sysfs = None;
            Some(Port { name, sysfs })
        })
        .collect();
    ports.sort_by(|a, b| a.name.cmp(&b.name));
    log::debug!("serial ports {ports:?}");
    ports
}

/// The CAN interfaces of the system.
#[cfg(target_os = "linux")]
fn can_interfaces() -> Vec<Port> {
    /// `ARPHRD_CAN`.
    const CAN: &str = "280";
    let Ok(dir) = std::fs::read_dir("/sys/class/net") else {
        return Vec::new();
    };
    let mut found: Vec<Port> = dir
        .flatten()
        .filter(|e| std::fs::read_to_string(e.path().join("type")).is_ok_and(|t| t.trim() == CAN))
        .filter_map(|e| {
            Some(Port {
                name: e.file_name().to_str()?.to_string(),
                sysfs: usb_device(e.path().join("device")),
            })
        })
        .collect();
    found.sort_by(|a, b| a.name.cmp(&b.name));
    found
}

#[cfg(not(target_os = "linux"))]
fn can_interfaces() -> Vec<Port> {
    Vec::new()
}

/// The adapters that the system has made an interface of, and the rest of
/// `devices`.
fn describe_interfaces(interfaces: &[Port], devices: &mut Vec<Device>) -> Vec<Found> {
    interfaces
        .iter()
        .map(|i| {
            let of = |d: &Device| d.sysfs.is_some() && d.sysfs == i.sysfs;
            let product = devices
                .iter()
                .find(|&d| of(d))
                .map(|d| format!(" ({})", d.product))
                .filter(|p| p != " ()")
                .unwrap_or_default();
            // The system's driver has it.
            devices.retain(|d| !of(d));
            Found::new(
                format!("SocketCAN interface {}{product}", i.name),
                Kind::SocketCan,
                i.name.as_str(),
            )
        })
        .collect()
}

pub(super) fn find() -> Vec<Found> {
    let all = devices();
    let mut devices = all.clone();
    let mut found = describe_interfaces(&can_interfaces(), &mut devices);
    // On Windows it can only do without a port that has the WinUSB driver.
    found.extend(describe(&devices, &all, &serial_ports(), !cfg!(windows)));
    found.sort();
    found
}

#[cfg(test)]
mod tests {
    use super::*;

    fn device(ids: (u16, u16), product: &str, serial: Option<&str>) -> Device {
        Device {
            ids,
            product: product.into(),
            serial: serial.map(String::from),
            ..Device::default()
        }
    }

    fn port(name: &str) -> Port {
        Port {
            name: name.into(),
            sysfs: None,
        }
    }

    fn addresses(found: &[Found]) -> Vec<(&str, &str)> {
        found
            .iter()
            .filter_map(|f| f.open.as_ref())
            .map(|(name, address)| (name.kind, address.as_str()))
            .collect()
    }

    /// A serial port named after the device's serial number is that
    /// device's; one that canboat can open without is, when it is unclear
    /// which it has.
    #[test]
    fn an_adapter_gets_its_own_port() {
        let devices = [
            device((0x0403, 0xD9AA), "NGT-1", Some("1B0AB")),
            device((0x16D0, 0x117E), "CANable2", Some("2061358F")),
            device((0x046D, 0xC52B), "a mouse", None),
        ];
        let ports = [
            port("/dev/cu.usbmodem2061358F1"),
            port("/dev/cu.usbserial-9"),
        ];
        assert_eq!(
            addresses(&describe(&devices, &devices, &ports, true)),
            [("actisense", "usb"), ("slcan", "/dev/cu.usbmodem2061358F1")]
        );
        // The only port need not be its own.
        assert_eq!(
            addresses(&describe(&devices[..1], &devices, &ports[..1], true)),
            [("actisense", "usb")]
        );
        // Nor does a name with its serial number in it, when two have that.
        let two = [
            port("/dev/cu.usbmodem1B0AB91"),
            port("/dev/cu.usbserial-1B0AB"),
        ];
        assert_eq!(
            addresses(&describe(&devices[..1], &devices, &two, true)),
            [("actisense", "usb")]
        );
        // One that an address cannot have does not name it.
        let odd = ["A:1", "A:2"].map(|s| device((0x1D50, 0x606F), "candleLight", Some(s)));
        assert_eq!(usb_address(&odd[0], Kind::GsUsb, &odd), None);
        // Nor when another device has more of it.
        let devices_alike = [
            device((0x0403, 0xD9AA), "NGT-1", Some("2061358")),
            device((0x16D0, 0x117E), "CANable2", Some("2061358F")),
        ];
        assert_eq!(
            addresses(&describe(
                &devices_alike[..1],
                &devices_alike,
                &ports[..1],
                true
            )),
            [("actisense", "usb")]
        );
        let found = describe(&devices[..1], &devices, &[port("COM3")], false);
        assert_eq!(addresses(&found), [("actisense", "COM3")]);
        assert!(found[0].note.as_deref().unwrap().contains("probably"));
        let found = describe(
            &devices[1..],
            &devices,
            &[port("COM3"), port("COM4")],
            false,
        );
        assert_eq!(addresses(&found), [("slcan", "COM3")]);
        let note = found[0].note.as_deref().unwrap();
        assert!(note.contains("one of COM3, COM4"), "{note}");
        let none = describe(&devices[1..], &devices, &[], true);
        assert!(none[0].open.is_none(), "{none:?}");
    }

    /// Two of a kind are told apart by their serial numbers.
    #[test]
    fn two_adapters_of_a_kind_are_told_apart() {
        let devices = ["A", "B"].map(|s| device((0x1D50, 0x606F), "candleLight", Some(s)));
        assert_eq!(
            addresses(&describe(&devices, &devices, &[], true)),
            [("gs-usb", "usb:1d50:606f:A"), ("gs-usb", "usb:1d50:606f:B")]
        );
        // The driver sees one that is a network interface, too.
        assert_eq!(
            addresses(&describe(&devices[..1], &devices, &[], true)),
            [("gs-usb", "usb:1d50:606f:A")]
        );
        let devices = [None, None].map(|s| device((0x1D50, 0x606F), "candleLight", s));
        assert!(addresses(&describe(&devices, &devices, &[], true)).is_empty());
        // Two alike are still told apart by their ports.
        let devices = ["1-1", "1-2"].map(|at| Device {
            sysfs: Some(at.into()),
            ..device((0x1A86, 0x7523), "USB Serial", None)
        });
        let ports = ["1-1", "1-2"].map(|at| Port {
            name: format!("/dev/ttyUSB{}", &at[2..]),
            sysfs: Some(at.into()),
        });
        assert_eq!(
            addresses(&describe(&devices, &devices, &ports, true)),
            [("usb-can-a", "/dev/ttyUSB1"), ("usb-can-a", "/dev/ttyUSB2")]
        );
        // `usb` would mean either of these, though only one is for canboat.
        let devices = [
            device((0x0403, 0xD9AA), "NGT-1", Some("1")),
            device((0x0403, 0xD9A9), "NDC-4", Some("2")),
        ];
        assert_eq!(
            addresses(&describe(&devices, &devices, &[], true)),
            [("actisense", "usb:0403:d9aa")]
        );
    }

    /// An adapter that Linux drives itself is only there as its interface.
    #[test]
    fn an_interface_takes_the_place_of_its_adapter() {
        let mut adapter = device((0x1D50, 0x606F), "candleLight", Some("A"));
        adapter.sysfs = Some("/sys/devices/usb1/1-1".into());
        let mut devices = vec![adapter, device((0x1D50, 0x606F), "candleLight", Some("B"))];
        let interfaces = [
            Port {
                name: "can0".into(),
                sysfs: Some("/sys/devices/usb1/1-1".into()),
            },
            port("vcan0"),
        ];
        let found = describe_interfaces(&interfaces, &mut devices);
        assert_eq!(
            addresses(&found),
            [("socketcan", "can0"), ("socketcan", "vcan0")]
        );
        assert_eq!(found[0].what, "SocketCAN interface can0 (candleLight)");
        assert_eq!(devices.len(), 1);
    }
}
