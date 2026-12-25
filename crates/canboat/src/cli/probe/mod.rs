// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! `canboat probe`: which NMEA 2000 gateways and CAN adapters there are, and
//! how to open each.
//!
//! It looks at this computer ([`local`]: USB devices, serial ports,
//! SocketCAN interfaces) and at the network ([`network`]). It only looks:
//! nothing is written to a serial port, an adapter or a gateway's data port,
//! and no setting is read or changed. What a gateway on the network is set to
//! send tells which `--kind` it takes ([`stream`]).

mod local;
mod network;
mod stream;

use std::io::Write;
use std::time::Duration;

use anyhow::Result;

use crate::io::device::kind::{ActisenseFormat, Kind};

#[derive(Debug, clap::Args)]
pub struct Args {
    /// Only look at these gateways on the network, by name or address:
    /// for one that does not announce itself. With a port, only at that one.
    #[arg(value_name = "HOST[:PORT]")]
    hosts: Vec<String>,

    /// How long to wait for answers from the network, in seconds.
    #[arg(long, value_name = "SECONDS", default_value_t = 3,
          value_parser = clap::value_parser!(u64).range(1..=60))]
    timeout: u64,

    /// Only look at this computer's own USB devices, serial ports and
    /// SocketCAN interfaces.
    #[arg(long, conflicts_with = "hosts")]
    no_network: bool,

    /// Write one JSON object per line.
    #[arg(long)]
    json: bool,

    /// Show what is tried.
    #[arg(short, long)]
    verbose: bool,
}

pub const LONG_ABOUT: &str = "\
Find the NMEA 2000 gateways and CAN adapters on this computer and the network,
and show how to open each.

It finds USB adapters by their USB ids and SocketCAN interfaces by name. On the
network it finds what announces itself over mDNS (canboat servers, Actisense
and Yacht Devices gateways), EByte ECAN gateways, a Yacht Devices gateway whose
own Wi-Fi network this computer is on, and what is broadcast over UDP. It does
not try every address of the network: give the name or address of a gateway that
it does not find.

Nothing is written to a serial port, an adapter or a gateway's data port, and no
setting is changed. A gateway that takes few connections has one less while it is
looked at.";

/// Something found.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
struct Found {
    /// What it is, for people.
    what: String,
    /// How canboat opens it, when it can: the options and the address.
    open: Option<(KindName, String)>,
    /// It is only to be read from.
    read_only: bool,
    /// What to know before that.
    note: Option<String>,
}

/// `--kind`, with its `--data-format` for an Actisense gateway.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
struct KindName {
    kind: &'static str,
    data_format: Option<&'static str>,
}

impl From<Kind> for KindName {
    fn from(kind: Kind) -> Self {
        Self {
            kind: kind.name(),
            // The first is the default.
            data_format: kind
                .data_format()
                .filter(|&f| f != ActisenseFormat::NgtActisense)
                .map(ActisenseFormat::name),
        }
    }
}

impl Found {
    fn new(what: impl Into<String>, kind: Kind, address: impl Into<String>) -> Self {
        Self {
            what: what.into(),
            open: Some((kind.into(), address.into())),
            read_only: false,
            note: None,
        }
    }

    /// Found, but not to be opened.
    fn unusable(what: impl Into<String>, note: impl Into<String>) -> Self {
        Self {
            what: what.into(),
            open: None,
            read_only: false,
            note: Some(note.into()),
        }
    }

    fn read_only(self) -> Self {
        Self {
            read_only: true,
            ..self
        }
    }

    fn note(self, note: impl Into<String>) -> Self {
        Self {
            note: Some(note.into()),
            ..self
        }
    }

    fn maybe_note(self, note: Option<&str>) -> Self {
        match note {
            Some(note) => self.note(note),
            None => self,
        }
    }

    fn write_text(&self, out: &mut dyn Write) -> Result<()> {
        writeln!(out, "{}", printable(&self.what))?;
        if let Some((name, address)) = &self.open {
            write!(out, "    canboat interface --kind {}", name.kind)?;
            if let Some(format) = name.data_format {
                write!(out, " --data-format {format}")?;
            }
            if self.read_only {
                write!(out, " --read-only")?;
            }
            match argument(address) {
                // Not an option, whatever it is called.
                Some(arg) if address.starts_with('-') => writeln!(out, " -- {arg}")?,
                Some(arg) => writeln!(out, " {arg}")?,
                None => writeln!(out, " ADDRESS\n    ADDRESS is {}", printable(address))?,
            }
        }
        if let Some(note) = &self.note {
            writeln!(out, "    {}", printable(note))?;
        }
        Ok(())
    }

    fn write_json(&self, out: &mut dyn Write) -> Result<()> {
        let mut o = serde_json::Map::new();
        o.insert("description".into(), self.what.as_str().into());
        if let Some((name, address)) = &self.open {
            o.insert("kind".into(), name.kind.into());
            if let Some(format) = name.data_format {
                o.insert("dataFormat".into(), format.into());
            }
            o.insert("address".into(), address.as_str().into());
            if self.read_only {
                o.insert("readOnly".into(), true.into());
            }
        }
        if let Some(note) = &self.note {
            o.insert("note".into(), note.as_str().into());
        }
        writeln!(out, "{}", serde_json::Value::Object(o))?;
        Ok(())
    }
}

/// `address` as an argument in any shell, in quotes if it needs them. `None`
/// when a shell may take it for more: it can have a name in it that somebody
/// else chose.
fn argument(address: &str) -> Option<String> {
    let plain = |c: char| c.is_ascii_alphanumeric() || "/:._-".contains(c);
    if address.chars().all(plain) {
        Some(address.into())
    } else if address.chars().all(|c| plain(c) || " +,=@()".contains(c)) {
        Some(format!("\"{address}\""))
    } else {
        None
    }
}

/// `text` without what a terminal would act on.
fn printable(text: &str) -> String {
    text.replace(char::is_control, "\u{FFFD}")
}

pub fn run(args: Args) -> Result<()> {
    let level = if args.verbose {
        "debug,nusb=info,mdns_sd=info"
    } else {
        "warn,mdns_sd=error"
    };
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or(level)).init();
    let timeout = Duration::from_secs(args.timeout);
    let found = if args.hosts.is_empty() {
        let mut found = local::find();
        if !args.no_network {
            found.extend(network::find(timeout));
        }
        found
    } else {
        network::find_at(&args.hosts, timeout)?
    };
    let mut out = std::io::stdout().lock();
    for f in &found {
        if args.json {
            f.write_json(&mut out)?;
        } else {
            f.write_text(&mut out)?;
        }
    }
    if found.is_empty() {
        eprintln!(
            "Nothing found.{}",
            if args.hosts.is_empty() && !args.no_network {
                " For a gateway on the network, try its name or address: canboat probe HOST"
            } else {
                ""
            }
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn text(found: &Found) -> String {
        let mut out = Vec::new();
        found.write_text(&mut out).unwrap();
        String::from_utf8(out).unwrap()
    }

    #[test]
    fn it_says_how_to_open_what_it_found() {
        assert_eq!(
            text(&Found::new("Actisense NGT-1", Kind::NGT1, "/dev/ttyUSB0")),
            "Actisense NGT-1\n    canboat interface --kind actisense /dev/ttyUSB0\n"
        );
        let w2k = Found::new(
            "Actisense W2K",
            Kind::Actisense(ActisenseFormat::N2kAscii),
            "tcp://192.0.2.1:60002",
        )
        .note("Careful.");
        assert_eq!(
            text(&w2k),
            "Actisense W2K\n    canboat interface --kind actisense --data-format n2k-ascii \
             tcp://192.0.2.1:60002\n    Careful.\n"
        );
        assert_eq!(
            text(&Found::new("Server", Kind::Plain, "tcp://192.0.2.1").read_only()),
            "Server\n    canboat interface --kind plain --read-only tcp://192.0.2.1\n"
        );
        assert_eq!(
            text(&Found::new("CAN", Kind::SocketCan, "--help")),
            "CAN\n    canboat interface --kind socketcan -- --help\n"
        );
        assert_eq!(
            text(&Found::new("CAN", Kind::SocketCan, "-can@0")),
            "CAN\n    canboat interface --kind socketcan -- \"-can@0\"\n"
        );
        // A name that is a command stays out of ours.
        assert_eq!(
            text(&Found::new("An\x1b[2J", Kind::GsUsb, "usb:$(id)")),
            "An\u{FFFD}[2J\n    canboat interface --kind gs-usb ADDRESS\n    \
             ADDRESS is usb:$(id)\n"
        );
        assert_eq!(argument("usb:A 1").as_deref(), Some("\"usb:A 1\""));
        let mut json = Vec::new();
        w2k.write_json(&mut json).unwrap();
        assert_eq!(
            String::from_utf8(json).unwrap(),
            "{\"description\":\"Actisense W2K\",\"kind\":\"actisense\",\
             \"dataFormat\":\"n2k-ascii\",\"address\":\"tcp://192.0.2.1:60002\",\
             \"note\":\"Careful.\"}\n"
        );
    }
}
