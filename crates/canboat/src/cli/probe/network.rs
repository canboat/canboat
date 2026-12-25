// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! The gateways on the network: those that announce themselves over mDNS or
//! answer EByte's discovery, a Yacht Devices gateway that is this computer's
//! access point, and what is broadcast over UDP. What a gateway sends on its
//! data ports then tells how to open it.

use std::collections::{BTreeMap, BTreeSet};
use std::io::{self, Read, Write};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, TcpStream, ToSocketAddrs, UdpSocket};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};

use super::Found;
use super::stream::{Listener, Stream};
use crate::io::device::kind::{ActisenseFormat, Kind, Transport};

/// The data ports of a Yacht Devices gateway, as it comes.
const YACHT_DEVICES_PORTS: &[u16] = &[1456, 1457, 1458];
/// Those of an Actisense W2K or PRO-NDC-1E2K, and the W2K-2's CANDIRECT.
const ACTISENSE_PORTS: &[u16] = &[60001, 60002, 60003, 20000];
/// CAN1 and CAN2 of an EByte gateway.
const EBYTE_PORTS: &[u16] = &[8881, 8882];
/// Those other gateways use: NavLink2, N2K IP gateways, an NGT-1 behind a
/// serial server, Maretron, SeaSmart, MiniPlex.
const OTHER_PORTS: &[u16] = &[2000, 2599, 6001, MARETRON_PORT, 10001, 10110];
/// A Maretron IPG sends nothing before the client does.
const MARETRON_PORT: u16 = 6543;

/// How many hosts are looked at, and how many ports of each: all at once.
const MAX_HOSTS: usize = 32;
const MAX_PORTS: usize = 24;

/// The ports gateways send UDP to, broadcast or to this computer.
const UDP_PORTS: &[u16] = &[1456, 1457, 1458, 2000, 2002, 10110, 60002];

/// The address of a Yacht Devices gateway in its own Wi-Fi network.
const YACHT_DEVICES_AP: Ipv4Addr = Ipv4Addr::new(192, 168, 4, 1);

const CONNECT_TIMEOUT: Duration = Duration::from_millis(1500);
/// How long a data port has to tell what it is: a bus with any device on it
/// has a heartbeat a second, and some streams are known by two records.
const LISTEN: Duration = Duration::from_millis(2500);

/// EByte's discovery: see `doc/ebyte-ecan.md`.
const EBYTE_ASK: &[u8] = b"www.cdebyte.comwww.cdebyte.com";
const EBYTE_ASK_PORT: u16 = 1901;
const EBYTE_ANSWER_PORT: u16 = 1902;
const EBYTE_NAME: &str = "EByte device";

/// A host that may be a gateway.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
struct Host {
    /// What it is, as far as known.
    name: String,
    /// Its data ports, or those worth a look.
    ports: BTreeSet<u16>,
    /// It is known to be a gateway, also when no port tells.
    certain: bool,
    /// Only these ports are to be looked at.
    only: bool,
}

type Hosts = BTreeMap<Ipv4Addr, Host>;

/// Add what was found out about the host at `address`, if there is room.
fn add(hosts: &mut Hosts, address: Ipv4Addr, host: Host) {
    if hosts.len() >= MAX_HOSTS && !hosts.contains_key(&address) {
        log::warn!("more than {MAX_HOSTS} gateways: not looking at {address}");
        return;
    }
    let known = hosts.entry(address).or_default();
    if known.name.is_empty() || (host.certain && !known.certain) {
        known.name = host.name;
    }
    known.certain |= host.certain;
    for port in host.ports {
        if known.ports.len() < MAX_PORTS {
            known.ports.insert(port);
        }
    }
}

/// A service announced over mDNS.
#[derive(Debug, Clone, Default)]
#[cfg_attr(not(feature = "mdns"), allow(dead_code))]
struct Service {
    kind: &'static str,
    /// The instance's name, and the host's without `.local.`.
    name: String,
    host: String,
    address: Option<Ipv4Addr>,
    port: u16,
    txt: Vec<(String, String)>,
}

const CANBOAT: &str = "_canboat._tcp.local.";
const ACTISENSE: &str = "_bst._tcp.local.";
const WEB: &str = "_http._tcp.local.";
const NMEA0183: &str = "_nmea-0183._tcp.local.";

/// The data ports that an Actisense gateway announces: `ds4` is
/// `CANDIRECT,tcp,nmea-0183,20000`.
fn announced_ports(txt: &[(String, String)]) -> impl Iterator<Item = u16> {
    txt.iter()
        .filter(|(key, _)| key.starts_with("ds"))
        .filter_map(|(_, value)| {
            let mut fields = value.split(',').skip(1);
            (fields.next()? == "tcp").then_some(())?;
            fields.nth(1)?.trim().parse().ok()
        })
}

/// The host that `service` is of, if it may be a gateway. A web server is
/// one of many, so its name has to tell.
fn host_of(service: &Service) -> Option<Host> {
    let ports = |ports: &[u16]| ports.iter().copied().collect::<BTreeSet<_>>();
    let host = service.host.to_ascii_lowercase();
    match service.kind {
        ACTISENSE => Some(Host {
            name: format!("Actisense gateway {}", service.name),
            ports: ACTISENSE_PORTS
                .iter()
                .copied()
                .chain(announced_ports(&service.txt))
                .collect(),
            certain: true,
            ..Host::default()
        }),
        WEB if ["yden", "ydwg", "ydnr"].iter().any(|n| host.starts_with(n)) => Some(Host {
            name: format!("Yacht Devices gateway {}", service.host),
            ports: ports(YACHT_DEVICES_PORTS),
            certain: true,
            ..Host::default()
        }),
        WEB if ["w2k", "pro-ndc"].iter().any(|n| host.starts_with(n)) => Some(Host {
            name: format!("Actisense gateway {}", service.host),
            ports: ports(ACTISENSE_PORTS),
            certain: true,
            ..Host::default()
        }),
        WEB if [
            "navlink", "ikonvert", "miniplex", "seasmart", "ipg", "ecan", "n2k",
        ]
        .iter()
        .any(|n| host.contains(n)) =>
        {
            Some(Host {
                name: service.host.clone(),
                ports: ports(OTHER_PORTS)
                    .into_iter()
                    .chain(ports(EBYTE_PORTS))
                    .collect(),
                certain: false,
                ..Host::default()
            })
        }
        NMEA0183 => Some(Host {
            name: service.name.clone(),
            ports: ports(&[service.port]),
            certain: false,
            ..Host::default()
        }),
        _ => None,
    }
}

/// A canboat server: its raw port, which another canboat reads.
fn server(service: &Service) -> Option<Found> {
    let address = service.address?;
    let key = |name: &str| {
        let found = service.txt.iter().find(|(key, _)| key == name);
        found.map(|(_, value)| value.as_str())
    };
    let what = format!(
        "canboat server {:?}{}",
        service.name,
        key("version").map_or(String::new(), |v| format!(", version {v}"))
    );
    let raw = key("raw").and_then(|port| port.parse::<u16>().ok());
    Some(match raw {
        Some(port) => Found::new(what, Kind::Plain, format!("tcp://{address}:{port}"))
            .read_only()
            .note("Its raw port, to read from."),
        None => Found::unusable(
            what,
            format!(
                "It serves no raw data; see port {} at {address}.",
                service.port
            ),
        ),
    })
}

/// What announces itself over mDNS within `timeout`.
#[cfg(feature = "mdns")]
fn browse(timeout: Duration) -> Vec<Service> {
    let daemon = match mdns_sd::ServiceDaemon::new() {
        Ok(daemon) => daemon,
        Err(e) => {
            log::warn!("mDNS: {e}");
            return Vec::new();
        }
    };
    let until = Instant::now() + timeout;
    let browsing: Vec<_> = [CANBOAT, ACTISENSE, WEB, NMEA0183]
        .into_iter()
        .filter_map(|kind| match daemon.browse(kind) {
            Ok(events) => Some((kind, events)),
            Err(e) => {
                log::warn!("mDNS: browsing {kind}: {e}");
                None
            }
        })
        .collect();
    // An instance is told of again with each address that is learnt.
    let mut found = BTreeMap::new();
    for (kind, events) in browsing {
        while let Ok(event) = events.recv_timeout(until.saturating_duration_since(Instant::now())) {
            let mdns_sd::ServiceEvent::ServiceResolved(s) = event else {
                continue;
            };
            let address = s.addresses.iter().find_map(|a| match a.to_ip_addr() {
                IpAddr::V4(a) if !a.is_loopback() => Some(a),
                _ => None,
            });
            let service = Service {
                kind,
                name: instance(&s.fullname, kind),
                host: s
                    .host
                    .trim_end_matches('.')
                    .trim_end_matches(".local")
                    .into(),
                address,
                port: s.port,
                txt: s
                    .txt_properties
                    .iter()
                    .map(|p| (p.key().to_string(), p.val_str().to_string()))
                    .collect(),
            };
            log::debug!("mDNS: {service:?}");
            if address.is_some() {
                found.insert(s.fullname.clone(), service);
            }
        }
    }
    if let Ok(done) = daemon.shutdown() {
        let _ = done.recv_timeout(Duration::from_secs(1));
    }
    found.into_values().collect()
}

#[cfg(not(feature = "mdns"))]
fn browse(_timeout: Duration) -> Vec<Service> {
    log::warn!("canboat was built without the `mdns` feature, which finds most gateways");
    Vec::new()
}

/// The name in `fullname`, the instance's of a service of `kind`.
#[cfg(feature = "mdns")]
fn instance(fullname: &str, kind: &str) -> String {
    let name = fullname.strip_suffix(kind).unwrap_or(fullname);
    name.trim_end_matches('.').replace('\\', "")
}

/// This computer's IPv4 networks.
fn networks() -> Vec<if_addrs::Ifv4Addr> {
    let interfaces = if_addrs::get_if_addrs().unwrap_or_else(|e| {
        log::warn!("listing network interfaces: {e}");
        Vec::new()
    });
    interfaces
        .into_iter()
        .filter(|i| !i.is_loopback())
        .filter_map(|i| match i.addr {
            if_addrs::IfAddr::V4(a) => Some(a),
            _ => None,
        })
        .collect()
}

/// The MAC address in an EByte gateway's answer to its discovery.
fn ebyte_mac(answer: &[u8]) -> Option<String> {
    let mac = answer.strip_prefix(&[0xFD, 0x06])?.get(..6)?;
    let hex: Vec<String> = mac.iter().map(|b| format!("{b:02x}")).collect();
    Some(hex.join(":"))
}

/// The EByte devices that answer when asked at `addresses`.
fn ebyte_discover(addresses: &[Ipv4Addr], timeout: Duration) -> io::Result<Hosts> {
    // It answers to this port, whatever port asked, and to broadcast.
    let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, EBYTE_ANSWER_PORT))?;
    socket.set_broadcast(true)?;
    for address in addresses {
        if let Err(e) = socket.send_to(EBYTE_ASK, (*address, EBYTE_ASK_PORT)) {
            log::debug!("EByte discovery to {address}: {e}");
        }
    }
    let mut hosts = Hosts::new();
    let until = Instant::now() + timeout;
    let mut buf = [0; 2048];
    loop {
        let left = until.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Ok(hosts);
        }
        socket.set_read_timeout(Some(left))?;
        let (n, from) = match socket.recv_from(&mut buf) {
            Ok(got) => got,
            // Windows reports an unreachable port here.
            Err(e) if e.kind() == io::ErrorKind::ConnectionReset => continue,
            Err(_) => return Ok(hosts),
        };
        let IpAddr::V4(from) = from.ip() else {
            continue;
        };
        if let Some(mac) = ebyte_mac(&buf[..n]) {
            let host = Host {
                name: format!("{EBYTE_NAME} {mac}"),
                ports: EBYTE_PORTS.iter().copied().collect(),
                certain: true,
                ..Host::default()
            };
            add(&mut hosts, from, host);
        }
    }
}

/// What is sent to the UDP ports that gateways use, by port and sender.
fn listen_udp(timeout: Duration) -> Vec<(u16, IpAddr, Stream)> {
    let listeners: Vec<_> = UDP_PORTS
        .iter()
        .map(|&port| {
            thread::spawn(move || {
                let mut got: BTreeMap<IpAddr, Listener> = BTreeMap::new();
                let socket = match UdpSocket::bind((Ipv4Addr::UNSPECIFIED, port)) {
                    Ok(socket) => socket,
                    Err(e) => {
                        log::debug!("listening on UDP port {port}: {e}");
                        return Vec::new();
                    }
                };
                let until = Instant::now() + timeout;
                let mut buf = [0; 2048];
                loop {
                    let left = until.saturating_duration_since(Instant::now());
                    if left.is_zero() || socket.set_read_timeout(Some(left)).is_err() {
                        break;
                    }
                    let Ok((n, from)) = socket.recv_from(&mut buf) else {
                        break;
                    };
                    if got.len() >= MAX_HOSTS && !got.contains_key(&from.ip()) {
                        continue;
                    }
                    got.entry(from.ip()).or_default().push(&buf[..n]);
                }
                got.into_iter()
                    .filter_map(|(from, l)| Some((port, from, l.stream()?)))
                    .collect()
            })
        })
        .collect();
    listeners
        .into_iter()
        .flat_map(|l| l.join().unwrap_or_default())
        .collect()
}

/// The model a Yacht Devices gateway's web server gives, such as `YDEN03`.
fn yacht_devices_model(address: Ipv4Addr) -> Option<String> {
    let mut stream = TcpStream::connect_timeout(&(address, 80).into(), CONNECT_TIMEOUT).ok()?;
    stream.set_write_timeout(Some(LISTEN)).ok()?;
    stream
        .write_all(format!("GET / HTTP/1.0\r\nHost: {address}\r\n\r\n").as_bytes())
        .ok()?;
    let mut head = Vec::new();
    read_until(&mut stream, |got| {
        head.extend_from_slice(got);
        head.len() >= 1024 || head.windows(4).any(|w| w == b"\r\n\r\n")
    });
    model_in(&head)
}

fn model_in(head: &[u8]) -> Option<String> {
    let head = String::from_utf8_lossy(head);
    let model = head
        .lines()
        .take_while(|l| !l.is_empty())
        .filter_map(|l| l.split_once(':'))
        .find(|(name, _)| name.eq_ignore_ascii_case("server"))?
        .1
        .trim();
    model.starts_with("YD").then(|| model.to_string())
}

/// What a data port did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Port {
    Closed,
    /// Open, but nothing came.
    Silent,
    Sends(Stream),
}

/// Give what comes from `stream` to `enough` until that says so, for
/// [`LISTEN`] at most.
fn read_until(stream: &mut TcpStream, mut enough: impl FnMut(&[u8]) -> bool) {
    let until = Instant::now() + LISTEN;
    let mut buf = [0; 2048];
    loop {
        let left = until.saturating_duration_since(Instant::now());
        if left.is_zero() || stream.set_read_timeout(Some(left)).is_err() {
            break;
        }
        match stream.read(&mut buf) {
            Ok(0) => break,
            Ok(n) if enough(&buf[..n]) => break,
            Ok(_) => {}
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            Err(_) => break,
        }
    }
}

/// Listen to a TCP port for a moment. Nothing is sent to it.
fn look(address: SocketAddr) -> Port {
    let mut stream = match TcpStream::connect_timeout(&address, CONNECT_TIMEOUT) {
        Ok(stream) => stream,
        Err(e) => {
            log::debug!("{address}: {e}");
            return Port::Closed;
        }
    };
    let mut listener = Listener::default();
    read_until(&mut stream, |got| listener.push(got));
    let port = listener.stream().map_or(Port::Silent, Port::Sends);
    log::debug!("{address}: {port:?}");
    port
}

/// Whether what `host` sends at `port` is an Actisense gateway's.
fn is_actisense(host: &Host, port: u16) -> bool {
    host.name.starts_with("Actisense") || (host.name.is_empty() && ACTISENSE_PORTS.contains(&port))
}

/// Whether `host` answered EByte's discovery.
fn is_ebyte(host: &Host) -> bool {
    host.name.starts_with(EBYTE_NAME)
}

/// `kind`, as an Actisense gateway means it: the same lines and sentences
/// come from others.
fn actisense_kind(kind: Kind) -> Kind {
    match kind {
        Kind::YachtDevices => Kind::Actisense(ActisenseFormat::RawAscii),
        Kind::Miniplex => Kind::Actisense(ActisenseFormat::Mxpgn),
        kind => kind,
    }
}

/// `$MXPGN` does not say in what order its data is, nor does the port, when
/// `host` is not known.
fn mxpgn_note(host: &Host, kind: Kind) -> Option<&'static str> {
    match kind {
        Kind::Miniplex if !host.name.to_ascii_lowercase().contains("miniplex") => Some(
            "If it is an Actisense gateway: --kind actisense --data-format mxpgn, as that has \
             the data of these sentences in another order.",
        ),
        Kind::Actisense(ActisenseFormat::Mxpgn) if host.name.is_empty() => Some(
            "If it is a MiniPlex: --kind miniplex, as that has the data of these sentences in \
             another order.",
        ),
        _ => None,
    }
}

/// Whether to take `kind` rather than another that the same gateway has.
/// An NGT-1's format makes canboat set the gateway's operating mode, which
/// the others do not need.
fn rank(kind: Kind) -> u8 {
    match kind {
        Kind::NGT1 => 2,
        Kind::Actisense(ActisenseFormat::Mxpgn) => 1,
        _ => 0,
    }
}

/// What the `ports` of a host at `address` tell. `asked` for by the user:
/// then also what is of no use.
fn describe(address: Ipv4Addr, host: &Host, ports: &[(u16, Port)], asked: bool) -> Vec<Found> {
    let at = |port: u16| format!("tcp://{address}:{port}");
    let named = |port: u16, kind: Kind| {
        if is_actisense(host, port) && host.name.is_empty() {
            format!("Actisense gateway at {address}")
        } else if host.name.is_empty() {
            format!("Gateway at {address}: {}", kind.describe())
        } else {
            format!("{} at {address}", host.name)
        }
    };
    let mut usable: Vec<(u16, Kind)> = ports
        .iter()
        .filter_map(|&(port, state)| match state {
            Port::Sends(Stream::Kind(kind)) => {
                let actisense = is_actisense(host, port);
                Some((
                    port,
                    if actisense {
                        actisense_kind(kind)
                    } else {
                        kind
                    },
                ))
            }
            _ => None,
        })
        .collect();
    usable.sort_by_key(|&(port, kind)| (rank(kind), port));
    let mut found: Vec<Found> = usable
        .iter()
        .map(|&(port, kind)| {
            Found::new(named(port, kind), kind, at(port)).maybe_note(mxpgn_note(host, kind))
        })
        .collect();
    for &(port, state) in ports {
        let what = || {
            if host.name.is_empty() {
                format!("Port {port} at {address}")
            } else {
                format!("{} at {address}, port {port}", host.name)
            }
        };
        match state {
            Port::Sends(Stream::EbyteFull) => found.push(
                Found::new(what(), Kind::Ebyte, at(port))
                    .note("It has no room for another client now."),
            ),
            Port::Silent if port == MARETRON_PORT => found.push(
                Found::new(what(), Kind::Maretron, at(port))
                    .note("Perhaps a Maretron IPG100: that says nothing before canboat does."),
            ),
            Port::Silent if EBYTE_PORTS.contains(&port) && is_ebyte(host) => found.push(
                Found::new(what(), Kind::Ebyte, at(port))
                    .note("It sent nothing: is there traffic on its CAN bus?"),
            ),
            Port::Silent if asked => {
                found.push(Found::unusable(what(), "It is open, but sent nothing."));
            }
            Port::Sends(Stream::Nmea0183) if asked => found.push(Found::unusable(
                what(),
                "It sends NMEA 0183 without NMEA 2000 in it: set it to a format canboat reads.",
            )),
            Port::Sends(Stream::Unknown) if asked => found.push(Found::unusable(
                what(),
                "It sends something that canboat does not know.",
            )),
            _ => {}
        }
    }
    if found.is_empty() && (host.certain || asked) {
        let what = if host.name.is_empty() {
            address.to_string()
        } else {
            format!("{} at {address}", host.name)
        };
        let note = if is_ebyte(host) {
            "No CAN data here. An ECAN-W01 answers on its Ethernet port, but passes CAN data \
             over Wi-Fi only: give its Wi-Fi address."
        } else if ports.len() == 1 {
            "No connection to that port."
        } else {
            "None of its usual data ports sends NMEA 2000: see its own settings, \
             and give the port if it has another."
        };
        found.push(Found::unusable(what, note));
    }
    found
}

/// Look at the ports of all `hosts` at once.
fn look_at(hosts: Hosts, asked: bool) -> Vec<Found> {
    let (tx, rx) = mpsc::channel();
    for (address, mut host) in hosts {
        let tx = tx.clone();
        thread::spawn(move || {
            if !host.only
                && host.ports.contains(&YACHT_DEVICES_PORTS[0])
                && let Some(model) = yacht_devices_model(address)
            {
                host.name = format!("Yacht Devices {model}");
                host.certain = true;
            }
            let looks: Vec<_> = host
                .ports
                .iter()
                .map(|&port| (port, thread::spawn(move || look((address, port).into()))))
                .collect();
            let ports: Vec<(u16, Port)> = looks
                .into_iter()
                .map(|(port, look)| (port, look.join().unwrap_or(Port::Closed)))
                .collect();
            let _ = tx.send((address, describe(address, &host, &ports, asked)));
        });
    }
    drop(tx);
    let found: BTreeMap<Ipv4Addr, Vec<Found>> = rx.iter().collect();
    found.into_values().flatten().collect()
}

/// What is there to be found within `timeout`, and a moment more to look at
/// it.
pub(super) fn find(timeout: Duration) -> Vec<Found> {
    let networks = networks();
    let mut ask = vec![Ipv4Addr::BROADCAST];
    // That only goes out on one interface.
    ask.extend(networks.iter().filter_map(|n| n.broadcast));
    let mdns = thread::spawn(move || browse(timeout));
    let udp = thread::spawn(move || listen_udp(timeout));
    let mut hosts = ebyte_discover(&ask, timeout).unwrap_or_else(|e| {
        log::warn!("not looking for EByte gateways: UDP port {EBYTE_ANSWER_PORT}: {e}");
        Hosts::new()
    });
    let mut found = Vec::new();
    for service in mdns.join().unwrap_or_default() {
        if service.kind == CANBOAT {
            found.extend(server(&service));
        } else if let (Some(address), Some(host)) = (service.address, host_of(&service)) {
            add(&mut hosts, address, host);
        }
    }
    let own_network = |n: &if_addrs::Ifv4Addr| {
        let mask = u32::from(n.netmask);
        n.ip != YACHT_DEVICES_AP && u32::from(n.ip) & mask == u32::from(YACHT_DEVICES_AP) & mask
    };
    if !hosts.contains_key(&YACHT_DEVICES_AP)
        && networks.iter().any(own_network)
        && yacht_devices_model(YACHT_DEVICES_AP).is_some()
    {
        let host = Host {
            ports: YACHT_DEVICES_PORTS.iter().copied().collect(),
            certain: true,
            ..Host::default()
        };
        add(&mut hosts, YACHT_DEVICES_AP, host);
    }
    let sent = udp.join().unwrap_or_default();
    found.extend(sent.iter().filter_map(|s| describe_udp(s, &hosts)));
    found.extend(look_at(hosts, false));
    found
}

/// What came over UDP, as it is meant by the one of `hosts` that sent it.
fn describe_udp(&(port, from, stream): &(u16, IpAddr, Stream), hosts: &Hosts) -> Option<Found> {
    let Stream::Kind(kind) = stream else {
        return None;
    };
    let unknown = Host::default();
    let host = match from {
        IpAddr::V4(from) => hosts.get(&from).unwrap_or(&unknown),
        IpAddr::V6(_) => &unknown,
    };
    let kind = if is_actisense(host, port) {
        actisense_kind(kind)
    } else {
        kind
    };
    let what = format!("UDP from {from}: {}", kind.describe());
    let udp = |t: &Transport| matches!(t, Transport::Udp { .. });
    if !kind.transports().iter().any(udp) {
        return Some(Found::unusable(
            what,
            format!("canboat does not read this over UDP; it comes to port {port}."),
        ));
    }
    let found = Found::new(what, kind, format!("udp://{port}")).read_only();
    let mut note = "This reads what all send to that port.".to_string();
    if let Some(more) = mxpgn_note(host, kind) {
        note = format!("{note} {more}");
    }
    Some(found.note(note))
}

/// The address and the port, if any, that `host` names.
fn resolve(host: &str) -> Result<(Ipv4Addr, Option<u16>)> {
    let host = host.strip_prefix("tcp://").unwrap_or(host);
    let (name, port) = match host.rsplit_once(':') {
        Some((name, port)) => {
            let port = port
                .parse()
                .with_context(|| format!("{host}: {port:?} is no port number"))?;
            (name, Some(port))
        }
        None => (host, None),
    };
    let addresses = (name, port.unwrap_or(0))
        .to_socket_addrs()
        .with_context(|| format!("looking up {name}"))?;
    addresses
        .into_iter()
        .find_map(|a| match a.ip() {
            IpAddr::V4(a) => Some((a, port)),
            IpAddr::V6(_) => None,
        })
        .with_context(|| format!("{name} has no IPv4 address"))
}

/// What the hosts that the user names are.
pub(super) fn find_at(names: &[String], timeout: Duration) -> Result<Vec<Found>> {
    let mut hosts = Hosts::new();
    let mut whole = Vec::new();
    for name in names {
        let (address, port) = resolve(name)?;
        let ports = match port {
            Some(port) => [port].into(),
            None => {
                whole.push(address);
                [
                    YACHT_DEVICES_PORTS,
                    ACTISENSE_PORTS,
                    EBYTE_PORTS,
                    OTHER_PORTS,
                ]
                .concat()
                .into_iter()
                .collect()
            }
        };
        let host = Host {
            ports,
            ..Host::default()
        };
        add(&mut hosts, address, host);
    }
    for (address, host) in &mut hosts {
        host.only = !whole.contains(address);
    }
    if !whole.is_empty() {
        match ebyte_discover(&whole, timeout.min(Duration::from_secs(1))) {
            Ok(ebyte) => {
                for (address, host) in ebyte {
                    // Others may answer somebody else at the same time.
                    if whole.contains(&address) {
                        add(&mut hosts, address, host);
                    }
                }
            }
            Err(e) => log::debug!("EByte discovery: {e}"),
        }
    }
    Ok(look_at(hosts, true))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    const AT: Ipv4Addr = Ipv4Addr::new(192, 0, 2, 1);

    fn service(kind: &'static str, host: &str) -> Service {
        Service {
            kind,
            name: host.into(),
            host: host.into(),
            address: Some(AT),
            port: 80,
            txt: Vec::new(),
        }
    }

    fn opened(found: &[Found]) -> Vec<(&str, Option<&str>, &str)> {
        found
            .iter()
            .filter_map(|f| f.open.as_ref())
            .map(|(name, address)| (name.kind, name.data_format, address.as_str()))
            .collect()
    }

    /// As a W2K-2 and a YDEN-03 announce themselves.
    #[test]
    fn a_gateway_is_known_by_its_mdns_service() {
        let mut w2k = service(ACTISENSE, "w2k-344234");
        w2k.txt = vec![
            ("ds4".into(), "CANDIRECT,tcp,nmea-0183,20001".into()),
            ("ds5".into(), "other,udp,nmea-0183,20002".into()),
        ];
        let host = host_of(&w2k).unwrap();
        assert!(host.certain && host.ports.contains(&60002));
        assert!(host.ports.contains(&20001) && !host.ports.contains(&20002));
        let yden = host_of(&service(WEB, "yden")).unwrap();
        assert!(yden.certain && yden.ports.contains(&1456));
        assert_eq!(host_of(&service(WEB, "printer")), None);
    }

    /// The raw port of a canboat server is one to read.
    #[test]
    fn a_canboat_server_is_read_at_its_raw_port() {
        let mut s = service(CANBOAT, "canboat on boat");
        s.txt = vec![("version".into(), "10.2.0".into())];
        assert!(server(&s).unwrap().open.is_none());
        s.txt.push(("raw".into(), "2603;id".into()));
        assert!(server(&s).unwrap().open.is_none());
        s.txt[1].1 = "2603".into();
        let found = server(&s).unwrap();
        assert_eq!(opened(&[found]), [("plain", None, "tcp://192.0.2.1:2603")]);
    }

    /// A gateway with several ports: the one that needs no settings first,
    /// and what is of no use only for who asks.
    #[test]
    fn the_ports_tell_how_to_open_a_gateway() {
        let host = Host {
            name: "Actisense gateway w2k".into(),
            certain: true,
            ..Host::default()
        };
        let ports = [
            (60001, Port::Sends(Stream::Nmea0183)),
            (60002, Port::Sends(Stream::Kind(Kind::YachtDevices))),
            (60003, Port::Sends(Stream::Kind(Kind::NGT1))),
            (20000, Port::Closed),
        ];
        let found = describe(AT, &host, &ports, false);
        assert_eq!(
            opened(&found),
            [
                ("actisense", Some("raw-ascii"), "tcp://192.0.2.1:60002"),
                ("actisense", None, "tcp://192.0.2.1:60003"),
            ]
        );
        assert_eq!(found.len(), 2);
        assert_eq!(describe(AT, &host, &ports, true).len(), 3);
        // Asked for by its address, it is known by its ports.
        let unnamed = describe(AT, &Host::default(), &ports[1..2], true);
        assert_eq!(unnamed[0].what, "Actisense gateway at 192.0.2.1");
        assert_eq!(opened(&unnamed), opened(&found[..1]));
        // Its ports tell nothing: still say that it is there.
        let closed = [(60002, Port::Closed)];
        assert_eq!(describe(AT, &host, &closed, false).len(), 1);
        let one = describe(AT, &Host::default(), &closed, true);
        assert_eq!(one[0].note.as_deref(), Some("No connection to that port."));
        assert_eq!(describe(AT, &Host::default(), &closed, false).len(), 0);
    }

    /// Another gateway's port that sends nothing is no EByte's.
    #[test]
    fn a_silent_port_is_an_ebyte_only_at_an_ebyte() {
        let mut host = Host {
            name: "Actisense gateway w2k".into(),
            certain: true,
            ..Host::default()
        };
        let silent = [(8881, Port::Silent)];
        assert!(describe(AT, &host, &silent, false)[0].open.is_none());
        host.name = format!("{EBYTE_NAME} 02:00:5e:10:00:01");
        let found = describe(AT, &host, &silent, false);
        assert_eq!(opened(&found), [("ebyte", None, "tcp://192.0.2.1:8881")]);
    }

    /// The same sentences have their data in another order from an Actisense
    /// gateway than from a MiniPlex.
    #[test]
    fn what_comes_over_udp_is_as_its_sender_means_it() {
        let mut hosts = Hosts::new();
        let sent = |port| (port, IpAddr::V4(AT), Stream::Kind(Kind::Miniplex));
        let kind = |port, hosts: &Hosts| {
            let (name, _) = describe_udp(&sent(port), hosts).unwrap().open.unwrap();
            (name.kind, name.data_format)
        };
        assert_eq!(kind(10110, &hosts), ("miniplex", None));
        assert_eq!(kind(60002, &hosts), ("actisense", Some("mxpgn")));
        let w2k = host_of(&service(ACTISENSE, "w2k-344234")).unwrap();
        add(&mut hosts, AT, w2k);
        assert_eq!(kind(10110, &hosts), ("actisense", Some("mxpgn")));
        // On another port it may be either, unless its name tells.
        let sends = [(20001, Port::Sends(Stream::Kind(Kind::Miniplex)))];
        let note = |host: &Host| describe(AT, host, &sends, true)[0].note.clone();
        assert!(
            note(&Host::default())
                .unwrap()
                .contains("--data-format mxpgn")
        );
        let sends = [(60002, Port::Sends(Stream::Kind(Kind::Miniplex)))];
        let found = describe(AT, &Host::default(), &sends, true);
        assert!(found[0].note.clone().unwrap().contains("--kind miniplex"));
        let miniplex = Host {
            name: "MiniPlex-3".into(),
            ..Host::default()
        };
        assert_eq!(note(&miniplex), None);
        // Not all that comes over UDP can be read there.
        let plain = (1457, IpAddr::V4(AT), Stream::Kind(Kind::Plain));
        assert!(describe_udp(&plain, &hosts).unwrap().open.is_none());
    }

    /// Whatever is announced, there is an end to what is looked at.
    #[test]
    fn not_more_is_looked_at_than_there_is_room_for() {
        let mut hosts = Hosts::new();
        for n in 0..1000u16 {
            let host = Host {
                ports: [n].into(),
                ..Host::default()
            };
            add(&mut hosts, AT, host.clone());
            add(&mut hosts, Ipv4Addr::from(u32::from(n)), host);
        }
        assert_eq!(hosts.len(), MAX_HOSTS);
        assert_eq!(hosts[&AT].ports.len(), MAX_PORTS);
    }

    /// An ECAN-W01 answers on the cable, which carries no CAN data.
    #[test]
    fn an_ebyte_without_data_says_where_it_may_be() {
        let host = Host {
            name: format!("{EBYTE_NAME} 02:00:5e:10:00:01"),
            certain: true,
            ..Host::default()
        };
        let found = describe(AT, &host, &[(8881, Port::Closed)], false);
        assert!(found[0].open.is_none());
        assert!(found[0].note.as_deref().unwrap().contains("Wi-Fi address"));
    }

    #[test]
    fn an_ebyte_answer_has_its_mac() {
        let answer = [0xFD, 0x06, 0x02, 0, 0x5E, 0x10, 0, 1, 0x0A, 0];
        assert_eq!(ebyte_mac(&answer).as_deref(), Some("02:00:5e:10:00:01"));
        assert_eq!(ebyte_mac(EBYTE_ASK), None);
        assert_eq!(ebyte_mac(&answer[..5]), None);
    }

    #[test]
    fn a_yacht_devices_web_server_gives_its_model() {
        let head = b"HTTP/1.1 200 OK\r\nServer: YDEN03\r\nConnection: close\r\n\r\n";
        assert_eq!(model_in(head).as_deref(), Some("YDEN03"));
        let head = b"HTTP/1.1 200 OK\r\nserver: YDWG02\r\n\r\n";
        assert_eq!(model_in(head).as_deref(), Some("YDWG02"));
        assert_eq!(model_in(b"HTTP/1.1 200 OK\r\nServer: nginx\r\n\r\n"), None);
        assert_eq!(model_in(b"HTTP/1.1 200 OK\r\n\r\nServer: YDEN03\r\n"), None);
    }

    #[test]
    fn a_host_may_have_a_port() {
        let at = |s| resolve(s).unwrap();
        assert_eq!(at("192.0.2.1"), (AT, None));
        assert_eq!(at("tcp://192.0.2.1:1456"), (AT, Some(1456)));
        assert!(resolve("192.0.2.1:port").is_err());
    }

    /// Looking at a port sends nothing to it.
    #[test]
    fn a_port_is_only_listened_to() {
        // The lines mean something else at an Actisense gateway's port.
        let (listener, port) = std::iter::repeat_with(|| {
            let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
            let port = listener.local_addr().unwrap().port();
            (listener, port)
        })
        .find(|(_, port)| !ACTISENSE_PORTS.contains(port))
        .unwrap();
        let gateway = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            stream
                .write_all(b"21:12:52.599 R 19FB0228 20 4C 05 AF 49 96 0E FF\r\n")
                .unwrap();
            let mut got = Vec::new();
            let _ = stream.read_to_end(&mut got);
            got
        });
        let names = [format!("127.0.0.1:{port}")];
        let found = find_at(&names, Duration::from_secs(1)).unwrap();
        let address = format!("tcp://127.0.0.1:{port}");
        assert_eq!(opened(&found), [("yachtd", None, address.as_str())]);
        assert!(gateway.join().unwrap().is_empty());
    }
}
