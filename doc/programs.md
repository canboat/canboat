# The `canboat` binary

`canboat` is one executable with subcommands: it does what CANboat's C programs
do, plus `canboat server`, `canboat tui` and the gateways the C drivers never
had. Both are **tier 1**: supported, tested and released together, and where
both do a job they are interchangeable. The C programs are in
[c/programs.md](./c/programs.md).

The PGN database is compiled into it: there is nothing to load at runtime, and
every subcommand decodes the same way.

| Job | `canboat` | The C programs |
| --- | --- | --- |
| Decode a capture | [`canboat convert`](#canboat-convert) | [`analyzer`](./c/programs.md#analyzer) |
| Find the gateways and adapters there are | [`canboat probe`](#canboat-probe) | |
| Read and write a gateway | [`canboat interface`](#canboat-interface), for every gateway in [gateways.md](./gateways.md) | [`actisense-serial`](./c/programs.md#actisense-serial), [`ikonvert-serial`](./c/programs.md#ikonvert-serial), [`socketcan-serial`](./c/programs.md#socketcan-serial), [`maretron-ipg`](./c/programs.md#maretron-ipg) |
| Gateway, decode and serve in one process | [`canboat server`](./server.md) | |
| Serve decoded JSON to TCP clients | [`canboat n2kd`](#canboat-n2kd) | |
| Browse a live bus or a capture | [`canboat tui`](#canboat-tui) | |
| Build a message | [`canboat format-message`](#canboat-format-message) | [`format-message`](./c/programs.md#format-message) (PHP), [`request-group-function`, `command-group-function`](./c/programs.md#request-group-function-and-command-group-function) |
| Play a capture at its own pace | [`canboat replay`](#canboat-replay) | [`replay`](./c/programs.md#replay) |
| Convert other capture formats | `canboat convert` | [`candump2analyzer`](./c/programs.md#candump2analyzer), [`pcap2candump`](./c/programs.md#pcap2candump) |
| Write to a SocketCAN interface | `canboat interface --kind socketcan -w` | [`socketcan-writer`](./c/programs.md#socketcan-writer) |
| List the devices on the bus | `canboat tui` | [`list-product-information`](./c/programs.md#list-product-information) (PHP) |
| NMEA 0183 plumbing | | [`nmea0183-serial`](./c/programs.md#nmea0183-serial), [`iptee`](./c/programs.md#iptee) |

Every subcommand takes `--help`. [using.md](./using.md) puts them together
into pipelines.

> [!WARNING]
> The PGN database is reverse engineered. Most definitions have been confirmed
> against several devices, but some fields are educated guesses. Do not build
> something safety-critical on a decoded value without checking it against what
> the instrument itself shows.

## `canboat convert`

Decodes a capture, or converts it to another capture format. The input format is
detected from the first line, or set with `--from`; `.pcap`, `.pcap.gz` and
`.nif` containers are unwrapped. [file-formats.md](./file-formats.md) lists the
formats.

CANboat's own pseudo PGNs (0x40000 and up, such as an Actisense gateway's
System Status) never go on the bus, and only `--to plain` can carry them. The
other raw-frame formats leave them out and say how many on stderr.

```sh
canboat convert capture.log                 # JSON
canboat convert --to text capture.log       # human-readable
canboat convert --to plain capture.candump  # canboat PLAIN, for analyzer
canboat convert --pgn 129025 --src 3 capture.log
```

```text
$ canboat convert small.log
{"version":"8.3.0","commit":"7ac57fdb","units":"si","protocol":"nmea2000","showLookupValues":false}
{"timestamp":"2011-11-24T22:42:04.388Z","prio":2,"src":36,"dst":255,"pgn":127251,"description":"Rate of Turn","fields":{"sid":125,"rate":0.0050963438}}
{"timestamp":"2011-11-24T22:42:04.390Z","prio":2,"src":36,"dst":255,"pgn":127250,"description":"Vessel Heading","fields":{"sid":0,"heading":3.1834,"deviation":0.0000,"variation":0.0000,"reference":"Magnetic"}}
```

The first line is a header, not a message: the version, the units, the
protocol, and whether lookups are written as value and name (`--no-banner`
leaves it out). Its JSON is not quite the C `analyzer`'s: field keys are lowerCamelCase and values
are in SI units (radians, kelvin, pascal). `--id spaces --units metric` gives
`analyzer`'s keys and units. `--nv`, `--empty` and `--debug` match `analyzer`'s
`-nv`, `-empty` and `-debug` (`--no-nv` says the default, as `server` takes
both too). With `--empty` a record holds the whole message: the Reserved and
Spare fields that end it are written even at their default value, and the
bytes no field covers follow `"fields"` as `"trailing":"00 00 08"`, which
`--from json` writes back; `--protocol j1939` or `quick` decodes those
buses. `--quirk gps-rollover` corrects dates, as in
[server.md](./server.md#device-quirks).

## `canboat probe`

Finds the NMEA 2000 gateways and CAN adapters on this computer and the network,
and shows how to open each:

```console
$ canboat probe
Actisense NGT-1, serial number 1B0AB
    canboat interface --kind actisense /dev/ttyUSB0
SocketCAN interface can0 (SH-C31x)
    canboat interface --kind socketcan can0
Yacht Devices YDEN03 at 192.168.4.1
    canboat interface --kind yachtd tcp://192.168.4.1:1456
Actisense gateway w2k-344234 at 192.168.99.30
    canboat interface --kind actisense --data-format n2k-ascii tcp://192.168.99.30:60002
```

`--json` writes one object per line, with `description`, `kind`, `dataFormat`,
`address`, `readOnly` and `note`. `--no-network` looks at this computer only.

What it finds:

- USB adapters by their USB ids and names, and SocketCAN interfaces (Linux). The
  USB-CAN-A has the CH340 serial chip that many other devices have, so that one
  is a guess.
- What announces itself over mDNS: canboat servers, and Actisense W2K and Yacht
  Devices gateways.
- EByte ECAN gateways, by EByte's own discovery. An ECAN-W01 only answers that on
  its Ethernet port, which carries no CAN data.
- A Yacht Devices gateway whose own Wi-Fi network this computer is on.
- What is sent to this computer over UDP, on the ports gateways use.

It does not try every address on the network. Name a gateway that it does not
find, and it looks at the ports gateways use there, or only at the one you give:

```sh
canboat probe ecan.lan 192.168.1.20:10110
```

What a gateway sends tells how to open it, so one on a silent bus, or set to a
format canboat does not read, is not recognised that way. Nothing is written to a
serial port, an adapter or a gateway's data port, and no setting is changed.

## `canboat interface`

Bridges a live gateway to stdin and stdout, in canboat's FAST format: what it
receives goes to stdout, what it reads on stdin goes onto the bus.

```sh
canboat interface --kind actisense /dev/ttyUSB0
canboat interface --kind yachtd tcp://ydwg
canboat interface --kind socketcan can0
```

`-r` only reads, `-w` only writes, and `-b` sets the baud rate. The gateways,
their options and their PGN lists are in [gateways.md](./gateways.md).

## `canboat server`

The whole gateway → decode → serve chain in one process; see
[server.md](./server.md).

## `canboat n2kd`

Reads decoded JSON on stdin, from `analyzer -json` or `canboat convert`, and
serves it to TCP clients on the same ports as `canboat server`, from base port
2597 (`-p`): the snapshot, the JSON stream, NMEA 0183, the raw input port and
the AIS snapshot. It listens on 127.0.0.1 unless given `--public`.

```sh
actisense-serial -r /dev/ttyUSB0 | analyzer -json -nv | canboat n2kd
```

It replaces the C `n2kd`, which was removed in v8. For a new setup,
`canboat server` is usually the better choice: being one process, it can also
answer ISO Requests and Group Functions, track the devices on the bus, and
request what has gone stale. Use `canboat n2kd` when you want the pipeline, for
instance to decode elsewhere or to tee a stage with
[`iptee`](./c/programs.md#iptee).

## `canboat tui`

An interactive terminal browser: the PGNs on the bus, the devices sending them,
and the decoded fields of the one you select.

```sh
canboat tui --host pi.local       # a canboat server or n2kd
canboat tui --log capture.log     # a capture
```

It reads the snapshot (2597) and JSON stream (2598) ports. There is no default
host: with neither option it starts idle, with a dialog to load a capture or
connect.

## Filtering by manufacturer

`convert`, `interface`, `server`, `n2kd` and `tui` can keep or drop devices by
who made them: only some manufacturers, or everyone but some.

```sh
canboat convert --manufacturer-allow victron,raymarine capture.log
canboat server --kind actisense --device /dev/ttyUSB0 --manufacturer-deny garmin
canboat convert --list-manufacturers
```

- **Allow or deny:** `--manufacturer-allow` only keeps these, and
  `--manufacturer-deny` drops these. They can't be combined. Each is repeatable
  or comma-separated.
- **By device, not by PGN:** a message goes by the device that sent it, so every
  PGN from that source address goes the same way. Only what canboat reads is
  filtered, not what it sends.
- **Where the manufacturer comes from:** the ISO Address Claim (PGN 60928), which
  always overrides anything learned before. On NMEA 2000, the first proprietary
  PGN from an address counts provisionally. Its code names whose message format
  it is, so as soon as the address sends a different code it waits for its Address
  Claim: a B&G display often sends Simrad-coded PGNs.
- **Unknown until known:** nothing from an address passes until its manufacturer
  is known, with either list. Those messages are dropped, not held back, so a
  short capture may lose its start. `n2kd` and `server` ask an unknown device for
  its Address Claim, unless told not to.
- **What always passes:** a message canboat or a gateway makes itself (a pseudo
  PGN), and network management, whoever sends it: PGNs 59392, 59904, 60160, 60416,
  60928, 65240, 126208, 126464, 126993, 126996 and 126998. A node reading the
  stream has to hear every Address Claim and ISO Request to defend its address. So
  a filtered device can still show up in a device list.
- **Names:** a value is a code (`358`) or a name from `--list-manufacturers`. Case,
  spaces and punctuation don't matter, and `&` reads as "and", so `victron`,
  `Victron Energy` and `b&g` all work, and a unique prefix is enough. A name that can't be resolved stops the
  command before it reads anything. With `--protocol j1939` the names are J1939's,
  whose allocation differs. `n2kd` and `tui` use NMEA 2000's names, so give a code
  for a J1939 stream. A Quick bus has no manufacturers to filter by.
- **In `tui`,** it filters what is shown; a Raw save of a capture holds all of it.

## `canboat format-message`

Builds one message from field values, for any PGN, in canboat PLAIN or another
format (`--to`). A number is in the field's unit; `raw:N` writes the wire bits.

```sh
canboat format-message --list               # every PGN
canboat format-message 126996 --help        # a PGN's fields
canboat format-message isoRequest --dst 0 PGN=126996
```

## `canboat replay`

Writes a PLAIN or FAST capture from stdin to stdout at the pace it was
recorded, as the C [`replay`](./c/programs.md#replay) does. `canboat server
--replay` serves a capture as a live bus instead; see [server.md](./server.md).

## `canboat install-shims`

Makes the subcommands answer to the old names (`analyzer`, `n2kd`,
`actisense-serial`, …), with symlinks in the binary's own directory or in
`--dir`. It never takes a name that another program already holds, so it is
safe in a directory with the C programs installed, and it says which names it
left alone:

```text
/usr/local/bin/analyzer: left alone, a file is already there
/usr/local/bin/n2kd -> /usr/local/bin/canboat
```

