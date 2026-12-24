# EByte ECAN gateways

The EByte ECAN-E01 (Ethernet) and ECAN-W01 (Wi-Fi) put a CAN bus on a TCP
socket, and canboat runs its NMEA 2000 node on them: `canboat interface --kind
ebyte tcp://<address>`. They are cheap and work well once set up, but they are
not shipped ready for NMEA 2000, and EByte's set-up tool runs only on Windows.

**Caveat: the ECAN-W01 passes CAN data over Wi-Fi only.** It has an Ethernet
port, but that port is only for configuring it and updating its firmware, and
no setting changes that. If you want a wired connection, use the ECAN-E01.

This page is what we learned setting up an ECAN-W01 in the CANboat lab in
December 2026: how to wire it, what to set, and how to set it **without
EByte's tool**, over the gateway's UDP configuration protocol. The protocol
was first worked out for the E01 by
[pmarches/ecan-bridge](https://github.com/pmarches/ecan-bridge); the W01 speaks
the same protocol with a different page layout. The script below is for the
W01 only; for an E01, use EByte's tool.

## What canboat needs

| Setting | Factory | For NMEA 2000 |
| --- | --- | --- |
| CAN bit rate | E01: 1000 kbit/s, W01: 100 kbit/s | **250 kbit/s** |
| Mode of the CAN socket | TCP Server, 8881 for CAN1, 8882 for CAN2 | the same |
| W01 network | its own Wi-Fi access point, `ECAN-W01-<MAC>`, with EByte's published default password, at 192.168.4.101 | best: join your own Wi-Fi |

At the wrong bit rate the gateway receives nothing. canboat does not set or read
the gateway's rate: `--bitrate` only tells canboat what the bus runs at.

Leaving a W01 as an access point with its default password lets anyone in range
send onto your NMEA 2000 bus. Join it to your own Wi-Fi network instead
(below), which turns its own network off.

## The W01 passes CAN data over Wi-Fi only

The W01's Ethernet port is for configuration. Over the cable it answers ping
and the UDP configuration protocol, but its TCP ports 8881 and 8882 do not
accept connections, whether the W01 is an access point or has joined a
network. Connect canboat over Wi-Fi.

EByte says the same: its W01 manual (V1.0) describes the 10 Mbit/s Ethernet
port as the way to configure the gateway from a PC and to update its
firmware. EByte's configuration tool (V3.4) shows no Ethernet setting for the
W01, nor a choice between Ethernet and Wi-Fi: its address settings are the
Wi-Fi ones, and none of the gateway's configuration pages holds anything
else.

Expect Wi-Fi latency and bursts: in the lab, with a weak signal, about half
the pings were lost and the first connection attempt often failed. `canboat
interface` does not retry: when it cannot connect, or the connection drops, it
exits with an error. Run it under a service manager that restarts it (systemd's
`Restart=on-failure`, for one), or use `canboat server`, which reconnects to its
device by itself. Either way, place a W01 where its signal is good.

## Wiring

NMEA 2000 colours: **white is CAN_H, blue is CAN_L**, plus shield or ground.
The gateway's screw terminals are marked H and L.

A gateway that receives nothing at all from a busy bus is wired or set up
wrong, and must not be used to send: its frames can put the other nodes on the
bus off. So:

1. With the power of the bus and the gateway off, connect H, L and ground, and
   check them with a meter: about 60 Ω between H and L on a bus terminated at
   both ends, and no short to ground.
2. Switch the power on, and read before you send: run canboat with
   `--read-only --no-claim` and check that frames arrive.
3. Only then let canboat claim an address and send.

## Results with canboat

On the lab bus, with a W01 on Wi-Fi:

- canboat claims its address, and an ISO Request sent through the gateway is
  answered by every device on the bus.
- 13,000 frames sent at 100, 400 and 800 frames/s arrived on the bus complete
  and in order, and the gateway passed on 13,000 frames sent by another adapter
  at the same rates, none lost.
- The gateway does not send back the frames canboat sends.
- With all its TCP client slots taken it answers `Sorry,Limited`, which canboat
  reports.

## The configuration protocol

Everything is UDP. The gateway listens on port **1901**; send from port
**1902**, because it answers on 1902. It answers discovery to the broadcast
address `255.255.255.255:1902`, so the client must listen on `0.0.0.0:1902`,
not on one address. It answers on the Ethernet port and, for a W01, on Wi-Fi
too.

| Request | Bytes | Answer |
| --- | --- | --- |
| Discover | the ASCII text `www.cdebyte.comwww.cdebyte.com`, to the gateway or to broadcast | `fd 06`, the 6-byte MAC, 2 more bytes (`0a 00` on our W01) |
| Read page *p* | `fe 00`, MAC, *p* as 2 bytes big-endian | `fd 00`, MAC, *p*, CRC (2 bytes), the page's data |
| Write page *p* | `fe 01`, MAC, *p*, CRC, the page's whole data | 12 bytes starting `fd 01` and the MAC |
| Reboot | `fe 03`, MAC | `fd 03`, MAC, 2 more bytes |

- The MAC is the one in the discovery answer (on a W01, its Wi-Fi MAC).
- **CRC:** Modbus CRC-16 (start 0xFFFF, reflected polynomial 0xA001) over the
  page's data only, stored low byte first.
- A page read past the last page answers with the 12-byte header and no data.
- Settings take effect after a reboot.

### Pages on the ECAN-W01

Our W01 (firmware 9127-0-12) has pages 0 to 4. Offsets count from the start of
the page's data, after the 12-byte header; numbers are little-endian. Rows
marked *seen* match what the gateway did or what EByte's tool shows; the others
are our best reading and were not needed.

**Page 0, the device (120 bytes):** model `ECAN-W01`, firmware version, MAC,
name, serial number, the static IP address, gateway, mask and DNS, as in
ecan-bridge's E01 layout. Its last two bytes are the reboot time without data
in seconds (300, *seen* in EByte's tool; 0 turns it off).

**Pages 1 and 2, the CAN channels (290 bytes each):**

| Offset | Meaning | Factory |
| --- | --- | --- |
| 0 | close a quiet connection after this many seconds, 0 = never | 0 |
| 1 | empty the buffer when a client connects | 1 |
| 2 | frames per TCP packet | 50 |
| 3 | packet interval | 1 |
| 4–5 | **bit rate in kbit/s** (*seen*) | 100 |
| 6–7 | **prescaler (BRP)** (*seen*) | 40 |
| 8 | probably the sync jump width | 1 |
| 9 | time segment 1 | 13 |
| 10 | time segment 2 | 2 |

The CAN clock is 72 MHz: bit rate = 72,000,000 / (BRP × (3 + segment 1 +
segment 2)). With segments 13 and 2 that is 100 kbit/s at BRP 40 and **250
kbit/s at BRP 16**. Change the bit rate field and the prescaler together.
ecan-bridge takes page 2 for CAN1 and page 1 for CAN2; we set both alike, so
we did not check which is which.

**Page 3, the CAN filters (408 bytes):** a block for each CAN channel, 168
bytes apart. Factory: offsets 9–10 and 177–178 are 1, and offsets 340 and 376
hold 0x1FFFFFFF, a mask that passes every ID. Not needed; not decoded
further.

**Page 4, Wi-Fi and sockets (396 bytes):**

| Offset | Meaning | Factory |
| --- | --- | --- |
| 0 | **Wi-Fi mode: 1 = access point, 0 = join a network** (*seen*) | 1 |
| 1–32 | **network name (SSID)**, zero padded (*seen*) | `ECAN-W01-<MAC>` |
| 33–96 | **Wi-Fi password**, zero padded (*seen*) | EByte's default |
| 97 | probably the Wi-Fi security type | 3 |
| 98–101 | static IP address | 192.168.4.101 |
| 102–105 | gateway | 192.168.4.1 |
| 106–109 | mask | 255.255.255.0 |
| 114 | **DHCP: 1 = on** (*seen*) | 0 |
| 246, 248, 252 | CAN1 socket: probably its mode (1), then its port twice | 1, 8881, 8881 |
| 386, 388, 392 | CAN2 socket, the same | 1, 8882, 8882 |

Page 4 holds your Wi-Fi password: don't post a dump of it.

### Changing a setting safely

1. Discover the gateway and read the page.
2. Save the reply, to put back if needed.
3. Change only the bytes you mean to, and write the whole page with a new CRC.
4. Read it back and compare it byte for byte with what you wrote.
5. Reboot. The gateway is gone for about 30 s.

**250 kbit/s (W01):** on pages 1 and 2, set offsets 4–5 to 250 (`fa 00`) and
offsets 6–7 to 16 (`10 00`). This holds for time segments 13 and 2 at offsets 9
and 10, as from the factory: check them first.

**Join a Wi-Fi network (W01):** on page 4, set offset 0 to 0, the network name
at 1–32 and the password at 33–96, zero padded, and offset 114 to 1 for DHCP.
After the reboot it is on your network; find it with discovery, or reserve an
address for its MAC in your router. If the name or password is wrong it joins
nothing and must be reset.

**Factory reset:** hold the Reload button for more than 5 seconds.

### An example in Python

This sets 250 kbit/s on both CAN pages of an ECAN-W01, checks the result and
reboots. It first saves a copy of each page. Run it on a computer on the same network as the gateway.

```python
import os, socket, struct, sys

GATEWAY = socket.gethostbyname(sys.argv[1])  # its address, e.g. 192.168.4.101

def crc(data):
    c = 0xFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return struct.pack("<H", c)

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
s.bind(("0.0.0.0", 1902))
s.settimeout(3)

def ask(packet, answer):
    s.sendto(packet, (GATEWAY, 1901))
    while True:
        # Only the gateway's own answer: other EByte devices on the network
        # may answer too.
        reply, sender = s.recvfrom(2048)
        if sender[0] == GATEWAY and reply.startswith(answer):
            return reply

mac = ask(b"www.cdebyte.comwww.cdebyte.com", b"\xfd\x06")[2:8]
if len(mac) != 6:
    sys.exit("the discovery reply is too short to hold the gateway's MAC")

def read(page):
    p = struct.pack(">H", page)
    reply = ask(b"\xfe\x00" + mac + p, b"\xfd\x00" + mac + p)
    if crc(reply[12:]) != reply[10:12]:
        sys.exit(f"page {page}: bad CRC")
    return bytearray(reply[12:])

# Check everything before the first write.
if b"ECAN-W01" not in read(0):
    sys.exit("not an ECAN-W01: its pages may differ")
pages = {page: read(page) for page in (1, 2)}
for page, data in pages.items():
    if tuple(data[9:11]) != (13, 2):
        sys.exit(f"page {page}: other time segments than 13 and 2")
    copy = f"ecan-{mac.hex()}-page{page}.bin"  # to put back
    if not os.path.exists(copy):  # from an earlier run: that is the original
        with open(copy + ".tmp", "wb") as f:
            f.write(data)
        os.replace(copy + ".tmp", copy)  # only once it is all there
    if os.path.getsize(copy) != len(data):
        sys.exit(f"{copy} is not a whole page")

for page, data in pages.items():
    print(f"page {page}: {struct.unpack_from('<H', data, 4)[0]} kbit/s")
    struct.pack_into("<HH", data, 4, 250, 16)  # bit rate, prescaler
    ask(b"\xfe\x01" + mac + struct.pack(">H", page) + crc(data) + data,
        b"\xfd\x01" + mac)
    if read(page) != data:
        sys.exit(f"page {page}: read-back differs, not rebooting")

ask(b"\xfe\x03" + mac, b"\xfd\x03" + mac)
print("rebooting")
```

## Not known yet

- The rest of pages 0, 3 and 4.
- Whether the E01 needs the same settings at the same offsets: ecan-bridge
  shows its pages are longer (252 and 436 bytes), with other offsets.
- What the gateway does with several TCP clients at once, short of
  `Sorry,Limited`.
- EByte's manual also describes changing the bit rate over the TCP connection
  (a 13-byte command, `3f 03 ff 00 00 00 00 ff 00 00 00 00 ff` for 250
  kbit/s); we have not tried it.
