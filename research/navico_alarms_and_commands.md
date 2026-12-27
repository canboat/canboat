# Navico / Simrad alarms and commands over NMEA 2000

This note explains how alarms and the broader event/command channel work
on a Navico-family network — Simrad, B&G and Lowrance displays, autopilot
controllers and instruments. It is based on observing real bus traffic while
raising/clearing alarms, running race and trip timers, driving an autopilot, and
triggering a man-overboard, and is meant to help interpret the decoded PGNs in
canboat.

It is **not** part of the NMEA 2000 standard alert mechanism (PGNs 126983/126984/
126985). Navico devices use their own proprietary PGNs, disambiguated by the
manufacturer code in the first two data bytes (Simrad 1857, Navico 275).

> **A note on "alarm" vs "alert".** The NMEA 2000 standard and Navico's newer
> Ethernet/MQTT generation (Neon — the SRX/SR displays) call these *alerts*. The
> older generation that emits the proprietary PGNs documented here (Triton, the
> AP controllers, the NOS displays) calls them *alarms*. canboat follows the
> emitting devices and uses **"alarm"** for these proprietary Simnet/Navico PGNs
> and their fields, reserving "alert" for the standard NMEA alert PGNs.

## PGN 130850 — the Simnet command channel

PGN 130850 is a single Simrad-proprietary message that carries **all** of these
event/command families — alarms, race/trip timers, autopilot commands, MOB and
more. Despite canboat historically modelling it as several differently-shaped
variants, every 130850 frame on the wire uses **one fixed 12-byte layout**:

| Byte | Field | Meaning |
|------|-------|---------|
| 0–1 | Manufacturer + Industry | Simrad 1857, marine |
| 2 | Address | target address; `0xff` = broadcast to all |
| 3 | (reserved) | `0xff` |
| 4 | **Network Group** | display/alarm group: 1 = Default, 2..9 = Group x-1, `0xff` = all |
| 5 | **Command Type** | the discriminator that selects the family (see below) |
| 6 | **Command** | the action within that family |
| 7 | (spare) | `0x00` |
| 8–9 | Target id | meaning depends on family (alarm id, timer index, …) |
| 10–11 | Parameters | family-specific parameters |

There is **no "proprietary id"** in 130850, and the address does not move between
byte positions — earlier canboat variants that placed `Address` at byte 3, or
matched byte 4 as a "proprietary id", were mis-framed and produced wrong decodes
for anything outside the default group.

### Byte 5 — the command type (`SIMNET_EVENT_TYPE`)

Byte 5 is the single discriminator. The values seen on the wire:

| Value | Family | Byte 6 lookup |
|-------|--------|---------------|
| 2 | Follow Up | — |
| 10 | AP Command | autopilot command set |
| 23 | Timer | `SIMNET_TIMER_EVENT` (race / trip) |
| 31 | Siren | — |
| 36 | AIS | — |
| 255 | Alarm | `SIMNET_ALARM_COMMAND` |

The autopilot command type and the alarm/event type are **the same field** —
they are mutually-exclusive values of this one byte, not separate fields. Byte 4
is always the network/display group, independent of which family byte 5 selects.

### Byte 4 — the network group

Byte 4 (`SIMNET_DISPLAY_GROUP`) scopes the command to a display/alarm group:
`1` = Default, `2` = Group 1, etcetera (and `0xff` = all groups, used for ship-wide events
like MOB). A device assigned to "Group 2" emits and reacts to byte 4 = 3; a
listener that assumes byte 4 = 1 will silently miss those frames.

## The alarm families

A single alarm shows up on the wire through up to three cooperating PGNs, each
with a distinct job, all tied together by the same small **alarm id**:

| PGN | canboat name | Manufacturer | Role |
|-----|--------------|--------------|------|
| 130845 | Simnet: Key Value | Simrad (1857) | the **threshold** for each alarm type |
| 130850 | Simnet: Alarm | Simrad (1857) | the alarm **lifecycle command** |
| 130825 | Navico: Alarm | Navico (275) | the alarm **state** (id, state, severity) |
| 130856 | Simnet: Alarm Message | Simrad (1857) | the human-readable **text** for the id |

### Thresholds — PGN 130845 (Simnet: Key Value)

Alarm limits are published as key/value pairs keyed by `SIMNET_KEY_VALUE`. Each
display group broadcasts the current limit for every configured alarm. For
example the "True wind low" limit (key 516) is a `SPEED_UFIX16_CM` value:

```
Simnet: Key Value  Key=516 "True wind low"  Value=12.86   (= 25.0 kn)
```

Changing the limit on one device re-broadcasts the key with the new value, and
the other devices (including autopilot controllers) pick it up — which is why a
threshold edited on one display immediately appears on another. Related limit
keys live next to each other in the lookup, e.g. key 517 "Low boat speed".

### Display unit preferences — PGN 130845 (Simnet: Key Value)

The same Key Value channel also carries the **unit-of-measure preference** for
each quantity a display can show (Distance, Speed, Wind speed, Depth,
Temperature, Volume, Pressure, Barometric pressure, Heading reference). Each
quantity is its own key, but all of them share **command group 20** (the low
byte of the composite key), e.g.:

```
Simnet: Key Value  Display Group=Group 1  Key=5127 "Distance unit"  Value=Kilometers
```

Confirmed live against a Triton head (source 48) by starting a capture
filtered to `130845` from that source and cycling every option in its Units
menu, one at a time, correlating each Set frame with the button just pressed.
Findings:

- Like the alarm thresholds above, a unit change is broadcast per **Display
  Group** — switching the head to a different group (e.g. "Group 2") and
  changing a unit there produces a Set frame tagged with that group, using the
  *same* key and the *same* value encoding, so unit preferences are
  independent per display group rather than a single global setting.
- Distance (key 5127) always broadcasts together with a second key (5174,
  "Distance unit (companion)") that was only ever observed at value 0; its
  purpose is unconfirmed.
- Distance has a second, short-range unit (key 36871, "Distance unit
  (small)") for readouts like depth/anchor/waypoint proximity, distinct from
  the main Distance unit.
- Pressure (key 5163) and Barometric pressure (key 5164) are separate keys —
  the Triton menu has one setting for general/engine pressure and another for
  barometric pressure — and only some of their enum values were observed
  during the capture (see `SIMNET_PRESSURE_UNIT` / `SIMNET_BARO_PRESSURE_UNIT`
  in `lookup-generated-data.h`), so gaps remain (e.g. mbar/hPa/mmHg/atm variants not yet
  captured for the general Pressure key). See #729.

### Display backlight and night mode — PGN 130845 (Simnet: Key Value)

Brightness and the day/night palette are two separate keys, both sent as a Set
to every display in a Display Group:

| Key | Name | Value |
|---|---|---|
| 4863 (0x12FF) | Backlight level | 0–99, 99 the brightest (`SIMNET_BACKLIGHT_LEVEL`) |
| 9983 (0x26FF) | Night mode | 2 = Day, 4 = Night (`SIMNET_NIGHT_MODE`) |

The backlight is a **0–99 scale**, set in two ways:

- **Older-generation devices** set it in ten steps of 11: 0, 11, 22 … 99,
  shown on the device as 10 %, 20 % … 100 %. These are the
  `SIMNET_BACKLIGHT_LEVEL` labels. Devices that do this: B&G Triton and Triton²
  and their Simrad counterparts (IS35, IS40), the AP24, AP28 and AP48 autopilot
  controllers, and the NOS-based MFDs. In `samples/ac42-commissioning.raw` an
  AP48 (src 21) sweeps 30 %, 10 %, 50 % … 100 %, every value one of those
  steps.
- **NEON-based chartplotters** set it in steps of 1, so any value 0–99 occurs.
  In `samples/navico-source-selection.raw` a B&G Zeus SR-16 (src 32, software
  2.5.204) sends 64 and 46. A value between the labels is valid and decodes
  as a plain number.

Day and night mode are not backlight values. The lookup used to have "Day
mode" = 1 and "Night mode" = 4 entries, which no capture supports; the real
switch is key 9983, seen in `samples/ac42-commissioning.raw` (Day) and
`samples/simrad-ap48.raw` (Night, then Day).

### Instrument damping — PGN 130845 (Simnet: Key Value)

The same channel also carries **damping** (averaging time) for individual
instrument readouts: Heading, Apparent wind speed, True wind speed, Boat
speed, SOG, COG, Heel angle, Trim angle, Tide. All of these share **command
group 5**, and unlike the unit preferences above they are broadcast with
`Display Group = Default` regardless of which display group is active:

```
Simnet: Key Value  Display Group=Default  Key=1280 "Heading damping"  Value=00:00:09
```

Confirmed live against a Triton head (source 48) the same way as the unit
preferences — cycling each damping setting and correlating the Set frame
with the value just chosen.

- The raw value is the displayed number of **seconds scaled by a per-quantity
  factor** that doesn't reduce to a round SI resolution: most quantities use
  ×11 (1/11 s ≈ 90.9 ms resolution), but True wind speed damping uses ×111
  (1/111 s ≈ 9.0 ms) — why that one differs is unconfirmed. Modelled as two
  new field types, `DURATION_UFIX16_1_11S` and `DURATION_UFIX16_1_111S`.
- Most quantities are limited to whole seconds 0–9 (raw 0–99), the same
  0–99 raw-range convention already seen in `SIMNET_BACKLIGHT_LEVEL`. Tide
  damping is the exception, with a wider enum: Off, 15s, 30s, 45s, 1/2/3/4
  min (raw 0–2640).
- **True wind *direction* damping is the one exception** — it does not use
  the 130845 Key Value channel at all. It rides **PGN 130822, Command 3
  "Navico: Configuration Set"** (formerly documented as "Bulk Report 3"),
  Section 10, Item 1, as an object with **Source Setting Id 24 (0x18)** —
  the same `{00, SSI, 00 00 00, token, valueLen, value}` object shape
  already documented for the "Measured sources" objects in #727 (SSI
  17–22), just a higher SSI in the same Section 10 space. Unlike the other
  damping keys it is **not scaled** — the value byte is the literal number
  of seconds (0 = Off, 1 = 1s, 9 = 9s). Found by diffing a live capture of
  *all* traffic from the Triton before and after the change, since it
  doesn't stand out in a 130845-only filter.

  This also means "Bulk Report 3" was a misnomer for at least this traffic:
  the frame we captured is a single small per-object update (`Item = 1`),
  **change-driven** — sent only when the value changes, unlike `Source
  Report` (Command 1) which continually re-broadcasts its whole table — not
  a bulk/multi-item transfer. An earlier capture in this same session had
  already logged this exact SSI 24 update (during unrelated background
  traffic) and it was misread as unrelated "Measured sources" noise before
  the correlation was made. A companion `Item = 0` record fires alongside
  each change with a different, not-yet-understood 10-byte layout (doesn't
  match the SSI/token/value
  shape) — possibly a token/sequence header rather than a value.

See #730 (and #727 for the shared Section 10 SSI/token/value wire shape).

### Autopilot settings — PGN 130845 (Simnet: Key Value)

A B&G NAC-3 autopilot computer keeps its settings as 130845 keys, which a
display reads (Operation 0), sets (1) and gets a reply for (2). Values that do
not fit in four bytes go in 130846 instead. All of this is from #1234: a NAC-3
(firmware 1.1.07.02) with Triton2 displays, each value compared with the
Triton2 menu.

The frames:

```
Read:  41 9F <device> <instance> FF FF <group> <key lo> <key hi> 00 FF FF FF FF
Reply: 41 9F FF <instance> FF <b5> <group> <key lo> <key hi> 02 <value, 4 bytes LE>
```

- The NAC-3 and its rudder feedback node put `FF` in the Address byte of a reply.
  A Simrad RF25 rudder feedback unit puts its own address there.
- The Source byte (`b5`) of a reply is the same for every reply of one key, but
  differs between keys (for example `20` for 2584 and `03` for 3096). Its meaning
  is not determined.
- A display writes a one-byte setting as one byte followed by `FF FF FF`, and a
  two-byte one with `FF FF`. A value read back can keep that padding: 3610
  "Autotrim", instance 1, read back as `48 01 FF FF`.
- **Instance is the steering profile.** The NAC-3 keeps six (0–5) for the keys
  marked "per profile". With boat type Sail the Triton2 shows only two of them:
  "Low speed" is instance 0 and "High speed" is instance 1. A display sets most
  keys with instance `FF`, and names the instance when it changes one profile.

| Key | Group/key | Name | Unit | Per profile |
|---:|---|---|---|---|
| 265 | 09/0001 | Rudder calibration starboard | angle (signed) | |
| 521 | 09/0002 | Rudder calibration port | angle (signed, negative) | |
| 532 | 14/0002 | Minimum power | % | |
| 1556 | 14/0006 | Rudder deadband | angle; 0 = Auto | |
| 7444 | 14/001D | Drive voltage | 0.01 V | |
| 24852 | 14/0061 | Drive engage | 0 = Clutch, 1 = Auto | |
| 25364 | 14/0063 | Minimum rudder | angle | |
| 2584 | 18/000A | Boat type | 0 = Sail | |
| 2840 | 18/000B | Tack angle | 360/65536 degree | yes |
| 3096 | 18/000C | Transition speed | 0.01 m/s | |
| 22040 | 18/0056 | Boat length | 0.1 m | |
| 22296 | 18/0057 | AP low boat speed (alarm threshold; 0 = off) | 0.01 m/s | |
| 30744 | 18/0078 | Off heading limit | angle | yes |
| 31000 | 18/0079 | Init rudder | 0 = Actual, 1 = Midships | yes |
| 31256 | 18/007A | Rudder limit | angle | yes |
| 32536 | 18/007F | Cruising speed | 0.01 m/s | |
| 37144 | 18/0091 | Manual speed | 0.01 m/s | |
| 3354 | 1A/000D | Rudder gain | 0.01 | yes |
| 3610 | 1A/000E | Autotrim | raw; likely 0.1 s, not checked | yes |
| 3866 | 1A/000F | Counter rudder | 0.01 | yes |
| 4122 | 1A/0010 | Turn rate | 3.125e-8 rad/s, 4 bytes | yes |
| 3099 | 1B/000C | Course change confirm angle | angle | yes |
| 4379 | 1B/0011 | Track response | the menu value, one byte | yes |
| 33051 | 1B/0081 | Track approach angle | angle | yes |
| 2076 | 1C/0008 | Tack time | 0.1 s | yes |
| 2332 | 1C/0009 | Wind mode | bits: 0 Apparent, 1 True, 2 Auto | yes |

"Angle" is 0.0001 rad. Group/key is the notation of #1234: the group byte, then
the 16-bit key. The tack angle is the exception among the angles: it is a
binary angle, so 95° is written as 17294 and the NAC-3 replies with the nearest
value it keeps, 17279 (94.92°). The turn rate comes back 2 higher than written.

**Profile names** are key 18/8008 in 130846, 10 characters padded with `00`, one
per instance. After a factory reset they are LO SPD, HI SPD, WORK2 … WORK5; once
the boat type is set to Sail they become ENGINE, REACH, RUN, BEAT, WORK4 and
WORK5. The Triton2 does not show them. This is key 8390680, "Steering profile
name". The NAC-3 also sends key 14/800A (8391188), "Rudder feedback device",
after a restart: the 8-byte NAME of its own rudder feedback node.

**After a set of the boat type** the NAC-3 broadcasts a reply for about 50 keys,
each for all six instances, without a read request. This is the quickest way to
see what a NAC-3 has. Besides the keys above they are (values after that reset):

| Group/key | Name | Value |
|---|---|---|
| 18/0058, 005A | Turn radius, Turn type | 180.00 m; 0 |
| 18/0070 to 0073 | Use bow, midship, stern thruster, rudders | off, off, off, on |
| 18/0074 to 0077 | Wave filter, Wind compensation, Economy, Adaption | on, on, off, on |
| 18/007B, 007C, 007D, 0082 | Tow angle, Thruster sensitivity, push, assist | 0°, 3°, 0, off |
| 18/0087, 0088, 0089 | Work profile exists, enabled, is default | yes for instances 0-3, no for 4 and 5 |
| 18/008A | Work profile icon | motoring, reaching, running, beating, default, default |
| 18/00AE, 00B6, 00B7 | Performance mode, Automatic response, Recovery mode | 0, off, off |
| 18/00B8 to 00BB | Heel compensation, its response, minimum and maximum TWA | off, 5, 110°, 165° |
| 1C/00AF to 00B2 | Gust response, minimum, maximum bear away angle, response rate | off, 5, 5°, 2 |
| 1C/00B3, 00B4, 00B5 | TWA response, High wind response and its rate | 1, off, 2 |

A display also reads the turn patterns:

| Group/key | Name | Value |
|---|---|---|
| 1E/001A | Square turn leg distance | 200.0 m |
| 1F/001A, 001B | Spiral turn change of radius per turn, initial radius | 2.08 m; 200.0 m |
| 20/000B, 001B | Lazy-S turn course change, radius | 40°; 50.0 m |
| 21/0019 | C-turn rate of turn | 1.5°/s |
| 22/000B, 001A | Zigzag turn course change, leg distance | 60°; 100.0 m |
| 23/000B, 000D | Depth contour cross course angle, gain | 0°; 15 |

The icons follow the profile names (ENGINE, REACH, RUN, BEAT). The unit of the
gust minimum and the scale of the TWA response are not known, so both are plain
numbers. 18/009C and 18/009D (both `00 00 E0 3F`) are not identified. Neither are
04/0005, 14/0018, 14/0096 to 009A, 18/001E, 18/0020, 18/0023, 18/00EA, 18/00F5 and 23/001A,
which other captures have.

The NAC-3 did not answer for group 19 (the low profile; group 1A is then the high one)
or for 11524 "True wind shift"; the display still writes the latter (`F0 D8` on,
`00 00` off, three times 0.5 s apart), and the alarm's threshold is not in it.

### The lifecycle command — PGN 130850 (Simnet: Alarm)

When byte 5 = 255 (Alarm), byte 6 carries the lifecycle command
(`SIMNET_ALARM_COMMAND`), and bytes 8–9 carry the alarm id:

| Command | meaning |
|---------|---------|
| 57 Activate | the limit was crossed — raise the alarm |
| 56 Acknowledge | a user acknowledged it, sent by the display it was acknowledged on |
| 68 Silence | a user muted the audible part |
| 58 Deactivate | the cause has ended — clear the alarm |
| 104 Alarm History | history request |
| 107 MOB Activated | man overboard raised (see MOB below) |
| 108 MOB Cancelled | man overboard cleared |

When an alarm fires, the participating devices broadcast `Activate` for that id
(several devices within a second or two). User actions then broadcast
`Acknowledge` / `Silence`, and the clear broadcasts `Deactivate`. So a single
alarm id is seen cycling Activate → … → Deactivate. **Because these are broadcast
commands, acknowledging an alarm on one display clears it on the others** — that
is the network mechanism behind cross-device acknowledge.

> **56 and 58 were the other way round before #1234.** canboat called 56
> "Deactivate" and 58 "Acknowledge", a guess from firmware, never checked against
> the bus. A capture of a B&G NAC-3 autopilot with three Triton2 displays shows
> otherwise. 56 came only from a display, at the moment the user acknowledged
> the alarm on it. 58 came from the NAC-3 (the device that raised the alarm)
> 1–2 s after the cause had ended, whether the alarm had been acknowledged or
> not, and the NAC-3's repeated `Activate` stopped after it.
>
> `Deactivate` is not only sent by the device that raised the alarm. In
> `samples/navico-source-selection.raw` src 32 raises "No GPS fix" at
> 07:43:02.770, and about a second later, after a GPS source change, src 48, 49
> and 50 send `Deactivate` for it, and src 32 too. Four devices, the source
> among them, acknowledging within a second with no user would make no sense;
> each one seeing its fix return does. So every device that tracks the
> condition sends `Deactivate` when it sees the cause end.

### How a B&G NAC-3 runs an alarm

From the #1234 capture (NAC-3 firmware 1.1.07.02, Triton2 displays):

- While the cause holds, the NAC-3 repeats `Activate` about every 8.8 s, each
  followed within about 1 ms by the 130856 text.
- A user acknowledgement on one display is one `Acknowledge` from that display.
  The NAC-3 keeps repeating `Activate` after it, until the cause ends.
- When the cause ends the NAC-3 sends `Deactivate`, acknowledged or not.
- Helm displays sometimes send a `Deactivate` of their own, 40–55 s after the
  acknowledgement, followed by a 130846 "Alert bits" (see below). Which display
  does this, and why, is not determined.
- A Zeus SR-10 MFD repeated `Acknowledge` every 17–18 s for an alarm the NAC-3
  kept raising.
- The last two bytes (canboat's `F` and `G`) stay the same for one alarm id; `F`
  is 1 to 4. Meaning not determined.

The NAC-3's 130856 texts do not always match canboat's `SIMNET_ALARM_ID`, which
comes from the NOS displays' alarm table:

| Id | NAC-3 text | `SIMNET_ALARM_ID` |
|---:|---|---|
| 0x10 (16) | Low boat speed | Low boat speed |
| 0x15 (21) | Navigation data missing | Nav data missing |
| 0x17 (23) | Off heading | XTE |
| 0x3F (63) | Rudder limit | Engine low oil pressure |
| 0x4D (77) | Drive computer missing | Engine warning level 1 |

So an autopilot may number some alarms differently from the displays. Read the
130856 text that follows the command when the id and the source disagree.

### Which alarms are switched on — 130846 "Alert bits"

A display broadcasts which autopilot alarms are switched on in its menu as a
130846 Set (`41 9F FF FF 01 FF FF 15 80 01 08` + 8 bytes). Its key bytes are
`FF 15 80`: group `FF`, key `0x8015`, the 24-bit key 8394239 "Alert bits"
(32789 before canboat 10.2, a key no capture has). The first seven bytes hold 28 two-bit fields: field *n*
is bits 2*n*–2*n*+1, `01` = on, `00` = off. canboat's `SIMNET_ALERT_BITFIELD` names the lower bit of each
field. Switching each alarm off and on in a Triton2 menu confirmed fields 3–18
and 21–25 against those names (#1234). "Low boat speed" and "True wind shift"
are not in this bit field: they are 130845 keys of their own (22296 "AP low boat
speed", where 0 switches the alarm off, and 11524 "True wind shift").

### The alarm record — PGN 130825 (Navico: Alarm)

The alarm *status* is a small fixed record:

| Field | Meaning |
|-------|---------|
| Alarm Id | which alarm (matches the id in 130845 / 130850 / 130856) |
| Alarm State | lifecycle: Normal, Active, Silenced, Acknowledged, Awaiting Acknowledge |
| Alarm Severity | Emergency Alarm, Alarm, Warning, Caution |
| Value | associated value (often 0) |

In practice 130825 mainly re-announces **`Active`** while the condition holds — it
is the *state* view of the alarm. The actual lifecycle (acknowledge, silence,
clear) is driven by the 130850 **commands** above, not by 130825 state changes, so
a listener watching only 130825 sees it stay `Active` even after an acknowledge.
Watch 130850 for the transitions and 130825 for the steady-state severity. The
companion PGN 130856 carries the same id with the human-readable text.

## Timers — PGN 130850, byte 5 = 23

Race and trip timers ride the same 130850 with byte 5 = 23 (Timer); byte 6 is the
timer event (`SIMNET_TIMER_EVENT`):

| Command | meaning |
|---------|---------|
| 61 Race Timer Start | start the race countdown |
| 62 Race Timer Stop | stop it |
| 63 Race Timer Sync | round the countdown to the nearest minute (rolling start) |
| 64 Race Timer Reset | reset it |
| 65 Trip Timer Reset All | reset all trip logs |
| 100 Trip Timer Enable | start a trip log (parameter 1 = trip index) |
| 101 Trip Timer Disable | stop a trip log |

The trip enable/disable commands carry the trip index in the parameter bytes, and
a trip started on one display is picked up network-wide (the distance/time/average
fields then appear on other displays). A *partial* reset of a single field on a
display does **not** go on the wire — only the enable/disable and full-reset
commands are broadcast.

### Timer state — PGN 65305, report 23 (Simnet: Sailing Processor Status)

A B&G sailing processor broadcasts its state once a second as PGN 65305 report
23. Its `Data` field (shown as "Flags") shows whether the race timer runs (bit 0) and which trip
logs are enabled (bits 2 and 3), so a listener can follow the timers without
having seen the 130850 commands. The race timer bit is set in the
`simrad_event_timer_start` and `…_stop` captures and in no other sample.

The same word also tells which processor sent it. The Triton2 display picks
the name from five bits by precedence, so canboat leaves those bits unnamed
("Processor bit 4" and so on) and the name is worked out like this (#1236):

| Bits set (first rule that applies) | Processor |
|---|---|
| 9 | WTP3 |
| 11 and 7 | Hercules WTP |
| 11 and 4 | Hercules |
| 11 | Triton Edge |
| 7 and 10 | H3000 - Hercules |
| 7 | H5000 - Performance |
| 4 | H5000 - Hercules |
| 10 | H3000 - Hydra |
| none of these | H5000 - Hydra |

In the samples: a Triton Edge sends bit 11 alone (`bandg_tritonedge.raw`), a
Hercules bits 4, 8 and 11 (`navico-source-selection.raw`), and an H5000
Performance bits 4 and 7 (`h5000-settings-dumps.raw`).

## Man overboard — PGN 130850 + 127233

A man-overboard is an alarm-class event (byte 5 = 255) with byte 6 = **107 MOB
Activated** / **108 MOB Cancelled**, broadcast to all groups (byte 4 = `0xff`,
no alarm id). Unlike depth/wind alarms — which burst from several devices — the
MOB is emitted only by the **originating display** and is not re-broadcast by the
other devices.

The MOB **position** does not ride 130850; it rides the standard NMEA 2000 PGN
**127233 (Man Overboard Notification)**, emitted by the same source at the same
instant. So a complete MOB is a *pair*: 130850 carries the lifecycle
(Activated/Cancelled) and 127233 carries the latitude/longitude. To follow a MOB
in a capture, watch for the 130850 `MOB Activated` and read the position from the
paired 127233.

## Autopilot commands — PGN 130850, byte 5 = 10

Autopilot mode changes (Auto, Wind, Nav, No Drift), heading/course adjustments and
the like ride 130850 with byte 5 = 10 (AP Command). These share the same 12-byte
frame and the same byte-4 network group as the alarm and timer families.

### Finding the autopilot

Every device broadcasts **PGN 60928 (ISO Address Claim)** at startup and after
renumbering; the autopilot is the one claiming **Device Function 150**. Beware
that `DEVICE_FUNCTION` is an *indirect* lookup — the function number only has
meaning together with the **Device Class**. Function 150 is `Autopilot` only in
class **40** (Steering and Control surfaces); in other classes the same 150 means
Camera (class 20), Bridge (25), Function Controller (30) or Engine Controller
(50). Matching on the function alone will latch onto the wrong device:

```
on PGN 60928:
    if Device Class == 40 and Device Function == 150:
        autopilot_address = message.src
```

The autopilot's address also appears in byte 2 of every 130851 reply, so watching
the replies is an alternative to address-claim tracking.

### The command set

Byte 6 carries the action, from `SIMNET_AP_EVENTS`. The commands canboat models
as their own 130850 variants:

| Byte 6 | Command | canboat id |
|-------:|---------|------------|
| 6 | Standby (disengage) | `simnetCommandApStandby` |
| 9 | Heading mode | `simnetCommandApHeading` |
| 10 | Nav mode | `simnetCommandApNav` |
| 12 | No Drift mode | `simnetCommandApNodrift` |
| 15 | Wind mode | `simnetCommandApWind` |
| 17 | Tack | `simnetCommandApTack` |
| 26 | Change course | `simnetCommandApChangeCourse` |

Non-follow-up steering from a pilot keypad uses byte 5 = 2 (Follow Up) with
byte 6 = 13, `simnetCommandApNonFollowUp`. Byte 8 is the direction: 4 = left
rudder (port), 5 = right rudder (starboard), `0xff` = released. A Triton2 Pilot
Keypad sends two messages on a press, first with `0xff` and then with the
direction, and one with `0xff` on release. It sends nothing while the key is
held, and the rudder keeps moving until the release (#1234; an earlier
description had these sent continuously while pressed).

The mode commands carry no parameters — bytes 8–11 are `0xff`. Only *Change
course* uses the trailing bytes:

| Byte | Field | Meaning |
|------|-------|---------|
| 8 | **Direction** | `SIMNET_DIRECTION`: 2 = Port, 3 = Starboard (4/5 = left/right rudder) |
| 9–10 | **Angle** | `ANGLE_UFIX16`, radians in units of 0.0001, little-endian |

The angle is an unsigned magnitude; the sign lives in Direction. 10° to port is
`Direction = 2`, `Angle = 1745` (0x06d1), because 10 × π/180 = 0.1745 rad.

### The autopilot acknowledges — PGN 130851

An addressed 130850 AP command **is** acknowledged: the autopilot echoes it back
on **PGN 130851 (`Simnet: AP command Reply`)** byte-for-byte, exactly one reply
per command, within roughly 20–70 ms, with byte 2 set to its own address.
Commands sent to Address `0xff` (broadcast) are *not* acknowledged.

So the reply is the direct success/failure signal, and is more reliable than
inferring the outcome from state broadcasts. Watching only the state PGNs is
still useful as a cross-check:

- **PGN 65341 (`Simnet: Autopilot Angle`)** — current mode (`SIMNET_AP_MODE`) and
  angle.
- **PGN 127237 (Heading/Track Control)** — the standard PGN, carrying the active
  heading-to-steer.

**Nav needs confirmation.** After a Nav command the NAC-3 sets bit 7 of its
65305 mode ("Awaiting confirmation"), and a display asks the user to confirm.
If nobody confirms, the NAC-3 goes back to the previous mode after 10 s, without
any 130850 on the bus. In Auto, mode `10 00` became `90 00` and returned to
`10 00`; in Standby, `08 00` became `88 00` and returned (#1234).

An accepted command does not mean the mode engaged: the autopilot refuses
Heading/Wind/Nav when its sensor stack is incomplete (a Triton² logs "Reduced
functionality" when a heading or wind source is missing), so confirm the mode
actually changed rather than trusting the acknowledgement alone.

> **Frame length.** Every 130850 AP command variant is modelled as the full 12
> bytes, matching the fixed layout above. This was not always so: the mode
> commands carried a 24-bit trailing `Reserved` and so came to only 11, while the
> catch-all `simnetApCommand` carried two `Reserved` bytes too many and came to
> 14. Both were corrected against the captured frames.

## Propagation — why an alarm sometimes stays local

An alarm is only network-wide if it is actually broadcast. The same alarm type
can behave differently depending on where it is enabled:

- Raised through a display/instrument that broadcasts: every configured device
  reacts (audible/visual alarm) and the PGNs above appear on the bus.
- Enabled locally on a single controller without broadcasting: it alarms only on
  that device, and other displays stay silent — there is no traffic on the bus.

So when troubleshooting "device A beeps but device B does not", first check
whether the alarm PGNs appear on the bus at all.

## Correlating a capture

To follow an alarm in a capture:

1. Watch **130845** for the configured thresholds (and any live edits).
2. Follow the **130850** commands (Activate / Acknowledge / Silence / Deactivate) —
   note the alarm id (bytes 8–9), the command (byte 6) and the network group (byte 4).
3. Match that id in **130825** for the state and severity (and in **130856** for the
   alarm text).

The same alarm id ties the records together, and the manufacturer code in bytes
0–1 keeps the Simrad and Navico variants of these PGN numbers distinct from the
unrelated uses by other manufacturers.
