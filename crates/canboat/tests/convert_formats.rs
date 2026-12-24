// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Integration smoke for the frame-level `convert --to` output formats.
//! Drives the real `canboat convert` binary: PLAIN in → each new format
//! → (for the text formats) parse back to PLAIN and confirm the header
//! and payload survive the round trip.

use std::io::Write;
use std::process::{Command, Stdio};

fn canboat() -> &'static str {
    env!("CARGO_BIN_EXE_canboat")
}

/// Run `canboat <args>` feeding `input` on stdin; return stdout, or
/// panic with stderr on a non-zero exit.
fn run(args: &[&str], input: &[u8]) -> Vec<u8> {
    let mut child = Command::new(canboat())
        .args(args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn canboat");
    child
        .stdin
        .as_mut()
        .unwrap()
        .write_all(input)
        .expect("write stdin");
    let out = child.wait_with_output().expect("wait canboat");
    assert!(
        out.status.success(),
        "canboat {args:?} exited {:?}\nstderr: {}",
        out.status,
        String::from_utf8_lossy(&out.stderr)
    );
    out.stdout
}

/// Two different `--protocol` values are refused on every path, including
/// the frame-level one that never consults a PGN table.
#[test]
fn two_buses_are_refused_before_any_output() {
    let out = Command::new(canboat())
        .args([
            "convert",
            "--to",
            "plain",
            "--protocol",
            "nmea2000",
            "--protocol",
            "j1939",
        ])
        .stdin(Stdio::null())
        .output()
        .expect("run canboat");
    assert!(!out.status.success());
    assert!(out.stdout.is_empty());
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(stderr.contains("not supported yet"), "{stderr}");
}

/// A J1939 Engine Hours, Revolutions (65253) frame: 500 h, 10^9 revolutions.
const J1939_PLAIN: &[u8] = b"2026-01-01T00:00:00.000Z,6,65253,0,255,8,10,27,00,00,40,42,0f,00\n";
const J1939_BODY: &str = ",6,65253,0,255,8,10,27,00,00,40,42,0f,00\n";

/// A single received fast-packet PGN 127251 record.
const PLAIN: &[u8] = b"2026-01-01T00:00:00.000Z,3,127251,27,255,8,00,ca,8f,f3,ff,25,02,ff\n";
const BODY: &str = ",3,127251,27,255,8,00,ca,8f,f3,ff,25,02,ff";

#[test]
fn ydwg02_round_trips_to_plain() {
    let ydwg = run(&["convert", "--to", "ydwg02"], PLAIN);
    assert!(
        String::from_utf8_lossy(&ydwg).contains(" R 0DF1131B "),
        "ydwg: {ydwg:?}"
    );
    let back = run(&["convert", "--from", "ydwg02", "--to", "plain"], &ydwg);
    let s = String::from_utf8(back).unwrap();
    assert!(s.contains(BODY), "round-trip lost the body: {s}");
}

/// A canboat pseudo PGN (an Actisense gateway's System Status, 262386 =
/// 0x400F2) never went on the bus, and no frame format but PLAIN can carry
/// it: it is skipped, and counted once on stderr. The bus message beside it
/// still comes through.
#[test]
fn pseudo_pgns_stay_out_of_frame_formats() {
    let input = "2016-02-28T19:57:02.480Z,0,262386,0,0,33,01,0e,00,d7,e2,01,00,00,00,00,00,\
                 02,20,04,00,00,01,00,01,00,00,00,4e,62,02,13,00,01,01,1c,01,0a,0e\n\
                 2016-02-28T19:57:02.500Z,2,130306,1,255,8,00,64,00,10,27,fa,ff,ff\n";
    for to in [
        "raw-ascii",
        "n2k-ascii",
        "seasmart",
        "mxpgn",
        "actisense-mxpgn",
        "actisense-ebl",
    ] {
        let mut child = Command::new(canboat())
            .args(["convert", "--to", to])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn canboat");
        child
            .stdin
            .as_mut()
            .unwrap()
            .write_all(input.as_bytes())
            .expect("write stdin");
        let out = child.wait_with_output().expect("wait canboat");
        assert!(out.status.success(), "--to {to} exited {:?}", out.status);
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(
            stderr.contains("skipped 1 message(s) with a canboat pseudo PGN"),
            "--to {to} stderr: {stderr}"
        );
        let back = run(&["convert", "--from", to, "--to", "plain"], &out.stdout);
        let back = String::from_utf8(back).unwrap();
        assert!(!back.contains("262386"), "--to {to} kept it: {back}");
        assert!(
            back.contains(",130306,1,255,8,00,64,00,10,27,fa,ff,ff"),
            "--to {to} lost the bus message: {back}"
        );
    }
    let plain = run(&["convert", "--to", "plain"], input.as_bytes());
    assert_eq!(String::from_utf8(plain).unwrap(), input);
}

/// A pseudo PGN of 8 bytes or fewer is a whole record, not the first
/// frame of a fast-packet: the formats that join fast-packets first skip
/// and count it too.
#[test]
fn a_short_pseudo_pgn_is_counted_when_frames_are_joined() {
    let input = "2016-02-28T19:57:02.480Z,0,262657,0,0,8,01,02,03,04,05,06,07,08\n\
                 2016-02-28T19:57:02.500Z,2,130306,1,255,8,00,64,00,10,27,fa,ff,ff\n";
    for to in ["mxpgn", "actisense-mxpgn", "seasmart"] {
        let out = Command::new(canboat())
            .args(["convert", "--to", to])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .and_then(|mut child| {
                child.stdin.as_mut().unwrap().write_all(input.as_bytes())?;
                child.wait_with_output()
            })
            .expect("run canboat");
        assert!(out.status.success(), "--to {to} exited {:?}", out.status);
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(
            stderr.contains("skipped 1 message(s) with a canboat pseudo PGN"),
            "--to {to} stderr: {stderr}"
        );
        assert!(
            String::from_utf8_lossy(&out.stdout).contains("01FD02"),
            "--to {to} lost the bus message"
        );
    }
}

/// N2K ASCII and an `.ebl`'s N2K records carry whole messages: a
/// fast-packet read as its frames is joined first, not written one frame
/// per message.
#[test]
fn n2k_ascii_and_ebl_get_whole_messages() {
    let input = "$MXPGN,01F805,3824,C69C803AF1E62B00*16\r\n\
                 $MXPGN,01F805,3824,EB49AA3812000D01*60\r\n\
                 $MXPGN,01F805,3824,FB95440C00075102*6D\r\n\
                 $MXPGN,01F805,3824,0033E14000B81503*1A\r\n\
                 $MXPGN,01F805,3824,09FC130000000004*1D\r\n\
                 $MXPGN,01F805,3824,FFFFFF008C005A05*1D\r\n\
                 $MXPGN,01F805,3824,FFFFFFFFFF007F06*60\r\n\
                 $MXPGN,01F801,2801,C1308AC40C5DE343*19\r\n";
    let ascii = run(
        &["convert", "--from", "mxpgn", "--to", "n2k-ascii"],
        input.as_bytes(),
    );
    let ascii = String::from_utf8(ascii).unwrap();
    let lines: Vec<&str> = ascii.lines().collect();
    assert_eq!(lines.len(), 2, "{ascii}");
    let gnss = lines[0].split(' ').collect::<Vec<_>>();
    assert_eq!(gnss[2], "1F805", "{ascii}");
    assert_eq!(gnss[3].len(), 2 * 43, "{ascii}");

    let ebl = run(
        &["convert", "--from", "mxpgn", "--to", "actisense-ebl"],
        input.as_bytes(),
    );
    let back = run(
        &["convert", "--from", "actisense-ebl", "--to", "n2k-ascii"],
        &ebl,
    );
    let back = String::from_utf8(back).unwrap();
    let data = |s: &str| -> Vec<String> {
        s.lines()
            .map(|l| l.split(' ').skip(1).collect::<Vec<_>>().join(" "))
            .collect()
    };
    assert_eq!(data(&back), data(&ascii), "{back}");
}

/// A fast-packet in its `$MXPGN` frames comes out in the same frames: they
/// are joined first, not split a second time.
#[test]
fn mxpgn_round_trips_to_mxpgn() {
    let input = "$MXPGN,01F805,3824,C69C803AF1E62B00*16\r\n\
                 $MXPGN,01F805,3824,EB49AA3812000D01*60\r\n\
                 $MXPGN,01F805,3824,FB95440C00075102*6D\r\n\
                 $MXPGN,01F805,3824,0033E14000B81503*1A\r\n\
                 $MXPGN,01F805,3824,09FC130000000004*1D\r\n\
                 $MXPGN,01F805,3824,FFFFFF008C005A05*1D\r\n\
                 $MXPGN,01F805,3824,FFFFFFFFFF007F06*60\r\n\
                 $MXPGN,01F801,2801,C1308AC40C5DE343*19\r\n";
    let out = run(
        &["convert", "--from", "mxpgn", "--to", "mxpgn"],
        input.as_bytes(),
    );
    assert_eq!(String::from_utf8(out).unwrap(), input);
}

/// The same `$MXPGN` frames as SeaSmart: one `$PCDIN` per whole message,
/// which reads back to the same data.
#[test]
fn mxpgn_frames_become_whole_seasmart_messages() {
    let input = "$MXPGN,01F805,3824,C69C803AF1E62B00*16\r\n\
                 $MXPGN,01F805,3824,EB49AA3812000D01*60\r\n\
                 $MXPGN,01F805,3824,FB95440C00075102*6D\r\n\
                 $MXPGN,01F805,3824,0033E14000B81503*1A\r\n\
                 $MXPGN,01F805,3824,09FC130000000004*1D\r\n\
                 $MXPGN,01F805,3824,FFFFFF008C005A05*1D\r\n\
                 $MXPGN,01F805,3824,FFFFFFFFFF007F06*60\r\n\
                 $MXPGN,01F801,2801,C1308AC40C5DE343*19\r\n";
    let out = run(
        &["convert", "--from", "mxpgn", "--to", "seasmart"],
        input.as_bytes(),
    );
    let pcdin = String::from_utf8(out).unwrap();
    assert_eq!(
        pcdin,
        "$PCDIN,01F805,00000000,24,E6F13A809CC60D001238AA49EB5107000C4495FB15B80040E1\
         33000000000013FC095A008C00FFFFFF7F00*2D\r\n\
         $PCDIN,01F801,00000000,01,43E35D0CC48A30C1*23\r\n"
    );
    let back = run(
        &["convert", "--from", "seasmart", "--to", "plain"],
        pcdin.as_bytes(),
    );
    let back = String::from_utf8(back).unwrap();
    assert!(
        back.contains(",0,129025,1,255,8,43,e3,5d,0c,c4,8a,30,c1"),
        "{back}"
    );
    assert!(back.contains(",0,129029,36,255,43,e6,f1,3a,80,"), "{back}");
}

/// A wrong checksum drops the sentence, unless --ignore-checksum.
#[test]
fn ignore_checksum_takes_a_wrong_one() {
    let wrong = b"$PCDIN,01F119,00000000,0F,2AAF00D1067414FF*21\n";
    let out = run(&["convert", "--from", "seasmart", "--to", "plain"], wrong);
    assert!(out.is_empty(), "{}", String::from_utf8_lossy(&out));
    let out = run(&["convert", "--to", "plain", "--ignore-checksum"], wrong);
    let out = String::from_utf8(out).unwrap();
    assert!(
        out.contains(",0,127257,15,255,8,2a,af,00,d1,06,74,14,ff"),
        "{out}"
    );
}

#[test]
fn actisense_round_trips_to_plain() {
    let acti = run(&["convert", "--to", "actisense"], PLAIN);
    assert!(
        String::from_utf8_lossy(&acti).starts_with('A'),
        "acti: {acti:?}"
    );
    let back = run(&["convert", "--from", "actisense", "--to", "plain"], &acti);
    let s = String::from_utf8(back).unwrap();
    assert!(s.contains(BODY), "round-trip lost the body: {s}");
}

/// `--to json` leads with the same producer banner `analyzer` emits.
/// `n2kd` reads `"units"` off it to pick the schema it rebuilds records
/// against, so a missing banner means a stream decoded in the wrong
/// unit system, silently.
#[test]
fn json_leads_with_the_version_banner() {
    let out = run(&["convert", "--to", "json"], PLAIN);
    let s = String::from_utf8(out).unwrap();
    let banner = s.lines().next().expect("a first line");
    assert!(banner.starts_with(r#"{"version":"#), "banner: {banner}");
    assert!(banner.contains(r#""units":"si""#), "banner: {banner}");
    assert!(
        banner.contains(r#""showLookupValues":false"#),
        "banner: {banner}"
    );
    // …and the records still follow it.
    assert!(
        s.lines()
            .nth(1)
            .is_some_and(|l| l.contains("\"pgn\":127251"))
    );
}

#[test]
fn banner_tracks_the_output_shape() {
    let metric = String::from_utf8(run(
        &["convert", "--to", "json", "--units", "metric", "--nv"],
        PLAIN,
    ))
    .unwrap();
    let banner = metric.lines().next().unwrap();
    assert!(banner.contains(r#""units":"std""#), "banner: {banner}");
    assert!(
        banner.contains(r#""showLookupValues":true"#),
        "banner: {banner}"
    );
}

/// The banner names the table the records were decoded against: the
/// same PGN number means different things on NMEA 2000 and J1939.
#[test]
fn banner_names_the_protocol() {
    let n2k = String::from_utf8(run(&["convert", "--to", "json"], PLAIN)).unwrap();
    let banner = n2k.lines().next().unwrap();
    assert!(
        banner.contains(r#""protocol":"nmea2000""#),
        "banner: {banner}"
    );

    let j1939 = String::from_utf8(run(
        &["convert", "--to", "json", "--protocol", "j1939"],
        J1939_PLAIN,
    ))
    .unwrap();
    let banner = j1939.lines().next().unwrap();
    assert!(banner.contains(r#""protocol":"j1939""#), "banner: {banner}");
}

/// A J1939 JSON stream re-encodes against the J1939 table when asked
/// to, and is refused, naming the fix, when read as NMEA 2000.
#[test]
fn a_j1939_json_stream_needs_protocol_j1939() {
    let json = run(
        &["convert", "--to", "json", "--protocol", "j1939"],
        J1939_PLAIN,
    );
    let plain = String::from_utf8(run(
        &[
            "convert",
            "--from",
            "json",
            "--to",
            "plain",
            "--protocol",
            "j1939",
        ],
        &json,
    ))
    .unwrap();
    assert!(plain.ends_with(J1939_BODY), "round trip: {plain}");

    let out = Command::new(canboat())
        .args(["convert", "--from", "json", "--to", "plain"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .and_then(|mut child| {
            child.stdin.take().unwrap().write_all(&json)?;
            child.wait_with_output()
        })
        .expect("run canboat");
    assert!(!out.status.success());
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(stderr.contains("--protocol j1939"), "{stderr}");
}

#[test]
fn no_banner_suppresses_it_and_text_never_has_one() {
    let bare = String::from_utf8(run(&["convert", "--to", "json", "--no-banner"], PLAIN)).unwrap();
    assert!(
        !bare.contains("\"version\""),
        "banner leaked through --no-banner: {bare}"
    );
    // canboat C emits no banner in text mode either.
    let text = String::from_utf8(run(&["convert", "--to", "text"], PLAIN)).unwrap();
    assert!(!text.contains("\"version\""), "text got a banner: {text}");
}

/// The banner must not break `--from json`: it is not a record, and the
/// re-encoder skips `{"version":…}` lines. Uses PGN 127250 rather than
/// the shared `PLAIN` fixture because 127251's trailing Reserved field
/// renders as a hex display string that the encoder can't take back —
/// a pre-existing limitation, unrelated to the banner.
const HEADING: &[u8] = b"2026-01-01T00:00:00.000Z,3,127250,27,255,8,00,ca,8f,ff,7f,ff,7f,fd\n";

#[test]
fn json_round_trips_through_its_own_banner() {
    let json = run(&["convert", "--to", "json", "--nv"], HEADING);
    assert!(String::from_utf8_lossy(&json).starts_with(r#"{"version":"#));
    let back = run(&["convert", "--from", "json", "--to", "plain"], &json);
    assert_eq!(
        String::from_utf8(back).unwrap().as_bytes(),
        HEADING,
        "round trip through the banner is not byte-exact"
    );
}

/// `--from json` reads bare physical values against the unit system the
/// input's *banner* declares, not the one `--units` asks for on output.
/// That makes the pair a unit converter — and, more importantly, stops a
/// canboat C `"units":"std"` stream from having its degrees re-encoded
/// as radians now that SI is the default.
#[test]
fn json_input_follows_the_banners_units() {
    // Metric out: heading in degrees, banner says "std".
    let metric = run(&["convert", "--to", "json", "--units", "metric"], HEADING);
    let s = String::from_utf8(metric.clone()).unwrap();
    assert!(s.lines().next().unwrap().contains(r#""units":"std""#));
    assert!(s.contains(r#""heading":210.9"#), "metric json: {s}");

    // Feed it back with the default (SI) output: the same record must
    // come out in radians, not have 210.9 read as radians.
    let si = String::from_utf8(run(&["convert", "--from", "json"], &metric)).unwrap();
    assert!(si.lines().next().unwrap().contains(r#""units":"si""#));
    assert!(si.contains(r#""heading":3.68"#), "si json: {si}");
}

#[test]
fn the_banner_outranks_the_units_flag_on_input() {
    // SI-bannered input, `--units metric` on the command line: the flag
    // governs the output, the banner governs how the input is read, so
    // the wire bits survive.
    let si_json = run(&["convert", "--to", "json"], HEADING);
    let back = run(
        &[
            "convert", "--from", "json", "--to", "plain", "--units", "metric",
        ],
        &si_json,
    );
    assert_eq!(
        String::from_utf8(back).unwrap().as_bytes(),
        HEADING,
        "banner-declared input units were ignored"
    );
}

#[test]
fn actisense_ebl_emits_binary_framing() {
    // EBL is output-only; assert it produced a binary record that opens
    // with the `ESC SOH` timestamp-header framing.
    let ebl = run(&["convert", "--to", "actisense-ebl"], PLAIN);
    assert!(ebl.len() > 16, "ebl too short: {ebl:?}");
    assert_eq!(&ebl[..2], &[0x1b, 0x01], "expected ESC SOH opener");
}

/// Drop every `"timestamp":"…",` from JSON lines: a BST-D0 message
/// carries only the device's own clock, so its frames have none.
fn without_timestamps(json: &[u8]) -> String {
    let text = String::from_utf8_lossy(json);
    let mut out = String::new();
    let mut rest = text.as_ref();
    while let Some(i) = rest.find("\"timestamp\":\"") {
        out.push_str(&rest[..i]);
        let after = &rest[i + "\"timestamp\":\"".len()..];
        let end = after
            .find("\",")
            .expect("timestamp is followed by another field");
        rest = &after[end + 2..];
    }
    out.push_str(rest);
    out
}

/// Actisense BST-D0 messages (#993), as a W2K-1 sends them in its
/// Actisense mode. The fixture is pgn-test.in's 31 messages, 23 of them
/// fast-packets, written from the Actisense SDK's description of BST-D0
/// and BDTP (13 of its DLEs are doubled). They decode exactly as
/// pgn-test.in does.
#[test]
fn bst_d0_decodes_as_pgn_test() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../analyzer/tests");
    let plain = std::fs::read(dir.join("pgn-test.in")).expect("read pgn-test.in");
    let bst = std::fs::read(dir.join("pgn-test-bst-d0.bin")).expect("read fixture");
    let want = without_timestamps(&run(&["convert", "--no-banner"], &plain));
    let got = without_timestamps(&run(
        &["convert", "--no-banner", "--from", "n2k-actisense"],
        &bst,
    ));
    assert_eq!(got.lines().count(), 31);
    assert_eq!(got, want);
}

/// Actisense BST-95 raw CAN frames (#1011), as a PRO-NDC-1E2K or W2K-1
/// sends them in its "CAN Actisense" mode. The fixture is pgn-test.in's 31
/// messages as 115 CAN frames: the 26 fast-packets split into their frames,
/// written from the Actisense SDK's description of BST-95 and BDTP (18 of
/// its DLEs are doubled). Joined again, they decode exactly as pgn-test.in
/// does.
#[test]
fn bst_95_decodes_as_pgn_test() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../analyzer/tests");
    let plain = std::fs::read(dir.join("pgn-test.in")).expect("read pgn-test.in");
    let bst = std::fs::read(dir.join("pgn-test-bst-95.bin")).expect("read fixture");
    let want = without_timestamps(&run(&["convert", "--no-banner"], &plain));
    let got = without_timestamps(&run(
        &["convert", "--no-banner", "--from", "raw-actisense"],
        &bst,
    ));
    assert_eq!(got.lines().count(), 31);
    assert_eq!(got, want);
}

/// Waveshare USB-CAN-A frames (#1016), as the adapter sends them on its
/// serial port. The fixture is pgn-test.in's 31 messages as 115 20-byte
/// frames, the fast-packets split per canboat.json, written by a script
/// apart from canboat's encoder, from Waveshare's description of the
/// protocol. Joined again, they decode exactly as pgn-test.in does.
#[test]
fn usb_can_a_decodes_as_pgn_test() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../analyzer/tests");
    let plain = std::fs::read(dir.join("pgn-test.in")).expect("read pgn-test.in");
    let capture = std::fs::read(dir.join("pgn-test-usb-can-a.bin")).expect("read fixture");
    assert_eq!(capture.len(), 115 * 20);
    let want = without_timestamps(&run(&["convert", "--no-banner"], &plain));
    let got = without_timestamps(&run(
        &["convert", "--no-banner", "--from", "usb-can-a"],
        &capture,
    ));
    assert_eq!(got.lines().count(), 31);
    assert_eq!(got, want);
}

/// The frames of the USB-CAN-A capture above as the 13-byte records an EByte
/// ECAN gateway sends, made apart from canboat's encoder from the layout in
/// EByte's manuals.
#[test]
fn ebyte_decodes_as_pgn_test() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../analyzer/tests");
    let plain = std::fs::read(dir.join("pgn-test.in")).expect("read pgn-test.in");
    let capture = std::fs::read(dir.join("pgn-test-ebyte.bin")).expect("read fixture");
    assert_eq!(capture.len(), 115 * 13);
    let want = without_timestamps(&run(&["convert", "--no-banner"], &plain));
    let got = without_timestamps(&run(
        &["convert", "--no-banner", "--from", "ebyte"],
        &capture,
    ));
    assert_eq!(got.lines().count(), 31);
    assert_eq!(got, want);
}

/// `canboat convert --to plain` on `candump2analyzer/tests/<name>.in`, with
/// the timestamp column taken off each line, against `<name>.out` there.
/// The candump styles in these files carry no time and candump2analyzer
/// stamps them with the wall clock, so both sides compare what follows.
fn candump_matches_candump2analyzer(name: &str) -> usize {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../candump2analyzer/tests");
    let input = std::fs::read(dir.join(format!("{name}.in"))).expect("read .in");
    let want = std::fs::read_to_string(dir.join(format!("{name}.out"))).expect("read .out");
    let out = run(&["convert", "--no-banner", "--to", "plain"], &input);
    let got: String = String::from_utf8(out)
        .expect("utf-8")
        .lines()
        .map(|l| format!("{}\n", l.split_once(',').map_or(l, |(_, rest)| rest)))
        .collect();
    assert_eq!(got, want.replace("\r\n", "\n"), "{name}");
    got.lines().count()
}

/// candump in the style of the Angstrom distribution's can-utils (#998).
/// The capture starts with candump's `interface = …` banner, which must
/// not make format detection pick PLAIN.
#[test]
fn candump_angstrom_matches_candump2analyzer() {
    assert_eq!(candump_matches_candump2analyzer("angstrom"), 51);
}

/// Lines whose bytes do not match their `[len]` (cut short, more bytes
/// than declared, or more than 8) are skipped by both readers, in both
/// styles that declare a length. Tabs and runs of spaces between the bytes
/// are read as they come, and `candump -a`'s ASCII column is allowed.
#[test]
fn candump_bad_lengths_match_candump2analyzer() {
    assert_eq!(candump_matches_candump2analyzer("angstrom-bad-length"), 5);
    assert_eq!(candump_matches_candump2analyzer("debian-bad-length"), 2);
}

/// candump's pretty style after a `candump -t` timestamp: epoch seconds,
/// a local date and time, and seconds since the previous or first frame
/// (#1187). The timestamps are checked in the candump reader's own tests.
#[test]
fn candump_timed_matches_candump2analyzer() {
    for name in ["candump-t-epoch", "candump-t-date", "candump-t-relative"] {
        assert_eq!(candump_matches_candump2analyzer(name), 2, "{name}");
    }
}

/// `candump -tA` prints the capturing host's local time: read in the zone
/// `TZ` names and written in UTC, daylight saving time included. Unix only:
/// on Windows the local zone is the system's, whatever `TZ` says.
#[cfg(unix)]
#[test]
fn candump_local_time_is_read_in_the_hosts_zone() {
    let input = " (2023-11-14 22:13:19.123456)  can0  09F80103   [8]  C1 30 8A C4 0C 5D E3 43\n\
                  (2023-07-14 22:13:19.123456)  can0  09F80103   [8]  C1 30 8A C4 0C 5D E3 43\n";
    for (tz, want) in [
        (
            "UTC",
            ["2023-11-14T22:13:19.123Z", "2023-07-14T22:13:19.123Z"],
        ),
        (
            "Europe/Amsterdam",
            ["2023-11-14T21:13:19.123Z", "2023-07-14T20:13:19.123Z"],
        ),
    ] {
        let mut child = Command::new(canboat())
            .args(["convert", "--to", "plain"])
            .env("TZ", tz)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn canboat");
        child
            .stdin
            .as_mut()
            .unwrap()
            .write_all(input.as_bytes())
            .expect("write stdin");
        let out = child.wait_with_output().expect("wait canboat");
        let got: Vec<String> = String::from_utf8(out.stdout)
            .unwrap()
            .lines()
            .map(|l| l.split(',').next().unwrap_or("").to_string())
            .collect();
        assert_eq!(got, want, "TZ={tz}");
    }
}

/// One BDTP-framed BST-95 message from the bus: `data` (at most 8 bytes)
/// with the identifier of `prio`, `pgn` (PDU2), `src`.
fn bst95(prio: u8, pgn: u32, src: u8, data: &[u8]) -> Vec<u8> {
    let mut m = vec![
        0x95,
        6 + data.len() as u8,
        0,
        0,
        src,
        pgn as u8,
        (pgn >> 8) as u8,
        (prio << 2) | (pgn >> 16) as u8,
    ];
    m.extend_from_slice(data);
    let sum = m.iter().fold(0u8, |s, &b| s.wrapping_add(b));
    m.push(0u8.wrapping_sub(sum));
    let mut out = vec![0x10, 0x02];
    for b in m {
        out.push(b);
        if b == 0x10 {
            out.push(0x10);
        }
    }
    out.extend_from_slice(&[0x10, 0x03]);
    out
}

/// PGN 130816 is a fast-packet on NMEA 2000 but a single frame on J1939, so
/// a BST-95 capture read with `--protocol j1939` gives the frame as it is,
/// where NMEA 2000 waits for the rest of a fast-packet that never comes.
#[test]
fn bst_95_follows_the_protocol() {
    // Read as a fast-packet, its first two bytes say: sequence 1, frame 0,
    // a message of 20 bytes.
    let frame = bst95(6, 130816, 0x2a, &[0x20, 0x14, 2, 3, 4, 5, 6, 7]);
    let j1939 = run(
        &[
            "convert",
            "--from",
            "raw-actisense",
            "--protocol",
            "j1939",
            "--to",
            "plain",
        ],
        &frame,
    );
    let j1939 = String::from_utf8(j1939).unwrap();
    assert!(
        j1939.contains(",6,130816,42,255,8,20,14,02,03,04,05,06,07"),
        "{j1939}"
    );
    let n2k = run(
        &["convert", "--from", "raw-actisense", "--to", "plain"],
        &frame,
    );
    assert!(
        !String::from_utf8(n2k).unwrap().contains("130816"),
        "on NMEA 2000 it is the first frame of a fast-packet"
    );
}

/// `--manufacturer-allow` and `-deny` keep a device by what it claims, and see
/// the claim even when `--pgn` leaves it out. Every claim itself passes, as
/// network management (canboat#1177).
#[test]
fn manufacturers_are_filtered_by_device() {
    // Source 1 claims Victron (358), source 2 B&G (381); source 3 never says.
    let input = b"\
2024-01-01T00:00:00.000Z,2,127250,1,255,8,00,00,00,ff,7f,ff,7f,fd
2024-01-01T00:00:00.100Z,6,60928,1,255,8,00,00,c0,2c,00,00,00,80
2024-01-01T00:00:00.200Z,6,60928,2,255,8,00,00,a0,2f,00,00,00,80
2024-01-01T00:00:00.300Z,2,127250,1,255,8,01,00,00,ff,7f,ff,7f,fd
2024-01-01T00:00:00.400Z,2,127250,2,255,8,02,00,00,ff,7f,ff,7f,fd
2024-01-01T00:00:00.500Z,2,127250,3,255,8,03,00,00,ff,7f,ff,7f,fd
";
    let sources = |args: &[&str]| -> Vec<(u32, u8)> {
        let mut all = vec!["convert", "--no-banner", "-"];
        all.extend_from_slice(args);
        String::from_utf8(run(&all, input))
            .unwrap()
            .lines()
            .map(|line| {
                let record: serde_json::Value = serde_json::from_str(line).unwrap();
                (
                    record["pgn"].as_u64().unwrap() as u32,
                    record["src"].as_u64().unwrap() as u8,
                )
            })
            .collect()
    };
    let allowed = sources(&["--manufacturer-allow", "victron"]);
    assert_eq!(allowed, [(60928, 1), (60928, 2), (127250, 1)]);
    let denied = sources(&["--manufacturer-deny", "b&g"]);
    assert_eq!(denied, [(60928, 1), (60928, 2), (127250, 1)]);
    let both = sources(&["--manufacturer-allow", "358,381", "--pgn", "127250"]);
    assert_eq!(both, [(127250, 1), (127250, 2)]);

    // A capture whose format says its lines are whole messages: this one is
    // B&G's own, not a fast-packet frame, though it is 8 bytes on a fast PGN.
    let whole =
        b"# format=FAST\n2024-01-01T00:00:00.000Z,7,130820,7,255,8,7d,99,01,02,03,04,05,06\n";
    let plain = run(
        &[
            "convert",
            "--to",
            "plain",
            "-",
            "--manufacturer-allow",
            "b&g",
        ],
        whole,
    );
    assert_eq!(String::from_utf8(plain).unwrap().lines().count(), 1);

    // The list follows --protocol.
    let list = |args: &[&str]| String::from_utf8(run(args, b"")).unwrap();
    let marine = list(&["convert", "--list-manufacturers"]);
    let j1939 = list(&["convert", "--protocol", "j1939", "--list-manufacturers"]);
    assert!(marine.contains("Victron Energy"), "{marine}");
    assert!(j1939.contains("Motorenfabrik Hatz"), "{j1939}");
    assert!(!marine.contains("Motorenfabrik Hatz"));

    // The same on frames, passed on as frames.
    let mut all = vec![
        "convert",
        "--to",
        "plain",
        "-",
        "--manufacturer-deny",
        "381",
    ];
    let plain = String::from_utf8(run(&all, input)).unwrap();
    assert_eq!(plain.lines().count(), 3, "{plain}");
    all.truncate(4);
    assert_eq!(
        String::from_utf8(run(&all, input)).unwrap().lines().count(),
        6
    );
}

/// RAW ASCII lines are CAN frames, so a binary reader's whole messages go
/// out in their fast-packet frames: the 31 messages of the USB-CAN-A fixture
/// become its 115 frames again, and read back they decode as pgn-test.in
/// does, with no line refused.
#[test]
fn raw_ascii_from_a_binary_input_is_one_frame_per_line() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../analyzer/tests");
    let plain = std::fs::read(dir.join("pgn-test.in")).expect("read pgn-test.in");
    let capture = std::fs::read(dir.join("pgn-test-usb-can-a.bin")).expect("read fixture");
    let raw = run(
        &["convert", "--from", "usb-can-a", "--to", "raw-ascii"],
        &capture,
    );
    let raw = String::from_utf8(raw).unwrap();
    assert_eq!(raw.lines().count(), 115, "{raw}");
    for line in raw.lines() {
        // `<time> R <canid>` and at most 8 data bytes.
        assert!(line.split(' ').count() <= 3 + 8, "{line}");
    }
    let out = Command::new(canboat())
        .args(["convert", "--no-banner", "--from", "raw-ascii"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .and_then(|mut child| {
            child.stdin.take().unwrap().write_all(raw.as_bytes())?;
            child.wait_with_output()
        })
        .expect("run canboat");
    assert!(out.status.success());
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(!stderr.contains("malformed"), "{stderr}");
    let want = without_timestamps(&run(&["convert", "--no-banner"], &plain));
    assert_eq!(without_timestamps(&out.stdout), want);
}

/// A coalesced PLAIN line of a fast-packet goes out in its frames too, as
/// the binary inputs' messages do.
#[test]
fn raw_ascii_splits_a_coalesced_line() {
    let input = b"2026-01-01T00:00:00.000Z,3,129029,36,255,43,e6,f1,3a,80,9c,c6,0d,00,12,38,\
aa,49,eb,51,07,00,0c,44,95,fb,15,b8,00,40,e1,33,00,00,00,00,00,13,fc,09,5a,00,8c,00,ff,ff,ff,7f,00\n";
    let raw = String::from_utf8(run(&["convert", "--to", "raw-ascii"], input)).unwrap();
    let lines: Vec<&str> = raw.lines().collect();
    assert_eq!(lines.len(), 7, "{raw}");
    assert_eq!(lines[0], "00:00:00.000 R 0DF80524 00 2B E6 F1 3A 80 9C C6");
    assert_eq!(lines[6], "00:00:00.000 R 0DF80524 06 7F 00 FF FF FF FF FF");
}

/// Input that is CAN frames already keeps every one of them, in order: the
/// frames of an ISO TP transfer, which no longer message replaces, and those
/// of interleaved fast-packets.
#[test]
fn raw_ascii_keeps_the_frames_of_a_capture() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../analyzer/tests");
    let input = std::fs::read_to_string(dir.join("j1939-iso-tp.in")).expect("read fixture");
    // `can0  1CECFF21   [8]  20 0C …`: the identifier and the data.
    let want: Vec<String> = input
        .lines()
        .filter_map(|l| {
            let mut words = l.split_whitespace();
            (words.next()? == "can0").then_some(())?;
            let id = words.next()?;
            words.next()?;
            Some(format!("{id} {}", words.collect::<Vec<_>>().join(" ")))
        })
        .collect();
    assert!(want.len() >= 4, "{input}");
    let raw = run(
        &["convert", "--protocol", "j1939", "--to", "raw-ascii"],
        input.as_bytes(),
    );
    let raw = String::from_utf8(raw).unwrap();
    let got: Vec<&str> = raw
        .lines()
        .map(|l| l.splitn(3, ' ').nth(2).unwrap())
        .collect();
    assert_eq!(got, want);

    // A message of source 7 between two frames of its fast-packet, which says
    // the manufacturer: the filter knows it from the first frame.
    let mixed = "00:00:00.000 R 1DFF0407 00 09 7D 99 01 02 03 04\n\
                 00:00:00.001 R 09F11207 01 00 00 FF 7F FF 7F FD\n\
                 00:00:00.002 R 1DFF0407 01 05 06 07 FF FF FF FF\n";
    for filter in [&[][..], &["--manufacturer-allow", "b&g"][..]] {
        let mut args = vec!["convert", "--to", "raw-ascii"];
        args.extend_from_slice(filter);
        let raw = String::from_utf8(run(&args, mixed.as_bytes())).unwrap();
        assert_eq!(raw, mixed, "{filter:?}");
    }
}

/// A message that is neither a fast-packet nor fits a frame came by ISO TP,
/// and goes out so: to all, and to one address, from a line and from a
/// binary input. Read back it is the same message.
#[test]
fn a_long_message_goes_out_as_an_iso_tp_transfer() {
    for dst in [255, 5] {
        let line = format!(
            "2024-01-01T00:00:00.000Z,6,65226,33,{dst},12,a1,a2,a3,a4,a5,a6,a7,a8,a9,aa,ab,ac\n"
        );
        let args = |from, to| ["convert", "--protocol", "j1939", "--from", from, "--to", to];
        let ebl = run(&args("plain", "actisense-ebl"), line.as_bytes());
        for (from, input) in [("plain", line.as_bytes()), ("actisense-ebl", &ebl)] {
            for to in ["raw-ascii", "mxpgn"] {
                let frames = run(&args(from, to), input);
                let text = String::from_utf8(frames.clone()).unwrap();
                assert_eq!(text.lines().count(), 3, "{from} to {to}: {text}");
                let back = run(&args(to, "actisense"), &frames);
                let back = String::from_utf8(back).unwrap();
                assert!(
                    back.contains("A1A2A3A4A5A6A7A8A9AAABAC"),
                    "{from} to {to}: {back}"
                );
            }
        }
    }
}

/// `--pgn` is about the message, not the frames that carry it.
#[test]
fn a_pgn_filter_keeps_a_long_message() {
    let input = b"2024-01-01T00:00:00.000Z,6,65226,33,255,12,a1,a2,a3,a4,a5,a6,a7,a8,a9,aa,ab,ac\n\
2024-01-01T00:00:00.001Z,6,65227,33,255,12,b1,b2,b3,b4,b5,b6,b7,b8,b9,ba,bb,bc\n";
    let args = [
        "convert",
        "--protocol",
        "j1939",
        "--to",
        "raw-ascii",
        "--pgn",
        "65226",
    ];
    let raw = String::from_utf8(run(&args, input)).unwrap();
    assert_eq!(raw.lines().count(), 3, "{raw}");
    assert!(raw.contains("A1 A2") && !raw.contains("B1 B2"), "{raw}");
}

/// A fast-packet PGN with more data than a fast-packet holds goes by ISO TP.
#[test]
fn a_message_too_long_for_a_fast_packet_goes_by_iso_tp() {
    let line = format!(
        "2024-01-01T00:00:00.000Z,3,126208,33,255,224{}\n",
        ",5a".repeat(224)
    );
    let raw = run(&["convert", "--to", "raw-ascii"], line.as_bytes());
    assert_eq!(String::from_utf8_lossy(&raw).lines().count(), 1 + 32);
    let back = run(
        &["convert", "--from", "raw-ascii", "--to", "actisense"],
        &raw,
    );
    assert!(String::from_utf8(back).unwrap().contains(&"5A".repeat(224)));
}

/// A whole message between the frames of fast-packets with the same PGN and
/// source gets the number of none that is unfinished, whose reader would
/// lose it: not of the last one seen, nor of one before that.
#[test]
fn a_split_message_does_not_break_an_unfinished_one() {
    let frame = |data| format!("2024-01-01T00:00:00.000Z,7,130820,7,255,8,{data}\n");
    let whole = "2024-01-01T00:00:00.001Z,7,130820,7,255,9,7d,99,0a,0b,0c,0d,0e,0f,10\n";
    let heads = |input: String| -> Vec<String> {
        let args = ["convert", "--from", "plain-mix-fast", "--to", "raw-ascii"];
        String::from_utf8(run(&args, input.as_bytes()))
            .unwrap()
            .lines()
            .map(|l| l.split(' ').nth(3).unwrap().to_string())
            .collect()
    };
    let (first, last) = ("09,7d,99,01,02,03,04", "05,06,07,ff,ff,ff,ff");
    let one = frame(format!("00,{first}")) + whole + &frame(format!("01,{last}"));
    assert_eq!(heads(one), ["00", "20", "21", "01"]);
    let two = frame(format!("20,{first}"))
        + &frame(format!("00,{first}"))
        + whole
        + &frame(format!("01,{last}"))
        + whole
        + &frame(format!("21,{last}"));
    assert_eq!(heads(two), ["20", "00", "40", "41", "01", "60", "61", "21"]);
    // Three frames, the last before the second.
    let swapped = frame("00,14,7d,99,01,02,03,04".into())
        + &frame("02,0c,0d,0e,0f,10,11,12".into())
        + whole
        + &frame("01,05,06,07,08,09,0a,0b".into());
    assert_eq!(heads(swapped), ["00", "02", "20", "21", "01"]);
    // The end of an older message is not that of the one that starts after.
    let orphan = frame(format!("01,{last}"))
        + &frame(format!("00,{first}"))
        + whole
        + &frame(format!("01,{last}"));
    assert_eq!(heads(orphan), ["01", "00", "20", "21", "01"]);
}

/// The last bytes of the output, still in a buffer at the end of the input,
/// fail too.
#[cfg(target_os = "linux")]
#[test]
fn a_write_error_at_the_end_is_an_error() {
    let line = b"2024-01-01T00:00:00.000Z,2,127250,1,255,8,01,00,00,ff,7f,ff,7f,fd\n";
    for to in ["json", "text", "plain"] {
        let full = std::fs::OpenOptions::new()
            .write(true)
            .open("/dev/full")
            .unwrap();
        let mut child = Command::new(canboat())
            .args(["convert", "--no-banner", "--to", to])
            .stdin(Stdio::piped())
            .stdout(full)
            .stderr(Stdio::null())
            .spawn()
            .unwrap();
        child.stdin.take().unwrap().write_all(line).unwrap();
        assert!(!child.wait().unwrap().success(), "{to}");
    }
}

/// A conversion whose output goes away stops at once with an error, rather
/// than reading on: a live gateway never ends its input. Each case feeds
/// its input for as long as the process runs, and has it gone well before
/// the time is up.
#[test]
fn a_write_error_stops_the_conversion() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../analyzer/tests");
    let plain = std::fs::read(dir.join("pgn-test.in")).expect("read pgn-test.in");
    let capture = std::fs::read(dir.join("pgn-test-usb-can-a.bin")).expect("read fixture");
    let cases: [(&[&str], &[u8]); 4] = [
        // Text output has no banner, whose write would fail first.
        (
            &["convert", "--from", "usb-can-a", "--to", "text"],
            &capture,
        ),
        (&["convert", "--to", "text"], &plain),
        (
            &["convert", "--from", "usb-can-a", "--to", "raw-ascii"],
            &capture,
        ),
        (&["convert", "--to", "plain"], &plain),
    ];
    for (args, input) in cases {
        let mut child = Command::new(canboat())
            .args(args)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn canboat");
        drop(child.stdout.take());
        let mut stdin = child.stdin.take().unwrap();
        // Apart, as a process that hangs without reading blocks it. Ends once
        // the process has gone.
        let input = input.to_vec();
        let feeder = std::thread::spawn(move || while stdin.write_all(&input).is_ok() {});
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
        let status = loop {
            if let Some(status) = child.try_wait().expect("wait canboat") {
                break status;
            }
            if std::time::Instant::now() >= deadline {
                child.kill().expect("kill canboat");
                panic!("{args:?} still runs with its output gone");
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        };
        feeder.join().unwrap();
        assert!(!status.success(), "{args:?} exited {status:?}");
    }
}

/// `--from` is ignored for a `.pcap` container, which is read as PLAIN
/// whatever it says, so a binary `--from` does not drop its frames.
#[test]
fn a_binary_from_is_ignored_for_a_pcap() {
    // One SocketCAN record: CAN id 0x09F50B23 with the EFF flag, PGN 128267.
    let mut pcap = Vec::new();
    pcap.extend_from_slice(&0xa1b2_c3d4u32.to_le_bytes());
    pcap.extend_from_slice(&[0u8; 16]); // version, timezone, accuracy, snaplen
    pcap.extend_from_slice(&227u32.to_le_bytes()); // LINKTYPE_CAN_SOCKETCAN
    pcap.extend_from_slice(&1_502_984_881u32.to_le_bytes()); // ts_sec
    pcap.extend_from_slice(&664_000u32.to_le_bytes()); // ts_usec
    pcap.extend_from_slice(&16u32.to_le_bytes()); // incl_len
    pcap.extend_from_slice(&16u32.to_le_bytes()); // orig_len
    pcap.extend_from_slice(&0x89F5_0B23u32.to_be_bytes());
    pcap.extend_from_slice(&[8, 0, 0, 0]); // dlc, flags/pad
    pcap.extend_from_slice(&[0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0xff]);
    let path = std::env::temp_dir().join(format!("canboat-from-{}.pcap", std::process::id()));
    std::fs::write(&path, &pcap).expect("write pcap");
    let file = path.to_str().unwrap();
    for from in [
        "usb-can-a",
        "actisense-ebl",
        "raw-actisense",
        "json",
        "raw-ascii",
    ] {
        for to in ["plain", "json"] {
            let out = String::from_utf8(run(
                &["convert", "--no-banner", "--from", from, "--to", to, file],
                b"",
            ))
            .unwrap();
            assert!(out.contains("128267"), "--from {from} --to {to}: {out:?}");
        }
    }
    let _ = std::fs::remove_file(&path);
}
