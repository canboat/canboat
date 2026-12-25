// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Golden tests against canboat's `analyzer/tests/*.in` / `*.out`
//! files. Each case feeds an `.in` through the `canboat` binary
//! invoked as `analyzer` (its argv[0] alias) with the same flags
//! canboat C passes, then byte-diffs against the corresponding `.out`.
//!
//! Test data is read straight from the sibling canboat checkout at
//! `../canboat/analyzer/tests/`. If that directory isn't present the
//! tests skip gracefully — they're not blockers for users building
//! canboat-rs in isolation. Set `CANBOAT_GOLDEN=required` (CI does)
//! to turn a missing fixture directory into a hard failure instead.
//!
//! New cases are added by name. v0 covers the ones our decoder can
//! already render; the rest will be added (with documentation of
//! missing features) as their support lands.

use std::io::Write;
use std::path::PathBuf;
use std::process::{Command, Stdio};

/// Where `analyzer/tests/` lives, relative to this crate.
///
/// Resolution order, first match wins:
///
/// 1. `$CANBOAT_DIR` (when set) — explicit override for CI / local
///    development against another checkout.
/// 2. The repo this crate is part of (`../../analyzer/tests`) — the
///    fixtures and the code under test come from the same tree. This
///    must come before any sibling scan: a stale checkout next door
///    (e.g. a leftover worktree on an old branch) would otherwise
///    shadow the tree actually being tested.
/// 3. `../canboat-*` sibling checkouts (alphabetical), then
///    `../canboat` — legacy fallbacks from when the Rust crates lived
///    outside the canboat repo; kept for out-of-tree builds.
///
/// Returns `None` only when none of the above resolves — in that
/// case `run_case_skipping` skips the test gracefully so users
/// building canboat-rs in isolation aren't blocked.
fn canboat_tests_dir() -> Option<PathBuf> {
    if let Ok(dir) = std::env::var("CANBOAT_DIR") {
        let p = PathBuf::from(dir).join("analyzer").join("tests");
        if p.is_dir() {
            return Some(p);
        }
    }
    let manifest: PathBuf = env!("CARGO_MANIFEST_DIR").into();
    let own = manifest.parent()?.parent()?.join("analyzer").join("tests");
    if own.is_dir() {
        return Some(own);
    }
    let github_root = manifest.parent()?.parent()?.parent()?; // …/github
    let mut worktree_candidates: Vec<PathBuf> = std::fs::read_dir(github_root)
        .ok()?
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| {
            p.file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.starts_with("canboat-"))
                && p.is_dir()
        })
        .collect();
    worktree_candidates.sort();
    for p in worktree_candidates {
        let cand = p.join("analyzer").join("tests");
        if cand.is_dir() {
            return Some(cand);
        }
    }
    let p = github_root.join("canboat").join("analyzer").join("tests");
    if p.is_dir() { Some(p) } else { None }
}

fn canboat_path() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_canboat"))
}

/// The `canboat` binary invoked as `analyzer`, its argv[0] alias, as the
/// installed shim invokes it.
#[cfg(unix)]
fn analyzer() -> Command {
    use std::os::unix::process::CommandExt;
    let mut cmd = Command::new(canboat_path());
    cmd.arg0("analyzer");
    cmd
}

/// Windows has no argv[0] of its own choosing: a process's argv[0] is
/// the name it was started by. So start a copy named `analyzer.exe`,
/// as a user who copies the binary under that name would.
#[cfg(windows)]
fn analyzer() -> Command {
    use std::sync::OnceLock;
    static COPY: OnceLock<PathBuf> = OnceLock::new();
    let copy = COPY.get_or_init(|| {
        let copy = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("analyzer.exe");
        std::fs::copy(canboat_path(), &copy).expect("copy canboat.exe to analyzer.exe");
        copy
    });
    Command::new(copy)
}

/// The `.out` fixtures are canboat C's output, and canboat C prints
/// spaced field names in its humanized units. The Rust `analyzer` now
/// defaults to the machine-facing shape (camelCase keys, strict SI, no
/// record wrapper), so every golden case asks for the C shape back
/// explicitly (the units via [`default_units`]). Comparing against C is the whole point of these tests —
/// the defaults are exercised by the unit tests in `output_opts`.
const C_SHAPE: &[&str] = &["--id", "spaces"];

/// canboat C's default unit system, unless the case picks its own
/// (`-si` there is `--units si` here, and clap rejects a repeat).
fn default_units(args: &[&str]) -> &'static [&'static str] {
    if args.contains(&"--units") {
        &[]
    } else {
        &["--units", "metric"]
    }
}

/// Drive the analyzer binary on `<test_dir>/<in_name>` with `args`,
/// then byte-diff stdout against `<test_dir>/<expected_name>`.
fn run_case(in_name: &str, expected_name: &str, args: &[&str]) {
    run_case_skipping(in_name, expected_name, args, &[]);
}

/// Same as [`run_case`] but allow specific line indices (0-based) to
/// differ. Used for canboat-reference outputs that contain
/// canboat-specific quirks (e.g. reading uninitialized memory past
/// the declared payload) we deliberately don't replicate.
fn run_case_skipping(in_name: &str, expected_name: &str, args: &[&str], skip_lines: &[usize]) {
    let Some(dir) = canboat_tests_dir() else {
        if std::env::var_os("CANBOAT_GOLDEN").is_some_and(|v| v == "required") {
            panic!(
                "CANBOAT_GOLDEN=required but no canboat fixture directory found \
                 (set CANBOAT_DIR or provide a ../canboat checkout)"
            );
        }
        eprintln!("skipping: canboat test directory not available");
        return;
    };
    let input = std::fs::read(dir.join(in_name)).expect("read .in");
    let expected = std::fs::read(dir.join(expected_name)).expect("read .out");

    // Invoke the canboat binary as `analyzer` so its argv[0] alias
    // dispatches into the analyzer path — same as the installed shim.
    let mut child = analyzer()
        .args(C_SHAPE)
        .args(default_units(args))
        .args(args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn analyzer");
    // Feed stdin from its own thread: a fixture whose decoded output
    // exceeds the pipe buffer (~64 KiB) deadlocks otherwise — the child
    // blocks writing stdout that nobody drains while this thread blocks
    // writing stdin that the child is not reading. Only the J1939
    // fixture is currently large enough to hit it.
    let mut stdin = child.stdin.take().expect("stdin piped");
    let writer = std::thread::spawn(move || {
        stdin.write_all(&input).expect("write stdin");
        // Drop closes the pipe, signalling EOF to the analyzer.
    });
    let out = child.wait_with_output().expect("wait analyzer");
    writer.join().expect("stdin writer thread");
    assert!(
        out.status.success(),
        "analyzer exited with {:?}\nstderr: {}",
        out.status,
        String::from_utf8_lossy(&out.stderr)
    );

    if skip_lines.is_empty() {
        if out.stdout != expected {
            let actual = String::from_utf8_lossy(&out.stdout);
            let expected_str = String::from_utf8_lossy(&expected);
            panic!(
                "Golden mismatch for {in_name} → {expected_name}\n\
                 --- expected ({} bytes) ---\n{}\n\
                 --- actual ({} bytes) ---\n{}\n",
                expected.len(),
                expected_str,
                out.stdout.len(),
                actual,
            );
        }
        return;
    }

    // Line-by-line compare with allowed skips.
    let actual_str = String::from_utf8(out.stdout).expect("utf-8 stdout");
    let expected_str = String::from_utf8(expected).expect("utf-8 expected");
    let actual_lines: Vec<&str> = actual_str.lines().collect();
    let expected_lines: Vec<&str> = expected_str.lines().collect();
    assert_eq!(
        actual_lines.len(),
        expected_lines.len(),
        "line count differs for {in_name} → {expected_name}: actual={} expected={}",
        actual_lines.len(),
        expected_lines.len(),
    );
    for (i, (a, e)) in actual_lines.iter().zip(expected_lines.iter()).enumerate() {
        if skip_lines.contains(&i) {
            continue;
        }
        if a != e {
            panic!(
                "Golden mismatch at {in_name}:{i}\n--- expected ---\n{e}\n--- actual ---\n{a}\n",
            );
        }
    }
}

/// ShipModul MiniPlex `$MXPGN` (test-mxpgn in analyzer/tests/Makefile, #997):
/// ShipModul's examples, received and to send, one behind a TAG block, a
/// fast-packet in its frames, and other NMEA 0183 sentences, which hold
/// no frame and leave the format undecided until the first `$MXPGN`.
#[test]
fn mxpgn_json() {
    run_case(
        "mxpgn.in",
        "mxpgn.out",
        &["--json", "--nv", "--fixtime", "mxpgn"],
    );
}

/// A real ShipModul MiniPlex-3Wi-N2K (test-miniplex in analyzer/tests/Makefile):
/// the bus's devices as `$PSMDNC` / `$PSMDNP` among other NMEA 0183, then
/// `$MXPGN` with 129029 and 129540 in their fast-packet frames.
#[test]
fn miniplex_json() {
    run_case(
        "miniplex.in",
        "miniplex.out",
        &["--json", "--nv", "--fixtime", "miniplex"],
    );
}

/// Actisense `$MXPGN` (test-actisense-mxpgn in analyzer/tests/Makefile): the data in
/// bus order, as a W2K-2 sends it; the Actisense SDK's example, a W2K-2's
/// Position and a whole fast-packet, and an ISO Request in the send form.
#[test]
fn actisense_mxpgn_json() {
    run_case(
        "actisense-mxpgn.in",
        "actisense-mxpgn.out",
        &[
            "--json",
            "--nv",
            "--format",
            "actisense_mxpgn",
            "--fixtime",
            "actisense-mxpgn",
        ],
    );
}

/// SeaSmart `$PCDIN` (test-seasmart in analyzer/tests/Makefile, #1047):
/// canboatjs's sentence, also behind a TAG block, Chetco's examples, a
/// whole fast-packet, and other NMEA 0183 sentences, which hold no
/// message and leave the format undecided until the first `$PCDIN`.
#[test]
fn seasmart_json() {
    run_case(
        "seasmart.in",
        "seasmart.out",
        &["--json", "--nv", "--fixtime", "seasmart"],
    );
}

/// 126208 Requests for proprietary 126720 (test-pgn-126208-request-126720
/// in analyzer/tests/): the C steps past 126720's catch-all, listed
/// first, so Airmar's requests resolve their variants and parameter 4
/// reads as a Proprietary ID. A Raymarine request whose proprietary ID
/// no variant carries (samples/raymarine-ev1.raw) falls back to the
/// catch-all, the rest of the message as raw Data.
#[test]
fn pgn_126208_request_126720_json() {
    run_case(
        "pgn-126208-request-126720.in",
        "pgn-126208-request-126720.out",
        &["--json", "--nv", "--fixtime", "pgn-126208-request-126720"],
    );
}

/// 126208 Commands for proprietary 65287 (test-pgn-126208-command-65287 in
/// analyzer/tests/): one that gives the Industry Code in parameter 1's top
/// bits rather than as parameter 3 resolves Airmar's Access Level, as the
/// same command with both parameters does.
#[test]
fn pgn_126208_command_65287_json() {
    run_case(
        "pgn-126208-command-65287.in",
        "pgn-126208-command-65287.out",
        &["--json", "--nv", "--fixtime", "pgn-126208-command-65287"],
    );
}

/// `-si`: the database's non-SI units leave in SI (test-si-units in
/// analyzer/tests/Makefile) — kWh/Ah/% as J/C/ratio (65005, 127505,
/// 127506, 127513, 130576 signed), rpm as Hz (127488, 130825), L and L/h
/// as m3 and m3/s (127489, 127496, 127497, 130567), semi-circles and
/// degree offsets as rad (129541, 130818), Pa/hr, ppm and km/h (130324,
/// 130567, 130825).
#[test]
fn pgn_si_units_json() {
    run_case(
        "pgn-si-units.in",
        "pgn-si-units.out",
        &["--json", "--units", "si", "--fixtime", "pgn-test"],
    );
}

/// Dynamic field values follow the unit system as fields do (test-dynamic-units in
/// analyzer/tests/Makefile): Victron VE.Can registers in kWh, K and Ah,
/// and Simnet 130845 Heading Offset in rad.
#[test]
fn pgn_dynamic_units_json() {
    run_case(
        "pgn-dynamic-units.in",
        "pgn-dynamic-units.out",
        &["--json", "--fixtime", "pgn-test"],
    );
    run_case(
        "pgn-dynamic-units.in",
        "pgn-dynamic-units-si.out",
        &["--json", "--units", "si", "--fixtime", "pgn-test"],
    );
}

/// DECIMAL (#962, test-decimal in analyzer/tests/Makefile): a byte that is not
/// a digit pair, or a field the packet ends inside, is not available.
#[test]
fn pgn_decimal_json() {
    run_case(
        "pgn-decimal.in",
        "pgn-decimal.out",
        &["--json", "--fixtime", "pgn-test"],
    );
}

/// A BINARY field that starts mid-byte (#1143, test-binary-mid-byte in
/// analyzer/tests/Makefile) reads as its value, from bit 0.
#[test]
fn pgn_binary_mid_byte_json() {
    run_case(
        "pgn-binary-mid-byte.in",
        "pgn-binary-mid-byte.out",
        &["--json", "--fixtime", "pgn-test"],
    );
}

/// Below RangeMin (#983, test-below-range-min in analyzer/tests/Makefile): a latitude
/// below -90 deg and angles below -pi are out of range, a reading at the
/// edge or at an int16's full negative end is not. In Metric and SI.
#[test]
fn pgn_below_range_min_json() {
    run_case(
        "pgn-below-range-min.in",
        "pgn-below-range-min.out",
        &["--json", "--fixtime", "pgn-test"],
    );
    run_case(
        "pgn-below-range-min.in",
        "pgn-below-range-min-si.out",
        &["--json", "--fixtime", "pgn-test", "--units", "si"],
    );
}

/// A lookup value the lookup does not name is a value unless it is one of
/// the field's own sentinels (#1156, test-unnamed-lookup in
/// analyzer/tests/Makefile): 129540's 2-bit Range Residual Mode of 2 is
/// printed, not left out.
#[test]
fn pgn_unnamed_lookup_json() {
    run_case(
        "pgn-unnamed-lookup.in",
        "pgn-unnamed-lookup.out",
        &["--json", "--fixtime", "pgn-test"],
    );
}

/// A Maretron SIM100's inputs in error, 2 in a 2-bit OFF_ON field, in 127501
/// and in 130836/130837's Switch Status (test-switch-error in
/// analyzer/tests/Makefile).
#[test]
fn pgn_switch_error_json() {
    run_case(
        "pgn-switch-error.in",
        "pgn-switch-error.out",
        &["--json", "--fixtime", "pgn-test"],
    );
}

/// An unsigned 64-bit field's top three values are its sentinels and every
/// other value a reading (test-64-bit-sentinels in analyzer/tests/Makefile):
/// C compared them as int64_t, where all ones is -1.
#[test]
fn pgn_64_bit_sentinels_json() {
    run_case(
        "pgn-64-bit-sentinels.in",
        "pgn-64-bit-sentinels.out",
        &["--json", "--fixtime", "pgn-test"],
    );
}

/// A value above RangeMax is out of range, as one below RangeMin is, while
/// one at the edge is a reading (#1167, test-above-range-max in
/// analyzer/tests/Makefile). In Metric and SI.
#[test]
fn pgn_above_range_max_json() {
    run_case(
        "pgn-above-range-max.in",
        "pgn-above-range-max.out",
        &["--json", "--fixtime", "pgn-test"],
    );
    run_case(
        "pgn-above-range-max.in",
        "pgn-above-range-max-si.out",
        &["--json", "--fixtime", "pgn-test", "--units", "si"],
    );
}

/// Sentinels in a field with an offset (#984, test-offset-sentinels in
/// analyzer/tests/Makefile): 127513 Peukert Exponent 0xfd, 0xfe and 0xff
/// have no value, while 1.25 and the top value 1.5 decode.
#[test]
fn pgn_offset_sentinels_json() {
    run_case(
        "pgn-offset-sentinels.in",
        "pgn-offset-sentinels.out",
        &["--json", "--fixtime", "pgn-test"],
    );
}

/// The same for J1939 Excess-K temperatures (#984, test-j1939-offset-sentinels in
/// analyzer/tests/Makefile), in Metric and SI.
#[test]
fn j1939_offset_sentinels_json() {
    run_case(
        "j1939-offset-sentinels.in",
        "j1939-offset-sentinels.out",
        &["--json", "--protocol", "j1939", "--fixtime", "pgn-test"],
    );
    run_case(
        "j1939-offset-sentinels.in",
        "j1939-offset-sentinels-si.out",
        &[
            "--json",
            "--units",
            "si",
            "--protocol",
            "j1939",
            "--fixtime",
            "pgn-test",
        ],
    );
}

/// A real value for every unit the database uses, static and dynamic, in
/// Metric and SI (test-unit-coverage in analyzer/tests/Makefile).
#[test]
fn pgn_unit_coverage_json() {
    run_case(
        "pgn-unit-coverage.in",
        "pgn-unit-coverage.out",
        &["--json", "--fixtime", "pgn-test"],
    );
    run_case(
        "pgn-unit-coverage.in",
        "pgn-unit-coverage-si.out",
        &["--json", "--units", "si", "--fixtime", "pgn-test"],
    );
}

/// J1939 temperatures: 1 deg C per bit from -40 deg C (raw 0 is -40 C,
/// 233.15 K; raw 90 is 50 C) and 0.03125 deg C per bit from -273 deg C
/// (raw 0 is 0.15 K), with the 8-bit sentinels at the top. In Metric and SI.
#[test]
fn j1939_temperature_json() {
    for (expected, units) in [
        ("j1939-temperature.out", "metric"),
        ("j1939-temperature-si.out", "si"),
    ] {
        run_case(
            "j1939-temperature.in",
            expected,
            &[
                "--json",
                "--units",
                units,
                "--protocol",
                "j1939",
                "--fixtime",
                "2026-10-04T00:00:00.000Z",
            ],
        );
    }
}

/// The units only J1939 uses, each with a real value, in Metric and SI:
/// kg/h, cP, g/cm3, kWh, Hz, VAR, Cos Phi, W and VA with their offset, A,
/// revolutions (r) and L/h.
#[test]
fn j1939_unit_coverage_json() {
    run_case(
        "j1939-unit-coverage.in",
        "j1939-unit-coverage.out",
        &[
            "--json",
            "--protocol",
            "j1939",
            "--fixtime",
            "2026-10-03T00:00:00.000Z",
        ],
    );
    run_case(
        "j1939-unit-coverage.in",
        "j1939-unit-coverage-si.out",
        &[
            "--json",
            "--units",
            "si",
            "--protocol",
            "j1939",
            "--fixtime",
            "2026-10-03T00:00:00.000Z",
        ],
    );
}

/// FLOAT fields follow the unit system as scaled numbers do (test-float-units in
/// analyzer/tests/Makefile): Garmin autopilot heading and rates of turn,
/// and the 129045 datum rotations, all IEEE floats in rad and rad/s.
#[test]
fn pgn_float_units_json() {
    run_case(
        "pgn-float-units.in",
        "pgn-float-units.out",
        &["--json", "--fixtime", "pgn-test"],
    );
    run_case(
        "pgn-float-units.in",
        "pgn-float-units-si.out",
        &["--json", "--units", "si", "--fixtime", "pgn-test"],
    );
}

#[test]
fn pgn_60928_json_nv() {
    // The simplest passing case: two PGN 60928 frames, JSON -nv.
    run_case(
        "pgn-60928.in",
        "pgn-60928-nv.out",
        &["--json", "--nv", "--fixtime", "pgn-test"],
    );
}

/// `--quirk gps-rollover` in its three shapes over one fixture: the
/// GNSS rule alone, a device named by manufacturer:unique (so the NAME
/// has to be learned from the PGN 60928 claim that precedes its 129808),
/// and `all`. See test-gps-rollover in analyzer/tests/Makefile for what each line
/// is and why the expectations hold until ~2032.
#[test]
fn pgn_gps_rollover_quirk() {
    for (mode, quirk) in [
        ("gnss", "gps-rollover"),
        ("product", "gps-rollover=1851:491603"),
        ("all", "gps-rollover=all"),
    ] {
        run_case(
            "pgn-gps-rollover.in",
            &format!("pgn-gps-rollover-{mode}.out"),
            &[
                "--json",
                "--nv",
                "--fixtime",
                "pgn-gps-rollover",
                "--quirk",
                quirk,
            ],
        );
    }
}

#[test]
fn pgn_126983_json_nv() {
    // Exercises ISO_NAME recursive decode, Reserved-as-hex, and
    // PartOfPrimaryKey "key":true annotation.
    run_case(
        "pgn-126983.in",
        "pgn-126983-nv.out",
        &["--json", "--nv", "--fixtime", "pgn-test"],
    );
}

/// Big multi-PGN regression test (24 PGNs covering most field types,
/// repeating sets 1 and 2, ISO_NAME, STRING_LAU, DYNAMIC fields,
/// unit conversions, lat/lon width padding). Skips one line at the
/// end of the GNSS Sats in View payload where canboat C reads from
/// uninitialized memory past the declared payload length — that
/// behavior is a canboat-specific quirk we deliberately don't
/// replicate, see analyzer/print.c::extractNumber and the static
/// `RawMessage::data[FASTPACKET_MAX_SIZE]` buffer reuse.
#[test]
fn pgn_test_json() {
    // Line 6 (0-based) in pgn-test-json.out is the PGN 129540 "GNSS
    // Sats in View" frame. The last sat's `Range residuals` field
    // crosses the payload-end boundary; canboat extracts whatever was
    // in memory (happens to be `0.00000`), we correctly drop it.
    run_case_skipping(
        "pgn-test.in",
        "pgn-test-json.out",
        &["--json", "--fixtime", "pgn-test"],
        &[6],
    );
}

/// Same corpus as `pgn_test_json` but with `--nv`, exercising the
/// `{"value":N,"name":"..."}` lookup-object form, `"key":true`
/// annotation on primary-key Lookup / MMSI fields, the bit-flag
/// object form for BITLOOKUP, and the {value,name} wrappers for
/// Date / Time / Pgn fields.
#[test]
fn pgn_test_json_nv() {
    run_case_skipping(
        "pgn-test.in",
        "pgn-test-json-nv.out",
        &["--json", "--nv", "--fixtime", "pgn-test"],
        &[6],
    );
}

/// Actisense N2K ASCII input format + `-debug` byte/bit annotation +
/// `-nv` lookup form. Whole canboat reference output matches byte-
/// for-byte (no skip needed — the Actisense corpus has nothing that
/// reads past the payload like PGN 129540 does).
#[test]
fn pgn_test_actisense_json_nv_debug() {
    run_case(
        "pgn-test-actisense.in",
        "pgn-test-actisense.out",
        &["--json", "--nv", "--debug", "--fixtime", "pgn-test"],
    );
}

/// Text mode + `-debug` byte/bit annotation against the canboat
/// reference. Exercises everything the JSON tests do plus the
/// canboat text-mode quirks: repeating-field iteration suffixes
/// (`PRN 1 =`, `PRN 2 =`), uppercase Binary, "None" for empty
/// BITLOOKUPs, MMSI with quotes, PGN with description in parens.
///
/// Same line-6 skip as `pgn_test_json` — the PGN 129540 final-sat
/// short-payload extraction differs from canboat's uninitialised-
/// memory read.
#[test]
fn pgn_test_text_debug() {
    run_case_skipping("pgn-test.in", "pgn-test.out", &["--debug"], &[6]);
}

/// Actisense N2K ASCII input, plain text output (no -debug). Tests
/// the basic parse path plus canboat's "Unknown" display for
/// `NotAvailable` numeric fields.
#[test]
fn actisense_format_text() {
    run_case("actisense-format.in", "actisense-format.out", &[]);
}

/// Text + `-debug` of a Seatalk PGN-65379 capture. Exercises the
/// fast-packet PGN-65379 corner cases.
#[test]
fn pgn_65379_text_debug() {
    run_case("pgn-65379-test.in", "pgn-65379-test.out", &["--debug"]);
}

/// Issue #623 regression: a fast-packet first frame with no payload
/// followed by a single continuation frame produces a 2-frame
/// reassembly where the analyzer should fill missing bytes with 0xFF
/// (not read uninitialized memory). Exercises the extract_bits
/// padding path for fields that start in-bounds and run off the end.
#[test]
fn short_frame_text_debug() {
    run_case("short-frame.in", "short-frame.out", &["--debug"]);
}

/// Under `-empty`, a trailing Reserved or Spare field is written at its
/// default value, and the bytes no field covers as `"trailing"` (#1169).
#[test]
fn empty_writes_trailing_padding_and_bytes() {
    run_case(
        "empty-trailing.in",
        "empty-trailing.out",
        &["--json", "--empty", "--fixtime", "empty-trailing"],
    );
}

/// A repeating set nested in another: the B&G H5000 table dumps of PGN
/// 130822, each a list of tables that each hold a list of values (#1198).
#[test]
fn nested_repeating_json() {
    run_case(
        "nested-repeating.in",
        "nested-repeating.out",
        &["--json", "--fixtime", "nested-repeating"],
    );
}

/// The same dumps as text: a nested value is numbered by its table and
/// its place in it ("Value 2.3").
#[test]
fn nested_repeating_text() {
    run_case(
        "nested-repeating.in",
        "nested-repeating-text.out",
        &["--fixtime", "nested-repeating"],
    );
}

/// A real Yamaha outboard J1939 capture in candump's pretty format,
/// against the C fixture (regenerated with today's database via
/// `candump2analyzer | analyzer-j1939`). Exercises the J1939 schema
/// flavor (`--j1939`), candump input auto-detection, and the
/// anomalous-Reserved text rendering (`Reserved = FC` on ECU #2).
/// candump pretty lines carry no timestamps, so `--fixtime` supplies
/// the fixture's stamp.
///
#[test]
fn j1939_candump_text() {
    run_case(
        "j1939-pgn-test.in",
        "j1939-pgn-test.out",
        &["--j1939", "--fixtime", "2023-12-10T18:58:21.487Z"],
    );
}

/// J1939 catch-alls for PGNs the database does not define: Proprietary B
/// (0xFF45), Proprietary A (0xEF00) and an unknown standardized PDU2
/// (0xF0FF). Each decodes as plain `Data`: J1939 puts no Manufacturer
/// Code / Industry Code header on a payload, so none is shown. The C
/// analyzer-j1939 prints the same (bar candump2analyzer's wall-clock
/// timestamps); it used to drop the PropB frame, matching it to the
/// fast-packet catch-all at 126208.
#[test]
fn j1939_catchall_text() {
    run_case(
        "j1939-catchall.in",
        "j1939-catchall.out",
        &[
            "--protocol",
            "j1939",
            "--fixtime",
            "2023-12-10T18:58:21.487Z",
        ],
    );
}

/// J1939 data page 1 has no fast-packet framing. An 8-byte Proprietary B
/// frame on page 1 (PGN 130885) decodes as one frame — it used to be
/// taken for the first frame of a fast-packet and never printed — and a
/// 12-byte payload for the same PGN arrives through an ISO TP BAM. The
/// C analyzer-j1939 prints the same.
#[test]
fn j1939_iso_tp_text() {
    run_case(
        "j1939-iso-tp.in",
        "j1939-iso-tp.out",
        &[
            "--protocol",
            "j1939",
            "--fixtime",
            "2023-12-10T18:58:21.487Z",
        ],
    );
}

/// J1939 scalings that differ from NMEA 2000's, with values worked out
/// from SAE J1939-71 by hand: percent torque is 1 % per bit from -125 %
/// (0x7d = 0 %, 0x96 = 25 %, 0x64 = -25 %, 0xff = not available), and a
/// 16-bit temperature is 0.03125 deg C per bit from -273 deg C (0x2620 =
/// 32 deg C, shown as 31.85 C because the K scale drops 0.15 K).
/// EFL/P1 (65263): 4 kPa oil and fuel pressure, 0.4 % levels, and the
/// 16-bit crankcase pressure, 1/128 kPa from -250 kPa (0x7d40 = 0.5 kPa,
/// 0.005 bar in Metric). DD (65276): fuel level 0x3c = 24 %. PGN 0
/// (TSC1) falls to the 0x0000-0xE700 catch-all. DM1 (65226): lamp status
/// in J1939-73's bit order (0x40 = malfunction indicator on), and DTCs
/// whose SPN is split around the FMI and joined again (`continues:`):
/// 64 00 01 03 = SPN 100, FMI 1, OC 3, named Engine Oil Pressure from the
/// SPN lookup; 00 f0 e2 05 = SPN 61440 + 7 * 65536 = 520192, FMI 2, OC 5,
/// which no field of the database carries. The two 0xff padding bytes
/// after each single DTC are not a whole second DTC, so it is left out.
/// SI units and offsets: EGR differential pressure 0x7d40 = 0.5 kPa
/// (1/128 kPa from -250 kPa); transmission clutch and oil pressure at
/// 16 kPa per bit; oil level deviation 0x81 = +2 L (0.5 L from -62.5 L,
/// the first fractional offset); rated power 0x0320 = 400 kW; ECU
/// distance 0x320 = 100 km and run time 100 = 5 h.
#[test]
fn j1939_scaling_text() {
    run_case(
        "j1939-scaling.in",
        "j1939-scaling.out",
        &[
            "--protocol",
            "j1939",
            "--fixtime",
            "2023-12-10T18:58:21.487Z",
        ],
    );
}

/// Quick PCS (`--protocol quick`) from candump: 11-bit identifiers are the
/// message types. Lines from the windlass capture of canboat#938 decode
/// against `database/quick/`, Chain Count with its counter going down and
/// up again; an identifier with no definition is a plain 11-bit frame, not
/// a Quick one; and a 29-bit frame in the same file is skipped. Rust only:
/// Quick has no C analyzer.
#[test]
fn quick_pcs_text() {
    run_case("quick-pcs.in", "quick-pcs.out", &["--protocol", "quick"]);
}

/// The same as JSON: a Quick record has no `prio`, `src` or `dst`, as an
/// 11-bit identifier carries none of them.
#[test]
fn quick_pcs_json() {
    run_case(
        "quick-pcs.in",
        "quick-pcs-json.out",
        &["--protocol", "quick", "--json", "--fixtime", "quick-pcs"],
    );
}

/// Same pgn-test corpus through `-json -debug` (no -nv). Exercises
/// the debug-mode bytes annotation across every JSON path that's
/// shaped differently from -nv: Lookup as string (not {value,name}),
/// BitField as array of strings (not array of objects), Date/Time
/// as named strings, PGN as bare numeric value (name only with -nv).
/// Same line-6 skip as `pgn_test_json` for the canboat-uninitialized-
/// memory read on the GNSS Sats in View last sat.
#[test]
fn pgn_test_json_debug() {
    // See `pgn_test_json` for skip rationale.
    run_case_skipping(
        "pgn-test.in",
        "pgn-test-json-debug.out",
        &["--json", "--debug", "--fixtime", "pgn-test"],
        &[6],
    );
}

/// pgn-test corpus through `-json -nv -debug`. Exercises the full
/// debug JSON output: every field wrapped, lookup objects keep
/// {value, name} form with name nullable, PGN reference fields
/// keyed with name even when unresolved. Same line-6 skip.
#[test]
fn pgn_test_json_nv_debug() {
    // See `pgn_test_json` for skip rationale.
    run_case_skipping(
        "pgn-test.in",
        "pgn-test-json-nv-debug.out",
        &["--json", "--nv", "--debug", "--fixtime", "pgn-test"],
        &[6],
    );
}

/// Mixed PLAIN_MIX_FAST capture exercising DYNAMIC_FIELD_KEY /
/// DYNAMIC_FIELD_LENGTH / DYNAMIC_FIELD_VALUE on PGN 130824 (B&G
/// key-value data). Two reassembled / coalesced records and three
/// frames that pass through individually (the format intentionally
/// interleaves coalesced FAST records with raw 8-byte continuations).
#[test]
fn mixed_format_text_debug() {
    run_case(
        "mixed-format.in",
        "mixed-format.out",
        &["--format", "plain_mix_fast", "--debug"],
    );
}

/// Switch-multi capture: exercises the synthetic-PGN range (PGN
/// 262386 = `ACTISENSE_BEM + 0xf2`, "Actisense: System status",
/// defined in canboat's `analyzer/pgn.h` but not in canboat.json —
/// loaded from `data/synthetic-pgns.json`), plus STRING_FIX's
/// embedded-NUL truncation on a Mastervolt Product Information
/// field that packs two C-strings into one fixed-width slot.
#[test]
fn switch_multi_text_debug() {
    run_case(
        "switch-multi-to-one-line.in",
        "switch-multi-to-one-line.out",
        &["--debug"],
    );
}

/// `-geo dd|dm|dms` lat/lon formatting. The canboat reference test
/// runs the analyzer three times and concatenates the outputs; do
/// the same here.
#[test]
fn dms_format_text() {
    let Some(dir) = canboat_tests_dir() else {
        if std::env::var_os("CANBOAT_GOLDEN").is_some_and(|v| v == "required") {
            panic!(
                "CANBOAT_GOLDEN=required but no canboat fixture directory found \
                 (set CANBOAT_DIR or provide a ../canboat checkout)"
            );
        }
        eprintln!("skipping: canboat test directory not available");
        return;
    };
    let input = std::fs::read(dir.join("dms-format.in")).expect("read .in");
    let expected = std::fs::read(dir.join("dms-format.out")).expect("read .out");
    let mut combined = Vec::new();
    for geo in ["dd", "dm", "dms"] {
        let mut child = analyzer()
            .args(["--geo", geo])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn analyzer");
        child.stdin.as_mut().unwrap().write_all(&input).unwrap();
        let out = child.wait_with_output().expect("wait analyzer");
        assert!(out.status.success(), "analyzer failed");
        combined.extend_from_slice(&out.stdout);
    }
    assert_eq!(
        combined,
        expected,
        "dms-format mismatch\nactual:\n{}\nexpected:\n{}",
        String::from_utf8_lossy(&combined),
        String::from_utf8_lossy(&expected),
    );
}

/// Big multi-scenario fast-packet recombination test. Covers in-order
/// frames with interspersed short frames, two parallel fast-packets
/// from the same source, out-of-order frames, a sequence where the
/// duplicate-frame-index recovery has to discard a partial and
/// continue, and a 32-frame (max-size) fast-packet from an unknown
/// PGN that has to fall through to the `0x1FF00-0x1FFFF` catch-all.
/// Exercises: reassembly slot reuse, fallback PGN lookup, the count=0
/// repeating-set quirk, BINARY field width clamping.
#[test]
fn recombine_frames_text_debug() {
    run_case("recombine-frames.in", "recombine-frames.out", &["--debug"]);
}

/// Two ISO TP transfers of one source don't end up in one message.
#[test]
fn iso_tp_mixed_json() {
    run_case(
        "iso-tp-mixed-test.in",
        "iso-tp-mixed-test.out",
        &["--json", "--nv", "--units", "si", "--fixtime", "tp-mixed"],
    );
}

/// Frames of an incomplete message don't end up in a later one that reuses
/// its sequence counter (canboat#1278).
#[test]
fn stale_frames_json() {
    run_case(
        "stale-frames.in",
        "stale-frames.out",
        &["--json", "--nv", "--units", "si", "--fixtime", "stale"],
    );
}

#[test]
fn signed_offset_range() {
    run_case(
        "pgn-signed-offset-range.in",
        "pgn-signed-offset-range.out",
        &["--json", "--nv", "--units", "si", "--fixtime", "pgn-test"],
    );
}
