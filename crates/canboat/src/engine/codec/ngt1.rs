// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Actisense NGT-1 gateway codec.
//!
//! Wraps [`crate::engine::format::ngt1`]: received bytes go through
//! `Ngt1Decoder`, frames for the bus go out as `N2K_MSG_SEND` (0x94)
//! messages. On connect the codec asks for the gateway's product
//! information and its operating mode, and logs them. Only a gateway in
//! another mode than [`Config::operating_mode`] is set to it (BEM Set
//! Operating Mode), once; the gateway answers with the mode in force, and a
//! mismatch is warned about.
//!
//! There is no keepalive. canboat C's `actisense-serial` long set the mode
//! again every 20 s, added in 2020 against NGT-1 hangs; the Actisense SDK
//! has no keepalive, and the gateway keeps the mode in non-volatile memory.
//! An NGT-1 with firmware 2.690 (2026-10) ran 15 minutes without one,
//! through 5 minutes of nothing written and stalls of up to 60 s in reading
//! with commands written meanwhile, and never hung.
//!
//! Setting the mode is not free: that NGT-1 restarts about 150 ms after it
//! answers Set Operating Mode, even to the mode it is in, and drops what is
//! written to it meanwhile, BEM commands for 50 to 200 ms and N2K messages
//! for 400 to 450 ms. Its clock starts again from zero, and with P-Codes on
//! it says so with a Startup Status (canboat#1122). So the mode is set only
//! when it differs, and frames for the bus that [`Codec::send`] is given
//! in the 500 ms after the mode is set, or after opening, come back empty,
//! held, and go out as [`Event::Send`] from [`Codec::receive`] or
//! [`Codec::tick`] once that time is over.
//!
//! The gateway's own BEM messages come out as canboat's `Actisense: …`
//! PGNs (`0x40000` + the BEM id), as canboat C's `actisense-serial` gives
//! them. A Startup Status (the gateway restarted) makes the codec read the
//! product information, the operating mode and the transmit list again,
//! without setting the mode a second time; an Error Report or a
//! Negative Ack is logged with the Actisense SDK's name for its error. Synthetic PGNs (`>= 0x40000`) are refused, matching
//! canboat's behaviour.
//!
//! Alongside the bus traffic the codec emits the synthetic `NMEA 2000
//! gateway: network status` (PGN 262400), as canboat C's `actisense-serial`
//! does. After startup it reads the gateway's Transmit PGN Enable list,
//! and with [`Config::pgn_lists`] naming Transmit PGNs brings it up to date
//! (see [`super::ngt1_tx_list`]). Without, a frame for a PGN not on it is
//! sent all the same, and dropped by the gateway, so the first of each is
//! warned about.
//!
//! Then it reads the gateway's P-Code output per port and, by default,
//! switches every port on ([`Config::pcode`], see [`super::ngt1_pcode`]):
//! with P-Codes on the gateway sends `Actisense: System status`, the source
//! of the network status's bus load and error count.
//!
//! A gateway that answers no BEM command within [`PROBE_AFTER_MS`] is asked
//! whether it is an Across Ocean Systems simulator ([`crate::engine::format::aos`]),
//! which speaks this framing too. One that says so is logged, nothing more
//! is waited for from it, and [`Ngt1::aos`] tells the application. One that
//! answers neither is warned about.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use crate::engine::RawFrame;
use crate::engine::format::aos::{self, Answers, AosInfo};
use crate::engine::format::ikonvert::{NetworkStatus, build_network_status};
use crate::engine::format::ngt1::{
    BEM_ERROR_REPORT, BEM_NEGATIVE_ACK, BEM_OPERATING_MODE, BEM_PRODUCT_INFO, BEM_STARTUP_STATUS,
    BEM_SYSTEM_STATUS, BemResponse, Ngt1Decoder, NgtEvent, OperatingMode, ProductInfo,
    describe_error, encode_get_operating_mode, encode_get_product_info, encode_n2k_send_frame,
    encode_set_operating_mode, startup_status,
};
use crate::engine::pgn_list::{self, PgnListStatus, PgnListSupport, PgnLists, TxGate};

use super::ngt1_pcode::{PCodeRequest, PCodeSync};
use super::ngt1_tx_list::{NGT_MSG_RECEIVED, TxListRecord, TxListSync};
use super::{Codec, Event, Refused, SYNTHETIC_PGN_START};
use crate::engine::format_iso_ms;

/// The interval of the keepalive the codec no longer sends: the C
/// `actisense-serial` sets the operating mode again every 20 s.
#[deprecated(note = "the NGT-1 codec sends no keepalive; `Ngt1::keepalive` returns `None`")]
pub const KEEPALIVE_INTERVAL: Duration = Duration::from_secs(20);

/// `Actisense: System status` — `ACTISENSE_BEM + 0xf2`. The NGT-1 sends
/// it about once a second, but only when P-codes are enabled for the
/// port, so its two fields may never arrive.
const ACTISENSE_SYSTEM_STATUS_PGN: u32 = ACTISENSE_BEM_PGN + BEM_SYSTEM_STATUS as u32;

/// The canboat PGN a BEM message comes out as, less the BEM id:
/// `Actisense: …`.
const ACTISENSE_BEM_PGN: u32 = SYNTHETIC_PGN_START;

/// How often to emit the synthetic gateway network status.
const NETWORK_STATUS_INTERVAL_MS: u64 = 5_000;

/// How long after the start a gateway that has answered no BEM command is
/// asked whether it is an AOS simulator. An NGT-1 answers Product Info
/// within 20 ms.
pub const PROBE_AFTER_MS: u64 = 2_000;

/// How long the AOS simulator gets to answer; it takes about 1 ms.
const PROBE_ANSWER_MS: u64 = 3_000;

/// NGT-1 settings. `Config::default()` puts the gateway in NGT Transfer Rx
/// All Mode and leaves its lists alone.
#[derive(Debug, Clone)]
pub struct Config {
    /// The operating mode to set: [`OperatingMode::NgTransferRxAll`] (the
    /// default) forwards every received PGN,
    /// [`OperatingMode::NgTransferNormal`] only those on the gateway's
    /// Receive PGN Enable list.
    pub operating_mode: OperatingMode,
    /// PGNs the application sends and reads. The Transmit PGNs are added
    /// to the gateway's Transmit PGN Enable list when missing from it —
    /// the NGT-1 does not transmit a PGN that is not there. The Receive
    /// PGNs are not used: the gateway runs in receive-all mode.
    ///
    /// **⚠️ ONCE `pgn_lists.tx` NAMES ANY PGN, EVERY PGN NOT ON IT IS
    /// REFUSED: THE CODEC DOES NOT SEND IT.** The NGT-1 only transmits the
    /// PGNs in its list, and the codec sets that list once, at startup, so
    /// name every PGN you will send before opening the device.
    /// Network-management PGNs are always sent. With `tx` empty the
    /// gateway's list is left alone and nothing is refused.
    pub pgn_lists: PgnLists,
    /// PGNs canboat itself transmits through the gateway (a quirk's, such
    /// as `wmm`'s 127258). Once `pgn_lists.tx` names a PGN they are enabled
    /// with it and allowed; on their own they neither write the gateway's
    /// list nor make the codec refuse anything.
    pub extra_tx_pgns: Vec<u32>,
    /// What this run has learned about the gateway's transmit list. Share
    /// one across reconnects (clone the `Arc` into each session's
    /// `Config`), so a reconnect does not write again what is known.
    pub tx_list_record: Arc<Mutex<TxListRecord>>,
    /// What to do with the gateway's P-Code output per port (see
    /// [`super::ngt1_pcode`]): by default every port is switched on, so the
    /// gateway sends `Actisense: System status`, which gives the network
    /// status its bus load and error count; [`PCodeRequest::Keep`] leaves it
    /// alone.
    pub pcode: PCodeRequest,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            operating_mode: OperatingMode::NgTransferRxAll,
            pgn_lists: PgnLists::default(),
            extra_tx_pgns: Vec::new(),
            tx_list_record: Arc::default(),
            pcode: PCodeRequest::default(),
        }
    }
}

/// The Transmit PGNs to enable: the named ones and canboat's own — none
/// when nothing is named, so the gateway's list is left alone.
fn wanted_tx_pgns(named: &[u32], extra: &[u32]) -> (Vec<u32>, Vec<u32>) {
    if named.is_empty() {
        return (Vec::new(), Vec::new());
    }
    pgn_list::merge(&[], &[named, extra].concat())
}

/// How the gateway takes the `named` lists (and canboat's own `extra`
/// PGNs): a named Transmit list is written into it
/// ([`PgnListSupport::Pushed`]), otherwise its list is left
/// ([`PgnListSupport::Untouched`]); there is no known way to set what it
/// advertises as received. `dropped` names the PGNs that do not fit.
pub fn pgn_list_status(named: &PgnLists, extra: &[u32]) -> PgnListStatus {
    PgnListStatus {
        tx: if named.tx.is_empty() {
            PgnListSupport::Untouched
        } else {
            PgnListSupport::Pushed
        },
        rx: if named.rx.is_empty() {
            PgnListSupport::Untouched
        } else {
            PgnListSupport::Unsupported
        },
        dropped: wanted_tx_pgns(&named.tx, extra).1,
    }
}

/// The NGT-1 protocol; see the [module docs](self).
pub struct Ngt1 {
    inner: Ngt1Decoder,
    /// State for the synthetic network status, so a consumer sees the same
    /// per-gateway record whichever gateway is feeding it.
    net: NetworkStatusState,
    /// Brings the gateway's Transmit PGN Enable list up to date.
    tx_list: TxListSync,
    /// Reads, and if asked sets, the gateway's P-Codes.
    pcode: PCodeSync,
    gate: Option<TxGate>,
    /// The operating mode to set.
    mode: OperatingMode,
    /// The mode the gateway last reported, to log only a change.
    reported_mode: Option<OperatingMode>,
    /// When Set Operating Mode was sent: at most once, as the gateway
    /// restarts on it.
    mode_set_at: Option<u64>,
    /// When Get Operating Mode was last sent, and how often, while no
    /// answer has come.
    mode_asked: Option<(u64, u8)>,
    /// The gateway's product information as its parts arrive.
    product_info: ProductInfo,
    /// Whether the gateway has sent any BEM message.
    bem_seen: bool,
    probe: Probe,
    /// The AOS simulator's answers, out of the text between frames.
    answers: Answers,
    /// The AOS simulator this gateway turned out to be.
    aos: Option<AosInfo>,
    /// Whether frames for the bus wait for a Set Operating Mode to settle.
    settle: Settle,
    /// Frames for the bus held meanwhile, encoded.
    held: Vec<Vec<u8>>,
    /// PGNs sent that the gateway's list lacks, each warned about once.
    warned: Vec<u32>,
}

/// Asking a gateway that answers no BEM command what it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Probe {
    NotYet,
    Sent { at: u64 },
    Done,
}

/// How long after Set Operating Mode frames for the bus are held: an NGT-1
/// (firmware 2.690) drops everything written in the 400 to 450 ms after
/// it, N2K messages and BEM commands alike.
const MODE_SETTLE_MS: u64 = 500;

/// How long after opening frames for the bus wait for the gateway to
/// report its mode. An NGT-1 answers in about 15 ms; a gateway that
/// answers no BEM command (the AOS simulator) is not waited for longer.
const MODE_ANSWER_MS: u64 = 2_000;

/// How long to wait for the answer to Get Operating Mode before asking
/// again: a gateway that is still starting may drop the request, and the
/// transmit list is read only once the mode is known.
const MODE_RETRY_MS: u64 = 1_000;

/// How many times to ask for the mode, the first included.
const MODE_TRIES: u8 = 3;

/// How long after Set Operating Mode a Startup Status is the restart that
/// it causes (about 150 ms on an NGT-1 with firmware 2.690), and not a
/// surprise.
const RESTART_AFTER_SET_MS: u64 = 2_000;

/// Holding frames for the bus after a Set Operating Mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Settle {
    /// Nothing held.
    Settled,
    /// [`Codec::open`] asked for the mode, which it may have to set, and
    /// has no clock; the hold runs from the first time the codec is given.
    Opened,
    /// Held until the gateway reports its mode, so that no frame goes out
    /// just before a Set restarts it, but not before `not_before`, and at
    /// the latest until `until`.
    AwaitMode { not_before: u64, until: u64 },
    /// Held until then.
    Until(u64),
}

struct NetworkStatusState {
    /// When the codec first saw the time: the uptime's zero, and the
    /// wall-clock status timer's base. `None` until then.
    start_ms: Option<u64>,
    next_ms: u64,
    /// Distinct source addresses seen, for the device count.
    seen: [bool; 256],
    /// Ch1 Rx Load and Error ID, cached from the last System Status.
    /// Stay `None` — and ride the canboat sentinel — until one arrives.
    load_pct: Option<u8>,
    errors: Option<u32>,
}

impl Ngt1 {
    /// A codec with [`Config`].
    pub fn new(config: Config) -> Self {
        let (tx_pgns, dropped) = wanted_tx_pgns(&config.pgn_lists.tx, &config.extra_tx_pgns);
        if !dropped.is_empty() {
            log::warn!(
                "ngt1: not enabling transmit PGNs {dropped:?} (invalid, or the list is full)"
            );
        }
        Self {
            inner: Ngt1Decoder::new(),
            net: NetworkStatusState {
                start_ms: None,
                next_ms: 0,
                seen: [false; 256],
                load_pct: None,
                errors: None,
            },
            tx_list: TxListSync::new(tx_pgns, config.tx_list_record.clone()),
            pcode: PCodeSync::new(config.pcode.clone()),
            gate: TxGate::new("ngt1", &config.pgn_lists.tx, &config.extra_tx_pgns),
            mode: config.operating_mode,
            reported_mode: None,
            mode_set_at: None,
            mode_asked: None,
            product_info: ProductInfo::default(),
            bem_seen: false,
            probe: Probe::NotYet,
            answers: Answers::default(),
            aos: None,
            settle: Settle::Settled,
            held: Vec::new(),
            warned: Vec::new(),
        }
    }

    /// The AOS simulator this gateway is, once it has said so. It answers
    /// no BEM command and transmits every PGN, from the source address of
    /// an `N2K_MSG_RECEIVED` message (see
    /// [`crate::engine::format::ngt1::encode_n2k_received_frame`]), or
    /// from a fixed address it never claims.
    pub fn aos(&self) -> Option<&AosInfo> {
        self.aos.as_ref()
    }

    /// Whether the gateway has answered a BEM command, as an Actisense
    /// NGT-1 does and the AOS simulator does not.
    pub fn answers_bem(&self) -> bool {
        self.bem_seen
    }

    /// Ask a gateway that has answered no BEM command whether it is an AOS
    /// simulator, and give up on one that does not answer that either.
    fn probe(&mut self, now_ms: u64, events: &mut Vec<Event>) {
        if self.bem_seen {
            self.probe = Probe::Done;
            return;
        }
        match self.probe {
            Probe::NotYet if now_ms >= self.net.start_ms.unwrap_or(now_ms) + PROBE_AFTER_MS => {
                self.inner.collect_text();
                events.push(Event::Send(aos::GET_INFO.to_vec()));
                self.probe = Probe::Sent { at: now_ms };
            }
            Probe::Sent { at } if now_ms >= at + PROBE_ANSWER_MS => {
                log::warn!(
                    "ngt1: the gateway answers no BEM command: no product information, operating mode or transmit list"
                );
                self.probe = Probe::Done;
            }
            _ => {}
        }
    }

    /// Look for the AOS simulator's answer in the text between frames.
    fn on_text(&mut self) {
        let text = self.inner.take_text();
        if text.is_empty() {
            return;
        }
        for answer in self.answers.push(&text) {
            let Some(info) = aos::parse_get_info(&answer) else {
                continue;
            };
            if info.product_type != aos::SIMULATOR_TYPE {
                log::info!(
                    "ngt1: the gateway is an AOS product of type {}, not the simulator",
                    info.product_type
                );
                continue;
            }
            log::info!(
                "ngt1: gateway AOS NMEA 2000/0183 Simulator, serial {}, hardware {}, firmware {}; it takes no BEM command and transmits every PGN",
                info.serial,
                info.hardware_version,
                info.firmware_version
            );
            self.tx_list.abandon();
            self.pcode = PCodeSync::new(PCodeRequest::Keep);
            self.gate = None;
            self.aos = Some(info);
            self.probe = Probe::Done;
        }
    }

    /// Say so, once per PGN, when the gateway's list lacks a PGN sent: the
    /// gateway drops it without a word. Only without a transmit list of
    /// our own ([`Config::pgn_lists`]): with one, the gate refuses what is
    /// not on it, and the sync has put on it what is.
    fn warn_if_dropped(&mut self, pgn: u32) {
        if self.gate.is_some() || self.warned.contains(&pgn) {
            return;
        }
        let Some(complete) = self.tx_list.lacks(pgn) else {
            return;
        };
        self.warned.push(pgn);
        let fix = "name it, and every PGN you send, with --tx-pgn (pgn_lists.tx in the library)";
        if complete {
            log::warn!(
                "ngt1: PGN {pgn} is not on the NGT-1's transmit list, which drops it; {fix}"
            );
        } else {
            log::warn!(
                "ngt1: PGN {pgn} is not on the NGT-1's transmit list as read (Format 1, which \
                 can miss some), so it may be dropped; {fix}"
            );
        }
    }

    /// Start or end holding frames for the bus, as the time goes by.
    fn settle(&mut self, now_ms: u64, events: &mut Vec<Event>) {
        match self.settle {
            Settle::Opened => {
                self.settle = Settle::AwaitMode {
                    not_before: now_ms,
                    until: now_ms + MODE_ANSWER_MS,
                };
                self.mode_asked = Some((now_ms, 1));
            }
            Settle::AwaitMode { until, .. } | Settle::Until(until) if now_ms >= until => {
                self.release(events)
            }
            _ => {}
        }
    }

    /// When the current hold ends at the earliest: 0 when nothing is held.
    fn held_until(&self) -> u64 {
        match self.settle {
            Settle::Until(t) | Settle::AwaitMode { not_before: t, .. } => t,
            Settle::Settled | Settle::Opened => 0,
        }
    }

    /// Ask for the mode again when no answer came, a few times, but only
    /// of a gateway that answers BEM commands: one that does not is left to
    /// the AOS probe.
    fn retry_mode(&mut self, now_ms: u64, events: &mut Vec<Event>) {
        let Some((at, tries)) = self.mode_asked else {
            return;
        };
        if !self.bem_seen || now_ms < at + MODE_RETRY_MS {
            return;
        }
        if tries < MODE_TRIES {
            events.push(Event::Send(encode_get_operating_mode()));
            self.mode_asked = Some((now_ms, tries + 1));
        } else {
            log::warn!(
                "ngt1: the gateway does not report its operating mode; not reading its transmit list"
            );
            self.mode_asked = None;
        }
    }

    /// End holding frames for the bus: send what was held.
    fn release(&mut self, events: &mut Vec<Event>) {
        self.settle = Settle::Settled;
        if !self.held.is_empty() {
            log::debug!(
                "ngt1: sending {} frames held since opening or Set Operating Mode",
                self.held.len()
            );
        }
        send_all(events, std::mem::take(&mut self.held));
    }

    /// Act on a BEM message from the gateway: pass it on as an `Actisense:
    /// …` PGN, and log or answer it.
    fn on_bem(&mut self, payload: &[u8], now_ms: u64, events: &mut Vec<Event>) {
        let Some(response) = BemResponse::parse(payload) else {
            return;
        };
        send_all(events, self.pcode.on_response(&response, now_ms));
        match response.bem {
            BEM_OPERATING_MODE => self.on_operating_mode(&response, now_ms, events),
            BEM_PRODUCT_INFO => {
                if self.product_info.add(&response) {
                    let info = &self.product_info;
                    log::info!(
                        "ngt1: gateway {} serial {}, software {}, hardware {}, product code {}, NMEA 2000 {}.{:03}",
                        info.model,
                        info.serial_number,
                        info.software_version,
                        info.hardware_version,
                        info.product_code,
                        info.nmea2000_version / 1000,
                        info.nmea2000_version % 1000
                    );
                    if let Some(firmware) = info.firmware() {
                        self.tx_list.set_firmware(firmware);
                    }
                }
            }
            BEM_STARTUP_STATUS => {
                let set_by_us = self
                    .mode_set_at
                    .is_some_and(|at| now_ms < at + RESTART_AFTER_SET_MS);
                if let Some((firmware, reset)) = startup_status(&response) {
                    let firmware = format!("{}.{:03}", firmware / 1000, firmware % 1000);
                    if set_by_us {
                        log::info!(
                            "ngt1: the gateway restarted after Set Operating Mode, as it does (firmware {firmware}, reset status {reset:#x})"
                        );
                    } else {
                        log::warn!(
                            "ngt1: the gateway restarted (firmware {firmware}, reset status {reset:#x}); reading its settings again"
                        );
                    }
                }
                self.reported_mode = None;
                self.product_info = ProductInfo::default();
                self.tx_list.restart();
                self.pcode.restart();
                // Read, never set: setting the mode would restart it again.
                events.push(Event::Send(encode_get_product_info()));
                events.push(Event::Send(encode_get_operating_mode()));
                self.mode_asked = Some((now_ms, 1));
                // The gateway sends this before it is done starting: after a
                // Set its first N2K message came some 300 ms later. Hold the
                // frames for the bus as after a Set, or longer if already so,
                // and until the mode is known again, as after opening.
                let not_before = (now_ms + MODE_SETTLE_MS).max(self.held_until());
                let until = match self.settle {
                    Settle::AwaitMode { until, .. } => until.max(not_before),
                    _ => not_before.max(now_ms + MODE_ANSWER_MS),
                };
                self.settle = Settle::AwaitMode { not_before, until };
            }
            BEM_ERROR_REPORT => log::warn!(
                "ngt1: the gateway reports error {}",
                describe_error(response.error)
            ),
            BEM_NEGATIVE_ACK => log::warn!(
                "ngt1: the gateway refused a command: error {}",
                describe_error(response.error)
            ),
            _ => {}
        }
        let frame = RawFrame::new(
            Some(format_iso_ms(now_ms)),
            0,
            ACTISENSE_BEM_PGN + u32::from(response.bem),
            0,
            0,
            payload[1..].iter().copied(),
        );
        self.note_frame(frame, now_ms, events);
    }

    /// Check the gateway's answer to Get or Set Operating Mode: set the
    /// mode when it is another one and has not been set yet, log the mode
    /// it reports when that changes, and warn when it is not the one set.
    fn on_operating_mode(
        &mut self,
        response: &BemResponse<'_>,
        now_ms: u64,
        events: &mut Vec<Event>,
    ) {
        let Some(mode) = response.operating_mode() else {
            return;
        };
        self.mode_asked = None;
        if mode != self.mode && self.mode_set_at.is_none() {
            log::info!("ngt1: the gateway is in {mode}; setting {}", self.mode);
            self.mode_set_at = Some(now_ms);
            events.push(Event::Send(encode_set_operating_mode(self.mode)));
            // Frames already held keep their place, ahead of new ones.
            self.settle = Settle::Until((now_ms + MODE_SETTLE_MS).max(self.held_until()));
            return;
        }
        // Nothing is set now, so the frames held for the mode need wait
        // only for the restart hold, if any.
        if let Settle::AwaitMode { not_before, .. } = self.settle {
            if now_ms >= not_before {
                self.release(events);
            } else {
                self.settle = Settle::Until(not_before);
            }
        }
        if response.error != 0 {
            log::warn!(
                "ngt1: the gateway refused {} (error {}); it stays in {mode}",
                self.mode,
                describe_error(response.error)
            );
        }
        if self.reported_mode == Some(mode) {
            return;
        }
        self.reported_mode = Some(mode);
        if mode == self.mode {
            log::info!(
                "ngt1: gateway model {:#06x}, serial {}, in {mode}",
                response.model_id,
                response.serial
            );
        } else {
            log::warn!(
                "ngt1: gateway model {:#06x}, serial {}, is in {mode}, not {}",
                response.model_id,
                response.serial,
                self.mode
            );
        }
    }

    /// Start the clock on the first time seen.
    fn started(&mut self, now_ms: u64) {
        if self.net.start_ms.is_none() {
            self.net.start_ms = Some(now_ms);
            self.net.next_ms = now_ms + NETWORK_STATUS_INTERVAL_MS;
        }
    }

    /// Per-frame bookkeeping for the synthetic network status: note the
    /// source address, and harvest the two fields `Actisense: System
    /// status` carries. Pushes the frame itself, plus a fresh status
    /// record when that message is what arrived.
    fn note_frame(&mut self, frame: RawFrame, now_ms: u64, events: &mut Vec<Event>) {
        // The gateway's own messages come from no bus device.
        if frame.pgn < SYNTHETIC_PGN_START {
            self.net.seen[frame.src as usize] = true;
        }
        // Frame data drops the subcommand byte, so the C's msg[8..11]
        // and msg[14] are data[7..10] and data[13] here.
        if frame.pgn == ACTISENSE_SYSTEM_STATUS_PGN {
            if frame.data.len() >= 11 {
                self.net.errors = Some(u32::from_le_bytes([
                    frame.data[7],
                    frame.data[8],
                    frame.data[9],
                    frame.data[10],
                ]));
            }
            if frame.data.len() >= 14 {
                self.net.load_pct = Some(frame.data[13]);
            }
            events.push(Event::Frame(frame));
            // A System Status arrival is the authoritative trigger for
            // a fresh record, as it is in the C — which also makes this
            // work during a file replay, where the wall-clock fallback
            // never fires.
            self.emit_network_status(now_ms, events);
            return;
        }
        events.push(Event::Frame(frame));
    }

    /// Emit the synthetic PGN 262400 record and re-arm the timer.
    fn emit_network_status(&mut self, now_ms: u64, events: &mut Vec<Event>) {
        self.started(now_ms);
        let start_ms = self.net.start_ms.unwrap_or(now_ms);
        let device_count = self.net.seen.iter().filter(|s| **s).count().min(255) as u8;
        let frame = build_network_status(
            NetworkStatus {
                load_pct: self.net.load_pct,
                errors: self.net.errors,
                device_count: Some(device_count),
                uptime_s: Some(now_ms.saturating_sub(start_ms).div_euclid(1000) as u32),
                // The NGT-1 reports neither its own address nor any
                // rejected-TX count, so both stay at the canboat
                // "no data" sentinel.
                gateway_addr: 0xff,
                rejected_tx: None,
            },
            Some(format_iso_ms(now_ms)),
        );
        events.push(Event::Frame(frame));
        self.net.next_ms = now_ms + NETWORK_STATUS_INTERVAL_MS;
    }
}

impl Default for Ngt1 {
    fn default() -> Self {
        Self::new(Config::default())
    }
}

/// Queue each command for the gateway.
fn send_all(events: &mut Vec<Event>, commands: Vec<Vec<u8>>) {
    events.extend(commands.into_iter().map(Event::Send));
}

impl Codec for Ngt1 {
    /// 550 frames a second at 115200 baud, all of which reached the bus,
    /// where waiting for the port gave 125.
    fn takes_back_to_back(&self) -> bool {
        true
    }

    /// Product Info and Get Operating Mode: the mode is set only when the
    /// answer shows another one. Frames for the bus are held until that
    /// answer, at most [`MODE_ANSWER_MS`] after the first
    /// [`Codec::receive`] or [`Codec::tick`], and then for
    /// [`MODE_SETTLE_MS`] when the mode is set.
    fn open(&mut self) -> Vec<u8> {
        self.settle = Settle::Opened;
        let mut out = encode_get_product_info();
        out.extend(encode_get_operating_mode());
        out
    }

    fn receive(&mut self, bytes: &[u8], now_ms: u64, events: &mut Vec<Event>) {
        self.tick(now_ms, events);
        for ev in self.inner.push_bytes(bytes) {
            match ev {
                NgtEvent::Message(msg) if msg.command == NGT_MSG_RECEIVED => {
                    self.bem_seen = true;
                    send_all(events, self.tx_list.on_message(&msg.payload, now_ms));
                    self.on_bem(&msg.payload, now_ms, events);
                }
                NgtEvent::Message(msg) => {
                    if let Some(mut frame) = msg.to_raw_frame() {
                        // The message carries the NGT-1's ms-since-power-up
                        // clock; a live stream wants wall-clock time, as
                        // canboat C's actisense-serial and the iKonvert
                        // codec give it.
                        frame.timestamp = Some(format_iso_ms(now_ms));
                        self.note_frame(frame, now_ms, events);
                    }
                }
                NgtEvent::Error(e) => events.push(Event::Error(e.to_string())),
            }
        }
        if self.probe != Probe::Done {
            self.on_text();
        }
    }

    /// The codec's deadlines, run on every receive too, so they advance
    /// on a quiet bus.
    fn tick(&mut self, now_ms: u64, events: &mut Vec<Event>) {
        self.started(now_ms);
        self.settle(now_ms, events);
        self.retry_mode(now_ms, events);
        // Wall-clock fallback, for a gateway whose P-codes are off and
        // so never sends a System Status to trigger on.
        if now_ms >= self.net.next_ms {
            self.emit_network_status(now_ms, events);
        }
        if self.probe != Probe::Done {
            self.probe(now_ms, events);
        }
        if !self.tx_list.is_done() {
            send_all(events, self.tx_list.on_tick(now_ms));
        }
        if !self.pcode.is_done() {
            // after the transmit list, so its reads and writes are not
            // in the way, and never in the hold after Set Operating Mode
            let ready = self.bem_seen && self.settle == Settle::Settled && self.tx_list.is_done();
            send_all(events, self.pcode.on_tick(now_ms, ready));
        }
    }

    fn send(&mut self, frame: &RawFrame) -> Result<Vec<u8>, Refused> {
        if frame.pgn >= SYNTHETIC_PGN_START {
            log::debug!("ngt1: skipping synthetic PGN {}", frame.pgn);
            return Err(Refused::Synthetic);
        }
        if let Some(gate) = &self.gate
            && !gate.allows(frame.pgn)
        {
            return Err(Refused::NotOnTxList);
        }
        // Six header bytes + data must fit the one-byte message length.
        if 6 + frame.data.len() > u8::MAX as usize {
            return Err(Refused::TooLarge);
        }
        self.warn_if_dropped(frame.pgn);
        let bytes = encode_n2k_send_frame(frame);
        if self.settle == Settle::Settled {
            Ok(bytes)
        } else {
            // Written now it would be lost; `tick` sends it later.
            self.held.push(bytes);
            Ok(Vec::new())
        }
    }

    /// None: the NGT-1 needs no keepalive (see the module documentation).
    fn keepalive(&self) -> Option<(Duration, Vec<u8>)> {
        None
    }
}

#[cfg(test)]
mod settle_tests {
    use super::*;

    const NOW: u64 = 1_780_082_164_826;

    fn frame(pgn: u32) -> RawFrame {
        RawFrame::new(None, 6, pgn, 0, 21, vec![0x14, 0xf0, 0x01])
    }

    fn sent(events: &[Event]) -> Vec<&Vec<u8>> {
        events
            .iter()
            .filter_map(|e| match e {
                Event::Send(b) => Some(b),
                _ => None,
            })
            .collect()
    }

    /// Without `open` nothing was set, so nothing is held.
    #[test]
    fn frames_go_straight_out_without_open() {
        let mut d = Ngt1::default();
        assert_eq!(
            d.send(&frame(59904)),
            Ok(encode_n2k_send_frame(&frame(59904)))
        );
    }

    /// Frames given after `open` are held until the gateway reports its
    /// mode, or [`MODE_ANSWER_MS`] after the first tick when it does not,
    /// then sent in order.
    #[test]
    fn frames_after_open_are_held_until_the_mode_is_known() {
        let mut d = Ngt1::default();
        d.open();
        assert_eq!(d.send(&frame(59904)), Ok(Vec::new()));
        let mut events = Vec::new();
        d.tick(NOW, &mut events);
        assert_eq!(d.send(&frame(126208)), Ok(Vec::new()));
        d.tick(NOW + MODE_ANSWER_MS - 1, &mut events);
        assert!(sent(&events).is_empty(), "still waiting for the mode");
        d.tick(NOW + MODE_ANSWER_MS, &mut events);
        // The AOS probe goes out then too: nothing has answered.
        assert_eq!(
            sent(&events)[..2],
            [
                &encode_n2k_send_frame(&frame(59904)),
                &encode_n2k_send_frame(&frame(126208))
            ]
        );
        assert_eq!(
            d.send(&frame(59904)),
            Ok(encode_n2k_send_frame(&frame(59904)))
        );
    }

    /// A gateway already in the mode releases the frames held at once.
    #[test]
    fn the_mode_in_force_releases_the_frames_at_once() {
        let mut d = Ngt1::default();
        d.open();
        assert_eq!(d.send(&frame(59904)), Ok(Vec::new()));
        let mut events = Vec::new();
        d.receive(&bem(BEM_OPERATING_MODE, &[0x02, 0x00]), NOW, &mut events);
        assert_eq!(sent(&events), [&encode_n2k_send_frame(&frame(59904))]);
    }

    /// A gateway in another mode that answers late still has the frames
    /// held when the mode is set, and for [`MODE_SETTLE_MS`] after.
    #[test]
    fn frames_stay_held_through_a_late_answer_and_the_set() {
        let mut d = Ngt1::default();
        d.open();
        assert_eq!(d.send(&frame(59904)), Ok(Vec::new()));
        let mut events = Vec::new();
        d.tick(NOW, &mut events);
        d.tick(NOW + MODE_SETTLE_MS + 100, &mut events);
        d.receive(
            &bem(BEM_OPERATING_MODE, &[0x01, 0x00]),
            NOW + MODE_SETTLE_MS + 100,
            &mut events,
        );
        assert!(
            !sent(&events).contains(&&encode_n2k_send_frame(&frame(59904))),
            "sent before the Set"
        );
        events.clear();
        d.tick(NOW + 2 * MODE_SETTLE_MS + 100, &mut events);
        assert_eq!(sent(&events), [&encode_n2k_send_frame(&frame(59904))]);
    }

    /// A refused frame is refused at once, not held.
    #[test]
    fn a_refused_frame_is_not_held() {
        let mut d = Ngt1::default();
        d.open();
        assert_eq!(d.send(&frame(SYNTHETIC_PGN_START)), Err(Refused::Synthetic));
        assert!(d.held.is_empty());
    }

    /// A BEM message from the gateway, `payload` after its header.
    fn bem(id: u8, data: &[u8]) -> Vec<u8> {
        let mut payload = vec![id, 0, 0x0e, 0];
        payload.extend_from_slice(&[0; 8]);
        payload.extend_from_slice(data);
        let mut wire = Vec::new();
        crate::engine::format::ngt1::encode_ngt_message(NGT_MSG_RECEIVED, &payload, &mut wire);
        wire
    }

    /// A restart holds frames until the gateway reports its mode again,
    /// and for [`MODE_SETTLE_MS`] at least, as it is not done starting when
    /// it says so; setting the mode holds them too.
    #[test]
    fn a_restart_and_setting_the_mode_hold_frames() {
        let mut d = Ngt1::default();
        let mut events = Vec::new();
        d.receive(&bem(BEM_STARTUP_STATUS, &[0x8e, 0x0a, 0]), NOW, &mut events);
        assert_eq!(d.send(&frame(59904)), Ok(Vec::new()));
        d.receive(
            &bem(BEM_OPERATING_MODE, &[0x02, 0x00]),
            NOW + 40,
            &mut events,
        );
        events.clear();
        d.tick(NOW + MODE_SETTLE_MS - 1, &mut events);
        assert!(sent(&events).is_empty(), "the gateway is still starting");
        d.tick(NOW + MODE_SETTLE_MS, &mut events);
        assert_eq!(sent(&events), [&encode_n2k_send_frame(&frame(59904))]);

        d.receive(
            &bem(BEM_OPERATING_MODE, &[0x01, 0x00]),
            NOW + 1_000,
            &mut events,
        );
        assert_eq!(d.send(&frame(59904)), Ok(Vec::new()));
        events.clear();
        d.tick(NOW + 1_000 + MODE_SETTLE_MS, &mut events);
        assert_eq!(sent(&events), [&encode_n2k_send_frame(&frame(59904))]);
    }

    /// A restart soon after a Set holds frames until 500 ms after the
    /// restart, the later of the two.
    #[test]
    fn a_restart_after_a_set_extends_the_hold() {
        let mut d = Ngt1::default();
        let mut events = Vec::new();
        d.receive(&bem(BEM_OPERATING_MODE, &[0x01, 0x00]), NOW, &mut events);
        d.receive(
            &bem(BEM_STARTUP_STATUS, &[0x82, 0x0a, 0x0b, 0, 0, 0]),
            NOW + 150,
            &mut events,
        );
        assert_eq!(d.send(&frame(59904)), Ok(Vec::new()));
        d.receive(
            &bem(BEM_OPERATING_MODE, &[0x02, 0x00]),
            NOW + 190,
            &mut events,
        );
        events.clear();
        d.tick(NOW + MODE_SETTLE_MS + 149, &mut events);
        assert!(sent(&events).is_empty(), "the gateway is still starting");
        d.tick(NOW + MODE_SETTLE_MS + 150, &mut events);
        assert_eq!(sent(&events), [&encode_n2k_send_frame(&frame(59904))]);
    }

    /// A restart while the codec waits for the mode after opening keeps it
    /// waiting: a late answer that calls for a Set still finds the frames
    /// held.
    #[test]
    fn a_restart_keeps_the_wait_for_the_mode() {
        let mut d = Ngt1::default();
        d.open();
        let mut events = Vec::new();
        d.tick(NOW, &mut events);
        assert_eq!(d.send(&frame(59904)), Ok(Vec::new()));
        d.receive(
            &bem(BEM_STARTUP_STATUS, &[0x8e, 0x0a, 0]),
            NOW + 100,
            &mut events,
        );
        events.clear();
        d.tick(NOW + 100 + MODE_SETTLE_MS + 200, &mut events);
        assert!(sent(&events).is_empty(), "sent before the mode is known");
        d.receive(
            &bem(BEM_OPERATING_MODE, &[0x01, 0x00]),
            NOW + 100 + MODE_SETTLE_MS + 300,
            &mut events,
        );
        assert!(
            !sent(&events).contains(&&encode_n2k_send_frame(&frame(59904))),
            "sent before the Set"
        );
    }

    /// Get Operating Mode is asked again when no answer comes, up to
    /// [`MODE_TRIES`] times in all.
    #[test]
    fn the_mode_is_asked_again_when_no_answer_comes() {
        let gets = |events: &[Event]| {
            events
                .iter()
                .filter(|e| matches!(e, Event::Send(b) if *b == encode_get_operating_mode()))
                .count()
        };
        let mut d = Ngt1::default();
        let mut events = Vec::new();
        d.receive(&bem(BEM_STARTUP_STATUS, &[0x8e, 0x0a, 0]), NOW, &mut events);
        assert_eq!(gets(&events), 1);
        events.clear();
        d.tick(NOW + MODE_RETRY_MS - 1, &mut events);
        assert_eq!(gets(&events), 0);
        d.tick(NOW + MODE_RETRY_MS, &mut events);
        d.tick(NOW + 2 * MODE_RETRY_MS, &mut events);
        d.tick(NOW + 3 * MODE_RETRY_MS, &mut events);
        d.tick(NOW + 4 * MODE_RETRY_MS, &mut events);
        assert_eq!(gets(&events), usize::from(MODE_TRIES) - 1);

        let mut d = Ngt1::default();
        let mut events = Vec::new();
        d.receive(&bem(BEM_STARTUP_STATUS, &[0x8e, 0x0a, 0]), NOW, &mut events);
        d.receive(
            &bem(BEM_OPERATING_MODE, &[0x02, 0x00]),
            NOW + 40,
            &mut events,
        );
        events.clear();
        d.tick(NOW + MODE_RETRY_MS, &mut events);
        assert_eq!(gets(&events), 0, "asked again after the answer");
    }
}

#[cfg(test)]
mod tx_list_warning_tests {
    use super::*;

    fn frame(pgn: u32) -> RawFrame {
        RawFrame::new(None, 2, pgn, 0, 255, vec![1, 2, 3])
    }

    /// A PGN the gateway's list lacks is still sent, and warned about
    /// once; one on it, or sent before the list is read, is not.
    #[test]
    fn a_pgn_the_gateway_drops_is_warned_about_once() {
        let mut d = Ngt1::new(Config::default());
        assert!(d.send(&frame(127250)).is_ok());
        assert!(d.warned.is_empty(), "the list is not read yet");
        d.tx_list.read_for_test(&[59904, 127508], true);
        assert!(d.send(&frame(127508)).is_ok());
        assert!(d.send(&frame(127250)).is_ok());
        assert!(d.send(&frame(127250)).is_ok());
        assert!(d.send(&frame(130306)).is_ok());
        assert_eq!(d.warned, [127250, 130306]);
    }

    /// With a transmit list of our own the gate refuses what is not on it,
    /// and the sync put the rest on the gateway's: no warning.
    #[test]
    fn a_named_transmit_list_warns_nothing() {
        let mut d = Ngt1::new(Config {
            pgn_lists: PgnLists {
                tx: vec![127250],
                rx: Vec::new(),
            },
            ..Default::default()
        });
        d.tx_list.read_for_test(&[59904], true);
        assert!(d.send(&frame(127250)).is_ok());
        assert_eq!(d.send(&frame(130306)), Err(Refused::NotOnTxList));
        assert!(d.warned.is_empty());
    }
}

#[cfg(test)]
mod network_status_tests {
    use super::*;

    const NOW: u64 = 1_780_082_164_826;

    /// The NGT-1 codec must produce the same synthetic PGN 262400
    /// record the iKonvert and SocketCAN drivers do — canboat C's
    /// `actisense-serial` emits it, and a consumer should see one
    /// uniform per-gateway status whichever gateway is feeding it.
    #[test]
    fn system_status_yields_a_network_status_record() {
        let mut d = Ngt1::default();
        let mut events = Vec::new();

        // `Actisense: System status` (ACTISENSE_BEM + 0xf2) as the
        // decoder hands it over: the subcommand byte is stripped, so
        // Error ID sits at data[7..10] and Ch1 Rx Load at data[13].
        let mut data = vec![0u8; 16];
        data[7..11].copy_from_slice(&1234u32.to_le_bytes());
        data[13] = 42; // 42 % bus load
        d.net.seen[3] = true;
        d.net.seen[9] = true;
        d.note_frame(
            RawFrame {
                timestamp: None,
                prio: 0,
                pgn: ACTISENSE_SYSTEM_STATUS_PGN,
                src: 0,
                dst: 0,
                data: data.into(),
            },
            NOW,
            &mut events,
        );

        let status = events
            .iter()
            .filter_map(|e| match e {
                Event::Frame(f) if f.pgn == 0x40100 => Some(f),
                _ => None,
            })
            .next()
            .expect("a network status frame");
        assert_eq!(status.data.len(), 15);
        assert_eq!(status.data[0], 42, "Ch1 Rx Load");
        assert_eq!(
            u32::from_le_bytes([
                status.data[1],
                status.data[2],
                status.data[3],
                status.data[4]
            ]),
            1234,
            "Error ID"
        );
        // src 3 and 9 seen by now; the gateway's own message is no device.
        assert_eq!(status.data[5], 2, "device count");
        // The NGT-1 knows neither of these.
        assert_eq!(status.data[10], 0xff, "gateway address sentinel");
        assert_eq!(&status.data[11..15], &[0xff; 4], "rejected TX sentinel");
        assert_eq!(
            status.timestamp.as_deref(),
            Some("2026-05-29T19:16:04.826Z")
        );
    }

    /// The status timer and the uptime run on the caller's clock.
    #[test]
    fn network_status_runs_on_the_callers_clock() {
        let mut d = Ngt1::default();
        let mut events = Vec::new();
        // The question to a gateway that answers no BEM command aside.
        let frames = |events: &mut Vec<Event>| {
            events.retain(|e| matches!(e, Event::Frame(_)));
            events.len()
        };
        d.tick(NOW, &mut events);
        assert_eq!(frames(&mut events), 0, "the first status is 5 s out");
        d.tick(NOW + 4_999, &mut events);
        assert_eq!(frames(&mut events), 0);
        d.tick(NOW + 7_000, &mut events);
        frames(&mut events);
        let [Event::Frame(f)] = &events[..] else {
            panic!("expected one status frame, got {events:?}")
        };
        assert_eq!(f.pgn, 0x40100);
        assert_eq!(
            u32::from_le_bytes([f.data[6], f.data[7], f.data[8], f.data[9]]),
            7,
            "uptime in seconds"
        );
    }

    /// A received bus frame is stamped with the caller's time, not the
    /// NGT-1's ms-since-power-up clock that rides in the message.
    #[test]
    fn received_frames_carry_the_callers_time() {
        let frame = RawFrame::new(
            None,
            2,
            127250,
            52,
            255,
            [0xff, 0xac, 0xc9, 0xff, 0x7f, 0xff, 0x7f, 0xfd],
        );
        let wire =
            crate::engine::format::ngt1::encode_n2k_received_frame(&frame, 148).expect("fits");
        let mut d = Ngt1::default();
        let mut events = Vec::new();
        d.receive(&wire, NOW, &mut events);
        let [Event::Frame(f)] = &events[..] else {
            panic!("expected one frame, got {events:?}")
        };
        assert_eq!(f.pgn, 127250);
        assert_eq!(f.timestamp.as_deref(), Some("2026-05-29T19:16:04.826Z"));
    }

    /// The gateway's own answers (`NGT_MSG_RECEIVED`) feed the transmit
    /// list sync, and come out as `Actisense: …` PGNs, never as bus frames.
    #[test]
    fn gateway_answers_are_actisense_pgns() {
        let mut d = Ngt1::new(Config {
            pgn_lists: PgnLists {
                tx: vec![127508],
                rx: vec![],
            },
            ..Default::default()
        });
        let mut payload = vec![0x11, 1, 0x0e, 0];
        payload.extend_from_slice(&[0; 8]);
        payload.extend_from_slice(&[2, 0]);
        let mut wire = Vec::new();
        crate::engine::format::ngt1::encode_ngt_message(NGT_MSG_RECEIVED, &payload, &mut wire);
        let mut events = Vec::new();
        d.receive(&wire, NOW, &mut events);
        let pgns: Vec<u32> = events
            .iter()
            .filter_map(|e| match e {
                Event::Frame(f) => Some(f.pgn),
                _ => None,
            })
            .collect();
        assert_eq!(pgns, [262161], "Actisense: Operating mode");
        assert!(!d.tx_list.is_done(), "startup confirmed, list read pending");
    }

    /// canboat's own PGNs alone (the wmm quirk) do not write the gateway's
    /// list, and a status says so.
    #[test]
    fn extra_pgns_alone_leave_the_list_alone() {
        let d = Ngt1::new(Config {
            extra_tx_pgns: vec![127258],
            ..Default::default()
        });
        assert!(
            d.tx_list.lacks(127258).is_none(),
            "nothing written, nor read yet"
        );
        let status = pgn_list_status(&PgnLists::default(), &[127258]);
        assert_eq!(status.tx, PgnListSupport::Untouched);
        let status = pgn_list_status(
            &PgnLists {
                tx: vec![],
                rx: vec![129025],
            },
            &[],
        );
        assert_eq!(status.tx, PgnListSupport::Untouched);
        assert_eq!(status.rx, PgnListSupport::Unsupported);
    }

    /// With a named transmit list, only its PGNs, canboat's own and the
    /// network-management PGNs go out; with only canboat's own, nothing is
    /// refused.
    #[test]
    fn a_named_transmit_list_refuses_the_rest() {
        let frame = |pgn| RawFrame {
            timestamp: None,
            prio: 6,
            pgn,
            src: 0,
            dst: 255,
            data: vec![0; 8].into(),
        };
        let mut strict = Ngt1::new(Config {
            pgn_lists: PgnLists {
                tx: vec![127508],
                rx: vec![],
            },
            extra_tx_pgns: vec![127258],
            ..Default::default()
        });
        for pgn in [127508, 127258, 59904] {
            assert!(strict.send(&frame(pgn)).is_ok(), "{pgn}");
        }
        assert_eq!(strict.send(&frame(127506)), Err(Refused::NotOnTxList));
        assert_eq!(strict.send(&frame(0x40100)), Err(Refused::Synthetic));
        let mut long = frame(127508);
        long.data = std::iter::repeat_n(0, 250).collect();
        assert_eq!(strict.send(&long), Err(Refused::TooLarge));
        long.data.pop();
        assert!(strict.send(&long).is_ok(), "249 bytes of data fit");
        let mut open = Ngt1::new(Config {
            extra_tx_pgns: vec![127258],
            ..Default::default()
        });
        assert!(open.send(&frame(127506)).is_ok());
    }

    /// With no System Status ever seen — P-codes off — the two fields
    /// it carries must ride the sentinel rather than read as zero.
    #[test]
    fn without_system_status_load_and_errors_are_sentinel() {
        let mut d = Ngt1::default();
        let mut events = Vec::new();
        d.emit_network_status(NOW, &mut events);
        let Event::Frame(f) = &events[0] else {
            panic!("expected a frame")
        };
        assert_eq!(f.data[0], 0xff, "load sentinel");
        assert_eq!(&f.data[1..5], &[0xff; 4], "errors sentinel");
    }
}

#[cfg(test)]
mod operating_mode_tests {
    use super::*;
    use crate::engine::format::ngt1::{NGT_MSG_SEND, encode_ngt_message};

    /// The gateway's answer to Operating Mode, reporting `mode`.
    fn answer(mode: u16, error: u32) -> Vec<u8> {
        let mut payload = vec![BEM_OPERATING_MODE, 0, 0x0e, 0x00];
        payload.extend_from_slice(&1234u32.to_le_bytes());
        payload.extend_from_slice(&error.to_le_bytes());
        payload.extend_from_slice(&mode.to_le_bytes());
        let mut wire = Vec::new();
        encode_ngt_message(NGT_MSG_RECEIVED, &payload, &mut wire);
        wire
    }

    /// The Set Operating Mode commands among `events`.
    fn sets(events: &[Event]) -> Vec<&Vec<u8>> {
        events
            .iter()
            .filter_map(|e| match e {
                Event::Send(b)
                    if b.len() > 5
                        && b[2] == NGT_MSG_SEND
                        && b[4] == BEM_OPERATING_MODE
                        && b[3] == 3 =>
                {
                    Some(b)
                }
                _ => None,
            })
            .collect()
    }

    /// Opening asks for the mode, and sets nothing: setting it restarts an
    /// NGT-1 (canboat#1122). Nothing keeps it alive.
    #[test]
    fn open_reads_the_mode_and_nothing_keeps_it_alive() {
        let mut d = Ngt1::default();
        let mut open = encode_get_product_info();
        open.extend(encode_get_operating_mode());
        assert_eq!(d.open(), open);
        assert_eq!(d.keepalive(), None);
    }

    /// A gateway already in the mode is not set; one in another mode is
    /// set, once, whatever it answers.
    #[test]
    fn the_mode_is_set_only_when_it_differs_and_only_once() {
        let mut d = Ngt1::default();
        let mut events = Vec::new();
        d.receive(&answer(2, 0), NOW, &mut events);
        assert!(sets(&events).is_empty());

        let mut d = Ngt1::new(Config {
            operating_mode: OperatingMode::NgTransferNormal,
            ..Config::default()
        });
        let mut events = Vec::new();
        d.receive(&answer(2, 0), NOW, &mut events);
        let mut wire = Vec::new();
        encode_ngt_message(NGT_MSG_SEND, &[BEM_OPERATING_MODE, 1, 0], &mut wire);
        assert_eq!(sets(&events), [&wire]);
        events.clear();
        d.receive(&answer(2, 0x8000_0001), NOW + 20, &mut events);
        assert!(sets(&events).is_empty(), "set a second time");
        assert_eq!(d.reported_mode, Some(OperatingMode::NgTransferRxAll));
    }

    #[test]
    fn the_reported_mode_is_noted_and_never_a_frame() {
        let mut d = Ngt1::default();
        let mut events = Vec::new();
        d.receive(&answer(2, 0), NOW, &mut events);
        assert_eq!(d.reported_mode, Some(OperatingMode::NgTransferRxAll));
        d.mode_set_at = Some(NOW);
        d.receive(&answer(1, 0x8000_0001), NOW, &mut events);
        assert_eq!(d.reported_mode, Some(OperatingMode::NgTransferNormal));
        assert!(
            !events
                .iter()
                .any(|e| matches!(e, Event::Frame(f) if f.pgn < SYNTHETIC_PGN_START)),
            "{events:?}"
        );
    }

    /// A BEM message from the gateway: `bem`, part `sequence`, `data`.
    fn bem(bem: u8, sequence: u8, error: i32, data: &[u8]) -> Vec<u8> {
        let mut payload = vec![bem, sequence, 0x0e, 0x00];
        payload.extend_from_slice(&1234u32.to_le_bytes());
        payload.extend_from_slice(&error.to_le_bytes());
        payload.extend_from_slice(data);
        let mut wire = Vec::new();
        encode_ngt_message(NGT_MSG_RECEIVED, &payload, &mut wire);
        wire
    }

    fn padded(text: &str) -> Vec<u8> {
        let mut v = text.as_bytes().to_vec();
        v.resize(32, 0xff);
        v
    }

    /// Before, every BEM message was dropped, so a live NGT-1's System
    /// Status never reached the network status.
    #[test]
    fn a_live_system_status_reaches_the_network_status() {
        let mut d = Ngt1::default();
        let mut data = vec![0u8; 4];
        data[2] = 37; // Ch1 Rx Load, after channel count and bandwidth
        let mut events = Vec::new();
        d.receive(&bem(BEM_SYSTEM_STATUS, 0, 0, &data), NOW, &mut events);
        assert_eq!(d.net.load_pct, Some(37));
        assert!(
            events
                .iter()
                .any(|e| matches!(e, Event::Frame(f) if f.pgn == 262386))
        );
        assert!(
            events
                .iter()
                .any(|e| matches!(e, Event::Frame(f) if f.pgn == 0x40100))
        );
    }

    #[test]
    fn product_info_in_five_parts() {
        let mut d = Ngt1::default();
        let mut events = Vec::new();
        let mut main = 2100u16.to_le_bytes().to_vec();
        main.extend_from_slice(&1234u16.to_le_bytes());
        main.extend_from_slice(&[0, 1]);
        d.receive(&bem(BEM_PRODUCT_INFO, 1, 0, &main), NOW, &mut events);
        for (part, text) in [(2, "NGT-1"), (3, "2.190"), (4, "Rev B"), (5, "110763")] {
            d.receive(
                &bem(BEM_PRODUCT_INFO, part, 0, &padded(text)),
                NOW,
                &mut events,
            );
        }
        assert_eq!(d.product_info.model, "NGT-1");
        assert_eq!(d.product_info.software_version, "2.190");
        assert_eq!(d.product_info.serial_number, "110763");
        assert_eq!(d.product_info.nmea2000_version, 2100);
        let mut probe = d.product_info.clone();
        let header = [BEM_PRODUCT_INFO, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        let mut payload = header.to_vec();
        payload.extend(padded("x"));
        assert!(
            probe.add(&BemResponse::parse(&payload).unwrap()),
            "complete"
        );
    }

    #[test]
    fn product_info_in_one_message() {
        let mut data = 17u32.to_le_bytes().to_vec();
        data.extend_from_slice(&2100u16.to_le_bytes());
        data.extend_from_slice(&1234u16.to_le_bytes());
        for text in ["W2K-1", "1.010", "B", "123456"] {
            data.extend(padded(text));
        }
        data.extend_from_slice(&[0, 2]);
        let mut d = Ngt1::default();
        let mut events = Vec::new();
        d.receive(&bem(BEM_PRODUCT_INFO, 6, 0, &data), NOW, &mut events);
        assert_eq!(d.product_info.model, "W2K-1");
        assert_eq!(d.product_info.hardware_version, "B");
        assert_eq!(d.product_info.product_code, 1234);
    }

    /// A gateway that restarted is read again: the product information,
    /// the operating mode and the transmit list. Its mode is not set: that
    /// would restart it again, as an NGT-1 with P-Codes on showed by
    /// sending a Startup Status several times a second (canboat#1122).
    #[test]
    fn a_startup_status_reads_the_gateway_again() {
        let mut d = Ngt1::new(Config {
            pgn_lists: PgnLists {
                tx: vec![127508],
                rx: vec![],
            },
            ..Default::default()
        });
        d.tx_list.on_message(&[BEM_OPERATING_MODE, 1], NOW);
        let mut events = Vec::new();
        d.receive(
            &bem(BEM_STARTUP_STATUS, 0, 0, &[0x8e, 0x08, 0]),
            NOW,
            &mut events,
        );
        let sent: Vec<&Vec<u8>> = events
            .iter()
            .filter_map(|e| match e {
                Event::Send(b) => Some(b),
                _ => None,
            })
            .collect();
        assert_eq!(
            sent,
            [&encode_get_product_info(), &encode_get_operating_mode()]
        );
        assert!(
            events
                .iter()
                .any(|e| matches!(e, Event::Frame(f) if f.pgn == 262384))
        );
        assert!(!d.tx_list.is_done());
    }

    /// Set, restart, read: the mode is now right, and nothing is set
    /// again, so the gateway does not restart again.
    #[test]
    fn the_restart_after_setting_the_mode_ends_there() {
        let mut d = Ngt1::new(Config {
            operating_mode: OperatingMode::NgTransferNormal,
            ..Config::default()
        });
        let startup = bem(BEM_STARTUP_STATUS, 0, 0, &[0x82, 0x0a, 0x0b, 0, 0, 0]);
        let mut events = Vec::new();
        d.open();
        d.receive(&bem(BEM_OPERATING_MODE, 0, 0, &[2, 0]), NOW, &mut events);
        d.receive(&startup, NOW + 150, &mut events);
        d.receive(
            &bem(BEM_OPERATING_MODE, 0, 0, &[1, 0]),
            NOW + 200,
            &mut events,
        );
        d.receive(&startup, NOW + 400, &mut events);
        d.receive(
            &bem(BEM_OPERATING_MODE, 0, 0, &[1, 0]),
            NOW + 450,
            &mut events,
        );
        let modes: Vec<&Vec<u8>> = events
            .iter()
            .filter_map(|e| match e {
                Event::Send(b) if b.get(4) == Some(&BEM_OPERATING_MODE) => Some(b),
                _ => None,
            })
            .collect();
        let mut set = Vec::new();
        encode_ngt_message(NGT_MSG_SEND, &[BEM_OPERATING_MODE, 1, 0], &mut set);
        let get = encode_get_operating_mode();
        assert_eq!(modes, [&set, &get, &get]);
        assert_eq!(d.reported_mode, Some(OperatingMode::NgTransferNormal));
    }

    #[test]
    fn errors_have_the_sdk_names() {
        assert_eq!(describe_error(-1158), "-1158 (command timeout)");
        assert_eq!(describe_error(-697), "-697");
        let mut d = Ngt1::default();
        let mut events = Vec::new();
        d.receive(
            &bem(BEM_NEGATIVE_ACK, 0, -1158, &[1, 0, 0, 0]),
            NOW,
            &mut events,
        );
        d.receive(
            &bem(BEM_ERROR_REPORT, 0, -1497, &[4, 1, 0, 0, 0]),
            NOW,
            &mut events,
        );
        let pgns: Vec<u32> = events
            .iter()
            .filter_map(|e| match e {
                Event::Frame(f) => Some(f.pgn),
                _ => None,
            })
            .collect();
        assert_eq!(pgns, [262388, 262385]);
    }

    const NOW: u64 = 1_780_082_164_826;
}

#[cfg(test)]
mod aos_probe_tests {
    use super::*;
    use crate::engine::format::ngt1::{
        NGT_MSG_RECEIVED as BEM_RECEIVED, encode_n2k_received_frame, encode_ngt_message,
    };

    const NOW: u64 = 1_780_082_164_826;

    /// The start of a real answer, with the fields the codec reads.
    const ANSWER: &[u8] = b"{\r\n  \"cmdr\": \"GetInfo\",\r\n  \"Serial\": {\r\n    \"Type\": 24,\r\n    \"Sno\": 2154,\r\n    \"HwVersion\": \"2.0\",\r\n    \"FwVersion\": \"1.6.3.843\"\r\n  }\r\n}\r\n";

    fn probes(events: &[Event]) -> usize {
        events
            .iter()
            .filter(|e| matches!(e, Event::Send(b) if b == aos::GET_INFO))
            .count()
    }

    fn named_tx() -> Ngt1 {
        Ngt1::new(Config {
            pgn_lists: PgnLists {
                tx: vec![127508],
                rx: vec![],
            },
            ..Config::default()
        })
    }

    /// A gateway that answers no BEM command is asked once; the AOS
    /// simulator answers between frames, and then nothing is waited for.
    #[test]
    fn a_silent_gateway_is_asked_and_the_simulator_recognised() {
        let mut d = named_tx();
        let mut events = Vec::new();
        d.tick(NOW, &mut events);
        d.tick(NOW + PROBE_AFTER_MS - 1, &mut events);
        assert_eq!(probes(&events), 0);
        d.tick(NOW + PROBE_AFTER_MS, &mut events);
        d.tick(NOW + PROBE_AFTER_MS + 10, &mut events);
        assert_eq!(probes(&events), 1);
        assert!(d.aos().is_none());

        // A frame, the answer split in two, a frame.
        let frame = RawFrame::new(None, 2, 129025, 21, 255, [1, 2, 3, 4, 5, 6, 7, 8]);
        let wire = encode_n2k_received_frame(&frame, 1).unwrap();
        let mut stream = wire.clone();
        stream.extend_from_slice(ANSWER);
        stream.extend_from_slice(&wire);
        let (a, b) = stream.split_at(wire.len() + 30);
        events.clear();
        d.receive(a, NOW + PROBE_AFTER_MS + 20, &mut events);
        d.receive(b, NOW + PROBE_AFTER_MS + 21, &mut events);
        let info = d.aos().expect("recognised");
        assert_eq!(info.serial, 2154);
        assert_eq!(info.firmware_version, "1.6.3.843");
        assert_eq!(
            events
                .iter()
                .filter(|e| matches!(e, Event::Frame(f) if f.pgn == 129025))
                .count(),
            2
        );
        // It sends every PGN, so none is refused.
        assert!(
            d.send(&RawFrame::new(None, 6, 130306, 0, 255, [0; 8]))
                .is_ok()
        );
        assert!(d.tx_list.is_done());
    }

    /// An NGT-1 answers Product Info at once, and is never asked.
    #[test]
    fn a_gateway_that_answers_bem_is_not_asked() {
        let mut d = Ngt1::default();
        let mut payload = vec![BEM_PRODUCT_INFO, 0, 0x0e, 0x00];
        payload.extend_from_slice(&[0; 8]);
        let mut wire = Vec::new();
        encode_ngt_message(BEM_RECEIVED, &payload, &mut wire);
        let mut events = Vec::new();
        d.receive(&wire, NOW, &mut events);
        d.tick(NOW + 10 * PROBE_AFTER_MS, &mut events);
        assert_eq!(probes(&events), 0);
        assert_eq!(d.probe, Probe::Done);
    }

    /// Another AOS product answers too, but is not the simulator: nothing
    /// changes, and it is given up on as a gateway that does not answer.
    #[test]
    fn another_aos_product_is_not_the_simulator() {
        let mut d = named_tx();
        let mut events = Vec::new();
        d.tick(NOW, &mut events);
        d.tick(NOW + PROBE_AFTER_MS, &mut events);
        let other = String::from_utf8_lossy(ANSWER).replace("\"Type\": 24", "\"Type\": 7");
        d.receive(other.as_bytes(), NOW + PROBE_AFTER_MS + 20, &mut events);
        assert!(d.aos().is_none());
        assert!(d.gate.is_some());
        assert!(!d.tx_list.is_done());
        d.tick(NOW + PROBE_AFTER_MS + PROBE_ANSWER_MS, &mut events);
        assert_eq!(d.probe, Probe::Done);
        assert!(d.aos().is_none());
    }

    /// No answer to the question either: given up on, and asked once only.
    #[test]
    fn a_gateway_that_answers_nothing_is_given_up_on() {
        let mut d = Ngt1::default();
        let mut events = Vec::new();
        d.tick(NOW, &mut events);
        d.tick(NOW + PROBE_AFTER_MS, &mut events);
        d.tick(NOW + PROBE_AFTER_MS + PROBE_ANSWER_MS, &mut events);
        d.tick(NOW + 100 * PROBE_AFTER_MS, &mut events);
        assert_eq!(probes(&events), 1);
        assert_eq!(d.probe, Probe::Done);
        assert!(d.aos().is_none());
    }
}

#[cfg(test)]
mod pcode_tests {
    use super::*;
    use crate::engine::format::ngt1::{NGT_MSG_SEND, encode_ngt_message};

    const NOW: u64 = 1_780_082_164_826;

    fn sent(events: &[Event]) -> Vec<Vec<u8>> {
        events
            .iter()
            .filter_map(|e| match e {
                Event::Send(b) => {
                    let mut d = Ngt1Decoder::new();
                    match &d.push_bytes(b)[..] {
                        [NgtEvent::Message(m)] if m.command == NGT_MSG_SEND => {
                            Some(m.payload.clone())
                        }
                        _ => None,
                    }
                }
                _ => None,
            })
            .collect()
    }

    fn bem(bem: u8, data: &[u8]) -> Vec<u8> {
        let mut payload = vec![bem, 0, 0x0e, 0x00];
        payload.extend_from_slice(&1234u32.to_le_bytes());
        payload.extend_from_slice(&0i32.to_le_bytes());
        payload.extend_from_slice(data);
        let mut wire = Vec::new();
        encode_ngt_message(NGT_MSG_RECEIVED, &payload, &mut wire);
        wire
    }

    fn with_pcode(request: &str) -> Ngt1 {
        let mut d = Ngt1::new(Config {
            pcode: PCodeRequest::parse(request).unwrap(),
            ..Default::default()
        });
        d.tx_list.abandon();
        d
    }

    /// Not before the gateway has answered a BEM command and the hold
    /// after Set Operating Mode is over; then Get, and Set for a port that
    /// differs.
    #[test]
    fn reads_then_sets_once_the_gateway_is_set_up() {
        let mut d = with_pcode("1=on");
        d.open();
        let mut events = Vec::new();
        d.tick(NOW, &mut events);
        assert!(sent(&events).is_empty(), "no BEM answer yet");
        d.receive(
            &bem(BEM_OPERATING_MODE, &[0x02, 0x00]),
            NOW + 10,
            &mut events,
        );
        assert!(
            !sent(&events).iter().any(|p| p[0] == 0x13),
            "still in the hold"
        );
        events.clear();
        d.tick(NOW + MODE_SETTLE_MS + 20, &mut events);
        assert_eq!(sent(&events), [vec![0x13]]);
        events.clear();
        d.receive(&bem(0x13, &[2, 0, 0]), NOW + 1_000, &mut events);
        assert_eq!(sent(&events), [vec![0x13, 0x02, 0xff, 0x01]]);
        events.clear();
        d.receive(&bem(0x13, &[2, 0, 1]), NOW + 1_100, &mut events);
        assert!(sent(&events).is_empty());
        assert!(d.pcode.is_done());
    }

    /// By default the P-Codes are read once the gateway is set up.
    #[test]
    fn read_by_default() {
        let mut d = Ngt1::default();
        d.tx_list.abandon();
        let mut events = Vec::new();
        d.receive(&bem(BEM_OPERATING_MODE, &[0x02, 0x00]), NOW, &mut events);
        d.tick(NOW + MODE_SETTLE_MS + 20, &mut events);
        assert!(sent(&events).iter().any(|p| p == &[0x13]));
    }

    /// With `keep` nothing is asked.
    #[test]
    fn nothing_with_keep() {
        let mut d = with_pcode("keep");
        let mut events = Vec::new();
        d.receive(&bem(BEM_OPERATING_MODE, &[0x02, 0x00]), NOW, &mut events);
        d.tick(NOW + 5_000, &mut events);
        assert!(!sent(&events).iter().any(|p| p[0] == 0x13));
    }
}
