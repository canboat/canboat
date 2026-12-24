// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Transport-agnostic ISO 11783-5 address-claim state machine.
//!
//! The claim handshake — scan the bus, pick a source address, defend it
//! by NAME arbitration, re-claim on conflict — is identical whether the
//! node lives behind a Linux SocketCAN socket (see
//! [`crate::io::device::socketcan`]) or is a synthetic device conjured by a
//! canboat server quirk (the H5000 Motion Sensor impersonation). This
//! module holds *only* that logic, free of any I/O: it consumes the two
//! ISO PGNs that drive claiming (60928 Address Claim, 59904 ISO Request)
//! plus a monotonic `now_ms`, and returns the [`RawFrame`]s to put on the
//! bus. The caller owns the transport and every device-specific PGN
//! (Product Information, heartbeat, PGN lists, …).
//!
//! Returned frames carry no timestamp (`None`); the caller stamps and
//! sends them however its transport requires. The claim / scan frames are
//! all single-frame ≤8-byte PGNs, so no fast-packet splitting is needed.

use crate::engine::{ADDR_GLOBAL, ADDR_NULL, RawFrame};

/// Highest assignable source address; 254 (null) and 255 (global) are
/// reserved (see [`ADDR_NULL`] / [`ADDR_GLOBAL`]).
pub const ADDR_MAX: u8 = 253;

/// How long a claim must go uncontested before we consider it ours.
pub const CLAIM_TIMEOUT_MS: u64 = 250;
/// How long to listen for others' claims before picking an address.
pub const SCAN_TIMEOUT_MS: u64 = 1000;
/// How long an address stays "in use" after its claim was last heard.
/// Devices don't announce leaving; canboat asks every device to re-claim
/// every 5 minutes (`n2kd::request_engine::DEVICE_REQUEST_INTERVAL`), so
/// three missed rounds mean it is gone. A device that is still there but
/// quiet simply wins or loses the arbitration if we pick its address.
pub const USED_TTL_MS: u64 = 15 * 60 * 1000;

const PGN_ISO_REQUEST: u32 = 59904;
const PGN_ISO_ADDRESS_CLAIM: u32 = 60928;

/// How long after we gave up an address or a NAME a claim with it can still
/// be our own, echoed back late.
const ECHO_MS: u64 = 1000;
/// Upper bound of the random time added to the scan of a node that may
/// change its NAME (ISO 11783-5 has a random delay of up to 153 ms too).
/// Two such nodes started at the same moment would otherwise claim at the
/// same moment, and if also for the same address, with identical frames.
const SCAN_JITTER_MS: u64 = 153;
/// How often within [`USED_TTL_MS`] an owned address is claimed again to
/// tell another node that it uses our NAME. Bounded, so that two nodes that
/// both keep the NAME don't answer each other for ever.
const MAX_CLASH_REPLIES: u8 = 3;
/// The NAME's 21-bit unique number.
const UNIQUE_MASK: u64 = 0x1f_ffff;

/// Where the node is in the ISO 11783-5 claim handshake.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ClaimState {
    /// Claiming is switched off (passive sniff) — no address is ever taken.
    Disabled,
    /// Listening for existing claims before choosing an address.
    Scanning,
    /// A claim has been broadcast and is awaiting the uncontested timeout.
    Pending,
    /// The address is ours.
    Claimed,
    /// No address could be claimed (bus full, or lost while not
    /// arbitrary-address-capable). The node is silent on the wire.
    Failed,
}

/// The ISO 11783-5 address-claim state machine for one NAME.
pub struct AddressClaim {
    name: u64,
    address: u8,
    preferred: u8,
    state: ClaimState,
    deadline: u64,
    /// The NAME's arbitrary-address-capable bit: when set we move to
    /// another free address on losing a conflict, otherwise we go silent.
    arbitrary: bool,
    /// Pending only because we won a contest for an address we already
    /// owned: it stays ours, so we may go on sending from it.
    defending: bool,
    /// The claim that we wait to settle went out.
    announced: bool,
    /// When each address was last claimed by someone else (a 60928 heard,
    /// or a contest lost), and with which NAME; `None` if never. See
    /// [`USED_TTL_MS`].
    last_seen: [Option<(u64, u64)>; 256],
    /// The unique number to take others from when our NAME turns out to be
    /// in use, see [`renaming`](Self::renaming); `None`: keep the NAME.
    rename_from: Option<u32>,
    /// How many of those numbers we went through. We never go back to one,
    /// so nodes that keep meeting each other run out of the same ones.
    alternate: u32,
    /// Unique numbers not to take then: other nodes of this computer have
    /// them, on the bus now or not.
    reserved: Vec<u32>,
    /// Added to the scan, see [`SCAN_JITTER_MS`].
    scan_jitter: u64,
    /// We have owned an address under this NAME, so others know us by it:
    /// it no longer changes.
    settled: bool,
    /// We claimed again against a node that claims with our NAME, and wait
    /// to see which of us changes it.
    insisted: bool,
    /// Address, NAME and time of claims we gave up, see [`ECHO_MS`].
    given_up: Vec<(u8, u64, u64)>,
    /// Claims sent because of a clash, since when. [`MAX_CLASH_REPLIES`].
    clash_replies: (u64, u8),
    /// The warning that we keep a NAME someone else uses has been given.
    clash_warned: bool,
}

impl AddressClaim {
    /// A claimer for `name` that prefers source address `preferred`.
    /// `arbitrary` is the NAME's arbitrary-address-capable bit. Call
    /// [`start`](Self::start) to begin the handshake.
    pub fn new(name: u64, preferred: u8, arbitrary: bool) -> Self {
        Self {
            name,
            address: preferred,
            preferred,
            state: ClaimState::Pending,
            deadline: 0,
            arbitrary,
            defending: false,
            announced: false,
            last_seen: [None; 256],
            rename_from: None,
            alternate: 0,
            reserved: Vec::new(),
            scan_jitter: 0,
            settled: false,
            insisted: false,
            given_up: Vec::new(),
            clash_replies: (0, 0),
            clash_warned: false,
        }
    }

    /// Let the node take another unique number when, before it owns an
    /// address, it hears another node claim with its NAME. For a NAME
    /// derived from the machine, which every node on one computer shares;
    /// not for one the user chose. The node that is on the bus already
    /// keeps the NAME, so a node on its own always has the same one.
    /// It takes none of the `reserved` unique numbers.
    pub(crate) fn renaming(mut self, reserved: Vec<u32>) -> Self {
        self.reserved = reserved;
        self.rename_from = Some((self.name & UNIQUE_MASK) as u32);
        self.scan_jitter = crate::engine::os::random_delay_ms(SCAN_JITTER_MS);
        self
    }

    /// A claimer for a built [`Name`](crate::io::name::Name), preferring source
    /// address `preferred` and taking the NAME's own arbitrary-address-capable
    /// bit. The ergonomic pairing of [`Name`](crate::io::name::Name) and this
    /// state machine.
    pub fn for_name(name: &crate::io::name::Name, preferred: u8) -> Self {
        Self::new(
            name.to_u64(),
            preferred,
            name.is_arbitrary_address_capable(),
        )
    }

    /// A disabled (passive-sniff) claimer that never takes an address.
    pub fn disabled(name: u64) -> Self {
        Self {
            state: ClaimState::Disabled,
            ..Self::new(name, 0, true)
        }
    }

    /// Current handshake state.
    pub fn state(&self) -> ClaimState {
        self.state
    }

    /// True once the address is owned.
    pub fn is_claimed(&self) -> bool {
        self.state == ClaimState::Claimed
    }

    /// The claimed source address, or `None` until one is owned.
    pub fn address(&self) -> Option<u8> {
        self.is_claimed().then_some(self.address)
    }

    /// The source address application frames may go out from, or `None`
    /// when there is none: while scanning, while a claim for a new address
    /// settles, and once claiming failed. ISO 11783-5 lets only address
    /// claims go out from the null address, so callers drop anything else
    /// rather than send it from 254. Unlike [`address`](Self::address),
    /// this keeps the address while a won contest is re-claimed: the
    /// address never stopped being ours.
    pub fn send_address(&self) -> Option<u8> {
        (self.state == ClaimState::Claimed || (self.state == ClaimState::Pending && self.defending))
            .then_some(self.address)
    }

    /// The 64-bit ISO NAME this node claims under.
    pub fn name(&self) -> u64 {
        self.name
    }

    /// The next deadline (epoch ms) while [`Scanning`](ClaimState::Scanning)
    /// or [`Pending`](ClaimState::Pending); meaningless otherwise. A caller
    /// with its own event loop can use this to wake exactly on time.
    pub fn deadline(&self) -> u64 {
        self.deadline
    }

    /// The address and NAME we claim, settled or not.
    pub(crate) fn claiming(&self) -> Option<(u8, u64)> {
        matches!(self.state, ClaimState::Claimed | ClaimState::Pending)
            .then_some((self.address, self.name))
    }

    /// The address and NAME of a claim that we wait to settle, but that did
    /// not go out yet as far as [`claim_sent`](Self::claim_sent) told.
    pub(crate) fn unsent_claim(&self) -> Option<(u8, u64)> {
        (self.state == ClaimState::Pending && !self.announced).then_some((self.address, self.name))
    }

    /// Our claim went out at `now`, later than it was returned: others have
    /// from then to contest it. Repeating it, as a request for it makes us
    /// do, gives them no more time.
    pub(crate) fn claim_sent(&mut self, now: u64) {
        if self.unsent_claim().is_some() {
            self.announced = true;
            self.deadline = now + CLAIM_TIMEOUT_MS;
        }
    }

    /// Our claim was lost on its way out: make it again.
    pub(crate) fn claim_again(&mut self, now: u64) -> Vec<RawFrame> {
        self.settle(now);
        vec![self.claim_frame()]
    }

    /// Wait whether anyone contests the claim that we return next.
    fn settle(&mut self, now: u64) {
        self.state = ClaimState::Pending;
        self.announced = false;
        self.deadline = now + CLAIM_TIMEOUT_MS;
    }

    /// True while a scan/claim deadline is running.
    pub fn is_timing(&self) -> bool {
        matches!(self.state, ClaimState::Scanning | ClaimState::Pending)
    }

    /// Begin the handshake: scan the bus for existing claims. Returns the
    /// ISO Request (sent from the null address, since we own none yet)
    /// asking every node to (re)announce its address claim.
    pub fn start(&mut self, now: u64) -> Vec<RawFrame> {
        if self.state == ClaimState::Disabled {
            return Vec::new();
        }
        self.state = ClaimState::Scanning;
        self.deadline = now + SCAN_TIMEOUT_MS + self.scan_jitter;
        vec![request_frame(ADDR_NULL, ADDR_GLOBAL, PGN_ISO_ADDRESS_CLAIM)]
    }

    /// Feed an inbound PGN 60928 Address Claim from `src` carrying the
    /// 64-bit `their_name`. Learns the address as used and, if it collides
    /// with ours, arbitrates by NAME (lowest wins). Returns any (re)claim
    /// frame to broadcast.
    pub fn on_address_claim(&mut self, now: u64, src: u8, their_name: u64) -> Vec<RawFrame> {
        if src > ADDR_MAX || self.state == ClaimState::Disabled {
            return Vec::new();
        }
        // Our own claim, echoed back to us (e.g. a synthetic node whose
        // frames the pipeline feeds back through its own processing path).
        // Treating it as a conflict would make us "lose" to ourselves and
        // walk through every address. Ignore it.
        if self.is_echo(now, src, their_name) {
            return Vec::new();
        }
        // Our NAME, but not our claim: another node uses it.
        if their_name == self.name {
            return self.on_name_clash(now, src);
        }
        // While scanning we own no address yet — just learn what's in use.
        if self.state == ClaimState::Scanning || src != self.address {
            self.last_seen[src as usize] = Some((now, their_name));
            return Vec::new();
        }
        // Contention on our address. Lowest NAME wins (ISO 11783-5).
        if self.name < their_name {
            log::info!(
                "address claim: kept address {src} against a higher NAME ({}); ours is {}",
                describe_name(their_name),
                describe_name(self.name)
            );
            // Already ours (claimed, or defended before), or still
            // settling a claim for a new address.
            self.defending = self.send_address().is_some();
            self.settle(now);
            return vec![self.claim_frame()];
        }
        // We lost: yield the address.
        self.defending = false;
        self.last_seen[src as usize] = Some((now, their_name));
        self.give_up_claim(now);
        if self.arbitrary
            && let Some(next) = self.pick_free(now)
        {
            log::warn!(
                "address claim: lost address {src} to a lower NAME ({}); ours ({}) moves to {next}",
                describe_name(their_name),
                describe_name(self.name)
            );
            self.address = next;
            self.settle(now);
            return vec![self.claim_frame()];
        }
        // Nowhere to go (bus full or not arbitrary-address-capable).
        log::warn!(
            "address claim: lost address {src} to a lower NAME ({}); ours ({}) has no other \
             address to go to and goes silent",
            describe_name(their_name),
            describe_name(self.name)
        );
        self.address = ADDR_NULL;
        self.state = ClaimState::Failed;
        vec![self.claim_frame()] // "cannot claim" — broadcast from the null address
    }

    /// Whether a claim is our own coming back to us: it has the address and
    /// NAME we claim now, or ones we gave up a moment ago. While scanning we
    /// have no claim out, so our NAME is then another node's, whatever the
    /// address. Another node that claims the same address with the same NAME
    /// in the same instant can't be told from an echo; [`SCAN_JITTER_MS`]
    /// makes that unlikely.
    fn is_echo(&self, now: u64, src: u8, name: u64) -> bool {
        let claiming = matches!(self.state, ClaimState::Pending | ClaimState::Claimed);
        (claiming && src == self.address && name == self.name)
            || self.given_up.iter().any(|&(address, old, at)| {
                address == src && old == name && now.saturating_sub(at) < ECHO_MS
            })
    }

    /// Remember the present claim as one we gave up.
    fn give_up_claim(&mut self, now: u64) {
        self.given_up
            .retain(|&(_, _, at)| now.saturating_sub(at) < ECHO_MS);
        self.given_up.push((self.address, self.name, now));
    }

    /// Another node, at `src`, claims with our NAME. A node that owns no
    /// address yet takes another NAME, if it may; one that does keeps its
    /// NAME, since others know it by that.
    fn on_name_clash(&mut self, now: u64, src: u8) -> Vec<RawFrame> {
        self.last_seen[src as usize] = Some((now, self.name));
        if self.state == ClaimState::Failed {
            return Vec::new();
        }
        let Some(unique) = self.rename_from.filter(|_| !self.settled) else {
            return self.keep_name(now, src);
        };
        if self.state == ClaimState::Scanning {
            self.rename(now, src, unique);
            return Vec::new();
        }
        // Our first claim is out. If the other started when we did, one of
        // the two must keep the NAME: the lower address claims again, and
        // the higher one changes. If the other is still there after that, it
        // owned its address already, and we are the one to change.
        if self.address < src && !self.insisted {
            self.insisted = true;
        } else {
            self.give_up_claim(now);
            self.rename(now, src, unique);
        }
        self.settle(now);
        vec![self.claim_frame()]
    }

    /// Take the first of our other unique numbers that is not on the bus.
    fn rename(&mut self, now: u64, src: u8, unique: u32) {
        let old = self.name;
        let free = (self.alternate + 1..=1000)
            .map(|n| {
                (
                    n,
                    crate::engine::os::alternate_unique_number(unique, self.preferred, n),
                )
            })
            .filter(|(_, number)| !self.reserved.contains(number))
            .map(|(n, number)| (n, (old & !UNIQUE_MASK) | u64::from(number)))
            .find(|&(_, name)| !self.name_in_use(name, now));
        let Some((n, name)) = free else { return };
        self.alternate = n;
        self.name = name;
        self.insisted = false;
        log::warn!(
            "address claim: the node at address {src} on this bus already uses our NAME ({}); \
             using unique number {} instead. This happens when two canboat nodes on one \
             computer are on the same bus",
            describe_name(old),
            name & UNIQUE_MASK
        );
    }

    /// Keep our NAME though the node at `src` has it too, and say so. If
    /// that node may still change its NAME, a claim of ours makes it.
    fn keep_name(&mut self, now: u64, src: u8) -> Vec<RawFrame> {
        if !self.clash_warned {
            self.clash_warned = true;
            log::warn!(
                "address claim: the node at address {src} on this bus claims with our NAME ({}); \
                 give each node its own unique number (--unique <N>)",
                describe_name(self.name)
            );
        }
        if self.rename_from.is_none() || self.send_address().is_none() {
            return Vec::new();
        }
        let (since, count) = self.clash_replies;
        if count == 0 || now.saturating_sub(since) >= USED_TTL_MS {
            self.clash_replies = (now, 1);
        } else if count < MAX_CLASH_REPLIES {
            self.clash_replies = (since, count + 1);
        } else {
            return Vec::new();
        }
        vec![self.claim_frame()]
    }

    /// The response to an ISO Request for PGN 60928: our current claim if
    /// we have, or are establishing, one. The caller decides whether the
    /// request was addressed to us / broadcast before calling.
    pub fn respond_to_claim_request(&self) -> Option<RawFrame> {
        matches!(self.state, ClaimState::Claimed | ClaimState::Pending).then(|| self.claim_frame())
    }

    /// Advance the deadline-driven transitions (scan→claim, claim→owned).
    /// Returns any claim frame to broadcast. To detect the moment the
    /// address becomes owned (to announce Product Information, start
    /// heartbeat timers, …), compare [`is_claimed`](Self::is_claimed)
    /// across the call.
    pub fn tick(&mut self, now: u64) -> Vec<RawFrame> {
        match self.state {
            ClaimState::Scanning if now >= self.deadline => self.begin_claim(now),
            ClaimState::Pending if now >= self.deadline => {
                self.state = ClaimState::Claimed;
                self.defending = false;
                self.settled = true;
                Vec::new()
            }
            _ => Vec::new(),
        }
    }

    /// Pick an address (preferred if free, else the lowest free one) and
    /// broadcast the claim.
    fn begin_claim(&mut self, now: u64) -> Vec<RawFrame> {
        if self.in_use(self.preferred, now) {
            match self.pick_free(now) {
                Some(next) => self.address = next,
                None => {
                    self.address = ADDR_NULL;
                    self.state = ClaimState::Failed;
                    return vec![self.claim_frame()];
                }
            }
        } else {
            self.address = self.preferred;
        }
        self.defending = false;
        self.settle(now);
        vec![self.claim_frame()]
    }

    /// Whether someone else claimed `address` within [`USED_TTL_MS`].
    fn in_use(&self, address: u8, now: u64) -> bool {
        self.last_seen[address as usize]
            .is_some_and(|(seen, _)| now.saturating_sub(seen) < USED_TTL_MS)
    }

    /// Whether someone else claimed with `name` within [`USED_TTL_MS`].
    fn name_in_use(&self, name: u64, now: u64) -> bool {
        self.last_seen
            .iter()
            .flatten()
            .any(|&(seen, theirs)| theirs == name && now.saturating_sub(seen) < USED_TTL_MS)
    }

    /// The first free address upward from the preferred one, wrapping
    /// round. Not the lowest free address: that is where real devices
    /// like to sit, so a node parked there keeps being displaced.
    fn pick_free(&self, now: u64) -> Option<u8> {
        (self.preferred..=ADDR_MAX)
            .chain(0..self.preferred)
            .find(|&a| !self.in_use(a, now))
    }

    fn claim_frame(&self) -> RawFrame {
        RawFrame::new(
            None,
            6,
            PGN_ISO_ADDRESS_CLAIM,
            self.address,
            ADDR_GLOBAL,
            self.name.to_le_bytes(),
        )
    }
}

/// A NAME for the log: the raw 64-bit value, which is what arbitration
/// compares, plus its fields decoded.
fn describe_name(name: u64) -> String {
    format!(
        "{name:#018x}: manufacturer {}, class {}, function {}, instance {}, \
         system instance {}, industry {}, unique {:#x}",
        (name >> 21) & 0x7ff,
        (name >> 49) & 0x7f,
        (name >> 40) & 0xff,
        (name >> 32) & 0xff,
        (name >> 56) & 0x0f,
        (name >> 60) & 0x07,
        name & 0x1f_ffff
    )
}

/// A PGN 59904 ISO Request for `pgn`, from `src` to `dst`.
fn request_frame(src: u8, dst: u8, pgn: u32) -> RawFrame {
    RawFrame::new(
        None,
        6,
        PGN_ISO_REQUEST,
        src,
        dst,
        [pgn as u8, (pgn >> 8) as u8, (pgn >> 16) as u8],
    )
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;

    use super::*;

    // Two arbitrary NAMEs; LOW arbitrates as the winner (lower u64).
    const LOW: u64 = 0x00AA_BBCC_DDEE_FF00;
    const HIGH: u64 = 0x80AA_BBCC_DDEE_FF00;

    fn claim_frames(frames: &[RawFrame]) -> Vec<(u8, u8)> {
        frames
            .iter()
            .filter(|f| f.pgn == PGN_ISO_ADDRESS_CLAIM)
            .map(|f| (f.src, f.dst))
            .collect()
    }

    #[test]
    fn scan_then_claim_preferred() {
        let mut c = AddressClaim::new(LOW, 42, true);
        let out = c.start(0);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].pgn, PGN_ISO_REQUEST);
        assert_eq!(c.state(), ClaimState::Scanning);
        // Scan window elapses → claim the preferred address.
        let out = c.tick(SCAN_TIMEOUT_MS);
        assert_eq!(claim_frames(&out), vec![(42, ADDR_GLOBAL)]);
        assert_eq!(c.state(), ClaimState::Pending);
        assert_eq!(c.address(), None, "not owned until the claim settles");
        // Claim window elapses uncontested → owned.
        let out = c.tick(SCAN_TIMEOUT_MS + CLAIM_TIMEOUT_MS);
        assert!(out.is_empty());
        assert!(c.is_claimed());
        assert_eq!(c.address(), Some(42));
    }

    #[test]
    fn scan_learns_used_and_avoids_preferred() {
        let mut c = AddressClaim::new(LOW, 42, true);
        c.start(0);
        // 42 is already claimed by someone else during the scan.
        assert!(c.on_address_claim(10, 42, HIGH).is_empty());
        let out = c.tick(SCAN_TIMEOUT_MS);
        // Preferred 42 is taken → the next free address up from it.
        assert_eq!(claim_frames(&out), vec![(43, ADDR_GLOBAL)]);
    }

    #[test]
    fn wins_conflict_with_lower_name() {
        let mut c = AddressClaim::new(LOW, 42, true);
        c.start(0);
        c.tick(SCAN_TIMEOUT_MS); // Pending on 42
        // A higher NAME claims 42: we win and re-claim 42.
        let out = c.on_address_claim(SCAN_TIMEOUT_MS, 42, HIGH);
        assert_eq!(claim_frames(&out), vec![(42, ADDR_GLOBAL)]);
        assert_eq!(c.state(), ClaimState::Pending);
    }

    #[test]
    fn loses_conflict_and_moves_when_arbitrary() {
        let mut c = AddressClaim::new(HIGH, 42, true);
        c.start(0);
        c.tick(SCAN_TIMEOUT_MS); // Pending on 42
        // A lower NAME claims 42: we lose and move to another free address.
        let out = c.on_address_claim(SCAN_TIMEOUT_MS, 42, LOW);
        assert_eq!(
            claim_frames(&out),
            vec![(43, ADDR_GLOBAL)],
            "moved up from the contested address, not down to 0"
        );
        assert_eq!(c.state(), ClaimState::Pending);
    }

    #[test]
    fn the_search_for_a_free_address_wraps_round() {
        let mut c = AddressClaim::new(LOW, ADDR_MAX, true);
        c.start(0);
        c.on_address_claim(10, ADDR_MAX, HIGH);
        let out = c.tick(SCAN_TIMEOUT_MS);
        assert_eq!(claim_frames(&out), vec![(0, ADDR_GLOBAL)]);
    }

    /// An address whose claim has not been heard for USED_TTL_MS is free
    /// again: devices never say they leave.
    #[test]
    fn an_address_not_heard_from_is_free_again() {
        let mut c = AddressClaim::new(HIGH, 42, true);
        c.start(0);
        c.tick(SCAN_TIMEOUT_MS); // Pending on 42
        c.on_address_claim(SCAN_TIMEOUT_MS, 42, LOW); // lose 42 → 43
        assert_eq!(c.pick_free(SCAN_TIMEOUT_MS + 1), Some(43));
        assert_eq!(
            c.pick_free(SCAN_TIMEOUT_MS + USED_TTL_MS),
            Some(42),
            "the winner has not re-claimed 42 for a TTL"
        );
    }

    #[test]
    fn a_name_is_described_by_the_fields_that_arbitrate() {
        let name = crate::io::name::Name::new(381, 0x1234)
            .device_function(140)
            .device_class(60)
            .to_u64();
        assert_eq!(
            describe_name(name),
            format!(
                "{name:#018x}: manufacturer 381, class 60, function 140, instance 0, \
                 system instance 0, industry 4, unique 0x1234"
            )
        );
    }

    /// NAMEs that differ only in system instance arbitrate differently,
    /// so the log must tell them apart.
    #[test]
    fn a_description_shows_the_system_instance() {
        let base = crate::io::name::Name::new(999, 0x1234).device_class(25);
        let a = describe_name(base.to_u64());
        let b = describe_name(base.system_instance(15).to_u64());
        assert_ne!(a, b);
        assert!(b.contains("system instance 15"), "{b}");
    }

    #[test]
    fn loses_conflict_and_fails_when_not_arbitrary() {
        let mut c = AddressClaim::new(HIGH, 42, false);
        c.start(0);
        c.tick(SCAN_TIMEOUT_MS);
        let out = c.on_address_claim(SCAN_TIMEOUT_MS, 42, LOW);
        assert_eq!(claim_frames(&out), vec![(ADDR_NULL, ADDR_GLOBAL)]);
        assert_eq!(c.state(), ClaimState::Failed);
        assert_eq!(c.address(), None);
    }

    #[test]
    fn responds_to_claim_request_only_once_owned_or_pending() {
        let mut c = AddressClaim::new(LOW, 42, true);
        c.start(0);
        assert!(
            c.respond_to_claim_request().is_none(),
            "scanning: nothing to answer with"
        );
        c.tick(SCAN_TIMEOUT_MS); // Pending
        assert!(c.respond_to_claim_request().is_some());
        c.tick(SCAN_TIMEOUT_MS + CLAIM_TIMEOUT_MS); // Claimed
        let f = c.respond_to_claim_request().unwrap();
        assert_eq!(f.pgn, PGN_ISO_ADDRESS_CLAIM);
        assert_eq!(f.src, 42);
    }

    #[test]
    fn ignores_its_own_claim_echoed_back() {
        // A synthetic node's own 60928 claim is fed back to it (via the
        // pipeline). It must NOT be read as a conflict — otherwise the node
        // "loses" to itself and walks through every address.
        let mut c = AddressClaim::new(LOW, 42, true);
        c.start(0);
        c.tick(SCAN_TIMEOUT_MS); // claim 42
        c.tick(SCAN_TIMEOUT_MS + CLAIM_TIMEOUT_MS); // owned
        assert_eq!(c.address(), Some(42));
        // Our own claim (same NAME, our address) comes back: no-op.
        let out = c.on_address_claim(5000, 42, LOW);
        assert!(out.is_empty());
        assert_eq!(c.address(), Some(42), "still owns 42, did not move");
    }

    /// Several nodes on one bus, each hearing the others' claims and
    /// requests as soon as they are sent.
    struct TestBus {
        now: u64,
        nodes: Vec<AddressClaim>,
        /// Claims sent so far.
        claims: usize,
    }

    impl TestBus {
        fn new() -> Self {
            TestBus {
                now: 0,
                nodes: Vec::new(),
                claims: 0,
            }
        }

        fn join(&mut self, mut node: AddressClaim, jitter: u64) -> usize {
            node.scan_jitter = jitter;
            let out = node.start(self.now);
            self.nodes.push(node);
            let from = self.nodes.len() - 1;
            self.deliver(out.into_iter().map(|f| (from, f)).collect());
            from
        }

        fn deliver(&mut self, mut frames: VecDeque<(usize, RawFrame)>) {
            while let Some((from, f)) = frames.pop_front() {
                let is_claim = f.pgn == PGN_ISO_ADDRESS_CLAIM;
                self.claims += usize::from(is_claim);
                assert!(self.claims < 100, "a claim storm");
                for (i, node) in self.nodes.iter_mut().enumerate() {
                    if i == from {
                        continue;
                    }
                    let out = if is_claim {
                        let name = u64::from_le_bytes(f.data[..8].try_into().unwrap());
                        node.on_address_claim(self.now, f.src, name)
                    } else {
                        node.respond_to_claim_request().into_iter().collect()
                    };
                    frames.extend(out.into_iter().map(|f| (i, f)));
                }
            }
        }

        fn run(&mut self, ms: u64) {
            for _ in 0..ms {
                self.now += 1;
                // All timers first: what is due at one moment crosses.
                let mut due = VecDeque::new();
                for (i, node) in self.nodes.iter_mut().enumerate() {
                    due.extend(node.tick(self.now).into_iter().map(|f| (i, f)));
                }
                self.deliver(due);
            }
        }

        /// Everyone owns an address, all differ, and so do the NAMEs.
        fn assert_all_distinct(&self) {
            for (i, a) in self.nodes.iter().enumerate() {
                assert!(a.is_claimed(), "node {i}");
                for b in &self.nodes[..i] {
                    assert_ne!(a.name(), b.name());
                    assert_ne!(a.address(), b.address());
                }
            }
        }
    }

    #[test]
    fn a_node_on_its_own_keeps_its_name() {
        let mut bus = TestBus::new();
        bus.join(AddressClaim::new(LOW, 42, true).renaming(Vec::new()), 0);
        bus.run(2000);
        assert_eq!(bus.nodes[0].name(), LOW);
        assert_eq!(bus.nodes[0].address(), Some(42));
    }

    /// The node that is on the bus already keeps its NAME; those that come
    /// later each take another, the same one every time.
    #[test]
    fn newcomers_take_other_names() {
        let run = |second: u8, third: u8| {
            let mut bus = TestBus::new();
            for address in [40, second, third] {
                bus.join(
                    AddressClaim::new(LOW, address, true).renaming(Vec::new()),
                    0,
                );
                bus.run(2000);
            }
            bus.assert_all_distinct();
            assert_eq!(bus.nodes[0].name(), LOW);
            assert_eq!(bus.nodes[0].address(), Some(40));
            for node in &bus.nodes {
                assert_eq!(node.name() & !UNIQUE_MASK, LOW & !UNIQUE_MASK);
            }
            [bus.nodes[1].name(), bus.nodes[2].name()]
        };
        // Higher, lower and the same preferred address.
        for (second, third) in [(121, 122), (3, 2), (40, 40)] {
            assert_eq!(run(second, third), run(second, third));
        }
    }

    /// Started together: one of the two keeps the NAME.
    #[test]
    fn of_two_nodes_starting_together_one_keeps_the_name() {
        for (a, b, jitter) in [(40, 121, 0), (121, 40, 0), (40, 121, 5), (40, 40, 5)] {
            let mut bus = TestBus::new();
            bus.join(AddressClaim::new(LOW, a, true).renaming(Vec::new()), 0);
            bus.join(AddressClaim::new(LOW, b, true).renaming(Vec::new()), jitter);
            bus.run(3000);
            bus.assert_all_distinct();
            let kept = bus.nodes.iter().filter(|n| n.name() == LOW).count();
            assert_eq!(kept, 1, "{a} {b} {jitter}");
        }
    }

    /// Four nodes started within a millisecond, in every combination of
    /// neighbouring addresses: all end up with an address and a NAME of
    /// their own. Two that claim the same address in the same instant are
    /// left out: their claims are one frame on the wire, and neither can
    /// know of the other. The random scan time keeps them apart.
    #[test]
    fn many_nodes_starting_together_all_settle() {
        for combination in 0..8u32.pow(4) {
            let starts: Vec<(u8, u64)> = (0..4)
                .map(|i| combination >> (3 * i) & 7)
                .map(|c| (40 + (c >> 1) as u8, u64::from(c & 1)))
                .collect();
            if (1..4).any(|i| starts[..i].contains(&starts[i])) {
                continue;
            }
            let mut bus = TestBus::new();
            for &(address, jitter) in &starts {
                bus.join(
                    AddressClaim::new(LOW, address, true).renaming(Vec::new()),
                    jitter,
                );
            }
            // Nothing happens before the first scan ends.
            bus.now = SCAN_TIMEOUT_MS - 1;
            bus.run(1500);
            let ends: Vec<_> = bus.nodes.iter().map(|n| (n.address(), n.name())).collect();
            for (i, end) in ends.iter().enumerate() {
                assert!(end.0.is_some(), "{starts:?}: {ends:x?}");
                assert!(
                    ends[..i].iter().all(|e| e.0 != end.0 && e.1 != end.1),
                    "{starts:?}: {ends:x?}"
                );
            }
        }
    }

    /// The newcomer missed the answer to its scan. Its claim gets another
    /// one, also when its address is the lower.
    #[test]
    fn a_newcomer_that_missed_the_scan_changes_its_name() {
        for address in [3, 121] {
            let mut bus = TestBus::new();
            bus.join(AddressClaim::new(LOW, 40, true).renaming(Vec::new()), 0);
            bus.run(2000);
            let mut late = AddressClaim::new(LOW, address, true).renaming(Vec::new());
            late.scan_jitter = 0;
            late.start(bus.now); // the request is lost
            bus.nodes.push(late);
            bus.run(3000);
            bus.assert_all_distinct();
            assert_eq!(bus.nodes[0].name(), LOW, "the first keeps its NAME");
        }
    }

    /// Two nodes that both own an address keep the NAME, and don't answer
    /// each other for ever.
    #[test]
    fn settled_nodes_keep_their_name() {
        let mut c = AddressClaim::new(LOW, 42, true).renaming(Vec::new());
        let t = c.scan_jitter + SCAN_TIMEOUT_MS;
        c.start(0);
        c.tick(t);
        c.tick(t + CLAIM_TIMEOUT_MS);
        let sent: usize = (0..10)
            .map(|i| c.on_address_claim(5000 + i, 50, LOW).len())
            .sum();
        assert_eq!(sent, usize::from(MAX_CLASH_REPLIES));
        assert_eq!(c.name(), LOW);
        assert_eq!(c.address(), Some(42));
    }

    /// A NAME the user chose stays, but the other node's address is taken.
    #[test]
    fn a_chosen_name_is_never_changed() {
        let mut c = AddressClaim::new(LOW, 42, true);
        c.start(0);
        assert!(c.on_address_claim(10, 42, LOW).is_empty());
        let out = c.tick(SCAN_TIMEOUT_MS);
        assert_eq!(claim_frames(&out), vec![(43, ADDR_GLOBAL)]);
        assert!(c.on_address_claim(SCAN_TIMEOUT_MS, 50, LOW).is_empty());
        c.tick(SCAN_TIMEOUT_MS + CLAIM_TIMEOUT_MS);
        assert_eq!(c.name(), LOW);
        assert_eq!(c.address(), Some(43));
    }

    /// A claim made before we changed our NAME or address comes back late:
    /// still ours, not a node to give way to.
    #[test]
    fn ignores_an_echo_of_a_claim_it_gave_up() {
        let mut c = AddressClaim::new(LOW, 42, true).renaming(Vec::new());
        let t = c.scan_jitter + SCAN_TIMEOUT_MS;
        c.start(0);
        c.tick(t);
        let out = c.on_address_claim(t + 1, 7, LOW); // clash: rename
        assert_eq!(claim_frames(&out), vec![(42, ADDR_GLOBAL)]);
        let renamed = c.name();
        assert_ne!(renamed, LOW);
        assert!(c.on_address_claim(t + 2, 42, LOW).is_empty());
        assert_eq!(c.name(), renamed);

        let mut c = AddressClaim::new(HIGH, 42, true);
        c.start(0);
        c.tick(SCAN_TIMEOUT_MS);
        c.on_address_claim(SCAN_TIMEOUT_MS, 42, LOW); // lost: moves to 43
        assert!(
            c.on_address_claim(SCAN_TIMEOUT_MS + 1, 42, HIGH).is_empty(),
            "our claim for 42"
        );
        assert!(!c.clash_warned);
    }

    /// The number of a node that is not on the bus now is left for it.
    #[test]
    fn takes_no_reserved_number() {
        let renamed = |reserved: Vec<u32>| {
            let mut c = AddressClaim::new(LOW, 42, true).renaming(reserved);
            c.start(0);
            c.on_address_claim(10, 7, LOW);
            (c.name() & UNIQUE_MASK) as u32
        };
        let first = renamed(Vec::new());
        let second = renamed(vec![first]);
        assert_ne!(first, second);
        assert_eq!(second, renamed(vec![first, 1234]));
    }

    #[test]
    fn disabled_never_claims() {
        let mut c = AddressClaim::disabled(LOW);
        assert!(c.start(0).is_empty());
        assert!(c.on_address_claim(0, 42, HIGH).is_empty());
        assert!(c.tick(10_000).is_empty());
        assert_eq!(c.state(), ClaimState::Disabled);
        assert_eq!(c.address(), None);
    }

    /// Nothing but a claim goes out from the null address: no address to
    /// send from until the first claim settles.
    #[test]
    fn no_send_address_until_claimed() {
        let mut c = AddressClaim::new(LOW, 42, true);
        c.start(0);
        assert_eq!(c.send_address(), None, "scanning");
        c.tick(SCAN_TIMEOUT_MS);
        assert_eq!(c.send_address(), None, "first claim settling");
        c.tick(SCAN_TIMEOUT_MS + CLAIM_TIMEOUT_MS);
        assert_eq!(c.send_address(), Some(42));
    }

    /// Defending an owned address against a higher NAME re-claims it, but
    /// it never stopped being ours: sending goes on.
    #[test]
    fn keeps_sending_while_defending_an_owned_address() {
        let mut c = AddressClaim::new(LOW, 42, true);
        c.start(0);
        c.tick(SCAN_TIMEOUT_MS);
        let now = SCAN_TIMEOUT_MS + CLAIM_TIMEOUT_MS;
        c.tick(now);
        c.on_address_claim(now, 42, HIGH);
        assert_eq!(c.state(), ClaimState::Pending);
        assert_eq!(c.address(), None);
        assert_eq!(c.send_address(), Some(42));
        // A second contest during the re-claim: still ours.
        c.on_address_claim(now + 10, 42, HIGH);
        assert_eq!(c.send_address(), Some(42));
        c.tick(now + 10 + CLAIM_TIMEOUT_MS);
        assert_eq!(c.address(), Some(42));
        assert_eq!(c.send_address(), Some(42));
    }

    /// Winning a contest before the first claim settled doesn't make the
    /// address ours any sooner.
    #[test]
    fn winning_before_the_claim_settles_is_not_owning() {
        let mut c = AddressClaim::new(LOW, 42, true);
        c.start(0);
        c.tick(SCAN_TIMEOUT_MS);
        c.on_address_claim(SCAN_TIMEOUT_MS, 42, HIGH);
        assert_eq!(c.send_address(), None);
    }

    /// Losing the address stops sending until the new claim settles, also
    /// when it was being defended.
    #[test]
    fn losing_an_owned_address_stops_sending() {
        let mut c = AddressClaim::new(HIGH, 42, true);
        c.start(0);
        c.tick(SCAN_TIMEOUT_MS);
        let now = SCAN_TIMEOUT_MS + CLAIM_TIMEOUT_MS;
        c.tick(now);
        c.on_address_claim(now, 42, u64::MAX); // won: defending 42
        assert_eq!(c.send_address(), Some(42));
        c.on_address_claim(now + 10, 42, LOW); // lost: moves to 43
        assert_eq!(c.send_address(), None);
        c.tick(now + 10 + CLAIM_TIMEOUT_MS);
        assert_eq!(c.send_address(), Some(43));
    }

    #[test]
    fn no_send_address_once_claiming_failed() {
        let mut c = AddressClaim::new(HIGH, 42, false);
        c.start(0);
        c.tick(SCAN_TIMEOUT_MS);
        c.tick(SCAN_TIMEOUT_MS + CLAIM_TIMEOUT_MS);
        c.on_address_claim(SCAN_TIMEOUT_MS + CLAIM_TIMEOUT_MS, 42, LOW);
        assert_eq!(c.state(), ClaimState::Failed);
        assert_eq!(c.send_address(), None);
    }
}
