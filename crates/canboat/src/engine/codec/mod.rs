// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! Sans-I/O gateway codecs: the byte-level protocol of each serial / TCP
//! NMEA 2000 gateway, with no port, thread or clock of its own.
//!
//! One stateful object per gateway ([`ngt1::Ngt1`], [`ikonvert::Ikonvert`],
//! [`maretron::Maretron`], [`bst_d0::BstD0`]) owns everything the protocol needs — the partial
//! message between reads, the init handshake, the transmit list — and is
//! driven entirely by its caller through the [`Codec`] trait:
//!
//! * [`Codec::open`] — the bytes to write once the link is up;
//! * [`Codec::receive`] — bytes read from the gateway in, [`Event`]s out:
//!   bus frames, and bytes the handshake needs written back;
//! * [`Codec::tick`] — lets deadlines advance while the line is quiet, and
//!   [`Codec::next_deadline`] says when one is due;
//! * [`Codec::send`] — a frame for the bus in, the gateway's bytes out, or
//!   a [`Refused`] reason ([`Codec::send_at`] with the time);
//! * [`Codec::close`] — the goodbye (an iKonvert goes off the bus).
//!
//! The caller supplies the time (`now_ms`, Unix milliseconds) wherever a
//! codec needs one, so the same code runs under the threaded runners of
//! `bus::Device`, in an async task, or in a browser over WebSerial.

pub mod bst95;
pub mod bst_d0;
pub mod canalyst;
pub mod ebyte;
pub mod gs_usb;
pub mod ikonvert;
pub mod maretron;
pub mod ngt1;
pub mod ngt1_pcode;
pub mod ngt1_tx_list;
pub mod raw;
pub(crate) mod raw_can;
pub mod slcan;
pub mod usb_can_a;

use std::time::Duration;

use crate::engine::RawFrame;

/// What a [`Codec`] hands back as bytes arrive.
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    /// A frame received from the bus — or one the codec synthesises about
    /// the gateway itself, such as its network status (PGN 262400).
    Frame(RawFrame),
    /// Bytes to write to the gateway now: the next step of a handshake
    /// that is driven by what the gateway sends.
    Send(Vec<u8>),
    /// A framing or protocol error. The codec carries on.
    Error(String),
}

/// Why [`Codec::send`] did not encode a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Refused {
    /// A canboat-internal PGN (`>= 0x40000`), which never goes on the bus.
    Synthetic,
    /// The application named a transmit list and this PGN is not on it;
    /// the gateway would not transmit it.
    NotOnTxList,
    /// The payload does not fit the gateway's framing.
    TooLarge,
    /// The gateway does not transmit frames as they are given: it only
    /// receives ([`raw`]).
    ReceiveOnly,
    /// The gateway cannot carry this kind of frame: an 11-bit standard
    /// frame on one that carries 29-bit frames only, or an identifier that
    /// does not fit its kind ([`raw`]).
    Unsupported,
    /// Too many ISO TP transfers already wait for this source and
    /// destination.
    Busy,
}

impl std::fmt::Display for Refused {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Synthetic => "synthetic PGN, never sent on the bus",
            Self::NotOnTxList => "PGN is not on the named transmit list",
            Self::TooLarge => "payload too large for the gateway",
            Self::ReceiveOnly => "the gateway only receives",
            Self::Unsupported => "the gateway cannot carry this kind of frame",
            Self::Busy => "too many ISO TP transfers queued",
        })
    }
}

impl std::error::Error for Refused {}

/// A gateway's protocol, driven by its caller. See the [module
/// docs](self).
pub trait Codec {
    /// Bytes to write as soon as the link is up (NGT-1 Set Operating Mode,
    /// iKonvert `N2NET_OFFLINE`, Maretron `CONNECT`). Empty when the
    /// gateway needs none.
    fn open(&mut self) -> Vec<u8> {
        Vec::new()
    }

    /// Feed bytes read from the gateway; what they complete is pushed onto
    /// `events`. `now_ms` is the current time in Unix milliseconds.
    fn receive(&mut self, bytes: &[u8], now_ms: u64, events: &mut Vec<Event>);

    /// Advance the codec's deadlines with nothing received. Call it
    /// periodically — the threaded runners do every 250 ms of silence —
    /// and at [`Self::next_deadline`].
    fn tick(&mut self, _now_ms: u64, _events: &mut Vec<Event>) {}

    /// When [`Self::tick`] next has something to send, in Unix
    /// milliseconds: the next packet of an ISO TP transfer, which goes out
    /// 50 ms after the one before, or its timeout. `None` when nothing is
    /// due but what the 250 ms tick does.
    fn next_deadline(&self) -> Option<u64> {
        None
    }

    /// Encode `frame` for the gateway. A codec that paces what it sends
    /// (ISO TP) takes the time from the last [`Self::receive`] or
    /// [`Self::tick`]; [`Self::send_at`] gives it.
    fn send(&mut self, frame: &RawFrame) -> Result<Vec<u8>, Refused>;

    /// [`Self::send`] at `now_ms`, Unix milliseconds.
    fn send_at(&mut self, frame: &RawFrame, now_ms: u64) -> Result<Vec<u8>, Refused> {
        let _ = now_ms;
        self.send(frame)
    }

    /// Bytes to write when the application closes the link on purpose.
    /// Empty when the gateway needs nothing.
    fn close(&mut self) -> Vec<u8> {
        Vec::new()
    }

    /// Bytes to write every `interval` the link carries nothing else.
    /// `None` when the gateway needs no keepalive.
    fn keepalive(&self) -> Option<(Duration, Vec<u8>)> {
        None
    }

    /// Whether the gateway takes frames as fast as its serial port carries
    /// them. By default the writer lets the port finish each write first,
    /// which takes longer.
    fn takes_back_to_back(&self) -> bool {
        false
    }

    /// Why the link is no use, once the codec has found that out (the
    /// device is not the one it is for): the caller should stop. `None`
    /// while all is well, and always for most codecs.
    fn failure(&self) -> Option<&str> {
        None
    }
}

/// Synthetic-PGN marker: frames at or above it are canboat-internal and
/// never reach the bus.
pub const SYNTHETIC_PGN_START: u32 = 0x40000;
