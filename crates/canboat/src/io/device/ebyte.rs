// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! EByte ECAN-E01/W01 device: a full NMEA 2000 or J1939 node on the gateway
//! ([`super::can_link`]), as on a CANalyst-II, its frames in the 13-byte
//! records of [`crate::engine::codec::ebyte`] over TCP (see [`run`]).
//!
//! Unlike a USB-CAN-A this gateway has no configuration packet: its bit rate
//! is set with EByte's own tool and the in-band command is never sent
//! unasked, so [`run`] starts reading straight away.

use std::io::{self, Read, Write};
use std::sync::Arc;
use std::sync::atomic::AtomicU8;
use std::time::Duration;

use crate::engine::codec::ebyte::{FRAME_LEN, Records, encode_frame};
use crate::engine::codec::raw_can::CanFrame;

use super::DeviceHandle;
use super::can_link::{self, Link};
use super::iso11783_node::Config;

struct Ebyte;

impl Link for Ebyte {
    const NAME: &'static str = "ebyte";
    const FRAMES_PER_WRITE: usize = 1;
    const READ_LEN: usize = 64 * FRAME_LEN;
    type Decoder = Records;

    /// A 250 kbit/s frame is 175 bit times on the wire, and the gateway needs a
    /// margin to queue it; the same spacing the USB-CAN-A gateway needs.
    fn write_gap(bitrate: u32) -> Duration {
        let bits = Duration::from_micros(175_000_000 / u64::from(bitrate.max(1)));
        bits.max(Duration::from_micros(700))
    }

    /// The gateway answering "Sorry,Limited" instead of passing frames on
    /// is the end of the stream: it has no free client slot and will not
    /// send anything else.
    fn ended(decoder: &Records) -> Option<String> {
        decoder.saturated.then(|| {
            "the EByte gateway is saturated with TCP clients (it answered \"Sorry,Limited\")".into()
        })
    }

    fn decode(decoder: &mut Records, bytes: &[u8], frames: &mut Vec<CanFrame>) {
        let skipped = decoder.skipped;
        decoder.push(bytes, |f| frames.push(f));
        if decoder.skipped != skipped {
            log::debug!(
                "ebyte: skipped {} bytes to find a record",
                decoder.skipped - skipped
            );
        }
    }

    fn encode(frames: &[CanFrame], out: &mut Vec<u8>) {
        for f in frames {
            encode_frame(f, out);
        }
    }
}

/// Run the node on an already open TCP connection to the gateway.
pub fn run(
    reader: Box<dyn Read + Send>,
    writer: Box<dyn Write + Send>,
    config: Config,
    claim_addr: Arc<AtomicU8>,
) -> io::Result<DeviceHandle> {
    can_link::run::<Ebyte>(reader, writer, config, claim_addr)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::codec::raw_can::CanFrame;
    use smallvec::SmallVec;

    #[test]
    fn a_decoded_record_reaches_the_node() {
        let mut decoder = Records::default();
        let mut frames = Vec::new();
        Ebyte::decode(
            &mut decoder,
            &[
                0x88, 0x1c, 0xff, 0x00, 0x09, 0x3f, 0x9f, 0xdc, 0xff, 0xff, 0xff, 0xff, 0xff,
            ],
            &mut frames,
        );
        assert_eq!(frames.len(), 1);
        assert_eq!((frames[0].id, frames[0].extended), (0x1cff0009, true));
    }

    #[test]
    fn an_encoded_frame_is_one_record() {
        let mut out = Vec::new();
        Ebyte::encode(
            &[CanFrame {
                id: 0x1cff0009,
                extended: true,
                data: SmallVec::from_slice(&[1, 2, 3]),
            }],
            &mut out,
        );
        assert_eq!(out.len(), FRAME_LEN);
        assert_eq!(out[0] & 0x0f, 3);
    }

    #[test]
    fn the_write_gap_grows_as_the_bit_rate_drops() {
        assert!(Ebyte::write_gap(125_000) > Ebyte::write_gap(500_000));
        assert_eq!(Ebyte::write_gap(1_000_000), Duration::from_micros(700));
    }
}
