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

use crate::engine::BusProtocol;
use crate::engine::codec::ebyte::{FRAME_LEN, Records, SATURATED, encode_frame};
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

    fn decoder(protocol: BusProtocol) -> Records {
        Records::with_protocol(protocol)
    }

    /// As for the USB-CAN-A: no faster than the bus takes the frames, so the
    /// gateway's transmit buffer does not overflow.
    fn write_gap(bitrate: u32) -> Duration {
        crate::engine::codec::usb_can_a::write_gap(bitrate)
    }

    /// The gateway answering "Sorry,Limited" instead of passing frames on
    /// is the end of the stream: it has no free client slot and will not
    /// send anything else.
    fn ended(decoder: &Records) -> Option<String> {
        decoder.saturated.then(|| SATURATED.into())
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

    /// A quiet gateway lets out the record that waits to see what follows
    /// it, so the last frame before a pause is not held until the next.
    fn idle(decoder: &mut Records, frames: &mut Vec<CanFrame>) {
        decoder.flush(|f| frames.push(f));
    }

    /// The end of the stream lets out what a pause keeps: a record ending
    /// in what may be the start of the reply.
    fn end(decoder: &mut Records, frames: &mut Vec<CanFrame>) {
        decoder.finish(|f| frames.push(f));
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
        let record = [
            0x88, 0x1c, 0xff, 0x00, 0x09, 0x3f, 0x9f, 0xdc, 0xff, 0xff, 0xff, 0xff, 0xff,
        ];
        // The first record counts once the next is seen to start.
        Ebyte::decode(&mut decoder, &record.repeat(2), &mut frames);
        assert_eq!(frames.len(), 2);
        assert_eq!((frames[0].id, frames[0].extended), (0x1cff0009, true));
    }

    /// A lone record waits to see what follows it, until the gateway
    /// goes quiet.
    #[test]
    fn a_quiet_gateway_lets_the_last_record_out() {
        let mut decoder = Records::default();
        let mut frames = Vec::new();
        let record = [
            0x88, 0x1c, 0xff, 0x00, 0x09, 0x3f, 0x9f, 0xdc, 0xff, 0xff, 0xff, 0xff, 0xff,
        ];
        Ebyte::decode(&mut decoder, &record, &mut frames);
        assert!(frames.is_empty());
        Ebyte::idle(&mut decoder, &mut frames);
        assert_eq!(frames.len(), 1);

        // One ending in an `S` may end in the gateway's reply: a pause keeps
        // it, the end of the stream lets it out.
        let mut decoder = Records::default();
        let mut frames = Vec::new();
        let mut s = record;
        s[12] = b'S';
        Ebyte::decode(&mut decoder, &s, &mut frames);
        Ebyte::idle(&mut decoder, &mut frames);
        assert!(frames.is_empty());
        Ebyte::end(&mut decoder, &mut frames);
        assert_eq!(frames.len(), 1);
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
