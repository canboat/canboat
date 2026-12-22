// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! `gs_usb` (candleLight) device: a full NMEA 2000 or J1939 node on the
//! adapter's CAN channel ([`super::can_link`]), its frames in the records of
//! [`crate::engine::codec::gs_usb`].

use std::io::{self, Read, Write};
use std::sync::Arc;
use std::sync::atomic::AtomicU8;

use crate::engine::codec::gs_usb::{FRAME_LEN, Record, Records, close_record, encode_frame, parse};
use crate::engine::codec::raw_can::CanFrame;

use super::DeviceHandle;
use super::can_link::{self, Link};
use super::iso11783_node::Config;

struct GsUsb;

impl Link for GsUsb {
    const NAME: &'static str = "gs-usb";
    const FRAMES_PER_WRITE: usize = 1;
    const READ_LEN: usize = 16 * FRAME_LEN;
    type Decoder = Records;

    fn decode(records: &mut Records, bytes: &[u8], frames: &mut Vec<CanFrame>) {
        records.push(bytes, |r| {
            if let Record::Frame(f) = parse(r) {
                frames.push(f);
            }
        });
    }

    fn encode(frames: &[CanFrame], out: &mut Vec<u8>) {
        for f in frames {
            out.extend_from_slice(&encode_frame(f));
        }
    }

    /// Wait for the adapter to send what it holds, and stop the channel.
    fn shutdown_bytes() -> Vec<u8> {
        close_record().to_vec()
    }
}

/// Run the node over a started channel's record streams (see
/// `io::gs_usb::open_rw`). `claim_addr` follows the address the node holds,
/// as for SocketCAN.
pub fn run(
    reader: Box<dyn Read + Send>,
    writer: Box<dyn Write + Send>,
    config: Config,
    claim_addr: Arc<AtomicU8>,
) -> io::Result<DeviceHandle> {
    can_link::run::<GsUsb>(reader, writer, config, claim_addr)
}
