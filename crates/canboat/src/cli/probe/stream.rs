// (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

//! What a gateway is, from the first bytes it sends.

use crate::engine::codec::ebyte;
use crate::engine::format::bst::{BST_95, BdtpDecoder, to_raw_frame};
use crate::engine::format::bst_d0::BST_D0;
use crate::engine::format::ngt1::N2K_MSG_RECEIVED;
use crate::engine::format::{InputFormat, detect, is_undecided, parse_with};
use crate::io::device::kind::{ActisenseFormat, Kind};

/// What some bytes are.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Stream {
    /// What canboat opens as this kind.
    Kind(Kind),
    /// An EByte gateway with no room for another client.
    EbyteFull,
    /// NMEA 0183 sentences with no NMEA 2000 in them.
    Nmea0183,
    /// Something else, or too little.
    Unknown,
}

/// The kind for a stream of BST messages, by the first good one that has
/// NMEA 2000 in it.
fn bst(bytes: &[u8]) -> Option<Kind> {
    let mut framer = BdtpDecoder::default();
    bytes.iter().find_map(|&b| {
        let message = framer.push_byte(b)?;
        to_raw_frame(&message, false)?;
        Some(Kind::Actisense(match message[0] {
            N2K_MSG_RECEIVED => ActisenseFormat::NgtActisense,
            BST_D0 => ActisenseFormat::N2kActisense,
            BST_95 => ActisenseFormat::RawActisense,
            _ => return None,
        }))
    })
}

/// The kind for a stream of lines of `format`.
fn line_kind(format: InputFormat, line: &str) -> Option<Kind> {
    Some(match format {
        // Any line that starts with an A may be one, until it is read.
        InputFormat::ActisenseAscii if matches!(parse_with(format, line), Ok(Some(_))) => {
            Kind::Actisense(ActisenseFormat::N2kAscii)
        }
        InputFormat::Ydwg02 => Kind::YachtDevices,
        InputFormat::Ikonvert => Kind::Ikonvert,
        InputFormat::SeaSmart => Kind::SeaSmart,
        InputFormat::Mxpgn => Kind::Miniplex,
        InputFormat::Candump => Kind::Candump,
        // Any line with a comma may be one, until it is read.
        InputFormat::Plain if matches!(parse_with(InputFormat::Plain, line), Ok(Some(_))) => {
            Kind::Plain
        }
        _ => return None,
    })
}

/// What `bytes`, the first of a connection or a few datagrams, are.
pub(super) fn classify(bytes: &[u8]) -> Stream {
    if bytes.starts_with(ebyte::LIMITED) {
        return Stream::EbyteFull;
    }
    // Its data may look like a BST message.
    match ebyte::is_stream(bytes) {
        Some(true) => return Stream::Kind(Kind::Ebyte),
        Some(false) => {}
        None => return Stream::Unknown,
    }
    if let Some(kind) = bst(bytes) {
        return Stream::Kind(kind);
    }
    let mut nmea0183 = false;
    // The last line is perhaps not whole.
    for line in bytes.split_inclusive(|&b| b == b'\n') {
        let Some(line) = line.strip_suffix(b"\n") else {
            break;
        };
        let Ok(line) = std::str::from_utf8(line) else {
            continue;
        };
        let line = line.trim_end();
        if let Some(kind) = detect(line).and_then(|format| line_kind(format, line)) {
            return Stream::Kind(kind);
        }
        nmea0183 |= is_undecided(line);
    }
    if nmea0183 {
        Stream::Nmea0183
    } else {
        Stream::Unknown
    }
}

/// Listens to a stream until it knows what it is.
#[derive(Debug, Default)]
pub(super) struct Listener {
    /// The last of it, while undecided.
    bytes: Vec<u8>,
    known: Option<Stream>,
}

impl Listener {
    /// The most that is looked at together: a gateway may mix many other
    /// sentences with those that tell. Half of it holds the longest line, of
    /// 1,785 bytes in hex.
    const MOST: usize = 16384;

    /// More of the stream. Whether it is known now.
    pub fn push(&mut self, bytes: &[u8]) -> bool {
        if self.known.is_none() {
            self.bytes.extend_from_slice(bytes);
            let stream = classify(&self.bytes);
            if matches!(stream, Stream::Kind(_) | Stream::EbyteFull) {
                self.known = Some(stream);
            } else if self.bytes.len() > Self::MOST {
                self.bytes.drain(..self.bytes.len() - Self::MOST / 2);
            }
        }
        self.known.is_some()
    }

    /// What it is; `None` when nothing came.
    pub fn stream(&self) -> Option<Stream> {
        self.known
            .or_else(|| (!self.bytes.is_empty()).then(|| classify(&self.bytes)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::format::bst::encode_bst95;

    /// As captured from the gateways themselves, where there is one.
    #[test]
    fn each_gateway_is_known_by_what_it_sends() {
        let ngt = [
            0x10, 0x02, 0x93, 0x13, 0x02, 0x01, 0xF8, 0x01, 0xFF, 0x01, 0x4C, 0x3B, 0x8E, 0x0A,
            0x08, 0x10, 0x10, 0, 0, 0, 0, 0, 0, 0, 0x27, 0x10, 0x03,
        ];
        let mut raw = Vec::new();
        encode_bst95(2, 129025, 16, 255, &[1, 2, 3, 4, 5, 6, 7, 8], &mut raw);
        let ecan = [
            0x88, 0x11, 0xF8, 0x0E, 0x28, 0xC0, 0x1C, 0x01, 0xD1, 0x73, 0x8E, 0x0E, 0x35, 0x88,
            0x11, 0xF8, 0x0E, 0x28, 0xC1, 0x63, 0x3A, 0x03, 0xF7, 0x48, 0xB2, 0x1F,
        ];
        let bst_inside = [
            0x88, 0x09, 0xF1, 0x12, 0x01, 0x10, 0x02, 0x93, 0, 0, 0x10, 0x03, 0, 0x88, 0x09, 0xF1,
            0x12, 0x01, 0, 0, 0, 0, 0, 0, 0, 0,
        ];
        let cases: [(&[u8], Kind); 12] = [
            (&ngt, Kind::NGT1),
            (&raw, Kind::Actisense(ActisenseFormat::RawActisense)),
            (&ecan, Kind::Ebyte),
            (&bst_inside, Kind::Ebyte),
            (
                b"A491133.364 28FF2 1F801 BE52B11F7DDA3903\r\n",
                Kind::Actisense(ActisenseFormat::N2kAscii),
            ),
            (
                b"21:12:52.599 R 19FB0228 20 4C 05 AF 49 96 0E FF\r\n",
                Kind::YachtDevices,
            ),
            (b"!PDGY,129025,2,1,255,0.0,AAAAAAAAAAA\r\n", Kind::Ikonvert),
            (
                b"$GPGLL,,,,,,V*06\r\n$PCDIN,01F119,00000000,0F,2AAF00D1067414FF*59\r\n",
                Kind::SeaSmart,
            ),
            (
                b"!AIVDM,1,1,,A,x,0*00\r\n$MXPGN,01F801,2801,C1308AC40C5DE343*19\r\n",
                Kind::Miniplex,
            ),
            (
                b"  can0  09F80115   [8]  7E 47 2B 1D B8 39 05 03\n",
                Kind::Candump,
            ),
            (
                b"2024-01-01T00:00:00.000Z,2,127250,1,255,8,01,00,00,ff,7f,ff,7f,fd\n",
                Kind::Plain,
            ),
            (
                // The first line may be the end of one.
                b"FF 7F FF 7F FD\r\n21:12:52.599 R 09F1120A 01 02 03 04 05 06 07 08\r\n",
                Kind::YachtDevices,
            ),
        ];
        for (bytes, kind) in cases {
            assert_eq!(classify(bytes), Stream::Kind(kind));
        }
    }

    /// However much comes before the first sentence that tells.
    #[test]
    fn a_listener_waits_for_what_tells() {
        let mut l = Listener::default();
        assert_eq!(l.stream(), None);
        for _ in 0..50 {
            assert!(!l.push(&b"$GPGLL,,,,,,V*06\r\n".repeat(100)));
        }
        assert!(l.bytes.len() <= Listener::MOST);
        assert_eq!(l.stream(), Some(Stream::Nmea0183));
        assert!(!l.push(b"$PCDIN,01F119,00000000,0F,"));
        assert!(l.push(b"2AAF00D1067414FF*59\r\n"));
        assert!(l.push(b"SSH-2.0-OpenSSH_9.9\r\n"));
        assert_eq!(l.stream(), Some(Stream::Kind(Kind::SeaSmart)));
    }

    /// Also when it comes in many pieces.
    #[test]
    fn a_listener_takes_the_longest_line() {
        let line = format!(
            "2024-01-01T00:00:00.000Z,6,130820,1,255,1785{}\n",
            ",ff".repeat(1785)
        );
        let mut l = Listener::default();
        assert!(line.as_bytes().chunks(1024).any(|c| l.push(c)));
        assert_eq!(l.stream(), Some(Stream::Kind(Kind::Plain)));
    }

    #[test]
    fn what_is_no_gateway_is_not_taken_for_one() {
        assert_eq!(classify(b"$GPGLL,,,,,,V*06\r\n"), Stream::Nmea0183);
        assert_eq!(classify(b"Sorry,Limited"), Stream::EbyteFull);
        for other in [
            &b""[..],
            b"HTTP/1.1 400 Bad Request\r\nDate: Mon, 01 Jan 2024\r\n\r\n",
            b"SSH-2.0-OpenSSH_9.9\r\n",
            b"A1 ready\r\n",
            // The first of two EByte records, with a BST message inside, and
            // that without its last byte.
            &[
                0x88, 0x09, 0xF1, 0x12, 0x01, 0x10, 0x02, 0x93, 0, 0, 0x10, 0x03,
            ],
            &[
                0x88, 0x09, 0xF1, 0x12, 0x01, 0x10, 0x02, 0x93, 0, 0, 0x10, 0x03, 0,
            ],
            b"220 mail, ready\r\n",
            b"{\"version\":\"10.1.0\",\"units\":\"si\"}\n",
            // An unfinished line, and a BST message that is not.
            b"21:12:52.599 R 09F1120A 01",
            &[0x10, 0x02, 0x93, 0x13],
            // One with nothing in it.
            &[0x10, 0x02, 0x93, 0x10, 0x03],
            &[0; 26],
        ] {
            assert_eq!(classify(other), Stream::Unknown, "{other:?}");
        }
    }
}
