//! The binary frame stream a connection switches to after `camera.subscribe`:
//! 4-byte big-endian length, a JSON [`FrameHeader`] line, then the JPEG bytes as the camera made them.

use std::io::{Read, Write};

use anyhow::{Context, Result, bail};

use crate::types::FrameHeader;

/// Larger frames are refused on both sides: a 640x480 MJPG frame is about 70 KB.
pub const MAX_FRAME_BYTES: usize = 8 * 1024 * 1024;

pub fn write_frame(w: &mut impl Write, header: &FrameHeader, jpeg: &[u8]) -> Result<()> {
    let mut head = serde_json::to_vec(header).context("serialise frame header")?;
    head.push(b'\n');
    let len = head.len() + jpeg.len();
    if len > MAX_FRAME_BYTES {
        bail!("frame of {len} bytes exceeds the {MAX_FRAME_BYTES} byte cap");
    }
    w.write_all(&(len as u32).to_be_bytes())?;
    w.write_all(&head)?;
    w.write_all(jpeg)?;
    w.flush()?;
    Ok(())
}

pub fn read_frame(r: &mut impl Read) -> Result<(FrameHeader, Vec<u8>)> {
    let mut len = [0u8; 4];
    r.read_exact(&mut len).context("read frame length")?;
    let len = u32::from_be_bytes(len) as usize;
    if len > MAX_FRAME_BYTES {
        bail!("frame of {len} bytes exceeds the {MAX_FRAME_BYTES} byte cap");
    }
    let mut body = vec![0u8; len];
    r.read_exact(&mut body).context("read frame body")?;
    let nl = body
        .iter()
        .position(|&b| b == b'\n')
        .context("frame has no header line")?;
    let header: FrameHeader = serde_json::from_slice(&body[..nl]).context("parse frame header")?;
    let jpeg = body.split_off(nl + 1);
    Ok((header, jpeg))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn header() -> FrameHeader {
        FrameHeader {
            id: "left".into(),
            seq: 123,
            t_ns: 456,
            w: 640,
            h: 480,
        }
    }

    #[test]
    fn round_trip_empty_and_large() {
        for payload in [
            vec![],
            vec![0xABu8; 1024 * 1024],
            b"\xff\xd8\n\n\xff\xd9".to_vec(),
        ] {
            let mut buf = Vec::new();
            write_frame(&mut buf, &header(), &payload).unwrap();
            let (h, jpeg) = read_frame(&mut buf.as_slice()).unwrap();
            assert_eq!(h, header());
            assert_eq!(jpeg, payload);
        }
    }

    #[test]
    fn two_frames_back_to_back() {
        let mut buf = Vec::new();
        write_frame(&mut buf, &header(), b"one").unwrap();
        let mut h2 = header();
        h2.seq = 124;
        write_frame(&mut buf, &h2, b"two").unwrap();
        let mut r = buf.as_slice();
        assert_eq!(read_frame(&mut r).unwrap().1, b"one");
        let (h, j) = read_frame(&mut r).unwrap();
        assert_eq!((h.seq, j.as_slice()), (124, &b"two"[..]));
        assert!(read_frame(&mut r).is_err(), "nothing left");
    }

    #[test]
    fn oversize_is_refused() {
        let mut buf = (MAX_FRAME_BYTES as u32 + 1).to_be_bytes().to_vec();
        buf.extend_from_slice(b"{}");
        assert!(read_frame(&mut buf.as_slice()).is_err());
    }
}
