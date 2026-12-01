//! Stream framing for V1: UART input can begin between packets or contain request echo.
//! Only accept a complete frame matching the requested ID, size and checksum.
use super::{PacketV1, V1};
use crate::{Result, dynamixel_protocol::{CommunicationErrorKind, Protocol, packet::{InstructionPacket, Packet, StatusPacket}}};
use serialport::SerialPort;
use std::time::Instant;

fn pop_frame(buf: &mut Vec<u8>, expected: &[(u8, Option<usize>)], echo: &[u8]) -> Option<Vec<u8>> {
    let mut partial = None;
    for at in 0..buf.len() {
        if buf[at] != 255 { continue; }
        if at + 3 >= buf.len() { partial.get_or_insert(at); continue; }
        if buf[at + 1] != 255 { continue; }
        let id = buf[at + 2];
        let length = buf[at + 3] as usize;
        if length < 2 || !expected.iter().any(|&(want, n)| want == id && n.is_none_or(|n| length == n + 2)) { continue; }
        let end = at + length + 4;
        if end > buf.len() { partial.get_or_insert(at); continue; }
        let frame = &buf[at..end];
        if frame == echo || frame[2..].iter().fold(0u8, |sum, n| sum.wrapping_add(*n)) != 255 { continue; }
        let frame = frame.to_vec();
        buf.drain(..end);
        return Some(frame);
    }
    if let Some(at) = partial { buf.drain(..at); } else { buf.clear(); }
    None
}

impl V1 {
    fn receive(&self, port: &mut dyn SerialPort, expected: &[(u8, Option<usize>)], echo: &[u8]) -> Result<Vec<Box<dyn StatusPacket<PacketV1>>>> {
        let saved_timeout = port.timeout();
        let deadline = Instant::now() + saved_timeout;
        let result = (|| {
            let mut buf = Vec::new();
            let mut replies: Vec<Option<Box<dyn StatusPacket<PacketV1>>>> = (0..expected.len()).map(|_| None).collect();
            while replies.iter().any(Option::is_none) {
                while let Some(frame) = pop_frame(&mut buf, expected, echo) {
                    let at = expected.iter().position(|&(id, _)| id == frame[2]).unwrap();
                    replies[at] = Some(PacketV1::status_packet(&frame, frame[2])?);
                }
                if replies.iter().all(Option::is_some) { break; }
                let left = deadline.saturating_duration_since(Instant::now());
                if left.is_zero() { return Err(Box::new(CommunicationErrorKind::TimeoutError) as Box<dyn std::error::Error>); }
                port.set_timeout(left)?;
                let mut chunk = [0u8; 1024];
                let count = (port.bytes_to_read()? as usize).clamp(1, chunk.len());
                match port.read(&mut chunk[..count]) {
                    Ok(0) => return Err(Box::new(CommunicationErrorKind::TimeoutError)),
                    Ok(n) => buf.extend_from_slice(&chunk[..n]),
                    Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                    Err(e) => return Err(Box::new(e)),
                }
            }
            Ok(replies.into_iter().map(Option::unwrap).collect())
        })();
        // Never leave a short remaining deadline as the timeout for the next request.
        let restored = port.set_timeout(saved_timeout);
        match result { Err(e) => Err(e), Ok(replies) => { restored?; Ok(replies) } }
    }
    fn exchange(&self, port: &mut dyn SerialPort, request: Box<dyn InstructionPacket<PacketV1>>, expected: &[(u8, Option<usize>)]) -> Result<Vec<Box<dyn StatusPacket<PacketV1>>>> {
        self.send_instruction_packet(port, request.as_ref())?;
        self.receive(port, expected, &request.to_bytes())
    }
}

impl Protocol<PacketV1> for V1 {
    fn ping(&self, port: &mut dyn SerialPort, id: u8) -> Result<bool> {
        Ok(self.exchange(port, PacketV1::ping_packet(id), &[(id, Some(0))]).is_ok())
    }
    fn read(&self, port: &mut dyn SerialPort, id: u8, addr: u8, length: u8) -> Result<Vec<u8>> {
        Ok(self.exchange(port, PacketV1::read_packet(id, addr, length), &[(id, Some(length as usize))])?.remove(0).params().to_vec())
    }
    fn write(&self, port: &mut dyn SerialPort, id: u8, addr: u8, data: &[u8]) -> Result<()> {
        self.exchange(port, PacketV1::write_packet(id, addr, data), &[(id, Some(0))]).map(|_| ())
    }
    fn write_fb(&self, port: &mut dyn SerialPort, id: u8, addr: u8, data: &[u8]) -> Result<Vec<u8>> {
        Ok(self.exchange(port, PacketV1::write_packet(id, addr, data), &[(id, None)])?.remove(0).params().to_vec())
    }
    fn sync_read(&self, port: &mut dyn SerialPort, ids: &[u8], addr: u8, length: u8) -> Result<Vec<Vec<u8>>> {
        let expected: Vec<_> = ids.iter().map(|&id| (id, Some(length as usize))).collect();
        Ok(self.exchange(port, PacketV1::sync_read_packet(ids, addr, length), &expected)?.iter().map(|p| p.params().to_vec()).collect())
    }
    fn read_status_packet(&self, port: &mut dyn SerialPort, id: u8) -> Result<Box<dyn StatusPacket<PacketV1>>> {
        Ok(self.receive(port, &[(id, None)], &[])?.remove(0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn status(id: u8, data: &[u8]) -> Vec<u8> {
        let mut b = vec![255,255,id,(data.len()+2) as u8,0];
        b.extend(data); b.push(!b[2..].iter().fold(0u8, |s,n|s.wrapping_add(*n))); b
    }
    #[test]
    fn noise_echo_and_every_fragment_split() {
        let good = status(20, &[10,31]);
        let echo = PacketV1::read_packet(20,3,2).to_bytes();
        let mut bytes = vec![255,255,247,191,111,255];
        bytes.extend(&echo); bytes.extend(&[255,255,255]); bytes.extend(&good);
        for cut in 0..=bytes.len() {
            let mut buf = bytes[..cut].to_vec();
            let mut got = pop_frame(&mut buf, &[(20,Some(2))], &echo);
            buf.extend(&bytes[cut..]);
            got = got.or_else(||pop_frame(&mut buf, &[(20,Some(2))], &echo));
            assert_eq!(got, Some(good.clone()), "split {cut}");
        }
    }
    #[test]
    fn corrupt_incomplete_and_wrong_length_cannot_hide_good_frame() {
        let good = status(20, &[10,31]);
        let mut b=vec![255,255,20,250,0]; // bogus length cannot swallow the real frame
        let mut bad = good.clone(); *bad.last_mut().unwrap() ^= 1;
        b.extend(bad); b.extend(status(21,&[1,2])); b.extend(status(20,&[1])); b.extend(&good);
        assert_eq!(pop_frame(&mut b,&[(20,Some(2))],&[]),Some(good));
    }
    #[test]
    fn multiple_frames_preserve_order_and_remainder() {
        let a=status(22,&[1,2]); let b=status(20,&[3,4]);
        let mut stream=a.clone(); stream.extend(&b);
        let expected=[(20,Some(2)),(22,Some(2))];
        assert_eq!(pop_frame(&mut stream,&expected,&[]),Some(a));
        assert_eq!(pop_frame(&mut stream,&expected,&[]),Some(b));
        assert!(stream.is_empty());
    }
}
