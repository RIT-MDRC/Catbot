//! Two sockets in the temporary vcan namespace created by vcan.sh.
use socketcan::{CanFrame, CanSocket, EmbeddedFrame, Frame, Socket};
use std::{fs, io, path::Path, time::Duration};
pub struct Pair(CanSocket, CanSocket);
impl Pair {
    pub fn open() -> io::Result<Option<Self>> {
        if std::env::var("CATBOT_TEST_VCAN").as_deref() != Ok("1") {
            return Ok(None);
        }
        let names = fs::read_dir("/sys/class/net")?
            .map(|entry| entry.map(|e| e.file_name()))
            .collect::<io::Result<Vec<_>>>()?;
        if names.len() != 2
            || !names.iter().any(|n| n == "lo")
            || !Path::new("/sys/devices/virtual/net/cbtest0").is_dir()
        {
            return Err(io::Error::other("expected isolated vcan namespace"));
        }
        Ok(Some(Self(
            CanSocket::open("cbtest0")?,
            CanSocket::open("cbtest0")?,
        )))
    }
    pub fn check(&self, id: u32, bytes: &[u8]) -> io::Result<()> {
        let frame =
            CanFrame::from_raw_id(id, bytes).ok_or_else(|| io::Error::other("invalid frame"))?;
        self.0.write_frame(&frame)?;
        let rx = self.1.read_frame_timeout(Duration::from_secs(1))?;
        if rx.raw_id() != id
            || rx.is_extended()
            || rx.is_remote_frame()
            || rx.is_error_frame()
            || rx.data() != bytes
        {
            return Err(io::Error::other("SocketCAN frame mismatch"));
        }
        Ok(())
    }
}
