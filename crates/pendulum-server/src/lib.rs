//! Serial link to the real ACROME controller board.

use pendulum_core::link::ByteLink;
use serialport::{ClearBuffer, SerialPort};
use std::io::{self, Read, Write};
use std::time::Duration;

pub struct SerialLink {
    port: Box<dyn SerialPort>,
    name: String,
    baud: u32,
}

impl SerialLink {
    pub fn open(name: &str, baud: u32) -> io::Result<Self> {
        let port = serialport::new(name, baud)
            .data_bits(serialport::DataBits::Eight)
            .parity(serialport::Parity::None)
            .stop_bits(serialport::StopBits::One)
            .flow_control(serialport::FlowControl::None)
            .timeout(Duration::from_millis(5))
            .open()
            .map_err(io::Error::other)?;
        Ok(Self { port, name: name.to_string(), baud })
    }
}

impl ByteLink for SerialLink {
    fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        self.port.write_all(data)?;
        self.port.flush()
    }

    fn read_some(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.port.set_timeout(timeout.max(Duration::from_micros(100))).map_err(io::Error::other)?;
        match self.port.read(buf) {
            Ok(n) => Ok(n),
            Err(e) if e.kind() == io::ErrorKind::TimedOut => Ok(0),
            Err(e) => Err(e),
        }
    }

    fn discard_input(&mut self) -> io::Result<()> {
        self.port.clear(ClearBuffer::Input).map_err(io::Error::other)
    }

    fn describe(&self) -> String {
        format!("serial {} @{}", self.name, self.baud)
    }
}

/// Last-resort motor disable on a freshly opened port (used after a panic).
pub fn emergency_disable(port: &str, baud: u32) {
    if let Ok(mut l) = SerialLink::open(port, baud) {
        let f = pendulum_core::protocol::CommandFrame::disabled().encode();
        for _ in 0..5 {
            let _ = l.write_all(&f);
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}

/// Best effort: SCHED_FIFO + locked memory for the control thread.
pub fn try_realtime(priority: i32) -> Result<(), String> {
    #[cfg(target_os = "linux")]
    unsafe {
        let p = libc::sched_param { sched_priority: priority };
        if libc::sched_setscheduler(0, libc::SCHED_FIFO, &p) != 0 {
            return Err(format!("sched_setscheduler: {}", io::Error::last_os_error()));
        }
        if libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE) != 0 {
            return Err(format!("mlockall: {}", io::Error::last_os_error()));
        }
        Ok(())
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = priority;
        Err("realtime scheduling only supported on Linux".into())
    }
}
