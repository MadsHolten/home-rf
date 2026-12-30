//! Linux's `/dev/spidevX.Y`.

use crate::Spi;
use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::path::Path;

/// `struct spi_ioc_transfer` (linux/spi/spidev.h).
#[repr(C)]
#[derive(Default)]
struct Transfer {
    tx_buf: u64,
    rx_buf: u64,
    len: u32,
    speed_hz: u32,
    delay_usecs: u16,
    bits_per_word: u8,
    cs_change: u8,
    tx_nbits: u8,
    rx_nbits: u8,
    word_delay_usecs: u8,
    pad: u8,
}

const _: () = assert!(std::mem::size_of::<Transfer>() == 32);

const SPI_IOC_WR_MODE: u32 = 0x4001_6b01;
const SPI_IOC_WR_BITS_PER_WORD: u32 = 0x4001_6b03;
const SPI_IOC_WR_MAX_SPEED_HZ: u32 = 0x4004_6b04;
const SPI_IOC_MESSAGE_1: u32 = 0x4020_6b00;

/// Well under the chip's 6.5 MHz: loose jumper wires are fine, and a packet takes half a ms.
const SPEED_HZ: u32 = 1_000_000;

/// An SPI device opened for a CC1101.
pub struct Spidev(File);

impl Spidev {
    pub fn open(path: &Path) -> io::Result<Spidev> {
        let f = OpenOptions::new().read(true).write(true).open(path)?;
        let (mode, bits, speed) = (0u8, 8u8, SPEED_HZ);
        // SAFETY: each request reads one value of the size its number says.
        unsafe {
            check(libc::ioctl(f.as_raw_fd(), SPI_IOC_WR_MODE as _, &mode))?;
            check(libc::ioctl(f.as_raw_fd(), SPI_IOC_WR_BITS_PER_WORD as _, &bits))?;
            check(libc::ioctl(f.as_raw_fd(), SPI_IOC_WR_MAX_SPEED_HZ as _, &speed))?;
        }
        Ok(Spidev(f))
    }
}

fn check(r: libc::c_int) -> io::Result<()> {
    if r < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

impl Spi for Spidev {
    fn transfer(&mut self, buf: &mut [u8]) -> io::Result<()> {
        let p = buf.as_mut_ptr() as u64;
        let t = Transfer {
            tx_buf: p,
            rx_buf: p,
            len: buf.len() as u32,
            speed_hz: SPEED_HZ,
            bits_per_word: 8,
            ..Default::default()
        };
        // SAFETY: the kernel copies `len` bytes out of and then into `buf`, which outlives the
        // call; sending and receiving in the same buffer is allowed.
        check(unsafe { libc::ioctl(self.0.as_raw_fd(), SPI_IOC_MESSAGE_1 as _, &t) })
    }
}
