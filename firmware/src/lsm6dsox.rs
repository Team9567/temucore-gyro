//! Minimal LSM6DSOX gyro driver: just what this firmware needs.
//!
//! Register addresses and bit fields are from the LSM6DSOX datasheet (DS12814), section 9.

use embassy_rp::i2c::{Async, Error, I2c, Instance};
use embassy_time::Timer;

/// SA0 is tied low on the Nano RP2040 Connect.
pub const ADDRESS: u8 = 0x6A;

const WHO_AM_I: u8 = 0x0F;
const WHO_AM_I_VALUE: u8 = 0x6C;
const INT1_CTRL: u8 = 0x0D;
const CTRL1_XL: u8 = 0x10;
const CTRL2_G: u8 = 0x11;
const CTRL3_C: u8 = 0x12;
const OUTX_L_G: u8 = 0x22;

const INT1_DRDY_G: u8 = 1 << 1;
const CTRL3_SW_RESET: u8 = 1 << 0;
const CTRL3_IF_INC: u8 = 1 << 2;
const CTRL3_BDU: u8 = 1 << 6;
/// ODR_G[7:4] = 0110 (416 Hz), FS_G[3:2] = 10 (±1000 dps), FS_125 = 0.
const CTRL2_G_416HZ_1000DPS: u8 = 0b0110_1000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InitError {
    I2c(Error),
    WrongChip(u8),
    ResetTimeout,
}

impl From<Error> for InitError {
    fn from(e: Error) -> Self {
        InitError::I2c(e)
    }
}

pub struct Lsm6dsox<'d, T: Instance> {
    i2c: I2c<'d, T, Async>,
}

impl<'d, T: Instance> Lsm6dsox<'d, T> {
    pub fn new(i2c: I2c<'d, T, Async>) -> Self {
        Self { i2c }
    }

    async fn write(&mut self, reg: u8, value: u8) -> Result<(), Error> {
        self.i2c.write_async(ADDRESS, [reg, value]).await
    }

    async fn read(&mut self, reg: u8) -> Result<u8, Error> {
        let mut b = [0];
        self.i2c.write_read_async(ADDRESS, [reg], &mut b).await?;
        Ok(b[0])
    }

    /// Resets the chip and starts the gyro at 416 Hz, ±1000 dps, with data-ready on INT1.
    /// The accelerometer stays off.
    pub async fn init(&mut self) -> Result<(), InitError> {
        let id = self.read(WHO_AM_I).await?;
        if id != WHO_AM_I_VALUE {
            return Err(InitError::WrongChip(id));
        }

        self.write(CTRL3_C, CTRL3_SW_RESET).await?;
        let mut reset_done = false;
        for _ in 0..10 {
            Timer::after_millis(1).await;
            if self.read(CTRL3_C).await? & CTRL3_SW_RESET == 0 {
                reset_done = true;
                break;
            }
        }
        if !reset_done {
            return Err(InitError::ResetTimeout);
        }

        // Block data update: high and low bytes always come from the same sample.
        // Auto-increment: one burst read gets all three axes.
        self.write(CTRL3_C, CTRL3_BDU | CTRL3_IF_INC).await?;
        self.write(CTRL1_XL, 0).await?;
        // Data-ready is latched (the default) until the output registers are read.
        self.write(INT1_CTRL, INT1_DRDY_G).await?;
        self.write(CTRL2_G, CTRL2_G_416HZ_1000DPS).await?;
        Ok(())
    }

    /// Reads the raw `[x, y, z]` gyro output. Clears data-ready.
    pub async fn read_gyro(&mut self) -> Result<[i16; 3], Error> {
        let mut b = [0u8; 6];
        self.i2c.write_read_async(ADDRESS, [OUTX_L_G], &mut b).await?;
        Ok([
            i16::from_le_bytes([b[0], b[1]]),
            i16::from_le_bytes([b[2], b[3]]),
            i16::from_le_bytes([b[4], b[5]]),
        ])
    }
}
