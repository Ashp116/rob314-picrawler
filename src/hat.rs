//! SunFounder Robot HAT servo driver, ported from `robot_hat.{PWM, Servo, device.reset_mcu}`.
//!
//! The HAT's MCU sits on I2C bus 1 and exposes 16-bit registers written as `[reg, hi, lo]`.

use std::thread::sleep;
use std::time::Duration;

use anyhow::{Context, Result, bail};
use rppal::gpio::Gpio;
use rppal::i2c::I2c;

const ADDRESSES: [u16; 3] = [0x14, 0x15, 0x16];
const REG_CHN: u8 = 0x20;
const REG_PSC: u8 = 0x40;
const REG_ARR: u8 = 0x44;
/// ADC register for channel A4, which reads the battery through a 1/3 divider.
const REG_ADC_BATTERY: u8 = 0x10 | (7 - 4);
const MCU_RESET_PIN: u8 = 5;

const CLOCK: f64 = 72_000_000.0;
const SERVO_FREQ: f64 = 50.0;
const SERVO_PERIOD: u16 = 4095;
const MIN_PW: f64 = 500.0;
const MAX_PW: f64 = 2500.0;
const RETRY: usize = 5;

/// Something that can put a servo channel at an angle in degrees (-90..90).
pub trait ServoDriver {
    fn set_angle(&mut self, channel: u8, angle: f64) -> Result<()>;

    fn battery_voltage(&mut self) -> Result<Option<f64>> {
        Ok(None)
    }
}

pub struct RobotHat {
    i2c: I2c,
}

impl RobotHat {
    /// Reset the HAT's MCU, find it on the bus and set up the timers for `channels` as 50 Hz servo outputs.
    pub fn new(channels: &[u8]) -> Result<Self> {
        reset_mcu()?;
        sleep(Duration::from_millis(200));

        let mut i2c = I2c::new().context("opening I2C bus 1 (is I2C enabled?)")?;
        let mut hat = None;
        for addr in ADDRESSES {
            i2c.set_slave_address(addr)?;
            // Probe with a harmless write: timer 0's period, which is set to this value below anyway.
            let [hi, lo] = SERVO_PERIOD.to_be_bytes();
            if i2c.write(&[REG_ARR, hi, lo]).is_ok() {
                hat = Some(addr);
                break;
            }
        }
        if hat.is_none() {
            bail!("Robot HAT not found on I2C bus 1 at {ADDRESSES:#04x?}");
        }

        let mut hat = Self { i2c };
        // Each timer drives 4 channels; configure every timer our servos use.
        let prescaler = (CLOCK / SERVO_FREQ / SERVO_PERIOD as f64).round() as u16;
        let mut timers: Vec<u8> = channels.iter().map(|c| c / 4).collect();
        timers.sort_unstable();
        timers.dedup();
        for timer in timers {
            hat.write_reg(REG_ARR + timer, SERVO_PERIOD)?;
            hat.write_reg(REG_PSC + timer, prescaler - 1)?;
        }
        Ok(hat)
    }

    fn write_reg(&mut self, reg: u8, value: u16) -> Result<()> {
        let [hi, lo] = value.to_be_bytes();
        let mut last = None;
        for _ in 0..RETRY {
            match self.i2c.write(&[reg, hi, lo]) {
                Ok(_) => return Ok(()),
                Err(e) => last = Some(e),
            }
        }
        Err(last.unwrap()).with_context(|| format!("writing register {reg:#04x}"))
    }
}

impl ServoDriver for RobotHat {
    fn set_angle(&mut self, channel: u8, angle: f64) -> Result<()> {
        let angle = angle.clamp(-90.0, 90.0);
        let pulse_us = (angle + 90.0) / 180.0 * (MAX_PW - MIN_PW) + MIN_PW;
        let value = (pulse_us / 20_000.0 * SERVO_PERIOD as f64) as u16;
        self.write_reg(REG_CHN + channel, value)
    }

    fn battery_voltage(&mut self) -> Result<Option<f64>> {
        self.write_reg(REG_ADC_BATTERY, 0)?;
        let mut buf = [0u8; 2];
        self.i2c.read(&mut buf).context("reading battery ADC")?;
        let raw = u16::from_be_bytes(buf) as f64;
        Ok(Some(raw * 3.3 / 4095.0 * 3.0))
    }
}

/// Pulse the HAT's MCU reset line (BCM 5).
pub fn reset_mcu() -> Result<()> {
    let mut pin = Gpio::new()
        .context("opening GPIO")?
        .get(MCU_RESET_PIN)?
        .into_output_high();
    pin.set_reset_on_drop(false);
    pin.set_low();
    sleep(Duration::from_millis(10));
    pin.set_high();
    sleep(Duration::from_millis(10));
    Ok(())
}

/// Driver that moves nothing, for trying gaits off the robot.
pub struct DryRun;

impl ServoDriver for DryRun {
    fn set_angle(&mut self, _channel: u8, _angle: f64) -> Result<()> {
        Ok(())
    }
}
