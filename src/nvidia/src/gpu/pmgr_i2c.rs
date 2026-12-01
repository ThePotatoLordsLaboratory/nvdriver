//! GV100 PMGR hardware I2C controller (`0x0000_d000 + port * 0x20`).
//!
//! Register stride and bitfields recovered from 580.178.04 `_nv036810rm` (`0x6b20f90`)
//! and `_nv036630rm` (`0x6b24910`):
//! - `0x0000_d000 + port * 0x20`: `NV_PMGR_I2C_CNTL`
//! - `0x0000_d004 + port * 0x20`: `NV_PMGR_I2C_ADDR`
//! - `0x0000_d008 + port * 0x20`: `NV_PMGR_I2C_TIMING`
//! - `0x0000_d00c + port * 0x20`: `NV_PMGR_I2C_DATA`
//! - `0x0000_d010 + port * 0x20`: `NV_PMGR_I2C_POLL`
//! - `0x0000_d014 + port * 0x20`: `NV_PMGR_I2C_OVERRIDE`
use crate::gpu::registers::RegisterIo;

pub const PMGR_I2C_BASE: u32 = 0x0000_d000;
pub const PMGR_I2C_STRIDE: u32 = 0x20;
const PRIV_LEVEL_MASK_BASE: u32 = 0x0000_d7a0;
const WRITE_LEVEL0: u32 = 1 << 4;
pub const PMGR_I2C_MAX_PORTS: u32 = 10;

pub const OFF_CNTL: u32 = 0x00;
pub const OFF_ADDR: u32 = 0x04;
pub const OFF_TIMING: u32 = 0x08;
pub const OFF_DATA: u32 = 0x0c;
pub const OFF_POLL: u32 = 0x10;
pub const OFF_OVERRIDE: u32 = 0x14;

/// `NV_PMGR_I2C_CNTL` bitfields (GV100 PMGR HW I2C state machine).
pub const CNTL_GEN_START: u32 = 1 << 0;
pub const CNTL_GEN_STOP: u32 = 1 << 1;
pub const CNTL_CMD_READ: u32 = 1 << 2;
pub const CNTL_CMD_WRITE: u32 = 2 << 2;
pub const CNTL_CMD_RESET: u32 = 3 << 2;
pub const CNTL_GEN_RAB: u32 = 1 << 4;
pub const CNTL_BURST_SIZE_SHIFT: u32 = 6;
pub const CNTL_NOACK: u32 = 1 << 9;
pub const CNTL_STATUS_SHIFT: u32 = 24;
pub const CNTL_STATUS_MASK: u32 = 0x07 << CNTL_STATUS_SHIFT;
pub const CNTL_STATUS_OKAY: u32 = 0x00;
pub const CNTL_STATUS_NO_ACK: u32 = 0x01;
pub const CNTL_STATUS_TIMEOUT: u32 = 0x02;
pub const CNTL_STATUS_BUS_BUSY: u32 = 0x03;
/// Exact busy mask from 580.178.04 `_nv036630rm` (`while ((cntl & 0x6000_0000) != 0)`).
pub const CNTL_CYCLE_BUSY: u32 = 0x6000_0000;
pub const CNTL_INTR_EN: u32 = 1 << 28;

/// `NV_PMGR_I2C_ADDR` bitfields.
pub const ADDR_DAB_MASK: u32 = 0x03ff;
pub const ADDR_TEN_BIT: u32 = 1 << 10;
pub const ADDR_RAB_SHIFT: u32 = 11;
pub const ADDR_RAB_MASK: u32 = 0xff << ADDR_RAB_SHIFT;

/// `NV_PMGR_I2C_OVERRIDE` bits (`0x0000_d014 + port * 0x20`, `_nv036630rm`).
pub const OVERRIDE_SCL_OUT: u32 = 1 << 0;
pub const OVERRIDE_SDA_OUT: u32 = 1 << 1;
pub const OVERRIDE_SIGNALS_ENABLE: u32 = 1 << 2;
pub const OVERRIDE_PMU: u32 = 1 << 3;
pub const OVERRIDE_SCL_IN: u32 = 1 << 4;
pub const OVERRIDE_SDA_IN: u32 = 1 << 5;
pub const OVERRIDE_IDLE_HIGH: u32 = OVERRIDE_SCL_IN | OVERRIDE_SDA_IN;

const POLL_LIMIT: u32 = 2_000;

#[inline]
pub const fn port_reg(port: u32, off: u32) -> Option<u32> {
    if port < PMGR_I2C_MAX_PORTS {
        Some(PMGR_I2C_BASE + port * PMGR_I2C_STRIDE + off)
    } else {
        None
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum I2cError {
    InvalidPort,
    BusError,
    NoAck,
    Timeout,
    BusBusy,
    IdentityMismatch,
    StaleConversion,
    InvalidSample,
    PrivLocked,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct I2cPortSnapshot {
    pub port: u32,
    pub cntl: u32,
    pub addr: u32,
    pub timing: u32,
    pub override_reg: u32,
}

impl I2cPortSnapshot {
    /// Returns true if the bus has active pull-ups (both SCL_IN and SDA_IN high).
    pub const fn lines_idle_high(&self) -> bool {
        (self.override_reg & OVERRIDE_IDLE_HIGH) == OVERRIDE_IDLE_HIGH
    }
}

#[inline]
const fn is_bad_read(val: u32) -> bool {
    val == u32::MAX || (val & 0xfff0_0000) == 0xbad0_0000
}

pub fn snapshot_port<R: RegisterIo>(regs: &mut R, port: u32) -> Result<I2cPortSnapshot, I2cError> {
    let cntl_reg = port_reg(port, OFF_CNTL).ok_or(I2cError::InvalidPort)?;
    let addr_reg = port_reg(port, OFF_ADDR).ok_or(I2cError::InvalidPort)?;
    let timing_reg = port_reg(port, OFF_TIMING).ok_or(I2cError::InvalidPort)?;
    let ovr_reg = port_reg(port, OFF_OVERRIDE).ok_or(I2cError::InvalidPort)?;

    let cntl = regs.read32(cntl_reg).map_err(|_| I2cError::BusError)?;
    let addr = regs.read32(addr_reg).map_err(|_| I2cError::BusError)?;
    let timing = regs.read32(timing_reg).map_err(|_| I2cError::BusError)?;
    let override_reg = regs.read32(ovr_reg).map_err(|_| I2cError::BusError)?;
    if is_bad_read(cntl) || is_bad_read(override_reg) {
        return Err(I2cError::BusError);
    }
    Ok(I2cPortSnapshot {
        port,
        cntl,
        addr,
        timing,
        override_reg,
    })
}

fn wait_idle<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    cntl_reg: u32,
    delay_us: &mut D,
) -> Result<u32, I2cError> {
    for _ in 0..POLL_LIMIT {
        let v = regs.read32(cntl_reg).map_err(|_| I2cError::BusError)?;
        if is_bad_read(v) {
            return Err(I2cError::BusError);
        }
        if (v & CNTL_CYCLE_BUSY) == 0 {
            return Ok(v);
        }
        delay_us(10);
    }
    Err(I2cError::Timeout)
}

/// Reads a big-endian 16-bit register (e.g., INA3221 / INA219) over PMGR HW I2C.
///
/// `addr_7bit` is the 7-bit I2C device address (e.g., `0x40`..`0x43` for INA3221).
pub fn i2c_read_reg16_be<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    port: u32,
    addr_7bit: u8,
    reg: u8,
    mut delay_us: D,
) -> Result<u16, I2cError> {
    let cntl_reg = port_reg(port, OFF_CNTL).ok_or(I2cError::InvalidPort)?;
    let addr_reg = port_reg(port, OFF_ADDR).ok_or(I2cError::InvalidPort)?;
    let data_reg = port_reg(port, OFF_DATA).ok_or(I2cError::InvalidPort)?;
    let ovr_reg = port_reg(port, OFF_OVERRIDE).ok_or(I2cError::InvalidPort)?;

    wait_idle(regs, cntl_reg, &mut delay_us)?;
    let override_state = regs.read32(ovr_reg).map_err(|_| I2cError::BusError)?;
    if is_bad_read(override_state) {
        return Err(I2cError::BusError);
    }
    if override_state & (OVERRIDE_SIGNALS_ENABLE | OVERRIDE_PMU) != 0 {
        return Err(I2cError::BusBusy);
    }

    let addr_val = (u32::from(addr_7bit) & ADDR_DAB_MASK) | (u32::from(reg) << ADDR_RAB_SHIFT);
    regs.write32(addr_reg, addr_val)
        .map_err(|_| I2cError::BusError)?;

    // START + RAB (write 1-byte register pointer) + repeated START + READ 2 bytes + STOP.
    let cmd = CNTL_GEN_START
        | CNTL_GEN_STOP
        | CNTL_CMD_READ
        | CNTL_GEN_RAB
        | (2u32 << CNTL_BURST_SIZE_SHIFT);
    regs.write32(cntl_reg, cmd)
        .map_err(|_| I2cError::BusError)?;

    let status_word = wait_idle(regs, cntl_reg, &mut delay_us)?;
    let status = (status_word & CNTL_STATUS_MASK) >> CNTL_STATUS_SHIFT;
    match status {
        CNTL_STATUS_OKAY => {}
        CNTL_STATUS_NO_ACK => return Err(I2cError::NoAck),
        CNTL_STATUS_TIMEOUT => return Err(I2cError::Timeout),
        CNTL_STATUS_BUS_BUSY => return Err(I2cError::BusBusy),
        _ => return Err(I2cError::BusError),
    }

    let raw = regs.read32(data_reg).map_err(|_| I2cError::BusError)?;
    if is_bad_read(raw) {
        return Err(I2cError::BusError);
    }
    let msb = (raw & 0xff) as u16;
    let lsb = ((raw >> 8) & 0xff) as u16;
    Ok((msb << 8) | lsb)
}

/// INA3221 register map (TI INA3221 3-channel shunt/bus power monitor).
pub const INA3221_REG_CONFIG: u8 = 0x00;
pub const INA3221_REG_CH1_SHUNT: u8 = 0x01;
pub const INA3221_REG_CH1_BUS: u8 = 0x02;
pub const INA3221_REG_CH2_SHUNT: u8 = 0x03;
pub const INA3221_REG_CH2_BUS: u8 = 0x04;
pub const INA3221_REG_CH3_SHUNT: u8 = 0x05;
pub const INA3221_REG_CH3_BUS: u8 = 0x06;
pub const INA3221_REG_MFG_ID: u8 = 0xfe;
pub const INA3221_REG_DIE_ID: u8 = 0xff;
pub const INA3221_MFG_ID_TI: u16 = 0x5449;
pub const INA3221_DIE_ID_3221: u16 = 0x3220;

/// Live 3-channel INA3221 reading from PMGR HW I2C.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ina3221Reading {
    pub mfg_id: u16,
    pub die_id: u16,
    pub ch_mw: [u32; 3],
    pub total_mw: u32,
}

/// GV100 RM synchronous register read (_nv036748rm -> _nv013725rm).
/// Falcon copies the response to this surface after completing the transaction.
pub const PMU_I2C_READ_SURFACE: u32 = 0x1b8f0;
pub const PMU_I2C_READ_SCRATCH: usize = 4;
pub fn pg500_pmu_read_request(addr: u8, reg: u8) -> Option<[u8; 32]> {
    if !matches!(addr, 0x40 | 0x41) || !matches!(reg, 0..=6 | 0x0f | 0xfe | 0xff) {
        return None;
    }
    let mut rpc = [0u8; 32];
    rpc[1] = 1;
    rpc[2] = 1;
    rpc[0x10] = addr << 1;
    rpc[0x12] = 2;
    // Dedicated port 2, timing selector 6 (0x01e00046), HW engine,
    // one register byte and standard address, per _nv013723rm.
    rpc[0x14..0x18].copy_from_slice(&0x2c2fu32.to_le_bytes());
    rpc[0x18] = reg;
    Some(rpc)
}

/// Synchronous unit-1 register read. The error tuple carries diagnostic stage,
/// transport/completion status and the Falcon status (0xff when unavailable).
#[inline(never)]
pub fn read_pg500_pmu(
    transport: &mut super::pmu_fbq::Transport,
    io: &mut impl super::pmu_fbq::Io,
    addr: u8,
    reg: u8,
) -> Result<u16, (u32, nv_rs_abi::NvStatus, u32)> {
    use super::pmu_fbq;
    use nv_rs_abi::NvStatus;
    let mut rpc = pg500_pmu_read_request(addr, reg).ok_or((0, NvStatus::INVALID_ARGUMENT, 0xff))?;
    let at = PMU_I2C_READ_SURFACE;
    // Invalidate previous output before posting. The FBQ post flushes
    // BAR2 before notifying the Falcon. DMA transfers are word aligned.
    io.surface_write(at, &[0xff; 4]).map_err(|e| (1, e, 0xff))?;
    rpc[4] = pmu_fbq::STATUS_PRESET;
    let status = transport
        .execute_with_scratch(io, pmu_fbq::Queue::Low, &mut rpc, PMU_I2C_READ_SCRATCH)
        .map_err(|e| (2, e, 0xff))?;
    if status != NvStatus::OK || rpc[5] != 0 {
        let flcn = if rpc[4] == pmu_fbq::STATUS_PRESET {
            0xff
        } else {
            u32::from(rpc[5])
        };
        return Err((3, status, flcn));
    }
    let mut out = [0; 2];
    io.surface_read(at, &mut out).map_err(|e| (4, e, 0))?;
    let word = u16::from_be_bytes(out);
    if word == u16::MAX {
        return Err((4, NvStatus::INVALID_ARGUMENT, 0));
    }
    Ok(word)
}

/// Compute the ROM's unity-weight TGP relation in mW from signed 40 µV and
/// unsigned 8 mV codes and an 8.8 fixed-point resistance in milliohms.
pub fn pg500_power(
    board: &super::pg500_rom::Board,
    mut read: impl FnMut(u8, u8) -> Result<u16, I2cError>,
) -> Result<u32, (u8, u8, I2cError)> {
    let mut total = 0i64;
    for (i, monitor) in board.monitors.iter().enumerate() {
        let addr = monitor.addr;
        let mut reg = |r| read(addr, r).map_err(|e| (addr, r, e));
        for (r, want) in [
            (INA3221_REG_MFG_ID, INA3221_MFG_ID_TI),
            (INA3221_REG_DIE_ID, INA3221_DIE_ID_3221),
        ] {
            if reg(r)? != want {
                return Err((addr, r, I2cError::IdentityMismatch));
            }
        }
        let mut config = None;
        for &(dev, lane) in &board.inputs {
            if usize::from(dev) != i {
                continue;
            }
            let cfg = match config {
                Some(cfg) => cfg,
                None => {
                    let cfg = reg(INA3221_REG_CONFIG)?;
                    if reg(0x0f)? & 1 == 0 {
                        return Err((addr, 0x0f, I2cError::StaleConversion));
                    }
                    config = Some(cfg);
                    cfg
                }
            };
            if lane >= 3 || cfg & 7 != 7 || cfg & (1 << (14 - lane)) == 0 {
                return Err((addr, INA3221_REG_CONFIG, I2cError::StaleConversion));
            }
            let shunt = *monitor
                .shunt_q8
                .get(usize::from(lane))
                .filter(|v| **v != 0)
                .ok_or((addr, 0, I2cError::InvalidSample))?;
            let r = 1 + 2 * lane;
            let shunt_word = reg(r)?;
            let bus_word = reg(r + 1)?;
            if !(8_000..=16_000).contains(&((u32::from(bus_word) >> 3) * 8)) || bus_word & 7 != 0 {
                return Err((addr, r + 1, I2cError::InvalidSample));
            }
            if shunt_word & 7 != 0 {
                return Err((addr, r, I2cError::InvalidSample));
            }
            total += super::pmu_pmgr::ina_lane_mw(shunt_word, bus_word, shunt).ok_or((
                addr,
                r,
                I2cError::InvalidSample,
            ))?;
        }
    }
    if total <= 0 || total > i64::from(board.limits_mw[2]) * 2 {
        return Err((0, 0, I2cError::InvalidSample));
    }
    u32::try_from(total).map_err(|_| (0, 0, I2cError::InvalidSample))
}

/// Standard-mode (~100 kHz) I2C bit-bang half-period delay (5 us).
const BB_DELAY_US: u32 = 5;

fn bb_set<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    ovr_reg: u32,
    scl: bool,
    sda: bool,
    delay_us: &mut D,
) -> Result<(), I2cError> {
    let v = OVERRIDE_SIGNALS_ENABLE
        | if scl { OVERRIDE_SCL_OUT } else { 0 }
        | if sda { OVERRIDE_SDA_OUT } else { 0 };
    regs.write32(ovr_reg, v).map_err(|_| I2cError::BusError)?;
    delay_us(BB_DELAY_US);
    Ok(())
}

fn bb_wait_scl_high<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    ovr_reg: u32,
    delay_us: &mut D,
) -> Result<(), I2cError> {
    for _ in 0..200 {
        let v = regs.read32(ovr_reg).map_err(|_| I2cError::BusError)?;
        if is_bad_read(v) {
            return Err(I2cError::BusError);
        }
        if (v & OVERRIDE_SCL_IN) != 0 {
            return Ok(());
        }
        delay_us(5);
    }
    Err(I2cError::Timeout)
}

fn bb_start<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    ovr_reg: u32,
    delay_us: &mut D,
) -> Result<(), I2cError> {
    bb_set(regs, ovr_reg, true, true, delay_us)?;
    bb_wait_scl_high(regs, ovr_reg, delay_us)?;
    bb_set(regs, ovr_reg, true, false, delay_us)?;
    bb_set(regs, ovr_reg, false, false, delay_us)
}

fn bb_stop<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    ovr_reg: u32,
    delay_us: &mut D,
) -> Result<(), I2cError> {
    bb_set(regs, ovr_reg, false, false, delay_us)?;
    bb_set(regs, ovr_reg, true, false, delay_us)?;
    let _ = bb_wait_scl_high(regs, ovr_reg, delay_us);
    bb_set(regs, ovr_reg, true, true, delay_us)?;
    // Release bit-bang override cleanly back to HW idle.
    let _ = regs.write32(ovr_reg, OVERRIDE_SCL_OUT | OVERRIDE_SDA_OUT);
    Ok(())
}

fn bb_write_byte<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    ovr_reg: u32,
    byte: u8,
    delay_us: &mut D,
) -> Result<(), I2cError> {
    for bit in (0..8).rev() {
        let sda = ((byte >> bit) & 1) != 0;
        bb_set(regs, ovr_reg, false, sda, delay_us)?;
        bb_set(regs, ovr_reg, true, sda, delay_us)?;
        bb_wait_scl_high(regs, ovr_reg, delay_us)?;
        bb_set(regs, ovr_reg, false, sda, delay_us)?;
    }
    // Release SDA and clock ACK bit.
    bb_set(regs, ovr_reg, false, true, delay_us)?;
    bb_set(regs, ovr_reg, true, true, delay_us)?;
    bb_wait_scl_high(regs, ovr_reg, delay_us)?;
    let ack = regs.read32(ovr_reg).map_err(|_| I2cError::BusError)?;
    bb_set(regs, ovr_reg, false, true, delay_us)?;
    if (ack & OVERRIDE_SDA_IN) != 0 {
        return Err(I2cError::NoAck);
    }
    Ok(())
}

fn bb_read_byte<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    ovr_reg: u32,
    send_ack: bool,
    delay_us: &mut D,
) -> Result<u8, I2cError> {
    let mut val = 0u8;
    for _ in 0..8 {
        bb_set(regs, ovr_reg, false, true, delay_us)?;
        bb_set(regs, ovr_reg, true, true, delay_us)?;
        bb_wait_scl_high(regs, ovr_reg, delay_us)?;
        let s = regs.read32(ovr_reg).map_err(|_| I2cError::BusError)?;
        val <<= 1;
        if (s & OVERRIDE_SDA_IN) != 0 {
            val |= 1;
        }
        bb_set(regs, ovr_reg, false, true, delay_us)?;
    }
    // ACK = pull SDA low; NACK = leave SDA high.
    let ack_sda = !send_ack;
    bb_set(regs, ovr_reg, false, ack_sda, delay_us)?;
    bb_set(regs, ovr_reg, true, ack_sda, delay_us)?;
    bb_wait_scl_high(regs, ovr_reg, delay_us)?;
    bb_set(regs, ovr_reg, false, ack_sda, delay_us)?;
    bb_set(regs, ovr_reg, false, true, delay_us)?;
    Ok(val)
}

/// Reads a big-endian 16-bit register (e.g., INA3221) by bit-banging
/// `NV_PMGR_I2C_OVERRIDE` (`0x0000_d014 + port * 0x20`).
pub fn i2c_bitbang_read_reg16_be<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    port: u32,
    addr_7bit: u8,
    reg: u8,
    mut delay_us: D,
) -> Result<u16, I2cError> {
    let ovr_reg = port_reg(port, OFF_OVERRIDE).ok_or(I2cError::InvalidPort)?;
    let init = regs.read32(ovr_reg).map_err(|_| I2cError::BusError)?;
    if is_bad_read(init) {
        return Err(I2cError::BusError);
    }
    let res = (|| {
        bb_start(regs, ovr_reg, &mut delay_us)?;
        bb_write_byte(regs, ovr_reg, addr_7bit << 1, &mut delay_us)?;
        bb_write_byte(regs, ovr_reg, reg, &mut delay_us)?;
        bb_start(regs, ovr_reg, &mut delay_us)?;
        bb_write_byte(regs, ovr_reg, (addr_7bit << 1) | 1, &mut delay_us)?;
        let msb = bb_read_byte(regs, ovr_reg, true, &mut delay_us)?;
        let lsb = bb_read_byte(regs, ovr_reg, false, &mut delay_us)?;
        Ok((u16::from(msb) << 8) | u16::from(lsb))
    })();
    let _ = bb_stop(regs, ovr_reg, &mut delay_us);
    res
}

/// PG500 transactions preserve the saved pad controls. Only the low three
/// output/override bits may change. Never take a port with an active controller
/// or a PMU owner. The status alone cannot identify the board's pad mux.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum ProbeStage {
    Validate,
    Idle,
    Acquire,
    Start,
    AddressWrite,
    Register,
    Restart,
    AddressRead,
    DataHigh,
    DataLow,
    Stop,
    Release,
    Conversion,
}

pub fn pg500_read_reg<R: RegisterIo>(
    regs: &mut R,
    port: u32,
    addr: u8,
    reg: u8,
    mut delay: impl FnMut(u32),
) -> Result<u16, (ProbeStage, I2cError)> {
    use ProbeStage::*;
    let ovr = port_reg(port, OFF_OVERRIDE).ok_or((Validate, I2cError::InvalidPort))?;
    let ctrl = port_reg(port, OFF_CNTL).ok_or((Validate, I2cError::InvalidPort))?;
    let mask = regs
        .read32(PRIV_LEVEL_MASK_BASE + 4 * port)
        .map_err(|_| (Validate, I2cError::BusError))?;
    if is_bad_read(mask) {
        return Err((Validate, I2cError::BusError));
    }
    if mask & WRITE_LEVEL0 == 0 {
        return Err((Acquire, I2cError::PrivLocked));
    }
    wait_idle(regs, ctrl, &mut delay).map_err(|e| (Idle, e))?;
    let saved = regs
        .read32(ovr)
        .map_err(|_| (Acquire, I2cError::BusError))?;
    if is_bad_read(saved) {
        return Err((Acquire, I2cError::BusError));
    }
    if saved & (OVERRIDE_PMU | OVERRIDE_SIGNALS_ENABLE) != 0
        || saved & OVERRIDE_IDLE_HIGH != OVERRIDE_IDLE_HIGH
    {
        return Err((Acquire, I2cError::BusBusy));
    }
    struct Pad<'a, R> {
        regs: &'a mut R,
        saved: u32,
    }
    impl<R: RegisterIo> RegisterIo for Pad<'_, R> {
        fn read32(&mut self, offset: u32) -> Result<u32, nv_rs_abi::NvStatus> {
            self.regs.read32(offset).and_then(|v| {
                if is_bad_read(v) {
                    Err(nv_rs_abi::NvStatus::INVALID_ARGUMENT)
                } else {
                    Ok(v)
                }
            })
        }
        fn write32(&mut self, offset: u32, v: u32) -> Result<(), nv_rs_abi::NvStatus> {
            self.regs.write32(offset, (self.saved & !7) | (v & 7))
        }
    }
    let mut pad = Pad { regs, saved };
    // Release both lines and verify the output latches before sending START.
    // Ignore the two input bits, which report external line levels.
    let acquire = bb_set(&mut pad, ovr, true, true, &mut delay)
        .and_then(|()| pad.read32(ovr).map_err(|_| I2cError::BusError))
        .and_then(|v| {
            if v & 7 == 7 {
                Ok(())
            } else {
                Err(I2cError::PrivLocked)
            }
        });
    if let Err(e) = acquire {
        pad.regs
            .write32(ovr, saved)
            .map_err(|_| (Release, I2cError::BusError))?;
        let after = pad.read32(ovr).map_err(|_| (Release, I2cError::BusError))?;
        if (after ^ saved) & !OVERRIDE_IDLE_HIGH != 0 {
            return Err((Release, I2cError::BusError));
        }
        return Err((Acquire, e));
    }
    let result = (|| {
        bb_start(&mut pad, ovr, &mut delay).map_err(|e| (Start, e))?;
        bb_write_byte(&mut pad, ovr, addr << 1, &mut delay).map_err(|e| (AddressWrite, e))?;
        bb_write_byte(&mut pad, ovr, reg, &mut delay).map_err(|e| (Register, e))?;
        bb_start(&mut pad, ovr, &mut delay).map_err(|e| (Restart, e))?;
        bb_write_byte(&mut pad, ovr, (addr << 1) | 1, &mut delay).map_err(|e| (AddressRead, e))?;
        let hi = bb_read_byte(&mut pad, ovr, true, &mut delay).map_err(|e| (DataHigh, e))?;
        let lo = bb_read_byte(&mut pad, ovr, false, &mut delay).map_err(|e| (DataLow, e))?;
        Ok(u16::from_be_bytes([hi, lo]))
    })();
    // Attempt a STOP even on NACK/stretch timeout and restore ownership on all exits.
    let stop = (|| {
        bb_set(&mut pad, ovr, false, false, &mut delay)?;
        bb_set(&mut pad, ovr, true, false, &mut delay)?;
        bb_wait_scl_high(&mut pad, ovr, &mut delay)?;
        bb_set(&mut pad, ovr, true, true, &mut delay)
    })();
    pad.regs
        .write32(ovr, saved)
        .map_err(|_| (Release, I2cError::BusError))?;
    let after = pad.read32(ovr).map_err(|_| (Release, I2cError::BusError))?;
    if (after ^ saved) & !OVERRIDE_IDLE_HIGH != 0 {
        return Err((Release, I2cError::BusError));
    }
    result.and_then(|word| stop.map(|()| word).map_err(|e| (Stop, e)))
}

/// Probes and reads a TI INA3221 on `(port, addr_7bit)` with per-channel shunt
/// resistances in milliohms (`shunt_mohm`, `0` disables a channel).
///
/// On Tesla V100-SXM2 (`DCB+0x12` entry 0 `4e 80 00 00`, `P[10][0]`):
/// `port = 0`, `addr_7bit = 0x40`, `shunt_mohm = [1, 0, 1]`.
pub fn ina3221_read_board_power<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    port: u32,
    addr_7bit: u8,
    shunt_mohm: [u32; 3],
    mut delay_us: D,
) -> Result<Ina3221Reading, I2cError> {
    let mfg_id =
        i2c_bitbang_read_reg16_be(regs, port, addr_7bit, INA3221_REG_MFG_ID, &mut delay_us)?;
    let die_id =
        i2c_bitbang_read_reg16_be(regs, port, addr_7bit, INA3221_REG_DIE_ID, &mut delay_us)?;
    let mut ch_mw = [0u32; 3];
    let mut total_mw = 0u32;
    let regs_pair = [
        (INA3221_REG_CH1_SHUNT, INA3221_REG_CH1_BUS),
        (INA3221_REG_CH2_SHUNT, INA3221_REG_CH2_BUS),
        (INA3221_REG_CH3_SHUNT, INA3221_REG_CH3_BUS),
    ];
    for i in 0..3 {
        if shunt_mohm[i] == 0 {
            continue;
        }
        let shunt =
            i2c_bitbang_read_reg16_be(regs, port, addr_7bit, regs_pair[i].0, &mut delay_us)?;
        let bus = i2c_bitbang_read_reg16_be(regs, port, addr_7bit, regs_pair[i].1, &mut delay_us)?;
        let mw = ina3221_channel_mw(shunt, bus, shunt_mohm[i]);
        ch_mw[i] = mw;
        total_mw = total_mw.saturating_add(mw);
    }
    Ok(Ina3221Reading {
        mfg_id,
        die_id,
        ch_mw,
        total_mw,
    })
}

/// Converts INA3221 raw shunt/bus registers to channel power in milliwatts.
///
/// - Shunt register: signed 13-bit in bits `[15:3]`, LSB = `40 uV`.
/// - Bus register: unsigned 13-bit in bits `[15:3]`, LSB = `8 mV`.
/// - `shunt_mohm`: shunt resistance in milliohms (e.g., `5` for 5 mOhm).
pub const fn ina3221_channel_mw(shunt_raw: u16, bus_raw: u16, shunt_mohm: u32) -> u32 {
    if shunt_mohm == 0 {
        return 0;
    }
    let shunt_signed = (shunt_raw as i16) >> 3;
    if shunt_signed <= 0 {
        return 0;
    }
    let shunt_uv = (shunt_signed as u64) * 40;
    let bus_mv = ((bus_raw >> 3) as u64) * 8;
    // I (mA) = V_shunt (uV) / R_shunt (mOhm); P (mW) = V_bus (mV) * I (mA) / 1000.
    let current_ma = shunt_uv / (shunt_mohm as u64);
    ((bus_mv * current_ma) / 1_000) as u32
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use nv_rs_abi::NvStatus;
    use std::collections::BTreeMap;

    struct MockRegs {
        map: BTreeMap<u32, u32>,
    }

    impl RegisterIo for MockRegs {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            Ok(*self.map.get(&offset).unwrap_or(&0))
        }
        fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
            self.map.insert(offset, value);
            Ok(())
        }
    }

    #[test]
    fn port_register_offsets_match_580_178_04() {
        assert_eq!(port_reg(0, OFF_CNTL), Some(0x0000_d000));
        assert_eq!(port_reg(0, OFF_OVERRIDE), Some(0x0000_d014));
        assert_eq!(port_reg(2, OFF_ADDR), Some(0x0000_d044));
        assert_eq!(port_reg(2, OFF_OVERRIDE), Some(0x0000_d054));
        assert_eq!(port_reg(10, OFF_CNTL), None);
    }

    #[test]
    fn pg500_pad_combined_read_sends_register_and_decodes_both_bytes() {
        struct InaBus {
            outputs: u32,
            phase: u8,
            pulse: usize,
            byte: u8,
            addresses: [u8; 3],
            stops: u8,
        }
        impl RegisterIo for InaBus {
            fn read32(&mut self, at: u32) -> Result<u32, nv_rs_abi::NvStatus> {
                if at == 0xd7a8 {
                    return Ok(0xff);
                }
                if at == 0xd040 {
                    return Ok(0);
                }
                assert_eq!(at, 0xd054);
                let mut v = self.outputs & !OVERRIDE_IDLE_HIGH;
                if v & OVERRIDE_SIGNALS_ENABLE == 0 {
                    return Ok(v | OVERRIDE_IDLE_HIGH);
                }
                if v & OVERRIDE_SCL_OUT != 0 {
                    v |= OVERRIDE_SCL_IN;
                }
                let slave_released = match (self.phase, self.pulse) {
                    (1, 9 | 18) | (2, 9) => false,
                    (2, 10..=17) => (0x54 >> (17 - self.pulse)) & 1 != 0,
                    (2, 19..=26) => (0x49 >> (26 - self.pulse)) & 1 != 0,
                    _ => true,
                };
                if slave_released && v & OVERRIDE_SDA_OUT != 0 {
                    v |= OVERRIDE_SDA_IN;
                }
                Ok(v)
            }
            fn write32(&mut self, _: u32, v: u32) -> Result<(), nv_rs_abi::NvStatus> {
                let old = self.outputs & 3;
                let new = v & 3;
                self.outputs = v;
                if v & OVERRIDE_SIGNALS_ENABLE == 0 {
                    return Ok(());
                }
                if old == 3 && new == 1 {
                    self.phase += 1;
                    self.pulse = 0;
                    self.byte = 0;
                }
                if old == 1 && new == 3 {
                    self.stops += 1;
                }
                if old & 1 == 0 && new & 1 != 0 && self.phase != 0 {
                    self.pulse += 1;
                    if self.phase == 1 || self.pulse <= 8 {
                        if self.pulse % 9 != 0 {
                            self.byte = (self.byte << 1) | ((new >> 1) as u8);
                        }
                        match (self.phase, self.pulse) {
                            (1, 8) => self.addresses[0] = self.byte,
                            (1, 17) => self.addresses[1] = self.byte,
                            (2, 8) => self.addresses[2] = self.byte,
                            _ => {}
                        }
                    }
                    if self.phase == 2 && self.pulse == 18 {
                        assert_eq!(new & 2, 0);
                    }
                    if self.phase == 2 && self.pulse == 27 {
                        assert_ne!(new & 2, 0);
                    }
                }
                Ok(())
            }
        }
        let mut bus = InaBus {
            outputs: 0x800,
            phase: 0,
            pulse: 0,
            byte: 0,
            addresses: [0; 3],
            stops: 0,
        };
        assert_eq!(pg500_read_reg(&mut bus, 2, 0x40, 0xfe, |_| {}), Ok(0x5449));
        assert_eq!(bus.addresses, [0x80, 0xfe, 0x81]);
        assert_eq!(bus.stops, 1);
        assert_eq!(bus.outputs & !OVERRIDE_IDLE_HIGH, 0x800);
    }

    #[test]
    fn pg500_does_not_take_owned_port_and_restores_original_pad_after_nack() {
        struct Port {
            pad: u32,
            writes: usize,
        }
        impl RegisterIo for Port {
            fn read32(&mut self, at: u32) -> Result<u32, nv_rs_abi::NvStatus> {
                match at {
                    0xd7a8 => Ok(0xff),
                    0xd040 => Ok(0),
                    0xd054 => Ok(self.pad | OVERRIDE_IDLE_HIGH),
                    _ => panic!("wrong port"),
                }
            }
            fn write32(&mut self, at: u32, v: u32) -> Result<(), nv_rs_abi::NvStatus> {
                assert_eq!(at, 0xd054);
                assert_eq!(v & 0x800, 0x800);
                self.pad = v;
                self.writes += 1;
                Ok(())
            }
        }
        let mut bus = Port {
            pad: 0x800 | OVERRIDE_PMU,
            writes: 0,
        };
        assert_eq!(
            pg500_read_reg(&mut bus, 2, 0x40, 0xfe, |_| {}),
            Err((ProbeStage::Acquire, I2cError::BusBusy))
        );
        assert_eq!(bus.writes, 0);
        bus.pad = 0x800 | OVERRIDE_IDLE_HIGH;
        assert_eq!(
            pg500_read_reg(&mut bus, 2, 0x40, 0xfe, |_| {}),
            Err((ProbeStage::AddressWrite, I2cError::NoAck))
        );
        assert_eq!(bus.pad, 0x800 | OVERRIDE_IDLE_HIGH);
        assert!(bus.writes > 2);
    }

    #[test]
    fn pg500_pmu_register_read_matches_rm_and_signed_firmware() {
        let rpc = pg500_pmu_read_request(0x40, 6).unwrap();
        assert_eq!(rpc[..16], [0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(
            rpc[16..],
            [0x80, 0, 2, 0, 0x2f, 0x2c, 0, 0, 6, 0, 0, 0, 0, 0, 0, 0]
        );
        assert_eq!(pg500_pmu_read_request(0x41, 0xfe).unwrap()[16], 0x82);
        assert!(pg500_pmu_read_request(0x42, 0xfe).is_none());
        assert!(pg500_pmu_read_request(0x40, 0x12).is_none());
    }

    #[test]
    fn pg500_rejects_locked_or_silently_dropped_pad_writes_before_start() {
        struct LockedPort(u32, usize);
        impl RegisterIo for LockedPort {
            fn read32(&mut self, offset: u32) -> Result<u32, nv_rs_abi::NvStatus> {
                Ok(match offset {
                    0xd7a8 => self.0,
                    0xd040 => 0,
                    0xd054 => 0x33,
                    _ => panic!("unexpected register"),
                })
            }
            fn write32(&mut self, offset: u32, value: u32) -> Result<(), nv_rs_abi::NvStatus> {
                assert_eq!(offset, 0xd054);
                assert_eq!(value, [0x37, 0x33][self.1]);
                self.1 += 1;
                Ok(())
            }
        }
        for (mask, writes) in [(0xcf, 0), (0xff, 2)] {
            let mut bus = LockedPort(mask, 0);
            assert_eq!(
                pg500_read_reg(&mut bus, 2, 0x40, 0xfe, |_| {}),
                Err((ProbeStage::Acquire, I2cError::PrivLocked))
            );
            assert_eq!(bus.1, writes);
        }
        assert_eq!(
            pg500_read_reg(&mut LockedPort(u32::MAX, 0), 2, 0x40, 0xfe, |_| {}),
            Err((ProbeStage::Validate, I2cError::BusError))
        );
    }

    #[test]
    fn i2c_read_reg16_be_decodes_msb_first() {
        let mut regs = MockRegs {
            map: BTreeMap::new(),
        };
        // Port 2 DATA returns 0x0000_3412 -> byte0=0x12 (MSB), byte1=0x34 (LSB) -> 0x1234.
        regs.map.insert(0x0000_d04c, 0x0000_3412);
        let val = i2c_read_reg16_be(&mut regs, 2, 0x40, 0x01, |_| {}).unwrap();
        assert_eq!(val, 0x1234);
        assert_eq!(regs.map[&0x0000_d044], 0x40 | (1 << 11));
    }

    #[test]
    fn ina3221_power_math() {
        // Shunt = 1000 * 40 uV = 40 mV across 5 mOhm -> 8000 mA = 8 A.
        // Bus = 1500 * 8 mV = 12,000 mV = 12 V -> 96 W = 96,000 mW.
        let shunt_raw = (1000u16) << 3;
        let bus_raw = (1500u16) << 3;
        assert_eq!(ina3221_channel_mw(shunt_raw, bus_raw, 5), 96_000);
    }
}
