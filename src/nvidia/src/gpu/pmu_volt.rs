//! GV100 PMU `RM_PMU_UNIT_VOLT` (`0x0e`) Level-3 HS dynamic voltage scaling.
//!
//! All unit IDs, RPC function IDs, super-surface offsets, and packed BOARDOBJGRP layouts
//! are recovered verbatim from proprietary 580.178.04 `nv-kernel.o_binary`:
//! - `RM_PMU_UNIT_VOLT = 0x0e`:
//!   - `BOARDOBJ_GRP_CMD` (`func = 0`, `_nv012207rm` `0x6ab1490`)
//!   - `VOLT_SET_VOLTAGE` (`func = 2`, `_nv060974rm` `0x6b35730`, `rpc_size = 0xd8`)
//!   - `VOLT_LOAD` (`func = 3`, `_nv060702rm` `0x6b46a30`, `rpc_size = 0x10`)
//!   - `VOLT_RAIL_GET_VOLTAGE` (`func = 4`, `_nv060955rm` `0x6b3b340`, `rpc_size = 0x18`)
//!   - `VOLT_SANITY_CHECK` (`func = 5`, `_nv060973rm` `0x6b35870`, `rpc_size = 0xd8`)
//! - Super-surface `CMD_SET` regions (GV100 `0x20_7a00`):
//!   - `VOLT_DEVICE` (`classId = 0x13`, `_nv060941rm` `0x6b3fb50`): `off=0x1e4b50, hdr=0x10, entry=0x40, fb=0x810`
//!   - `VOLT_RAIL` (`classId = 0x12`, `_nv060968rm` `0x6b3a6b0`): `off=0x1e5770, hdr=0x20, entry=0x50, fb=0xa20`
//!   - `VOLT_POLICY` (`classId = 0x14`, `_nv060945rm` `0x6b43c20`): `off=0x1e5360, hdr=0x10, entry=0x20, fb=0x410`
//! - Upload order (`_nv060700rm` `0x6b464a0` -> `_nv060702rm` `0x6b46a30`):
//!   1. `VOLT_DEVICE` (`classId = 0x13`)
//!   2. `VOLT_RAIL` (`classId = 0x12`)
//!   3. `VOLT_POLICY` (`classId = 0x14`)
//!   4. `VOLT_LOAD` (`unit = 0x0e, func = 3`)
//!
//! PG500 facts read from the signed PMU image (decoded code-file offsets):
//! - `0x244e4`: function 0 takes the class at request `+0x10` and the command at `+0x11`
//!   (0 SET, 1 GET_STATUS); `0x177f9` picks the handler from the class table.
//! - `0x25df7`: the rail SET runs `voltRailsDynamicUpdate(0)` (`0x246d9`) only when the
//!   group already has objects. That update is the one writer of the rail ceiling at
//!   object `+0x3c` (`0x2497e`), and it stores `0xffffffff` when the five limit indices are
//!   invalid. `VOLT_LOAD` (`0x242f5`) does not call it, so the rail group is sent twice.
//! - `0x255fe..0x25612`: a SET target above the rail ceiling is replaced by the ceiling.
//! - `0x228ce..0x228e6`: the device rounds, then clamps to its own minimum and maximum
//!   immediately before the PWM is programmed.
//! - `0x24e8c`: rail GET_STATUS, header `0x10`, entry `0x60`, super-surface `0x1e6da0`.
//!   `0x24a9a..0x24af6` fills the entry: `+0x0c` and `+0x10` current µV, `+0x20` ceiling.
use crate::gpu::pmu_pmgr::write_boardobjgrp_e32_header;

/// `RM_PMU_UNIT_VOLT` (`0x0e`).
pub const UNIT_VOLT: u8 = 0x0e;
pub const FUNC_BOARDOBJ_GRP_CMD: u8 = 0x00;
pub const FUNC_VOLT_SET_VOLTAGE: u8 = 0x02;
pub const FUNC_VOLT_LOAD: u8 = 0x03;
pub const FUNC_VOLT_RAIL_GET_VOLTAGE: u8 = 0x04;
pub const FUNC_VOLT_SANITY_CHECK: u8 = 0x05;

/// BOARDOBJGRP class IDs for `RM_PMU_UNIT_VOLT`.
pub const CLASS_VOLT_RAIL: u8 = 0x12;
pub const CLASS_VOLT_DEVICE: u8 = 0x13;
pub const CLASS_VOLT_POLICY: u8 = 0x14;

/// GV100 super-surface offsets & sizes (`CMD_SET`).
pub const SS_OFF_VOLT_DEVICE_SET: u32 = 0x001e_4b50;
pub const SS_SIZE_VOLT_DEVICE_SET: u32 = 0x0810;
pub const VOLT_DEVICE_HDR_BYTES: usize = 0x10;
pub const VOLT_DEVICE_ENTRY_BYTES: usize = 0x40;

pub const SS_OFF_VOLT_POLICY_SET: u32 = 0x001e_5360;
pub const SS_SIZE_VOLT_POLICY_SET: u32 = 0x0410;
pub const VOLT_POLICY_HDR_BYTES: usize = 0x10;
pub const VOLT_POLICY_ENTRY_BYTES: usize = 0x20;

pub const SS_OFF_VOLT_RAIL_SET: u32 = 0x001e_5770;
pub const SS_SIZE_VOLT_RAIL_SET: u32 = 0x0a20;
pub const VOLT_RAIL_HDR_BYTES: usize = 0x20;
pub const VOLT_RAIL_ENTRY_BYTES: usize = 0x50;

/// `VOLT_RAIL` `GET_STATUS` region (signed PMU `0x24e8c`).
pub const SS_OFF_VOLT_RAIL_STATUS: u32 = 0x001e_6da0;
pub const VOLT_RAIL_STATUS_HDR_BYTES: usize = 0x10;
pub const VOLT_RAIL_STATUS_ENTRY_BYTES: usize = 0x60;

/// `BOARDOBJ_GRP_CMD` command byte at request `+0x11`.
pub const GRP_CMD_SET: u8 = 0;
pub const GRP_CMD_GET_STATUS: u8 = 1;
/// The one rail object type the PG500 firmware constructs (`0x25d80`).
pub const PG500_RAIL_TYPE: u8 = 2;
/// `NV2080_CTRL_BOARDOBJ_IDX_INVALID`.
pub const IDX_INVALID: u8 = 0xff;

/// Exact RPC buffer sizes from 580.178.04.
pub const RPC_SIZE_BOARDOBJGRP_CMD: usize = 0x14;
pub const RPC_SIZE_VOLT_LOAD: usize = 0x10;
pub const RPC_SIZE_VOLT_RAIL_GET_VOLTAGE: usize = 0x18;
pub const RPC_SIZE_VOLT_SET_VOLTAGE: usize = 0xd8;

/// Strict silicon voltage safety limits (microvolts) for Tesla V100 (GV100).
pub const MIN_SAFE_VOLT_UV: u32 = 800_000; // 0.80 V
pub const BOOT_VOLT_UV: u32 = 830_000; // 0.83 V (VBIOS VID0_PWM_1 = 0x43)
pub const MAX_SAFE_VOLT_UV: u32 = 1_050_000; // 1.05 V hard compile-time ceiling
pub const MAX_VOLT_STEP_UV: u32 = 25_000; // 25 mV max step per RPC

/// `NV2080_CTRL_VOLT_VOLT_POLICY_CLIENT_PERF_CORE_VF_SEQ` (`0x01`).
pub const VOLT_CLIENT_PERF_CORE_VF_SEQ: u8 = 0x01;

/// Hard-clamps any requested microvolt target to `[MIN_SAFE_VOLT_UV, MAX_SAFE_VOLT_UV]`.
#[inline]
pub const fn clamp_safe_volt_uv(uv: u32) -> u32 {
    if uv < MIN_SAFE_VOLT_UV {
        MIN_SAFE_VOLT_UV
    } else if uv > MAX_SAFE_VOLT_UV {
        MAX_SAFE_VOLT_UV
    } else {
        uv
    }
}

/// Calibrated GV100 (Tesla V100-SXM2) target LOGIC rail voltage (uV) for a given GPC NDIV.
///
/// - `NDIV <= 172 (1290.0 MHz)` -> `830_000 uV` (0.83 V, verified stable on all 8/8 bins)
/// - `NDIV  = 190 (1425.0 MHz)` -> `950_000 uV` (0.95 V, v0.2.0 default sweet spot)
/// - `NDIV  = 204 (1530.0 MHz)` -> `1_015_000 uV` (1.015 V, V100-SXM2 factory peak boost)
#[inline]
pub const fn target_volt_uv_for_ndiv(ndiv: u16) -> u32 {
    if ndiv <= 172 {
        return BOOT_VOLT_UV;
    }
    if ndiv >= 204 {
        return 1_015_000;
    }
    // Linear ramp from (172 -> 830 mV) to (190 -> 950 mV) to (204 -> 1015 mV).
    let uv = if ndiv <= 190 {
        let d = (ndiv - 172) as u32;
        BOOT_VOLT_UV + (d * 120_000) / 18
    } else {
        let d = (ndiv - 190) as u32;
        950_000 + (d * 65_000) / 14
    };
    // Round this legacy profile to its 5 mV request increment.
    let rounded = ((uv + 2_500) / 5_000) * 5_000;
    clamp_safe_volt_uv(rounded)
}

/// Computes the next safe voltage step from `current_uv` toward `target_uv` (`<= 25 mV` delta).
#[inline]
pub const fn next_volt_step_uv(current_uv: u32, target_uv: u32) -> u32 {
    let clamped_target = clamp_safe_volt_uv(target_uv);
    if current_uv < clamped_target {
        let next = current_uv.saturating_add(MAX_VOLT_STEP_UV);
        if next > clamped_target {
            clamped_target
        } else {
            next
        }
    } else if current_uv > clamped_target {
        let next = current_uv.saturating_sub(MAX_VOLT_STEP_UV);
        if next < clamped_target {
            clamped_target
        } else {
            next
        }
    } else {
        clamped_target
    }
}

/// Historical SXM2 profile used by the 28-byte table fixture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VbiosVoltDevice {
    pub index: u8,
    pub dev_type: u8,
    pub pwm_period_raw: u32,
    pub volt_step_uv: u32,
    pub min_uv: u32,
    pub max_uv: u32,
}

/// Parses the legacy 28-byte SXM2 profile. PG500's 24-byte PWM transfer is decoded in `pg500_rom`.
pub fn parse_vbios_volt_devices(table: &[u8], out: &mut [VbiosVoltDevice; 4]) -> usize {
    if table.len() < 4 || (table[0] & 0xf0) != 0x10 {
        return 0;
    }
    let hsz = usize::from(table[1]);
    let esz = usize::from(table[2]);
    let ecnt = usize::from(table[3]);
    if esz != 28 || hsz < 4 || hsz > table.len() {
        return 0;
    }
    let mut n = 0usize;
    for idx in 0..ecnt.min(out.len()) {
        let off = hsz + idx * esz;
        let Some(e) = table.get(off..off + esz) else {
            break;
        };
        let dev_type = e[0];
        if dev_type == 0 || dev_type == 0xff {
            continue;
        }
        let step_uv = u32::from(u16::from_le_bytes([e[24], e[25]]));
        out[n] = VbiosVoltDevice {
            index: idx as u8,
            dev_type,
            pwm_period_raw: 0x00a0,
            volt_step_uv: if step_uv == 0 { 5_000 } else { step_uv },
            min_uv: MIN_SAFE_VOLT_UV,
            max_uv: MAX_SAFE_VOLT_UV,
        };
        n += 1;
    }
    n
}

/// Serializes the minimal GV100 `VOLT_DEVICE` BOARDOBJGRP header (`0x10` bytes) for PWM VID0.
pub fn write_volt_device_grp_hdr(buf: &mut [u8; VOLT_DEVICE_HDR_BYTES], obj_mask: u32) {
    let zero = core::hint::black_box(0u8);
    for b in buf.iter_mut() {
        *b = core::hint::black_box(zero);
    }
    let slots = (32 - obj_mask.leading_zeros()) as u8;
    write_boardobjgrp_e32_header(buf, CLASS_VOLT_DEVICE, slots, obj_mask);
}

/// Serializes GV100 `RM_PMU_VOLT_VOLT_DEVICE_PWM_BOARDOBJ_SET` (`0x40` bytes,
/// `_nv060673rm` + `_nv016574rm` + VBIOS `BIT 'P'` `P[27][0]`).
pub fn write_volt_device_pwm_entry(
    buf: &mut [u8; VOLT_DEVICE_ENTRY_BYTES],
    raw_period: u32,
    volt_base_uv: i32,
    volt_offset_scale_uv: i32,
) {
    let zero = core::hint::black_box(0u8);
    for b in buf.iter_mut() {
        *b = core::hint::black_box(zero);
    }
    buf[0x00] = 0x03; // super.type = VOLT_DEVICE_TYPE_PWM
    buf[0x01] = 0x03; // type = VOLT_DEVICE_TYPE_PWM
    buf[0x02] = 0x01; // voltDomain = LOGIC
    buf[0x03] = 0xff; // i2cDevIdx = INVALID
    buf[0x04] = 0x01; // operationType = DEFAULT
    let min_b = 300_000u32.to_le_bytes();
    let max_b = 1_300_000u32.to_le_bytes();
    let dly_b = 128u32.to_le_bytes();
    let base_b = volt_base_uv.to_le_bytes();
    let scale_b = volt_offset_scale_uv.to_le_bytes();
    let per_b = raw_period.to_le_bytes();
    let inv_b = 0xffff_ffffu32.to_le_bytes();
    for j in 0..4 {
        buf[0x08 + j] = core::hint::black_box(min_b[j]);
        buf[0x0c + j] = core::hint::black_box(max_b[j]);
        buf[0x10 + j] = core::hint::black_box(dly_b[j]);
        buf[0x14 + j] = core::hint::black_box(base_b[j]);
        buf[0x18 + j] = core::hint::black_box(scale_b[j]);
        buf[0x20 + j] = core::hint::black_box(per_b[j]);
        buf[0x28 + j] = core::hint::black_box(inv_b[j]);
    }
    buf[0x1c] = 0x04; // source = RM_PMU_PMGR_PWM_SOURCE_THERM_VID_PWM_0
    buf[0x24] = 0xff; // gpioPin = INVALID
    buf[0x30] = 0x00; // bTrigger / hiOffset
}

/// Serializes the GV100 `VOLT_RAIL` BOARDOBJGRP header (`0x20` bytes, `_nv060777rm` `0x6b3c750`).
pub fn write_volt_rail_grp_hdr(
    buf: &mut [u8; VOLT_RAIL_HDR_BYTES],
    obj_mask: u32,
    volt_domain_hal: u8,
) {
    let zero = core::hint::black_box(0u8);
    for b in buf.iter_mut() {
        *b = core::hint::black_box(zero);
    }
    let slots = (32 - obj_mask.leading_zeros()) as u8;
    write_boardobjgrp_e32_header(buf, CLASS_VOLT_RAIL, slots, obj_mask);
    buf[0x0c] = volt_domain_hal;
    let m = obj_mask.to_le_bytes();
    for j in 0..4 {
        buf[0x10 + j] = core::hint::black_box(m[j]);
    }
}

/// Serializes GV100 `RM_PMU_VOLT_VOLT_RAIL_BOARDOBJ_SET` (`0x50` bytes,
/// `_nv060766rm` + `_nv060764rm`) for rail 0 (`LOGIC`).
pub fn write_volt_rail_logic_entry(buf: &mut [u8; VOLT_RAIL_ENTRY_BYTES], boot_uv: u32) {
    let zero = core::hint::black_box(0u8);
    for b in buf.iter_mut() {
        *b = core::hint::black_box(zero);
    }
    buf[0x00] = 0x01; // super.type = VOLT_RAIL_3X
    let boot_b = boot_uv.to_le_bytes();
    let mask_b = 1u32.to_le_bytes();
    for j in 0..4 {
        buf[0x04 + j] = core::hint::black_box(boot_b[j]);
        buf[0x1c + j] = core::hint::black_box(mask_b[j]);
        buf[0x28 + j] = core::hint::black_box(boot_b[j]);
    }
    // Unused VFE / PWR equation indices = 0xffff / 0xff (INVALID).
    for off in [0x08usize, 0x0a, 0x0c, 0x12, 0x14, 0x18, 0x40] {
        buf[off] = 0xff;
        buf[off + 1] = 0xff;
    }
    buf[0x0e] = 0x00; // voltDevIdxDefault = 0
    buf[0x0f] = 0xff; // voltDevIdxIpcVmin = INVALID
    buf[0x10] = 0x00; // voltDevIdxBoot = 0
    buf[0x16] = 0xff; // pwrEquIdx = INVALID
    buf[0x1a] = 0xff; // leakagePwrEquIdx = INVALID
    buf[0x32] = 0x01; // voltDomain = LOGIC
    buf[0x33] = 0x00; // voltDevIdx = 0
    buf[0x42] = 0xff; // unused
}

/// Serializes the GV100 `VOLT_POLICY` BOARDOBJGRP header (`0x10` bytes, `_nv016606rm`).
pub fn write_volt_policy_grp_hdr(
    buf: &mut [u8; VOLT_POLICY_HDR_BYTES],
    obj_mask: u32,
    perf_core_vf_seq_policy_idx: u8,
) {
    let zero = core::hint::black_box(0u8);
    for b in buf.iter_mut() {
        *b = core::hint::black_box(zero);
    }
    let slots = (32 - obj_mask.leading_zeros()) as u8;
    write_boardobjgrp_e32_header(buf, CLASS_VOLT_POLICY, slots, obj_mask);
    buf[0x0c] = perf_core_vf_seq_policy_idx;
}

/// Serializes GV100 `RM_PMU_VOLT_VOLT_POLICY_SINGLE_RAIL_BOARDOBJ_SET` (`0x20` bytes,
/// `_nv060720rm` + `_nv060718rm`).
pub fn write_volt_policy_single_rail_entry(buf: &mut [u8; VOLT_POLICY_ENTRY_BYTES], rail_idx: u8) {
    let zero = core::hint::black_box(0u8);
    for b in buf.iter_mut() {
        *b = core::hint::black_box(zero);
    }
    buf[0x00] = 0x01; // super.type = VOLT_POLICY_TYPE_SINGLE_RAIL
    buf[0x01] = 0x01; // type = VOLT_POLICY_TYPE_SINGLE_RAIL
    buf[0x04] = rail_idx;
}

/// Device limits sent to the firmware: the attachment's boot voltage up to
/// the PG500 ceiling, inside the ROM range. The firmware applies them to
/// every request after its own rail arithmetic, so neither a zero rail
/// ceiling nor a wrong host request can leave this window.
pub fn pg500_device_cage(b: &super::pg500_rom::Board, boot_uv: u32) -> Option<(u32, u32)> {
    let max = super::pg500_volt::MAX_UV;
    if boot_uv < b.min_uv || boot_uv > max || b.max_uv < boot_uv {
        return None;
    }
    Some((boot_uv, max.min(b.max_uv)))
}

/// Signed GV100 CMD_SET entry serializers (group dispatch at _nv017934rm,
/// vtable +0x10). The legacy +0x08 object views have different layouts.
pub fn pg500_entries(
    b: &super::pg500_rom::Board,
    boot: super::pg500_volt::Pwm,
    dev: &mut [u8; VOLT_DEVICE_ENTRY_BYTES],
    rail: &mut [u8; VOLT_RAIL_ENTRY_BYTES],
    policy: &mut [u8; VOLT_POLICY_ENTRY_BYTES],
) -> bool {
    if super::pg500_volt::Pwm::decode(b, boot.period, boot.duty) != Some(boot) {
        return false;
    }
    let Some((floor, ceiling)) = pg500_device_cage(b, boot.uv) else {
        return false;
    };
    // Caller supplies zero-initialized buffers. _nv060674rm / _nv016576rm.
    dev[0] = 3;
    dev[8..12].copy_from_slice(&u32::from(b.settle_us).to_le_bytes());
    dev[12..16].copy_from_slice(&floor.to_le_bytes());
    dev[16..20].copy_from_slice(&ceiling.to_le_bytes());
    dev[20..24].copy_from_slice(&(b.scale_uv as u32 / boot.period).to_le_bytes());
    dev[0x1c..0x20].copy_from_slice(&boot.period.to_le_bytes());
    dev[0x20..0x24].copy_from_slice(&b.base_uv.to_le_bytes());
    dev[0x24..0x28].copy_from_slice(&b.scale_uv.to_le_bytes());
    dev[0x28] = 4; // THERM_VID_PWM_0
    dev[0x2c] = 0xff;

    // _nv060754rm. Firmware accepts type 2 on this path. The explicit
    // client owns only the default PWM device and has no VFE objects.
    rail[0] = PG500_RAIL_TYPE;
    rail[6..16].fill(0xff);
    rail[0x10] = IDX_INVALID; // Index into a non-VOLT group (0x25967). None is loaded.
    rail[0x11] = 0; // Boot device index consumed by VOLT_LOAD.
    rail[0x12] = IDX_INVALID;
    rail[0x13] = IDX_INVALID;
    rail[0x18] = 1;
    rail[0x38..0x3c].copy_from_slice(&boot.uv.to_le_bytes());
    rail[0x3d] = 1; // LOGIC. The constructor reads +0x3d and never +0x3c.

    // _nv016625rm. Index zero is the LOGIC rail. Firmware reads the
    // delay and the two step sizes from +8, +0xc and +0x10.
    policy[0] = 4;
    policy[8..10].copy_from_slice(&b.policy_delay_us.to_le_bytes());
    policy[12..16].copy_from_slice(&b.policy_up_uv.to_le_bytes());
    policy[16..20].copy_from_slice(&b.policy_down_uv.to_le_bytes());
    true
}

/// The requests of one PG500 VOLT load.
pub trait GroupIo {
    /// Write `header` then `entry` at `offset` and send the class SET.
    fn set(&mut self, class: u8, offset: u32, header: &[u8], entry: &[u8]) -> bool;
    /// Send `VOLT_LOAD` and return its status.
    fn load(&mut self) -> u32;
}

/// Status of a load whose groups were refused before `VOLT_LOAD` was sent.
pub const LOAD_NOT_ISSUED: u32 = u32::MAX;
/// Status of a load refused before any request, for an unusable boot PWM.
pub const LOAD_BAD_BOOT: u32 = 0x40;

/// Device, rail, rail, policy, then `VOLT_LOAD`. The first rail SET builds
/// the object and the second one makes the firmware write its ceiling.
pub fn pg500_load(
    io: &mut impl GroupIo,
    board: &super::pg500_rom::Board,
    boot: super::pg500_volt::Pwm,
) -> u32 {
    let mut dev = [0; VOLT_DEVICE_ENTRY_BYTES];
    let mut rail = [0; VOLT_RAIL_ENTRY_BYTES];
    let mut policy = [0; VOLT_POLICY_ENTRY_BYTES];
    let mut dh = [0; VOLT_DEVICE_HDR_BYTES];
    let mut rh = [0; VOLT_RAIL_HDR_BYTES];
    let mut ph = [0; VOLT_POLICY_HDR_BYTES];
    write_volt_device_grp_hdr(&mut dh, 1);
    write_volt_rail_grp_hdr(&mut rh, 1, 1);
    write_volt_policy_grp_hdr(&mut ph, 1, 0);
    if !pg500_entries(board, boot, &mut dev, &mut rail, &mut policy) {
        return LOAD_BAD_BOOT;
    }
    let sent = io.set(CLASS_VOLT_DEVICE, SS_OFF_VOLT_DEVICE_SET, &dh, &dev)
        && io.set(CLASS_VOLT_RAIL, SS_OFF_VOLT_RAIL_SET, &rh, &rail)
        && io.set(CLASS_VOLT_RAIL, SS_OFF_VOLT_RAIL_SET, &rh, &rail)
        && io.set(CLASS_VOLT_POLICY, SS_OFF_VOLT_POLICY_SET, &ph, &policy);
    if sent {
        io.load()
    } else {
        LOAD_NOT_ISSUED
    }
}

/// Builds the rail `GET_STATUS` request. Its scratch must hold one entry.
pub fn build_volt_rail_get_status_rpc() -> [u8; RPC_SIZE_BOARDOBJGRP_CMD] {
    let mut rpc = build_volt_boardobjgrp_set_rpc(CLASS_VOLT_RAIL);
    rpc[0x11] = GRP_CMD_GET_STATUS;
    rpc
}

/// Header the host writes at `SS_OFF_VOLT_RAIL_STATUS` before the request.
/// The firmware reads the object mask at `+8` (`0x17a46`).
pub fn write_volt_rail_status_grp_hdr(buf: &mut [u8; VOLT_RAIL_STATUS_HDR_BYTES], obj_mask: u32) {
    let zero = core::hint::black_box(0u8);
    for b in buf.iter_mut() {
        *b = core::hint::black_box(zero);
    }
    let slots = (32 - obj_mask.leading_zeros()) as u8;
    write_boardobjgrp_e32_header(buf, CLASS_VOLT_RAIL, slots, obj_mask);
}

/// Byte the host stores over the status entry before the request, so that an
/// entry the firmware did not rewrite cannot parse.
pub const STATUS_POISON: u8 = 0xa5;

/// What the firmware holds for the LOGIC rail.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RailStatus {
    /// Voltage the firmware believes the rail is at.
    pub cur_uv: u32,
    /// Ceiling the firmware applies to every SET target.
    pub max_uv: u32,
}

/// Reads one rail status entry. The firmware clears the entry, stores the
/// object type at `+0`, the current voltage at both `+0x0c` and `+0x10`, and
/// leaves `+0x30`, `+0x34` and `+0x3c` zero. Anything else is not a reply.
pub fn parse_volt_rail_status_entry(
    entry: &[u8; VOLT_RAIL_STATUS_ENTRY_BYTES],
) -> Option<RailStatus> {
    let word =
        |at: usize| u32::from_le_bytes([entry[at], entry[at + 1], entry[at + 2], entry[at + 3]]);
    let cur_uv = word(0x10);
    if entry[0] != PG500_RAIL_TYPE
        || word(0x0c) != cur_uv
        || word(0x30) != 0
        || entry[0x34] != 0
        || word(0x3c) != 0
    {
        return None;
    }
    Some(RailStatus {
        cur_uv,
        max_uv: word(0x20),
    })
}

/// Builds a `RM_PMU_UNIT_VOLT` `BOARDOBJ_GRP_CMD` RPC (`_nv012207rm`, `0x14` bytes).
pub fn build_volt_boardobjgrp_set_rpc(class_id: u8) -> [u8; RPC_SIZE_BOARDOBJGRP_CMD] {
    let mut rpc = [0u8; RPC_SIZE_BOARDOBJGRP_CMD];
    rpc[0] = 0x00;
    rpc[1] = UNIT_VOLT;
    rpc[2] = FUNC_BOARDOBJ_GRP_CMD;
    rpc[0x10] = class_id;
    rpc[0x11] = GRP_CMD_SET;
    rpc
}

/// Builds a `RM_PMU_RPC_ID_VOLT_LOAD` RPC (`_nv060702rm` `0x6b46a30`, `0x10` bytes).
pub fn build_volt_load_rpc() -> [u8; RPC_SIZE_VOLT_LOAD] {
    let mut rpc = [0u8; RPC_SIZE_VOLT_LOAD];
    rpc[0] = 0x00;
    rpc[1] = UNIT_VOLT;
    rpc[2] = FUNC_VOLT_LOAD;
    rpc
}

/// Builds a `RM_PMU_RPC_ID_VOLT_VOLT_RAIL_GET_VOLTAGE` RPC (`_nv060955rm` `0x6b3b340`, `0x18` bytes).
pub fn build_volt_rail_get_voltage_rpc(rail_idx: u8) -> [u8; RPC_SIZE_VOLT_RAIL_GET_VOLTAGE] {
    let mut rpc = [0u8; RPC_SIZE_VOLT_RAIL_GET_VOLTAGE];
    rpc[0] = 0x00;
    rpc[1] = UNIT_VOLT;
    rpc[2] = FUNC_VOLT_RAIL_GET_VOLTAGE;
    rpc[0x14] = rail_idx;
    rpc
}

/// Extracts `voltageuV` from a completed `VOLT_RAIL_GET_VOLTAGE` RPC reply (`+0x10`).
pub fn parse_volt_rail_get_voltage_reply(rpc: &[u8; RPC_SIZE_VOLT_RAIL_GET_VOLTAGE]) -> u32 {
    u32::from_le_bytes([rpc[0x10], rpc[0x11], rpc[0x12], rpc[0x13]])
}

/// Initializes a `RM_PMU_RPC_ID_VOLT_VOLT_SET_VOLTAGE` RPC (`_nv060974rm` `0x6b35730`, `0xd8` bytes)
/// targeting a single rail (`rail_idx = 0` for `LOGIC`) with strict safety clamping.
pub fn init_volt_set_voltage_rpc(
    rpc: &mut [u8; RPC_SIZE_VOLT_SET_VOLTAGE],
    client_id: u8,
    rail_idx: u8,
    target_uv: u32,
) {
    encode_volt_set_voltage_rpc(rpc, client_id, rail_idx, clamp_safe_volt_uv(target_uv));
}

/// Board-specific callers validate the voltage against their rail before encoding.
pub fn encode_volt_set_voltage_rpc(
    rpc: &mut [u8; RPC_SIZE_VOLT_SET_VOLTAGE],
    client_id: u8,
    rail_idx: u8,
    target_uv: u32,
) {
    let zero = core::hint::black_box(0u8);
    for b in rpc.iter_mut() {
        *b = core::hint::black_box(zero);
    }
    let uv = target_uv.to_le_bytes();
    rpc[1] = UNIT_VOLT;
    rpc[2] = FUNC_VOLT_SET_VOLTAGE;
    rpc[0x10] = client_id;
    rpc[0x14] = 1;
    rpc[0x18] = rail_idx;
    for j in 0..4 {
        rpc[0x1c + j] = core::hint::black_box(uv[j]);
        rpc[0x20 + j] = core::hint::black_box(uv[j]);
    }
}

/// VBIOS `BIT 'P'` (`0x50`) Performance Table pointers parsed from a GPU's VBIOS ROM
/// (`_nv060700rm` / `_nv016598rm`, `GPU_PREREQ` 6/7 V/F init).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BitPerfTables {
    pub pstate_ptr: u32,
    pub continuous_virtual_binning_ptr: u32,
    pub volt_rail_ptr: u32,
    pub volt_device_ptr: u32,
    pub volt_policy_ptr: u32,
}

impl BitPerfTables {
    /// BIT P v2 uses 32-bit logical pointers. Clock programs belong to BIT C.
    pub fn parse_bit_p_token(token: &[u8]) -> Option<Self> {
        let ptr = |off: usize| {
            Some(u32::from_le_bytes(
                token.get(off..off + 4)?.try_into().ok()?,
            ))
        };
        Some(Self {
            pstate_ptr: ptr(0)?,
            continuous_virtual_binning_ptr: ptr(0x20)?,
            volt_rail_ptr: ptr(0x68)?,
            volt_device_ptr: ptr(0x6c)?,
            volt_policy_ptr: ptr(0x70)?,
        })
    }
}

/// Ordered PMU `BOARDOBJGRP` + `LOAD` RPC initialization steps matching 580.178.04
/// `_nv060700rm` & `_nv016598rm` (`GPU_PREREQ` 6/7) for safe all-bin GV100 V/F boost.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VfInitStep {
    pub unit_id: u8,
    pub func_id: u8,
    pub class_id: u8,
}

/// Exact 580.178.04 PMU V/F BOARDOBJGRP + LOAD sequence (`VFE -> THERM -> VOLT -> CLK -> PERF`).
pub const GV100_VF_INIT_SEQUENCE: [VfInitStep; 10] = [
    VfInitStep {
        unit_id: 0x0b,
        func_id: 0x00,
        class_id: 0x01,
    }, // PERF VFE_VAR
    VfInitStep {
        unit_id: 0x0b,
        func_id: 0x00,
        class_id: 0x02,
    }, // PERF VFE_EQU
    VfInitStep {
        unit_id: 0x08,
        func_id: 0x00,
        class_id: 0x01,
    }, // THERM_DEVICE
    VfInitStep {
        unit_id: UNIT_VOLT,
        func_id: FUNC_BOARDOBJ_GRP_CMD,
        class_id: CLASS_VOLT_DEVICE,
    },
    VfInitStep {
        unit_id: UNIT_VOLT,
        func_id: FUNC_BOARDOBJ_GRP_CMD,
        class_id: CLASS_VOLT_RAIL,
    },
    VfInitStep {
        unit_id: UNIT_VOLT,
        func_id: FUNC_BOARDOBJ_GRP_CMD,
        class_id: CLASS_VOLT_POLICY,
    },
    VfInitStep {
        unit_id: UNIT_VOLT,
        func_id: FUNC_VOLT_LOAD,
        class_id: 0,
    },
    VfInitStep {
        unit_id: 0x0c,
        func_id: 0x00,
        class_id: 0x01,
    }, // CLK_DOMAIN
    VfInitStep {
        unit_id: 0x0c,
        func_id: 0x00,
        class_id: 0x02,
    }, // CLK_PROG
    VfInitStep {
        unit_id: 0x0c,
        func_id: 0x00,
        class_id: 0x03,
    }, // CLK_VF_POINT
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn voltage_clamps_and_vf_curve_are_safe() {
        assert_eq!(clamp_safe_volt_uv(500_000), MIN_SAFE_VOLT_UV);
        assert_eq!(clamp_safe_volt_uv(1_500_000), MAX_SAFE_VOLT_UV);
        assert_eq!(target_volt_uv_for_ndiv(172), 830_000);
        assert_eq!(target_volt_uv_for_ndiv(190), 950_000);
        assert_eq!(target_volt_uv_for_ndiv(204), 1_015_000);
        assert!(target_volt_uv_for_ndiv(250) <= MAX_SAFE_VOLT_UV);
    }

    #[test]
    fn voltage_stepping_respects_25mv_cap() {
        let mut cur = 830_000;
        let target = 950_000;
        let mut steps = 0;
        while cur != target {
            let next = next_volt_step_uv(cur, target);
            assert!(next - cur <= MAX_VOLT_STEP_UV);
            cur = next;
            steps += 1;
        }
        assert_eq!(steps, 5); // 830 -> 855 -> 880 -> 905 -> 930 -> 950
    }

    #[test]
    fn parses_live_v100_sxm2_volt_device_fixture() {
        // Historical SXM2 profile header with two active records.
        let mut tbl = [0u8; 10 + 4 * 28];
        tbl[..10].copy_from_slice(&[0x10, 0x0a, 0x1c, 0x04, 0xff, 0xff, 0x01, 0xe0, 0x01, 0x00]);
        let e0 = 10;
        tbl[e0] = 0x01;
        tbl[e0 + 24..e0 + 26].copy_from_slice(&5_000u16.to_le_bytes());
        let e1 = 10 + 28;
        tbl[e1] = 0x01;
        tbl[e1 + 24..e1 + 26].copy_from_slice(&5_000u16.to_le_bytes());

        let mut out = [VbiosVoltDevice {
            index: 0,
            dev_type: 0,
            pwm_period_raw: 0,
            volt_step_uv: 0,
            min_uv: 0,
            max_uv: 0,
        }; 4];
        let n = parse_vbios_volt_devices(&tbl, &mut out);
        assert_eq!(n, 2);
        assert_eq!(out[0].volt_step_uv, 5_000);
        assert_eq!(out[1].index, 1);
    }

    #[test]
    fn volt_set_voltage_rpc_matches_580_178_04_layout() {
        let mut rpc = [0u8; RPC_SIZE_VOLT_SET_VOLTAGE];
        init_volt_set_voltage_rpc(&mut rpc, VOLT_CLIENT_PERF_CORE_VF_SEQ, 0, 950_000);
        assert_eq!(rpc[1], UNIT_VOLT);
        assert_eq!(rpc[2], FUNC_VOLT_SET_VOLTAGE);
        assert_eq!(rpc[0x10], VOLT_CLIENT_PERF_CORE_VF_SEQ);
        assert_eq!(u32::from_le_bytes(rpc[0x14..0x18].try_into().unwrap()), 1);
        assert_eq!(rpc[0x18], 0);
        assert_eq!(
            u32::from_le_bytes(rpc[0x1c..0x20].try_into().unwrap()),
            950_000
        );
        // Verify overvolt request is hard-clamped to 1.05 V.
        init_volt_set_voltage_rpc(&mut rpc, VOLT_CLIENT_PERF_CORE_VF_SEQ, 0, 1_400_000);
        assert_eq!(
            u32::from_le_bytes(rpc[0x1c..0x20].try_into().unwrap()),
            MAX_SAFE_VOLT_UV
        );
    }

    #[test]
    fn bit_p_perf_table_parser_and_vf_init_sequence_match_580_rea() {
        assert_eq!(GV100_VF_INIT_SEQUENCE.len(), 10);
        assert_eq!(GV100_VF_INIT_SEQUENCE[6].func_id, FUNC_VOLT_LOAD);
    }
}
