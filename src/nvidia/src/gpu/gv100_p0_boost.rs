//! Clock-only GV100 P0 ramp and thermal guard. The PMU owns rail transitions.
use crate::gpu::registers::RegisterIo;

/// `NV_PMC_BOOT_0` chip-ID canary (`0x000000`).
pub const PMC_BOOT_0: u32 = 0x0000_0000;
/// Expected `NV_PMC_BOOT_0` value on GV100 (`Tesla V100`).
pub const BOOT0_GV100: u32 = 0x1400_00a1;

/// `NV_THERM_TEMPENC_TEMP_FIXED_POINT` (`0x020400`): bits `[8:0]` = on-die temp in deg C.
pub const THERM_TEMP_C: u32 = 0x0002_0400;

/// Derived SYS/HUB clock dividers (`0x1371d0` / `0x1371d8`) set to div-2.0 for P0.
pub const LDIV_0: u32 = 0x0013_71d0;
pub const LDIV_1: u32 = 0x0013_71d8;
pub const P0_LDIV_VAL: u32 = 0x8710_0202;

/// The four active GV100 AVFS NAFLL register bases (verified via 580.178.04 REA + live MMIO).
pub const NAFLL_XBAR: u32 = 0x0013_6400;
pub const NAFLL_NVD: u32 = 0x0013_6600;
pub const NAFLL_SYS: u32 = 0x0013_6e00;
pub const NAFLL_GPC: u32 = 0x0013_2a00;

pub const NAFLL_OFF_CTRL: u32 = 0x00;
pub const NAFLL_OFF_DEBUG2: u32 = 0x50;
pub const NAFLL_OFF_SW_FREQ_REQ: u32 = 0x58;
pub const NAFLL_LOCKED_MASK: u32 = 0x0001_0001;
pub const NAFLL_SW_OVERRIDE_NDIV: u32 = 0x0000_000c; // bits [3:2] = 0b11
pub const NAFLL_NDIV_MASK: u32 = 0x0000_1ff0; // bits [12:4]

/// Target P0 NDIVs (`MHz = ndiv * 7.5`): XBAR=1380.0, NVD=1350.0, SYS=1410.0, GPC=1425.0 MHz.
pub const P0_XBAR_NDIV: u16 = 184; // 1380.0 MHz (matches 1107 MHz HBM2 + NVLink)
pub const P0_NVD_NDIV: u16 = 180; // 1350.0 MHz
pub const P0_SYS_NDIV: u16 = 188; // 1410.0 MHz (FE/SKED/CWD command processor)
pub const DEFAULT_P0_GPC_NDIV: u16 = 190; // 1425.0 MHz (all-load V100-SXM2 sweet spot)
pub const WARM_GPC_NDIV: u16 = 180; // 1350.0 MHz (thermal step 1)
pub const HOT_GPC_NDIV: u16 = 160; // 1200.0 MHz (thermal step 2)
pub const MIN_SAFE_GPC_NDIV: u16 = 74; // 555.0 MHz (boot)
pub const MAX_SAFE_GPC_NDIV: u16 = 204; // 1530.0 MHz (V100-SXM2 factory max boost)

/// Thermal guard thresholds (deg C) with 4-5 C hysteresis (V100 TjMax throttle = 83 C).
pub const TEMP_WARM_ENTER_C: u32 = 75;
pub const TEMP_WARM_EXIT_C: u32 = 71;
pub const TEMP_HOT_ENTER_C: u32 = 81;
pub const TEMP_HOT_EXIT_C: u32 = 76;

const RAMP_STEP_NDIV: u16 = 16;
const RAMP_DELAY_US: u32 = 500;

#[inline]
pub const fn ndiv_to_khz(ndiv: u16) -> u32 {
    (ndiv as u32) * 7_500
}

#[inline]
const fn is_bus_error(val: u32) -> bool {
    val == u32::MAX || (val & 0xfff0_0000) == 0xbad0_0000
}

#[inline]
fn rd<R: RegisterIo>(regs: &mut R, offset: u32) -> u32 {
    regs.read32(offset).unwrap_or(u32::MAX)
}

#[inline]
fn wr<R: RegisterIo>(regs: &mut R, offset: u32, value: u32) {
    let _ = regs.write32(offset, value);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThermalTier {
    Full = 0,
    Warm = 1,
    Hot = 2,
}

/// Saved boot state + live dynamic boost state for thermal guard & clean teardown.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SavedP0State {
    orig_req: [u32; 4],
    pub ldiv0: u32,
    pub ldiv1: u32,
    pub orig_ndiv: [u16; 4],
    pub max_gpc_ndiv: u16,
    pub cur_gpc_ndiv: u16,
    pub tier: ThermalTier,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum P0BoostStatus {
    Boosted {
        saved: SavedP0State,
        gpc_from_khz: u32,
        gpc_to_khz: u32,
        xbar_to_khz: u32,
    },
    Disabled,
    NotGv100(u32),
    NafllNotReady(u32),
    InvalidTarget(u16),
}

const NAFLLS: [u32; 4] = [NAFLL_XBAR, NAFLL_NVD, NAFLL_SYS, NAFLL_GPC];

fn write_nafll_ndiv<R: RegisterIo>(regs: &mut R, base: u32, ndiv: u16) {
    let cur = rd(regs, base + NAFLL_OFF_SW_FREQ_REQ);
    if is_bus_error(cur) {
        return;
    }
    let next = (cur & !(NAFLL_NDIV_MASK | NAFLL_SW_OVERRIDE_NDIV))
        | (((ndiv as u32) & 0x1ff) << 4)
        | NAFLL_SW_OVERRIDE_NDIV;
    wr(regs, base + NAFLL_OFF_SW_FREQ_REQ, next);
}

fn ramp_naflls<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    from: [u16; 4],
    to: [u16; 4],
    delay_us: &mut D,
) {
    let mut cur = from;
    loop {
        let mut any_moved = false;
        let mut i = 0usize;
        while i < 4 {
            if cur[i] < to[i] {
                let next = cur[i].saturating_add(RAMP_STEP_NDIV).min(to[i]);
                write_nafll_ndiv(regs, NAFLLS[i], next);
                cur[i] = next;
                any_moved = true;
            } else if cur[i] > to[i] {
                let next = cur[i].saturating_sub(RAMP_STEP_NDIV).max(to[i]);
                write_nafll_ndiv(regs, NAFLLS[i], next);
                cur[i] = next;
                any_moved = true;
            }
            i += 1;
        }
        if !any_moved {
            break;
        }
        delay_us(RAMP_DELAY_US);
    }
}

fn ramp_single_gpc<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    from: u16,
    to: u16,
    delay_us: &mut D,
) {
    let mut cur = from;
    while cur != to {
        cur = if cur < to {
            cur.saturating_add(RAMP_STEP_NDIV).min(to)
        } else {
            cur.saturating_sub(RAMP_STEP_NDIV).max(to)
        };
        write_nafll_ndiv(regs, NAFLL_GPC, cur);
        delay_us(RAMP_DELAY_US);
    }
}

/// Smoothly ramps XBAR/NVD/SYS/GPC NAFLLs to P0 boost.
///
/// Pass `target_gpc_ndiv == 0` to leave clocks at VBIOS boot defaults.
#[inline(never)]
pub fn boost_gv100_p0<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    target_gpc_ndiv: u16,
    delay_us: D,
) -> P0BoostStatus {
    boost_gv100_p0_profile(regs, target_gpc_ndiv, false, None, delay_us)
}

/// `boot` holds the attachment's XBAR, NVD, SYS and GPC request dividers
/// before its first boost. A PG500 fabric clock follows the graphics clock
/// in proportion but is never requested below its own boot divider.
fn targets(gpc: u16, pg500: bool, boot: [u16; 4]) -> [u16; 4] {
    if pg500 {
        let ratio =
            |cap: u32, floor: u16| ((u32::from(gpc.min(184)) * cap / 184) as u16).max(floor);
        [
            ratio(175, boot[0]),
            ratio(165, boot[1]),
            ratio(171, boot[2]),
            gpc,
        ]
    } else {
        [
            P0_XBAR_NDIV.min(gpc),
            P0_NVD_NDIV.min(gpc),
            P0_SYS_NDIV.min(gpc),
            gpc,
        ]
    }
}

/// Read the four locked request latches in XBAR, NVD, SYS, GPC order.
pub fn pg500_boot_dividers(regs: &mut impl RegisterIo) -> Option<[u16; 4]> {
    let mut dividers = [0; 4];
    for (div, base) in dividers.iter_mut().zip(NAFLLS) {
        let req = rd(regs, base + NAFLL_OFF_SW_FREQ_REQ);
        let ctrl = rd(regs, base + NAFLL_OFF_CTRL);
        let ndiv = ((req & NAFLL_NDIV_MASK) >> 4) as u16;
        if is_bus_error(req)
            || is_bus_error(ctrl)
            || ctrl & NAFLL_LOCKED_MASK != NAFLL_LOCKED_MASK
            || !(1..=172).contains(&ndiv)
        {
            return None;
        }
        *div = ndiv;
    }
    Some(dividers)
}

/// `boot` is `SavedP0State::orig_ndiv` of the attachment's first boost.
pub fn pg500_latched(regs: &mut impl RegisterIo, gpc: u16, boot: [u16; 4]) -> bool {
    NAFLLS
        .iter()
        .zip(targets(gpc, true, boot))
        .all(|(base, target)| {
            let req = rd(regs, base + NAFLL_OFF_SW_FREQ_REQ);
            let ctrl = rd(regs, base + NAFLL_OFF_CTRL);
            !is_bus_error(req)
                && !is_bus_error(ctrl)
                && ctrl & NAFLL_LOCKED_MASK == NAFLL_LOCKED_MASK
                && req & 0x1ffc == (u32::from(target) << 4 | NAFLL_SW_OVERRIDE_NDIV)
        })
        && rd(regs, LDIV_0) == P0_LDIV_VAL
        && rd(regs, LDIV_1) == P0_LDIV_VAL
}

/// `boot` is `None` on the first boost of an attachment, when the dividers
/// read here are the boot dividers. A later step passes the `orig_ndiv` the
/// first boost saved.
#[inline(never)]
pub fn boost_gv100_p0_profile<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    target_gpc_ndiv: u16,
    pg500: bool,
    boot: Option<[u16; 4]>,
    mut delay_us: D,
) -> P0BoostStatus {
    if target_gpc_ndiv == 0 {
        return P0BoostStatus::Disabled;
    }
    if (pg500 && target_gpc_ndiv > 184)
        || !(MIN_SAFE_GPC_NDIV..=MAX_SAFE_GPC_NDIV).contains(&target_gpc_ndiv)
    {
        return P0BoostStatus::InvalidTarget(target_gpc_ndiv);
    }

    let boot0 = rd(regs, PMC_BOOT_0);
    if boot0 != BOOT0_GV100 {
        return P0BoostStatus::NotGv100(boot0);
    }

    let mut orig_req = [0u32; 4];
    let mut orig_ndiv = [0u16; 4];
    let mut i = 0usize;
    while i < 4 {
        let ctrl = rd(regs, NAFLLS[i] + NAFLL_OFF_CTRL);
        if is_bus_error(ctrl) || (ctrl & NAFLL_LOCKED_MASK) != NAFLL_LOCKED_MASK {
            return P0BoostStatus::NafllNotReady(NAFLLS[i]);
        }
        let req = rd(regs, NAFLLS[i] + NAFLL_OFF_SW_FREQ_REQ);
        if is_bus_error(req) {
            return P0BoostStatus::NafllNotReady(NAFLLS[i]);
        }
        orig_req[i] = req;
        orig_ndiv[i] = ((req >> 4) & 0x1ff) as u16;
        i += 1;
    }

    let ldiv0 = rd(regs, LDIV_0);
    let ldiv1 = rd(regs, LDIV_1);
    if is_bus_error(ldiv0) || is_bus_error(ldiv1) {
        return P0BoostStatus::NafllNotReady(LDIV_0);
    }
    let saved = SavedP0State {
        orig_req,
        ldiv0,
        ldiv1,
        orig_ndiv,
        max_gpc_ndiv: target_gpc_ndiv,
        cur_gpc_ndiv: target_gpc_ndiv,
        tier: ThermalTier::Full,
    };

    // Set derived SYS/HUB LDIV to div-2.0 before raising fabric clocks.
    wr(regs, LDIV_0, P0_LDIV_VAL);
    wr(regs, LDIV_1, P0_LDIV_VAL);

    // Smoothly ramp XBAR, NVD, SYS, and GPC NAFLLs to P0 targets.
    let targets = targets(target_gpc_ndiv, pg500, boot.unwrap_or(orig_ndiv));
    ramp_naflls(regs, orig_ndiv, targets, &mut delay_us);
    if pg500 {
        // A domain already at the target did not participate in the ramp.
        for (i, base) in NAFLLS.iter().enumerate() {
            if orig_ndiv[i] == targets[i]
                && orig_req[i] & NAFLL_SW_OVERRIDE_NDIV != NAFLL_SW_OVERRIDE_NDIV
            {
                write_nafll_ndiv(regs, *base, targets[i]);
            }
        }
    }

    P0BoostStatus::Boosted {
        saved,
        gpc_from_khz: ndiv_to_khz(orig_ndiv[3]),
        gpc_to_khz: ndiv_to_khz(target_gpc_ndiv),
        xbar_to_khz: ndiv_to_khz(targets[0]),
    }
}

/// 1 Hz dynamic thermal guard: reads on-die temperature (`0x20400`) and smoothly
/// adjusts GPC NAFLL with hysteresis.
///
/// Returns `Some((temp_c, new_gpc_khz))` only when a tier transition occurs.
#[inline(never)]
pub fn thermal_tick_gv100_p0<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    state: &mut SavedP0State,
    mut delay_us: D,
) -> Option<(u32, u32)> {
    let raw = rd(regs, THERM_TEMP_C);
    if is_bus_error(raw) {
        return None;
    }
    let temp_c = raw & 0x1ff;
    let next_tier = match state.tier {
        ThermalTier::Full => {
            if temp_c >= TEMP_HOT_ENTER_C {
                ThermalTier::Hot
            } else if temp_c >= TEMP_WARM_ENTER_C {
                ThermalTier::Warm
            } else {
                ThermalTier::Full
            }
        }
        ThermalTier::Warm => {
            if temp_c >= TEMP_HOT_ENTER_C {
                ThermalTier::Hot
            } else if temp_c <= TEMP_WARM_EXIT_C {
                ThermalTier::Full
            } else {
                ThermalTier::Warm
            }
        }
        ThermalTier::Hot => {
            if temp_c <= TEMP_WARM_EXIT_C {
                ThermalTier::Full
            } else if temp_c <= TEMP_HOT_EXIT_C {
                ThermalTier::Warm
            } else {
                ThermalTier::Hot
            }
        }
    };
    if next_tier == state.tier {
        return None;
    }
    let next_ndiv = match next_tier {
        ThermalTier::Full => state.max_gpc_ndiv,
        ThermalTier::Warm => state.max_gpc_ndiv.min(WARM_GPC_NDIV),
        ThermalTier::Hot => state.max_gpc_ndiv.min(HOT_GPC_NDIV),
    };
    ramp_single_gpc(regs, state.cur_gpc_ndiv, next_ndiv, &mut delay_us);
    state.tier = next_tier;
    state.cur_gpc_ndiv = next_ndiv;
    Some((temp_c, ndiv_to_khz(next_ndiv)))
}

/// Confirm that every owned divider and clock request returned to its saved
/// value before releasing ownership or reducing an explicitly raised rail.
pub fn restored_gv100_p0(regs: &mut impl RegisterIo, saved: &SavedP0State) -> bool {
    NAFLLS
        .iter()
        .zip(saved.orig_req)
        .all(|(base, req)| regs.read32(base + NAFLL_OFF_SW_FREQ_REQ) == Ok(req))
        && regs.read32(LDIV_0) == Ok(saved.ldiv0)
        && regs.read32(LDIV_1) == Ok(saved.ldiv1)
}

/// Restores GV100 NAFLL clocks and derived LDIVs.
#[inline(never)]
pub fn restore_gv100_p0<R: RegisterIo, D: FnMut(u32)>(
    regs: &mut R,
    saved: SavedP0State,
    mut delay_us: D,
) {
    if rd(regs, PMC_BOOT_0) != BOOT0_GV100 {
        return;
    }
    let mut cur = [0u16; 4];
    let mut i = 0usize;
    while i < 4 {
        let req = rd(regs, NAFLLS[i] + NAFLL_OFF_SW_FREQ_REQ);
        cur[i] = if is_bus_error(req) {
            saved.orig_ndiv[i]
        } else {
            ((req >> 4) & 0x1ff) as u16
        };
        i += 1;
    }

    // Ramp back before restoring the original software override fields.
    ramp_naflls(regs, cur, saved.orig_ndiv, &mut delay_us);
    for (base, req) in NAFLLS.iter().zip(saved.orig_req) {
        wr(regs, base + NAFLL_OFF_SW_FREQ_REQ, req);
    }
    wr(regs, LDIV_0, saved.ldiv0);
    wr(regs, LDIV_1, saved.ldiv1);
}

#[cfg(test)]
mod tests {
    const VID0_PWM_0: u32 = 0x20340;
    const VID0_PWM_1: u32 = 0x20344;
    use super::*;
    use nv_rs_abi::NvStatus;
    extern crate std;
    use std::collections::BTreeMap;

    struct MockGv100 {
        regs: BTreeMap<u32, u32>,
    }

    impl MockGv100 {
        fn new(boot0: u32) -> Self {
            let mut regs = BTreeMap::new();
            regs.insert(PMC_BOOT_0, boot0);
            regs.insert(VID0_PWM_0, 0x0000_0360);
            regs.insert(VID0_PWM_1, 0x0000_0000);
            regs.insert(THERM_TEMP_C, 38);
            regs.insert(LDIV_0, 0x8710_0001);
            regs.insert(LDIV_1, 0x8710_0001);
            for &base in &NAFLLS {
                regs.insert(base + NAFLL_OFF_CTRL, 0x0001_0001);
                regs.insert(base + NAFLL_OFF_DEBUG2, 0x0000_4a20);
                regs.insert(base + NAFLL_OFF_SW_FREQ_REQ, 0x3020_04a0);
            }
            Self { regs }
        }
    }

    impl RegisterIo for MockGv100 {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            Ok(*self.regs.get(&offset).unwrap_or(&0))
        }
        fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
            assert!(!matches!(offset, VID0_PWM_0 | VID0_PWM_1));
            self.regs.insert(offset, value);
            Ok(())
        }
    }

    #[test]
    fn pg500_proportional_fabric_and_every_clock_latch() {
        let mut regs = MockGv100::new(BOOT0_GV100);
        let boot = pg500_boot_dividers(&mut regs).unwrap();
        assert_eq!(boot, [74; 4]);
        for ndiv in 74..=184 {
            assert!(matches!(
                boost_gv100_p0_profile(&mut regs, ndiv, true, Some(boot), |_| {}),
                P0BoostStatus::Boosted { .. }
            ));
            assert!(pg500_latched(&mut regs, ndiv, boot));
            for (base, cap) in [(NAFLL_XBAR, 175), (NAFLL_SYS, 171), (NAFLL_NVD, 165)] {
                let req = rd(&mut regs, base + NAFLL_OFF_SW_FREQ_REQ);
                assert_eq!((req >> 4) & 511, (u32::from(ndiv) * cap / 184).max(74));
            }
        }
        assert!(pg500_boot_dividers(&mut regs).is_none());
        for base in NAFLLS {
            let off = base + NAFLL_OFF_SW_FREQ_REQ;
            let saved = regs.regs.insert(off, 0xbad00001).unwrap();
            assert!(!pg500_latched(&mut regs, 184, boot));
            regs.regs.insert(off, saved);
        }
        assert_eq!(
            boost_gv100_p0_profile(&mut regs, 185, true, Some(boot), |_| {}),
            P0BoostStatus::InvalidTarget(185)
        );
    }

    fn ndiv(regs: &mut MockGv100, base: u32) -> u16 {
        ((rd(regs, base + NAFLL_OFF_SW_FREQ_REQ) >> 4) & 511) as u16
    }

    #[test]
    fn pg500_fabric_never_drops_below_its_boot_dividers() {
        // Unequal boot dividers, each above the proportional value at a low GPC.
        let boot = [150, 140, 160, 74];
        for gpc in 74..=184u16 {
            let mut regs = MockGv100::new(BOOT0_GV100);
            for (base, ndiv) in NAFLLS.iter().zip(boot) {
                regs.regs.insert(
                    base + NAFLL_OFF_SW_FREQ_REQ,
                    0x3020_0000 | u32::from(ndiv) << 4,
                );
            }
            // The first boost of an attachment reads the floor itself.
            let P0BoostStatus::Boosted { saved, .. } =
                boost_gv100_p0_profile(&mut regs, gpc, true, None, |_| {})
            else {
                panic!("expected a boost at {gpc}");
            };
            assert_eq!(saved.orig_ndiv, boot);
            let got = NAFLLS.map(|base| ndiv(&mut regs, base));
            let ratio = |cap: u32| (u32::from(gpc) * cap / 184) as u16;
            assert_eq!(
                got,
                [
                    ratio(175).max(150),
                    ratio(165).max(140),
                    ratio(171).max(160),
                    gpc
                ]
            );
            assert!(got[..3].iter().zip(boot).all(|(now, boot)| *now >= boot));
            assert!(pg500_latched(&mut regs, gpc, boot));
            // A later step down keeps the saved floor, not the current clocks.
            assert!(matches!(
                boost_gv100_p0_profile(&mut regs, 74, true, Some(saved.orig_ndiv), |_| {}),
                P0BoostStatus::Boosted { .. }
            ));
            assert_eq!(NAFLLS.map(|base| ndiv(&mut regs, base)), boot);
            assert!(pg500_latched(&mut regs, 74, boot));
            // The proportional targets without a floor would not latch here.
            assert!(!pg500_latched(&mut regs, 74, [1; 4]));
        }
        // The stock top bin is unchanged by a boot floor of 74.
        assert_eq!(targets(184, true, [74; 4]), [175, 165, 171, 184]);
        assert_eq!(targets(172, true, [74; 4]), [163, 154, 159, 172]);
        assert_eq!(targets(74, true, [74; 4]), [74; 4]);
    }

    #[test]
    fn rail_restore_requires_all_original_clock_requests_and_dividers() {
        let mut gpu = MockGv100::new(BOOT0_GV100);
        let P0BoostStatus::Boosted { saved, .. } = boost_gv100_p0(&mut gpu, 172, |_| {}) else {
            panic!("expected a saved clock state");
        };
        assert!(!restored_gv100_p0(&mut gpu, &saved));
        restore_gv100_p0(&mut gpu, saved, |_| {});
        assert!(restored_gv100_p0(&mut gpu, &saved));
        gpu.regs.insert(NAFLL_GPC + NAFLL_OFF_SW_FREQ_REQ, u32::MAX);
        assert!(!restored_gv100_p0(&mut gpu, &saved));
    }

    #[test]
    fn gv100_p0_boost_thermal_guard_and_restore() {
        let mut gpu = MockGv100::new(BOOT0_GV100);
        let st = boost_gv100_p0(&mut gpu, DEFAULT_P0_GPC_NDIV, |_| {});
        let mut saved = match st {
            P0BoostStatus::Boosted {
                saved,
                gpc_from_khz,
                gpc_to_khz,
                xbar_to_khz,
            } => {
                assert_eq!(gpc_from_khz, 555_000);
                assert_eq!(gpc_to_khz, 1_425_000);
                assert_eq!(xbar_to_khz, 1_380_000);
                saved
            }
            other => panic!("unexpected: {:?}", other),
        };
        assert_eq!(rd(&mut gpu, VID0_PWM_0), 0x360);
        assert_eq!(rd(&mut gpu, VID0_PWM_1), 0);
        assert_eq!(
            (rd(&mut gpu, NAFLL_GPC + NAFLL_OFF_SW_FREQ_REQ) >> 4) & 0x1ff,
            190
        );
        assert_eq!(
            (rd(&mut gpu, NAFLL_XBAR + NAFLL_OFF_SW_FREQ_REQ) >> 4) & 0x1ff,
            184
        );

        // Cool (40 C): no change
        assert_eq!(thermal_tick_gv100_p0(&mut gpu, &mut saved, |_| {}), None);
        // Warm (76 C): step down to 1350 MHz
        gpu.regs.insert(THERM_TEMP_C, 76);
        assert_eq!(
            thermal_tick_gv100_p0(&mut gpu, &mut saved, |_| {}),
            Some((76, 1_350_000))
        );
        assert_eq!(
            (rd(&mut gpu, NAFLL_GPC + NAFLL_OFF_SW_FREQ_REQ) >> 4) & 0x1ff,
            180
        );
        // Hot (82 C): step down to 1200 MHz
        gpu.regs.insert(THERM_TEMP_C, 82);
        assert_eq!(
            thermal_tick_gv100_p0(&mut gpu, &mut saved, |_| {}),
            Some((82, 1_200_000))
        );
        assert_eq!(
            (rd(&mut gpu, NAFLL_GPC + NAFLL_OFF_SW_FREQ_REQ) >> 4) & 0x1ff,
            160
        );
        // Cooldown (68 C): recover back to 1425 MHz
        gpu.regs.insert(THERM_TEMP_C, 68);
        assert_eq!(
            thermal_tick_gv100_p0(&mut gpu, &mut saved, |_| {}),
            Some((68, 1_425_000))
        );
        assert_eq!(
            (rd(&mut gpu, NAFLL_GPC + NAFLL_OFF_SW_FREQ_REQ) >> 4) & 0x1ff,
            190
        );

        restore_gv100_p0(&mut gpu, saved, |_| {});
        assert_eq!(rd(&mut gpu, VID0_PWM_0), 0x0000_0360);
        assert_eq!(rd(&mut gpu, VID0_PWM_1), 0x0000_0000);
        assert_eq!(
            (rd(&mut gpu, NAFLL_GPC + NAFLL_OFF_SW_FREQ_REQ) >> 4) & 0x1ff,
            74
        );
    }

    #[test]
    fn boot_rail_ceiling_applies_to_fabric_and_restores_every_override_bit() {
        let mut gpu = MockGv100::new(BOOT0_GV100);
        for (i, base) in NAFLLS.iter().enumerate() {
            gpu.regs.insert(
                base + NAFLL_OFF_SW_FREQ_REQ,
                0x3020_04a0 | ((i as u32) << 2),
            );
        }
        let original = gpu.regs.clone();
        let P0BoostStatus::Boosted { saved, .. } = boost_gv100_p0(&mut gpu, 172, |_| {}) else {
            panic!()
        };
        for base in NAFLLS {
            assert_eq!((gpu.regs[&(base + NAFLL_OFF_SW_FREQ_REQ)] >> 4) & 511, 172);
        }
        restore_gv100_p0(&mut gpu, saved, |_| {});
        assert_eq!(gpu.regs, original);
    }

    #[test]
    fn non_gv100_and_disabled_are_untouched() {
        let mut other = MockGv100::new(0x1620_00a1);
        assert_eq!(
            boost_gv100_p0(&mut other, DEFAULT_P0_GPC_NDIV, |_| {}),
            P0BoostStatus::NotGv100(0x1620_00a1)
        );
        let mut gv = MockGv100::new(BOOT0_GV100);
        assert_eq!(boost_gv100_p0(&mut gv, 0, |_| {}), P0BoostStatus::Disabled);
        assert_eq!(
            boost_gv100_p0(&mut gv, 250, |_| {}),
            P0BoostStatus::InvalidTarget(250)
        );
    }
}
