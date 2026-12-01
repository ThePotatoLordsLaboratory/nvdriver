//! Live GV100 (Tesla V100) HBM2 memory-clock unlocker.
//!
//! Raises GV100 HBM2 memory clock from NVIDIA's driver-locked 877.5 MHz (`NDIV = 65`)
//! to 1053.0 MHz (`NDIV = 78`, +20% bandwidth, opt-in) or 1080.0 MHz (`NDIV = 80`, +23%)
//! via a single write to the write-only multicast HBM PLL coefficient register `0x98BC98`,
//! with full `PMC_BOOT_0` canary, PRI-ring read-guard, 16-partition lock polling, readback
//! verification, and automatic rollback on failure.
//!
//! Hardware register map & safety invariants derived from `FBR-RAM-Downloader` (`v100-unlock`, MIT).
use crate::gpu::registers::RegisterIo;

/// `NV_PMC_BOOT_0` chip-ID canary register (`0x000000`).
pub const PMC_BOOT_0: u32 = 0x0000_0000;
/// Expected `NV_PMC_BOOT_0` value on GV100 (`Tesla V100`).
pub const BOOT0_GV100: u32 = 0x1400_00a1;

/// Write-only multicast HBM PLL coefficient register (`0x98BC98`): one write updates all
/// 16 FBPA memory partitions simultaneously. NEVER read `0x988000..0x98C000` (hangs PRI ring).
pub const HBMPLL_COEFF_MC: u32 = 0x0098_bc98;
pub const NO_READ_START: u32 = 0x0098_8000;
pub const NO_READ_END: u32 = 0x0098_c000;

/// 16 FBPA memory partitions across 4 HBM2 stacks on GV100.
pub const FBPA_COUNT: usize = 16;
pub const FBPA_CFG_BASE: u32 = 0x0090_3c90;
pub const FBPA_COEFF_BASE: u32 = 0x0090_3c98;
pub const FBPA_STRIDE: u32 = 0x4000;
/// `PLL_LOCK` bit in `FBPA_CFG` (`bit 5`).
pub const CFG_PLL_LOCK: u32 = 1 << 5;

/// 8 HBM PLLs (each driving 2 partitions), each with a 36-bit free-running DRAM cycle counter.
pub const HBM_PLL_COUNT: usize = 8;
pub const DRAM_COUNTER_BASE: u32 = 0x0013_0000;
pub const DRAM_COUNTER_STRIDE: u32 = 0x100;

/// Stock GV100 HBM PLL dividers (`MHz = 27.0 * NDIV / MDIV / PLDIV = 13.5 * NDIV`).
pub const STOCK_MDIV: u8 = 2;
pub const STOCK_PLDIV: u8 = 1;
/// Lowest stock NDIV (V100-FHHL: 810.0 MHz).
pub const MIN_STOCK_NDIV: u8 = 60;
/// Example opt-in target NDIV (`78` = 1053.0 MHz, +20% bandwidth over 877.5 MHz).
pub const DEFAULT_TARGET_NDIV: u8 = 78;
/// Sprint target NDIV (`80` = 1080.0 MHz, +23% bandwidth).
pub const SPRINT_TARGET_NDIV: u8 = 80;
/// Hard safety ceiling (`82` = 1107.0 MHz, V100S factory spec).
pub const MAX_SAFE_NDIV: u8 = 82;

const LOCK_POLL_US: u32 = 20;
const LOCK_TIMEOUT_POLLS: u32 = 25_000; // 500 ms

#[inline]
pub const fn fbpa_cfg(i: usize) -> u32 {
    FBPA_CFG_BASE + (i as u32) * FBPA_STRIDE
}

#[inline]
pub const fn fbpa_coeff(i: usize) -> u32 {
    FBPA_COEFF_BASE + (i as u32) * FBPA_STRIDE
}

#[inline]
pub const fn dram_counter_lo(j: usize) -> u32 {
    DRAM_COUNTER_BASE + (j as u32) * DRAM_COUNTER_STRIDE + 0x34
}

#[inline]
pub const fn dram_counter_hi(j: usize) -> u32 {
    DRAM_COUNTER_BASE + (j as u32) * DRAM_COUNTER_STRIDE + 0x38
}

#[inline]
pub const fn is_bus_error(val: u32) -> bool {
    val == u32::MAX || (val & 0xfff0_0000) == 0xbad0_0000
}

#[inline]
pub const fn is_forbidden_read(off: u32) -> bool {
    off >= NO_READ_START && off < NO_READ_END
}

/// GV100 HBM PLL coefficient: `PLDIV` in `[21:16]`, `NDIV` in `[15:8]`, `MDIV` in `[7:0]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HbmCoeff(pub u32);

impl HbmCoeff {
    #[inline]
    pub const fn mdiv(self) -> u8 {
        self.0 as u8
    }

    #[inline]
    pub const fn ndiv(self) -> u8 {
        (self.0 >> 8) as u8
    }

    #[inline]
    pub const fn pldiv(self) -> u8 {
        ((self.0 >> 16) & 0x3f) as u8
    }

    #[inline]
    pub const fn with_ndiv(self, ndiv: u8) -> Self {
        Self((self.0 & !0xff00) | ((ndiv as u32) << 8))
    }

    pub fn is_supported(self) -> bool {
        self.mdiv() == STOCK_MDIV && self.pldiv() == STOCK_PLDIV
            && (MIN_STOCK_NDIV..=MAX_SAFE_NDIV).contains(&self.ndiv())
    }

    /// Frequency in kHz (`27_000 * NDIV / (MDIV * PLDIV)`).
    #[inline]
    pub const fn khz(self) -> u32 {
        let m = if self.mdiv() == 0 {
            1
        } else {
            self.mdiv() as u32
        };
        let p = if self.pldiv() == 0 {
            1
        } else {
            self.pldiv() as u32
        };
        (27_000u32 * (self.ndiv() as u32)) / (m * p)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HbmUnlockStatus {
    /// Disabled (`target_ndiv == 0`) or non-GV100 silicon.
    Skipped,
    /// Card is already at or above `target_ndiv` (e.g. V100S at 1107 MHz).
    AlreadyAtOrAbove { current: HbmCoeff },
    /// Successfully raised HBM2 clock and verified lock + readback on all 16 partitions.
    Unlocked {
        from: HbmCoeff,
        to: HbmCoeff,
        lock_us: u32,
    },
    /// A zero request restored the attachment's verified original clock.
    Restored { original: HbmCoeff },
    /// No write was issued because the baseline could not be verified.
    SurveyFailed,
    /// The requested change failed and the previous clock was verified.
    RolledBack { previous: HbmCoeff },
    /// A write may have occurred and the rollback could not be verified.
    ClockUnknown,
}

fn safe_read(io: &mut impl RegisterIo, off: u32) -> Option<u32> {
    if is_forbidden_read(off) {
        return None;
    }
    let v = io.read32(off).ok()?;
    if is_bus_error(v) {
        return None;
    }
    Some(v)
}

fn check_canary(io: &mut impl RegisterIo) -> bool {
    safe_read(io, PMC_BOOT_0) == Some(BOOT0_GV100)
}

/// Surveys all 16 GV100 FBPA partitions; returns `Some(coeff)` iff all 16 are locked,
/// agree on the same coefficient, and pass `PMC_BOOT_0` canary before and after.
pub fn survey_gv100_hbm(io: &mut impl RegisterIo) -> Option<HbmCoeff> {
    if !check_canary(io) {
        return None;
    }
    let mut first = 0u32;
    for i in 0..FBPA_COUNT {
        let cfg = safe_read(io, fbpa_cfg(i))?;
        let coeff = safe_read(io, fbpa_coeff(i))?;
        if (cfg & CFG_PLL_LOCK) == 0 {
            return None;
        }
        if i == 0 {
            first = coeff;
        } else if coeff != first {
            return None;
        }
    }
    if !check_canary(io) {
        return None;
    }
    Some(HbmCoeff(first))
}

fn program_coeff(
    io: &mut impl RegisterIo,
    coeff: HbmCoeff,
    mut delay_us: impl FnMut(u32),
) -> Option<u32> {
    if !check_canary(io) {
        return None;
    }
    io.write32(HBMPLL_COEFF_MC, coeff.0).ok()?;
    let _ = safe_read(io, fbpa_coeff(0))?;
    if !check_canary(io) {
        return None;
    }
    let mut elapsed_us = 0u32;
    for _ in 0..LOCK_TIMEOUT_POLLS {
        let mut all_locked = true;
        for i in 0..FBPA_COUNT {
            match safe_read(io, fbpa_cfg(i)) {
                Some(cfg) if (cfg & CFG_PLL_LOCK) != 0 => {}
                _ => {
                    all_locked = false;
                    break;
                }
            }
        }
        if all_locked {
            let confirmed = survey_gv100_hbm(io)?;
            if confirmed == coeff {
                return Some(elapsed_us);
            }
            return None;
        }
        delay_us(LOCK_POLL_US);
        elapsed_us = elapsed_us.saturating_add(LOCK_POLL_US);
    }
    None
}

/// Attempts to raise a GV100 card's HBM2 clock to a nonzero `target_ndiv` (e.g. 78 = 1053 MHz).
///
/// - Returns `Skipped` if `target_ndiv == 0` or the card is not a GV100.
/// - Clamps `target_ndiv` to `MAX_SAFE_NDIV` (`82` = 1107 MHz).
/// - Never lowers a card already at or above `target_ndiv`.
/// - Automatically rolls back to `from` if lock or readback fails.
pub fn unlock_gv100_hbm(
    io: &mut impl RegisterIo,
    target_ndiv: u8,
    mut delay_us: impl FnMut(u32),
) -> HbmUnlockStatus {
    if target_ndiv == 0 || !check_canary(io) {
        return HbmUnlockStatus::Skipped;
    }
    let target = target_ndiv.min(MAX_SAFE_NDIV);
    let Some(from) = survey_gv100_hbm(io) else {
        return HbmUnlockStatus::SurveyFailed;
    };
    if !from.is_supported() {
        return HbmUnlockStatus::Skipped;
    }
    if from.ndiv() >= target {
        return HbmUnlockStatus::AlreadyAtOrAbove { current: from };
    }
    let to = from.with_ndiv(target);
    match program_coeff(io, to, &mut delay_us) {
        Some(lock_us) => HbmUnlockStatus::Unlocked { from, to, lock_us },
        None if program_coeff(io, from, &mut delay_us).is_some() => {
            HbmUnlockStatus::RolledBack { previous: from }
        }
        None => HbmUnlockStatus::ClockUnknown,
    }
}

/// Per-card ownership of HBM writes for one driver attachment.
#[derive(Default)]
pub struct HbmSession {
    original: Option<HbmCoeff>,
    unknown: bool,
    inhibited: bool,
}

impl HbmSession {
    pub fn inhibit(&mut self) {
        self.inhibited = true;
    }
    pub fn inhibited(&self) -> bool {
        self.inhibited
    }
    pub fn raised(&self) -> bool {
        self.original.is_some()
    }
    pub fn unknown(&self) -> bool {
        self.unknown
    }

    pub fn request(
        &mut self,
        io: &mut impl RegisterIo,
        target: u8,
        delay: impl FnMut(u32),
    ) -> HbmUnlockStatus {
        if self.unknown {
            return HbmUnlockStatus::ClockUnknown;
        }
        if target == 0 {
            if let Some(original) = self.original {
                return if self.restore(io, delay) {
                    HbmUnlockStatus::Restored { original }
                } else {
                    HbmUnlockStatus::ClockUnknown
                };
            }
            return HbmUnlockStatus::Skipped;
        }
        if self.inhibited {
            return HbmUnlockStatus::Skipped;
        }
        let outcome = unlock_gv100_hbm(io, target, delay);
        match outcome {
            HbmUnlockStatus::Unlocked { from, .. } => {
                self.original.get_or_insert(from);
            }
            HbmUnlockStatus::ClockUnknown => self.unknown = true,
            _ => {}
        }
        outcome
    }

    pub fn restore(
        &mut self,
        io: &mut impl RegisterIo,
        delay: impl FnMut(u32),
    ) -> bool {
        if self.unknown {
            return false;
        }
        if let Some(original) = self.original {
            if !restore_gv100_hbm(io, original, delay) {
                self.unknown = true;
                return false;
            }
            self.original = None;
        }
        true
    }
}

/// Restores a GV100 card's HBM2 clock back to `original` on driver teardown.
pub fn restore_gv100_hbm(
    io: &mut impl RegisterIo,
    original: HbmCoeff,
    delay_us: impl FnMut(u32),
) -> bool {
    program_coeff(io, original, delay_us).is_some()
}

#[cfg(test)]
mod tests {
    use super::*;
    use nv_rs_abi::NvStatus;

    struct MockGv100 {
        boot0: u32,
        coeff: [u32; FBPA_COUNT],
        cfg: [u32; FBPA_COUNT],
        writes: usize,
        read_forbidden: bool,
        dropped_writes: usize,
        ecc_words: [u32; 3],
        ecc_reads: usize,
        ecc_topology: [u32;3],
    }

    impl MockGv100 {
        fn new(ndiv: u8) -> Self {
            let c = HbmCoeff(0x0001_0002 | ((ndiv as u32) << 8)).0;
            Self {
                boot0: BOOT0_GV100,
                coeff: [c; FBPA_COUNT],
                cfg: [CFG_PLL_LOCK; FBPA_COUNT],
                writes: 0,
                read_forbidden: false,
                dropped_writes: 0,
                ecc_words: [0; 3],
                ecc_reads: 0,
                ecc_topology:[16,0,0x111],
            }
        }
    }

    impl RegisterIo for MockGv100 {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            if is_forbidden_read(offset) {
                self.read_forbidden = true;
                return Err(NvStatus::INVALID_ARGUMENT);
            }
            if offset == PMC_BOOT_0 {
                return Ok(self.boot0);
            }
            match offset {
                0x2243c => return Ok(self.ecc_topology[0]),
                0x21c14 => return Ok(self.ecc_topology[1]),
                0x9a050c => return Ok(self.ecc_topology[2]),
                _ => {}
            }
            for i in 0..FBPA_COUNT {
                let base = 0x900000 + i as u32 * 0x4000;
                for (j, reg) in [0x478, 0x480, 0x488].iter().enumerate() {
                    if offset == base + reg || offset == base + reg + 4 {
                        self.ecc_reads += 1;
                        return Ok(if i == 6 && offset == base + reg {
                            self.ecc_words[j]
                        } else {
                            0
                        });
                    }
                }
                if offset == fbpa_cfg(i) {
                    return Ok(self.cfg[i]);
                }
                if offset == fbpa_coeff(i) {
                    return Ok(self.coeff[i]);
                }
            }
            Ok(0)
        }

        fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
            self.writes += 1;
            if offset == HBMPLL_COEFF_MC {
                if self.dropped_writes > 0 {
                    self.dropped_writes -= 1;
                    self.coeff[0] = value ^ 0x100;
                } else {
                    self.coeff = [value; FBPA_COUNT];
                }
            }
            Ok(())
        }
    }

    use crate::gpu::gv100_ecc::{Fault, Gv100FbpaEccCollector};
    use crate::rmapi::{
        gpu::{CMD_ECC_GET_DETAILED_ERROR_COUNTS, CMD_FB_ECC_GET_ERRORS},
        status,
    };

    #[test]
    fn ecc_snapshot_and_double_bit_replays_restore_and_report_exact_lane() {
        for (words, sec, ded, quarantine) in [([2, 137, 0], 137, 0, false), ([4, 0, 1], 0, 1, true)]
        {
            let mut gpu = MockGv100::new(65);
            let mut hbm = HbmSession::default();
            let mut ecc = Gv100FbpaEccCollector::default();
            ecc.sweep(&mut gpu, &mut hbm, |_| {}, |_, _, _| panic!());
            assert!(ecc.sample.valid);
            hbm.request(&mut gpu, 82, |_| {});
            assert_eq!(HbmCoeff(gpu.coeff[0]).khz(), 1_107_000);
            gpu.ecc_words = words;
            let expected = Fault {
                fbpa: 6,
                sub: 0,
                status: words[0],
                sec_delta: sec,
                ded_delta: ded,
            };
            let mut logs = 0;
            ecc.sweep(
                &mut gpu,
                &mut hbm,
                |_| {},
                |f, s, d| {
                    logs += 1;
                    assert_eq!((f, s, d), (expected, u64::from(sec), u64::from(ded)));
                },
            );
            assert_eq!(logs, 1);
            assert_eq!(gpu.ecc_reads, 2 * 96);
            assert_eq!(gpu.coeff, [0x0001_4102; FBPA_COUNT]);
            assert_eq!(gpu.writes, 2);
            assert_eq!(hbm.request(&mut gpu, 74, |_| {}), HbmUnlockStatus::Skipped);
            ecc.sweep(
                &mut gpu,
                &mut hbm,
                |_| {},
                |_, _, _| panic!("duplicate fault"),
            );
            let s = &ecc.sample;
            assert_eq!(
                (s.valid, s.fault_latched, s.quarantined),
                (true, true, quarantine)
            );
            assert_eq!(s.last_fault, expected);
            assert_eq!(
                s.sysfs_fields(4),
                Some([6, 0, words[0].into(), sec.into(), ded.into()])
            );
            for (i, value) in [u64::from(sec), u64::from(ded), 1, u64::from(quarantine)]
                .into_iter()
                .enumerate()
            {
                assert_eq!(s.sysfs_fields(i as u32).unwrap()[0], value);
            }
            let mut detailed = [0; 56];
            detailed[0] = 9;
            detailed[4] = 6;
            assert_eq!(
                s.rm_control(CMD_ECC_GET_DETAILED_ERROR_COUNTS, &mut detailed),
                status::OK
            );
            let count = |b: &[u8], pos| u64::from_le_bytes(b[pos..pos + 8].try_into().unwrap());
            assert_eq!(
                (detailed[16], count(&detailed, 24), count(&detailed, 40)),
                (1, sec.into(), ded.into())
            );
            let mut fb = [0; 1552];
            assert_eq!(s.rm_control(CMD_FB_ECC_GET_ERRORS, &mut fb), status::OK);
            assert_eq!((fb[0], fb[4], fb[8]), (0, 2, 16));
            assert_eq!(
                (count(&fb, 0x50 + 6 * 96), count(&fb, 0x58 + 6 * 96)),
                (ded.into(), sec.into())
            );
            assert_eq!(gpu.writes, 2);
        }
    }

    #[test]
    fn ecc_requires_exact_chip_topology_and_enabled_control_before_fbpa_reads() {
        for (chip,topology) in [
            (0xffff_ffff,[16,0,1]),(0x1620_00a1,[16,0,1]),
            (BOOT0_GV100,[15,0,1]),(BOOT0_GV100,[16,1,1]),
            (BOOT0_GV100,[16,0,0]),(BOOT0_GV100,[16,0,0xbadf5041]),
        ] {
            let mut gpu=MockGv100::new(65);
            gpu.boot0=chip;
            gpu.ecc_topology=topology;
            let mut ecc=Gv100FbpaEccCollector::default();
            ecc.sweep(&mut gpu,&mut HbmSession::default(),|_|{},|_,_,_|panic!());
            assert_eq!(gpu.ecc_reads,0);
            assert!(!ecc.sample.valid);
            assert_eq!(gpu.writes,0);
        }
    }

    #[test]
    fn ecc_bus_error_revokes_raise_and_withholds_totals_until_recovery() {
        let mut gpu = MockGv100::new(65);
        let mut hbm = HbmSession::default();
        let mut ecc = Gv100FbpaEccCollector::default();
        hbm.request(&mut gpu, 82, |_| {});
        gpu.ecc_words = [0, 0xbadf5040, 0];
        ecc.sweep(&mut gpu, &mut hbm, |_| {}, |_, _, _| panic!());
        assert!(!ecc.sample.valid && !ecc.sample.fault_latched);
        for index in 0..5 {
            assert_eq!(ecc.sample.sysfs_fields(index), None);
        }
        assert_eq!(gpu.coeff, [0x0001_4102; FBPA_COUNT]);
        assert_eq!(
            ecc.sample.rm_control(CMD_FB_ECC_GET_ERRORS, &mut [0; 1552]),
            status::NOT_SUPPORTED
        );
        gpu.ecc_words = [0; 3];
        ecc.sweep(&mut gpu, &mut hbm, |_| {}, |_, _, _| panic!());
        assert!(ecc.sample.valid && hbm.inhibited());
        assert_eq!(hbm.request(&mut gpu, 74, |_| {}), HbmUnlockStatus::Skipped);
        assert_eq!(gpu.writes, 2);
    }

    #[test]
    fn preexisting_counts_overflow_and_failed_restore_preserve_containment() {
        let mut gpu = MockGv100::new(65);
        let mut hbm = HbmSession::default();
        let mut ecc = Gv100FbpaEccCollector::default();
        gpu.ecc_words = [0, 137, 0];
        ecc.sweep(&mut gpu, &mut hbm, |_| {}, |_, _, _| {});
        assert_eq!(ecc.sample.dram_corrected_total, 137);
        assert_eq!(hbm.request(&mut gpu, 74, |_| {}), HbmUnlockStatus::Skipped);
        assert_eq!(gpu.writes, 0);
        gpu.ecc_words = [0x20000, 0, 0];
        ecc.sweep(&mut gpu, &mut hbm, |_| {}, |_, _, _| {});
        assert!(ecc.sample.quarantined && !ecc.sample.valid);
        gpu.ecc_words = [0; 3];
        ecc.sweep(&mut gpu, &mut hbm, |_| {}, |_, _, _| panic!());
        assert!(!ecc.sample.valid);
        let mut hbm = HbmSession::default();
        let mut ecc = Gv100FbpaEccCollector::default();
        hbm.request(&mut gpu, 82, |_| {});
        gpu.ecc_words = [2, 1, 0];
        gpu.dropped_writes = 1;
        ecc.sweep(&mut gpu, &mut hbm, |_| {}, |_, _, _| {});
        assert!(ecc.sample.quarantined && hbm.unknown());
        assert_eq!(
            hbm.request(&mut gpu, 74, |_| {}),
            HbmUnlockStatus::ClockUnknown
        );
    }

    #[test]
    fn gv100_hbm_unlock_877_to_1053_and_restore() {
        let mut gpu = MockGv100::new(65);
        assert_eq!(HbmCoeff(gpu.coeff[0]).khz(), 877_500);
        let st = unlock_gv100_hbm(&mut gpu, DEFAULT_TARGET_NDIV, |_| {});
        assert_eq!(
            st,
            HbmUnlockStatus::Unlocked {
                from: HbmCoeff(0x0001_4102),
                to: HbmCoeff(0x0001_4e02),
                lock_us: 0,
            }
        );
        assert!(!gpu.read_forbidden);
        assert_eq!(HbmCoeff(gpu.coeff[0]).khz(), 1_053_000);
        assert!(restore_gv100_hbm(&mut gpu, HbmCoeff(0x0001_4102), |_| {}));
        assert_eq!(HbmCoeff(gpu.coeff[0]).khz(), 877_500);
    }

    #[test]
    fn late_raise_and_second_raise_restore_the_first_baseline() {
        let mut gpu = MockGv100::new(65);
        let mut session = HbmSession::default();
        assert_eq!(session.request(&mut gpu, 0, |_| {}), HbmUnlockStatus::Skipped);
        assert_eq!(gpu.writes, 0);
        session.request(&mut gpu, 68, |_| {});
        session.request(&mut gpu, 74, |_| {});
        assert_eq!(HbmCoeff(gpu.coeff[0]).khz(), 999_000);
        session.request(&mut gpu, 82, |_| {});
        assert_eq!(HbmCoeff(gpu.coeff[0]).khz(), 1_107_000);
        let original = HbmCoeff(0x0001_4102);
        assert_eq!(session.request(&mut gpu, 0, |_| {}), HbmUnlockStatus::Restored { original });
        assert_eq!(gpu.coeff, [original.0; FBPA_COUNT]);
        session.request(&mut gpu, 74, |_| {});
        assert!(session.restore(&mut gpu, |_| {}));
        assert_eq!(gpu.coeff, [original.0; FBPA_COUNT]);
    }

    #[test]
    fn failed_verification_distinguishes_confirmed_rollback_from_unknown() {
        let mut gpu = MockGv100::new(65);
        let mut session = HbmSession::default();
        gpu.dropped_writes = 1;
        let previous = HbmCoeff(gpu.coeff[0]);
        assert_eq!(session.request(&mut gpu, 74, |_| {}), HbmUnlockStatus::RolledBack { previous });
        assert_eq!(gpu.coeff, [previous.0; FBPA_COUNT]);
        gpu.dropped_writes = 2;
        assert_eq!(session.request(&mut gpu, 74, |_| {}), HbmUnlockStatus::ClockUnknown);
        let writes = gpu.writes;
        assert_eq!(session.request(&mut gpu, 68, |_| {}), HbmUnlockStatus::ClockUnknown);
        assert!(!session.restore(&mut gpu, |_| {}));
        assert_eq!(gpu.writes, writes);
    }

    #[test]
    fn failed_explicit_restore_inhibits_later_writes() {
        let mut gpu = MockGv100::new(65);
        let mut session = HbmSession::default();
        session.request(&mut gpu, 74, |_| {});
        gpu.dropped_writes = 1;
        assert_eq!(session.request(&mut gpu, 0, |_| {}), HbmUnlockStatus::ClockUnknown);
        let writes = gpu.writes;
        assert!(!session.restore(&mut gpu, |_| {}));
        assert_eq!(gpu.writes, writes);
    }

    #[test]
    fn gv100_hbm_leaves_v100s_untouched_and_skips_non_gv100() {
        let mut v100s = MockGv100::new(82);
        assert_eq!(
            unlock_gv100_hbm(&mut v100s, DEFAULT_TARGET_NDIV, |_| {}),
            HbmUnlockStatus::AlreadyAtOrAbove {
                current: HbmCoeff(0x0001_5202),
            }
        );
        assert_eq!(v100s.writes, 0);

        let mut other = MockGv100::new(65);
        other.boot0 = 0x1620_00a1; // TU102
        assert_eq!(
            unlock_gv100_hbm(&mut other, DEFAULT_TARGET_NDIV, |_| {}),
            HbmUnlockStatus::Skipped
        );
        assert_eq!(other.writes, 0);
    }
}
