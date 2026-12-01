//! Passive FBPA ECC accounting for one GV100 attachment. No status or count
//! register is acknowledged or cleared. The runtime loop owns all sampling.
use super::{
    hbm_clock::{is_bus_error, HbmSession, BOOT0_GV100, FBPA_STRIDE},
    registers::RegisterIo,
};

const ACTIVE_FBPA_COUNT: u32 = 0x0002_243c;
const FBPA_DISABLE_MASK: u32 = 0x0002_1c14;
const ECC_CONTROL: u32 = 0x009a_050c;
const FBPA_BASE: u32 = 0x0090_0000;
const ECC_STATUS: u32 = 0x478;
const SEC_COUNT: u32 = 0x480;
const DED_COUNT: u32 = 0x488;
const SEC: u32 = 2;
const DED: u32 = 4;
const OVERFLOW: u32 = 0x0006_0000;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Fault {
    pub fbpa: u32,
    pub sub: u32,
    pub status: u32,
    pub sec_delta: u32,
    pub ded_delta: u32,
}

impl Fault {
    pub fn requires_quarantine(self) -> bool {
        self.ded_delta != 0 || (!is_bus_error(self.status) && self.status & (DED | OVERFLOW) != 0)
    }
}

/// Published together after the sweep. The counts are volatile for this attachment.
#[repr(C)]
#[derive(Default, Debug)]
pub struct Sample {
    pub dram_corrected_total: u64,
    pub dram_uncorrected_total: u64,
    pub lanes: [[u32; 2]; 32],
    pub last_fault: Fault,
    pub valid: bool,
    pub fault_latched: bool,
    pub quarantined: bool,
}

#[derive(Default)]
pub struct Gv100FbpaEccCollector {
    pub sample: Sample,
    previous_status: [u32; 32],
    discontinuity: bool,
}

fn read(regs: &mut impl RegisterIo, at: u32) -> Option<u32> {
    regs.read32(at).ok().filter(|v| !is_bus_error(*v))
}

// Keep the C hwmon snapshot layout identical across the FFI boundary.
const _: () =
    assert!(core::mem::size_of::<Sample>() == 296 && core::mem::offset_of!(Sample, valid) == 292);

impl Gv100FbpaEccCollector {
    /// The closed-loop HBM control supports the complete 16-partition topology.
    /// With a missing partition, an unreadable sample, or an unprovable counter
    /// wrap, a raised clock loses its admission and must be restored.
    #[inline(never)]
    pub fn sweep(
        &mut self,
        regs: &mut impl RegisterIo,
        hbm: &mut HbmSession,
        mut delay: impl FnMut(u32),
        mut log: impl FnMut(Fault, u64, u64),
    ) {
        let mut complete = read(regs, 0) == Some(BOOT0_GV100)
            && read(regs, ACTIVE_FBPA_COUNT) == Some(16)
            && read(regs, FBPA_DISABLE_MASK) == Some(0)
            && read(regs, ECC_CONTROL).is_some_and(|v| v & 1 != 0);
        if complete {
            for (lane, previous) in self.sample.lanes.iter_mut().enumerate() {
                let fbpa = lane as u32 / 2;
                let sub = lane as u32 % 2;
                let base = FBPA_BASE + fbpa * FBPA_STRIDE + sub * 4;
                let st = read(regs, base + ECC_STATUS);
                let sec = read(regs, base + SEC_COUNT);
                let ded = read(regs, base + DED_COUNT);
                complete &= st.is_some() && sec.is_some() && ded.is_some();
                let flags = st.unwrap_or_default() & (SEC | DED | OVERFLOW);
                let delta = |current: Option<u32>, prev: &mut u32, lost: &mut bool| {
                    let Some(n) = current else { return 0 };
                    // There is no owned clear. A backwards count cannot be
                    // distinguished from a hardware reset or multiple wraps.
                    *lost |= n < *prev;
                    let diff = n.saturating_sub(*prev);
                    *prev = n;
                    diff
                };
                let ds = delta(sec, &mut previous[0], &mut self.discontinuity);
                let dd = delta(ded, &mut previous[1], &mut self.discontinuity);
                self.sample.dram_corrected_total += u64::from(ds);
                self.sample.dram_uncorrected_total += u64::from(dd);
                let new_flags = flags & !self.previous_status[lane];
                if st.is_some() {
                    self.previous_status[lane] = flags;
                }
                self.discontinuity |= flags & OVERFLOW != 0;
                if ds != 0 || dd != 0 || new_flags != 0 {
                    let f = Fault {
                        fbpa,
                        sub,
                        status: st.unwrap_or(u32::MAX),
                        sec_delta: ds,
                        ded_delta: dd,
                    };
                    self.sample.last_fault = f;
                    self.sample.fault_latched = true;
                    self.sample.quarantined |= f.requires_quarantine();
                    log(
                        f,
                        self.sample.dram_corrected_total,
                        self.sample.dram_uncorrected_total,
                    );
                    hbm.inhibit();
                    if !hbm.restore(regs, &mut delay) {
                        self.sample.quarantined = true;
                    }
                }
            }
            complete &= read(regs, 0) == Some(BOOT0_GV100);
        }
        self.sample.valid = complete && !self.discontinuity;
        if !self.sample.valid && hbm.raised() {
            hbm.inhibit();
            if !hbm.restore(regs, delay) {
                self.sample.quarantined = true;
            }
        }
    }
}

impl Sample {
    /// Driver sysfs ABI. A scalar uses the first element. The last-fault
    /// attribute uses FBPA, subpartition, raw status, SEC delta and DED delta.
    pub fn sysfs_fields(&self, index: u32) -> Option<[u64; 5]> {
        if !self.valid {
            return None;
        }
        let scalar = match index {
            0 => self.dram_corrected_total,
            1 => self.dram_uncorrected_total,
            2 => u64::from(self.fault_latched),
            3 => u64::from(self.quarantined),
            4 if self.fault_latched => {
                let f = self.last_fault;
                return Some([f.fbpa, f.sub, f.status, f.sec_delta, f.ded_delta].map(u64::from));
            }
            _ => return None,
        };
        Some([scalar, 0, 0, 0, 0])
    }

    /// R580 unit 9 is device memory. The detailed and FB class controls order
    /// their two counts differently (_nv044862rm and _nv029277rm).
    pub fn rm_control(&self, cmd: u32, p: &mut [u8]) -> nv_rs_abi::NvStatus {
        use crate::rmapi::{
            gpu::{CMD_ECC_GET_DETAILED_ERROR_COUNTS, CMD_FB_ECC_GET_ERRORS},
            status,
        };
        if !self.valid {
            return status::NOT_SUPPORTED;
        }
        fn field(p: &[u8], pos: usize) -> u32 {
            u32::from_le_bytes([p[pos], p[pos + 1], p[pos + 2], p[pos + 3]])
        }
        match cmd {
            CMD_ECC_GET_DETAILED_ERROR_COUNTS => {
                if p.len() != 56 {
                    return status::INVALID_PARAM_STRUCT;
                }
                if field(p, 0) != 9 || field(p, 12) != 0 {
                    return status::NOT_SUPPORTED;
                }
                let fbpa = field(p, 4);
                let sub = field(p, 8);
                if fbpa >= 16 || sub >= 2 {
                    return status::INVALID_ARGUMENT;
                }
                let [sec, ded] = self.lanes[(2 * fbpa + sub) as usize];
                for v in &mut p[16..] {
                    *v = core::hint::black_box(0);
                }
                p[16] = 1;
                p[24..32].copy_from_slice(&u64::from(sec).to_le_bytes());
                p[40..48].copy_from_slice(&u64::from(ded).to_le_bytes());
            }
            CMD_FB_ECC_GET_ERRORS => {
                if p.len() != 1552 {
                    return status::INVALID_PARAM_STRUCT;
                }
                if field(p, 12) != 0 {
                    return status::NOT_SUPPORTED;
                }
                for v in p.iter_mut() {
                    *v = core::hint::black_box(0);
                }
                // Zero L2 slices, two DRAM subpartitions per FBPA, sixteen FBPAs.
                p[4] = 2;
                p[8] = 16;
                for (lane, [sec, ded]) in self.lanes.iter().enumerate() {
                    let at = 0x50 + (lane / 2) * 96 + (lane % 2) * 16;
                    p[at..at + 8].copy_from_slice(&u64::from(*ded).to_le_bytes());
                    p[at + 8..at + 16].copy_from_slice(&u64::from(*sec).to_le_bytes());
                }
            }
            _ => return status::NOT_SUPPORTED,
        }
        status::OK
    }
}
