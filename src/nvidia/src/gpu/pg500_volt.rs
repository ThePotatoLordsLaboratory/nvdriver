//! PG500 VID0 transfer and per-attachment rail ownership.
use super::{pg500_rom::Board, pmu_volt::MAX_VOLT_STEP_UV, registers::RegisterIo};

pub const MAX_UV: u32 = 825_000;
pub const BOOT_NDIV: u16 = 172;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pwm {
    pub period: u32,
    pub duty: u32,
    pub uv: u32,
}

impl Pwm {
    pub fn read(regs: &mut impl RegisterIo, board: &Board) -> Option<Self> {
        let period = regs.read32(0x20340).ok()?;
        let duty = regs.read32(0x20344).ok()?;
        Self::decode(board, period, duty)
    }

    pub fn decode(b: &Board, period: u32, duty: u32) -> Option<Self> {
        // Restrict this profile to the characterized device. Reject busy, bus
        // sentinels and reserved bits before doing arithmetic on the counters.
        if !(1..=0xfff).contains(&period)
            || duty > period
            || (b.base_uv, b.scale_uv, b.settle_us) != (300_000, 1_000_000, 128)
        {
            return None;
        }
        let uv = b.base_uv + duty * b.scale_uv as u32 / period;
        (b.min_uv..=b.max_uv)
            .contains(&uv)
            .then_some(Self { period, duty, uv })
    }

    fn expected(&self, b: &Board, target: u32) -> u32 {
        (((target - b.base_uv) as u64 * u64::from(self.period) + b.scale_uv as u64 / 2)
            / b.scale_uv as u64) as u32
    }

    pub fn accepts(&self, b: &Board, target: u32) -> bool {
        (self.uv..=MAX_UV.min(b.max_uv)).contains(&target) && self.uv >= b.min_uv
    }
}

pub trait RailIo {
    fn sample(&mut self) -> Option<Pwm>;
    /// Issue the synchronous SET and allow the board time to settle, even on error.
    fn set(&mut self, target: u32) -> bool;
}

#[derive(Default)]
pub struct Rail {
    pub boot: Option<Pwm>,
    pub load_attempted: bool,
    pub loaded: bool,
    pub inhibited: bool,
    pub target: Option<u32>,
    pub restore_pending: bool,
    last_set: Option<u32>,
}

impl Rail {
    pub fn at_boot(&self, sample: Option<Pwm>) -> bool {
        self.boot.zip(sample).is_some_and(|(boot, now)| {
            now.period == boot.period && now.duty.abs_diff(boot.duty) <= 1
        })
    }

    pub fn requested_ceiling(&self, board: &Board, uv: u32) -> u16 {
        if self.inhibited || !self.boot.is_some_and(|p| p.accepts(board, uv) && uv > p.uv) {
            BOOT_NDIV
        } else if uv >= 781_250 {
            184
        } else if uv >= 775_000 {
            183
        } else {
            BOOT_NDIV
        }
    }

    pub fn can_raise(&self, board: &Board, uv: u32) -> bool {
        !self.inhibited
            && !self.restore_pending
            && uv >= 775_000
            && self.boot.is_some_and(|boot| {
                boot.accepts(board, uv)
                    && uv > boot.uv
                    && boot.period * MAX_VOLT_STEP_UV >= board.scale_uv as u32
            })
    }

    pub fn ceiling(&self, board: &Board, sample: Option<Pwm>, requested_uv: u32) -> u16 {
        let (Some(boot), Some(pwm)) = (self.boot, sample) else {
            return BOOT_NDIV;
        };
        if self.inhibited
            || self.target != Some(requested_uv)
            || pwm.period != boot.period
            || pwm.duty.abs_diff(boot.expected(board, requested_uv)) > 1
            || pwm.uv <= boot.uv
            || pwm.uv > MAX_UV
        {
            return BOOT_NDIV;
        }
        // Use the stock sustained and peak brackets conservatively. A single
        // PWM count above boot is insufficient evidence for the peak bin.
        if pwm.uv >= 781_250 {
            184
        } else if pwm.uv >= 775_000 {
            183
        } else {
            BOOT_NDIV
        }
    }

    /// Called only while all clocks are known to be in their boot-rail envelope.
    pub fn raise(&mut self, io: &mut impl RailIo, b: &Board, target: u32) -> bool {
        let Some(boot) = self.boot else { return false };
        if !self.loaded || self.inhibited || !boot.accepts(b, target) || target <= boot.uv {
            return false;
        }
        self.restore_pending = true;
        if self.at_boot(io.sample())
            && self.ramp(io, b, target)
            && io.sample().is_some_and(|p| {
                p.period == boot.period
                    && p.duty.abs_diff(boot.expected(b, target)) <= 1
                    && p.uv >= 775_000
                    && p.uv > boot.uv
                    && p.uv <= MAX_UV
            })
        {
            self.target = Some(target);
            true
        } else {
            self.inhibited = true;
            self.restore(io, b);
            false
        }
    }

    /// Retain ownership on a missing clock acknowledgement so teardown can retry.
    pub fn restore_after_clocks(
        &mut self,
        io: &mut impl RailIo,
        board: &Board,
        clocks_verified: bool,
    ) -> bool {
        clocks_verified && self.restore(io, board)
    }

    fn restore(&mut self, io: &mut impl RailIo, b: &Board) -> bool {
        self.target = None;
        let Some(boot) = self.boot else { return false };
        let ok = self.ramp(io, b, boot.uv);
        self.restore_pending = !ok;
        self.inhibited |= !ok;
        ok
    }

    fn ramp(&mut self, io: &mut impl RailIo, b: &Board, target: u32) -> bool {
        let Some(boot) = self.boot else { return false };
        let Some(mut pwm) = io.sample() else {
            return false;
        };
        for _ in 0..48 {
            if pwm.period != boot.period {
                return false;
            }
            let expected = boot.expected(b, target);
            let last = self.last_set.unwrap_or(pwm.uv);
            if pwm.duty == expected && last == target {
                return true;
            }
            // A failed SET may have taken effect. Bound the next command
            // against both the wire request and what hardware actually did.
            let low = last.max(pwm.uv).saturating_sub(MAX_VOLT_STEP_UV);
            let high = last.min(pwm.uv).saturating_add(MAX_VOLT_STEP_UV);
            if low > high {
                return false;
            }
            let next = target.clamp(low, high);
            if !boot.accepts(b, next) {
                return false;
            }
            self.last_set = Some(next);
            if !io.set(next) {
                return false;
            }
            let Some(after) = io.sample() else {
                return false;
            };
            if after.period != boot.period
                || after.duty.abs_diff(boot.expected(b, next)) > 1
                || after.uv > MAX_UV
                || after.uv.abs_diff(pwm.uv) > MAX_VOLT_STEP_UV
                || (next != target && after.duty == pwm.duty && next == last)
            {
                return false;
            }
            if next == target {
                return after.duty != pwm.duty
                    || (target == boot.uv && after.duty.abs_diff(boot.duty) <= 1);
            }
            pwm = after;
        }
        false
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::gpu::{pg500_rom, pmu_unload, pmu_volt};
    use std::vec::Vec;

    fn board() -> Board {
        pg500_rom::parse(&pg500_rom::tests::fixture()).unwrap()
    }

    #[test]
    fn decodes_stock_pwm_and_refuses_busy_invalid_or_unrecognized_transfer() {
        let mut b = board();
        for (duty, uv) in [
            (64, 700000),
            (67, 718750),
            (68, 725000),
            (76, 775000),
            (77, 781250),
        ] {
            assert_eq!(Pwm::decode(&b, 160, duty).unwrap().uv, uv);
        }
        for (period, duty) in [
            (0, 0),
            (160, 161),
            (u32::MAX, 0),
            (160, u32::MAX),
            (160, 0xbad00043),
            (160, 0x80000043),
            (0x800000a0, 67),
        ] {
            assert!(Pwm::decode(&b, period, duty).is_none());
        }
        assert!(Pwm::decode(&b, 4095, 4095).is_some());
        b.scale_uv = -1;
        assert!(Pwm::decode(&b, 160, 67).is_none());
    }

    struct Mock {
        board: Board,
        pwm: Pwm,
        commands: Vec<u32>,
        fail_on: usize,
        stuck_on: usize,
    }

    impl RailIo for Mock {
        fn sample(&mut self) -> Option<Pwm> {
            Some(self.pwm)
        }
        fn set(&mut self, target: u32) -> bool {
            self.commands.push(target);
            if self.commands.len() != self.stuck_on {
                self.pwm =
                    Pwm::decode(&self.board, 160, self.pwm.expected(&self.board, target)).unwrap();
            }
            self.commands.len() != self.fail_on
        }
    }

    fn setup() -> (Board, Rail, Mock) {
        let b = board();
        let boot = Pwm::decode(&b, 160, 67).unwrap();
        let rail = Rail {
            loaded: true,
            boot: Some(boot),
            ..Rail::default()
        };
        (
            b,
            rail,
            Mock {
                board: b,
                pwm: boot,
                commands: Vec::new(),
                fail_on: 0,
                stuck_on: 0,
            },
        )
    }

    #[test]
    fn requires_measured_bracket_and_clock_acknowledgement_before_restore() {
        let (b, mut rail, mut hw) = setup();
        for bad in [0, 718749, 825001, 910000] {
            assert!(!rail.raise(&mut hw, &b, bad));
            assert!(hw.commands.is_empty());
        }
        assert!(rail.boot.unwrap().accepts(&b, 718750));
        assert!(rail.boot.unwrap().accepts(&b, 825000));
        assert_eq!(rail.ceiling(&b, hw.sample(), 781250), 172);
        assert!(rail.raise(&mut hw, &b, 781250));
        assert_eq!(hw.commands, [743750, 768750, 781250]);
        assert_eq!(rail.ceiling(&b, hw.sample(), 781250), 184);
        assert_eq!(rail.ceiling(&b, Pwm::decode(&b, 160, 76), 781250), 183);
        assert_eq!(rail.ceiling(&b, None, 781250), 172);
        assert_eq!(rail.ceiling(&b, hw.sample(), 0), 172);
        assert!(!rail.restore_after_clocks(&mut hw, &b, false));
        assert_eq!(hw.commands.len(), 3);
        assert!(rail.restore_pending);
        assert!(rail.restore_after_clocks(&mut hw, &b, true));
        assert_eq!(&hw.commands[3..], [756250, 731250, 718750]);
        assert_eq!(hw.sample(), rail.boot);
        assert!(!rail.restore_pending);
    }

    #[test]
    fn ambiguous_set_or_stuck_pwm_rolls_back_and_inhibits_high_clocks() {
        for fail in 1..=3 {
            for stuck in [true, false] {
                let (b, mut rail, mut hw) = setup();
                if stuck {
                    hw.stuck_on = fail;
                } else {
                    hw.fail_on = fail;
                }
                assert!(!rail.raise(&mut hw, &b, 781250));
                assert!(rail.inhibited);
                assert_eq!(hw.sample(), rail.boot);
                assert!(!rail.restore_pending);
                assert_eq!(rail.ceiling(&b, hw.sample(), 781250), 172);
                assert!(hw
                    .commands
                    .windows(2)
                    .all(|uv| uv[0].abs_diff(uv[1]) <= 25000));
            }
        }
    }

    #[test]
    fn failed_restore_keeps_ownership_and_clock_ack_is_required_on_retry() {
        let (b, mut rail, mut hw) = setup();
        assert!(rail.raise(&mut hw, &b, 781250));
        hw.stuck_on = hw.commands.len() + 1;
        assert!(!rail.restore_after_clocks(&mut hw, &b, true));
        assert!(rail.inhibited && rail.restore_pending);
        let count = hw.commands.len();
        assert!(!rail.restore_after_clocks(&mut hw, &b, false));
        assert_eq!(count, hw.commands.len());
        assert!(rail.restore_after_clocks(&mut hw, &b, true));
        assert_eq!(hw.sample(), rail.boot);
        assert!(!rail.restore_pending);
        assert!(!rail.can_raise(&b, 781250));
    }

    #[test]
    fn no_voltage_load_eligible_without_valid_boot_and_high_bin_request() {
        let (b, mut rail, _) = setup();
        for uv in [0, 700000, 718750, 725000, 825001, 910000] {
            assert!(!rail.can_raise(&b, uv));
            assert_eq!(rail.requested_ceiling(&b, uv), BOOT_NDIV);
        }
        for (uv, ndiv) in [(775000, 183), (781250, 184), (825000, 184)] {
            assert!(rail.can_raise(&b, uv));
            assert_eq!(rail.requested_ceiling(&b, uv), ndiv);
        }
        rail.boot = None;
        assert!(!rail.can_raise(&b, 781250));
        assert_eq!(rail.requested_ceiling(&b, 781250), BOOT_NDIV);
        assert!(!rail.at_boot(None));
    }

    #[test]
    fn firmware_group_fields_and_voltage_requests_use_pg500_wire_offsets() {
        let (b, rail, _) = setup();
        let (mut dev, mut logic, mut policy) = ([0; 64], [0; 80], [0; 32]);
        let boot = rail.boot.unwrap();
        assert!(!pmu_volt::pg500_entries(
            &b,
            Pwm { period: 0, ..boot },
            &mut dev,
            &mut logic,
            &mut policy
        ));
        assert!(pmu_volt::pg500_entries(
            &b,
            boot,
            &mut dev,
            &mut logic,
            &mut policy
        ));
        assert_eq!(logic[0x11], 0); // VOLT_LOAD must find device zero.
        fn word(s: &[u8], i: usize) -> u32 {
            u32::from_le_bytes(s[i..i + 4].try_into().unwrap())
        }
        assert_eq!(
            [
                word(&dev, 8),
                word(&dev, 12),
                word(&dev, 16),
                word(&dev, 20)
            ],
            [128, 300000, 1300000, 6250]
        );
        assert_eq!(
            [
                word(&dev, 28),
                word(&dev, 32),
                word(&dev, 36),
                word(&dev, 40)
            ],
            [160, 300000, 1000000, 4]
        );
        assert_eq!((dev[0], logic[0], policy[0]), (3, 2, 4));
        assert_eq!((word(&logic, 24), word(&logic, 56)), (1, 718750));
        assert_eq!(
            (word(&policy, 8), word(&policy, 12), word(&policy, 16)),
            (200, 0, 50000)
        );
        for uv in [718750, 743750, 775000, 781250] {
            let mut rpc = [0xff; pmu_volt::RPC_SIZE_VOLT_SET_VOLTAGE];
            pmu_volt::encode_volt_set_voltage_rpc(&mut rpc, 1, 0, uv);
            assert_eq!(&rpc[..3], &[0, 14, 2]);
            assert_eq!((word(&rpc, 0x1c), word(&rpc, 0x20)), (uv, uv));
        }
        let mut load = [0; 16];
        load[1] = 14;
        load[2] = 3;
        assert_eq!(pmu_volt::build_volt_load_rpc(), load);
        let mut detach = [0; 20];
        detach[1] = 15;
        detach[2] = 1;
        assert_eq!(pmu_unload::detach_request(), detach);
    }
}
