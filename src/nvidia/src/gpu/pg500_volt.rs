//! PG500 VID0 transfer and per-attachment rail ownership.
use super::{
    pg500_rom::Board,
    pmu_volt::{RailStatus, MAX_VOLT_STEP_UV},
    registers::RegisterIo,
};

pub const MAX_UV: u32 = 825_000;
pub const BOOT_NDIV: u16 = 172;
/// Consecutive supervised ticks a raised rail must hold its verified duty
/// before a graphics clock above `BOOT_NDIV` is allowed.
pub const DWELL_TICKS: u8 = 3;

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

    /// One PWM count in microvolts.
    fn step(&self, b: &Board) -> u32 {
        b.scale_uv as u32 / self.period
    }

    pub fn accepts(&self, b: &Board, target: u32) -> bool {
        (self.uv..=MAX_UV.min(b.max_uv)).contains(&target) && self.uv >= b.min_uv
    }
}

pub trait RailIo {
    fn sample(&mut self) -> Option<Pwm>;
    /// Send the device, rail, rail and policy groups, then `VOLT_LOAD`.
    fn load(&mut self, boot: Pwm) -> bool;
    /// `VOLT_RAIL_GET_VOLTAGE` for the LOGIC rail.
    fn get(&mut self) -> Option<u32>;
    /// Rail `GET_STATUS`: the firmware's current voltage and its ceiling.
    fn status(&mut self) -> Option<RailStatus>;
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
    /// Last rail status the firmware returned, for the log.
    pub status: Option<RailStatus>,
    /// The firmware ceiling was read back at or above `MAX_UV`. No SET is
    /// sent before this is true.
    verified: bool,
    stable: u8,
    held_duty: u32,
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

    /// A request equal to the boot voltage loads VOLT and reads it back. It
    /// never moves the rail.
    pub fn probe_only(&self, board: &Board, uv: u32) -> bool {
        uv != 0
            && self
                .boot
                .is_some_and(|boot| uv == boot.uv && boot.accepts(board, uv))
    }

    /// Any voltage above boot may be raised with the clocks in the boot-rail
    /// envelope. Which clocks it later permits is `ceiling`'s decision.
    pub fn can_raise(&self, board: &Board, uv: u32) -> bool {
        !self.inhibited
            && !self.restore_pending
            && self.boot.is_some_and(|boot| {
                boot.accepts(board, uv)
                    && uv > boot.uv
                    && boot.period * MAX_VOLT_STEP_UV >= board.scale_uv as u32
            })
    }

    /// The request needs PMU VOLT work: a raise, or the first probe.
    pub fn wants(&self, board: &Board, uv: u32) -> bool {
        self.can_raise(board, uv)
            || (!self.inhibited
                && !self.restore_pending
                && !self.load_attempted
                && self.probe_only(board, uv))
    }

    /// Serve the request in this pass. `low_clocks` is the verified
    /// boot-rail clock envelope and `supervised` a clear supervisor with
    /// live sensors. The graphics clock request is deliberately not an input.
    pub fn serve_now(&self, board: &Board, uv: u32, low_clocks: bool, supervised: bool) -> bool {
        low_clocks && supervised && self.wants(board, uv)
    }

    /// Return an owned rail to boot in this pass: the request changed, the
    /// rail was inhibited, or the supervisor reports pressure or lost sensors.
    pub fn lower_now(&self, uv: u32, low_clocks: bool, supervised: bool) -> bool {
        low_clocks && self.restore_pending && (!supervised || !self.holds(uv))
    }

    /// The rail is raised for exactly this request.
    pub fn holds(&self, uv: u32) -> bool {
        !self.inhibited && self.target == Some(uv)
    }

    pub fn verified(&self) -> bool {
        self.verified
    }

    pub fn stable_ticks(&self) -> u8 {
        self.stable
    }

    /// Once per supervised tick, before any rail change in that tick. Counts
    /// ticks on which the raised rail showed the same in-tolerance duty with
    /// a responsive PMU and a live power reading. Anything else restarts it.
    pub fn settle(&mut self, b: &Board, sample: Option<Pwm>, healthy: bool) {
        let duty = self
            .boot
            .zip(self.target)
            .zip(sample)
            .filter(|((boot, target), pwm)| {
                healthy
                    && !self.inhibited
                    && pwm.period == boot.period
                    && pwm.duty.abs_diff(boot.expected(b, *target)) <= 1
                    && pwm.uv > boot.uv
                    && pwm.uv <= MAX_UV
            })
            .map(|(_, pwm)| pwm.duty);
        self.stable = match duty {
            Some(duty) if duty == self.held_duty => self.stable.saturating_add(1),
            _ => 0,
        };
        self.held_duty = duty.unwrap_or(u32::MAX);
    }

    pub fn ceiling(&self, board: &Board, sample: Option<Pwm>, requested_uv: u32) -> u16 {
        let (Some(boot), Some(pwm)) = (self.boot, sample) else {
            return BOOT_NDIV;
        };
        if self.inhibited
            || self.target != Some(requested_uv)
            || self.stable < DWELL_TICKS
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

    /// The firmware must report the rail at boot and a ceiling that admits
    /// both the request and the whole PG500 range.
    fn read_back(&mut self, io: &mut impl RailIo, b: &Board, target: u32) -> bool {
        let Some(boot) = self.boot else { return false };
        self.status = io.status();
        self.verified = self.status.is_some_and(|s| {
            s.cur_uv.abs_diff(boot.uv) <= boot.step(b) && s.max_uv >= MAX_UV && s.max_uv >= target
        });
        self.verified
    }

    /// One request from the supervisor, with all clocks in the boot-rail
    /// envelope. Zero returns an owned rail to boot. The boot voltage loads
    /// and reads back without a SET. A higher voltage also raises the rail.
    pub fn request(&mut self, io: &mut impl RailIo, b: &Board, target: u32) {
        let Some(boot) = self.boot else { return };
        if target == 0 {
            if self.restore_pending && self.loaded {
                self.restore_after_clocks(io, b, true);
            }
            return;
        }
        if self.inhibited || !boot.accepts(b, target) {
            return;
        }
        if !self.loaded {
            self.load(io, b, target);
        }
        if target > boot.uv && !self.inhibited {
            self.raise(io, b, target);
        }
    }

    fn load(&mut self, io: &mut impl RailIo, b: &Board, target: u32) {
        let Some(boot) = self.boot else { return };
        if io.sample() != Some(boot) {
            self.inhibited = true;
            return;
        }
        self.load_attempted = true;
        self.loaded = io.load(boot);
        let got = if self.loaded { io.get() } else { None };
        let read_back = self.loaded && self.read_back(io, b, target);
        let after = io.sample();
        self.inhibited = !read_back
            || after != Some(boot)
            || !got.is_some_and(|uv| uv.abs_diff(boot.uv) <= boot.step(b));
        // A failed load may already have touched the rail. Never report
        // restoration on an unreadable or changed PWM without verification.
        if self.inhibited && after != Some(boot) {
            self.restore_pending = true;
            // Without a verified ceiling this sends nothing and stays pending.
            self.restore(io, b);
        }
    }

    /// Called only while all clocks are known to be in their boot-rail envelope.
    pub fn raise(&mut self, io: &mut impl RailIo, b: &Board, target: u32) -> bool {
        let Some(boot) = self.boot else { return false };
        if !self.loaded || self.inhibited || !boot.accepts(b, target) || target <= boot.uv {
            return false;
        }
        self.restore_pending = true;
        self.stable = 0;
        let raised =
            self.at_boot(io.sample()) && self.read_back(io, b, target) && self.ramp(io, b, target);
        let after = if raised { io.sample() } else { None }.filter(|p| {
            p.period == boot.period
                && p.duty.abs_diff(boot.expected(b, target)) <= 1
                && p.uv > boot.uv
                && p.uv <= MAX_UV
        });
        if let Some(after) = after {
            self.target = Some(target);
            self.held_duty = after.duty;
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
        self.stable = 0;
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
            // The ceiling the firmware applies to a SET was never read back.
            if !self.verified {
                return false;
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

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Op {
        Group(u8),
        Load,
        Get,
        Status,
        Set(u32),
    }

    /// The signed firmware as far as the disassembly fixes it: the rail
    /// ceiling is written only by a rail SET on an existing group, a SET
    /// target is cut to that ceiling, and the device clamps last.
    struct Fw {
        board: Board,
        pwm: Pwm,
        ops: Vec<Op>,
        device: (u32, u32),
        rail_sets: u8,
        ceiling: u32,
        cur_uv: u32,
        refuse_class: u8,
        no_update: bool,
        no_status: bool,
        fail_on: usize,
        stuck_on: usize,
    }

    impl Fw {
        fn sets(&self) -> Vec<u32> {
            self.ops
                .iter()
                .filter_map(|op| match op {
                    Op::Set(uv) => Some(*uv),
                    _ => None,
                })
                .collect()
        }
        fn status_entry(&self) -> [u8; pmu_volt::VOLT_RAIL_STATUS_ENTRY_BYTES] {
            let mut e = [0; pmu_volt::VOLT_RAIL_STATUS_ENTRY_BYTES];
            e[0] = pmu_volt::PG500_RAIL_TYPE;
            e[0x0c..0x10].copy_from_slice(&self.cur_uv.to_le_bytes());
            e[0x10..0x14].copy_from_slice(&self.cur_uv.to_le_bytes());
            e[0x20..0x24].copy_from_slice(&self.ceiling.to_le_bytes());
            e
        }
    }

    impl pmu_volt::GroupIo for Fw {
        fn set(&mut self, class: u8, offset: u32, header: &[u8], entry: &[u8]) -> bool {
            self.ops.push(Op::Group(class));
            if class == self.refuse_class {
                return false;
            }
            let word = |i: usize| u32::from_le_bytes(entry[i..i + 4].try_into().unwrap());
            match class {
                pmu_volt::CLASS_VOLT_DEVICE => {
                    assert_eq!(
                        (offset, header.len(), entry.len()),
                        (pmu_volt::SS_OFF_VOLT_DEVICE_SET, 0x10, 0x40)
                    );
                    // The constructor refuses a zero or inverted range.
                    assert!(word(12) != 0 && word(12) <= word(16));
                    self.device = (word(12), word(16));
                }
                pmu_volt::CLASS_VOLT_RAIL => {
                    assert_eq!(
                        (offset, header.len(), entry.len()),
                        (pmu_volt::SS_OFF_VOLT_RAIL_SET, 0x20, 0x50)
                    );
                    self.rail_sets += 1;
                    // Dynamic update with no limit equations: unlimited.
                    if self.rail_sets > 1
                        && !self.no_update
                        && entry[6..16].iter().all(|b| *b == 0xff)
                    {
                        self.ceiling = u32::MAX;
                    }
                }
                _ => assert_eq!(
                    (class, offset, header.len(), entry.len()),
                    (
                        pmu_volt::CLASS_VOLT_POLICY,
                        pmu_volt::SS_OFF_VOLT_POLICY_SET,
                        0x10,
                        0x20
                    )
                ),
            }
            true
        }
        fn load(&mut self) -> u32 {
            self.ops.push(Op::Load);
            self.cur_uv = self.pwm.uv.clamp(self.device.0, self.device.1);
            0
        }
    }

    impl RailIo for Fw {
        fn sample(&mut self) -> Option<Pwm> {
            Some(self.pwm)
        }
        fn load(&mut self, boot: Pwm) -> bool {
            let board = self.board;
            pmu_volt::pg500_load(self, &board, boot) == 0
        }
        fn get(&mut self) -> Option<u32> {
            self.ops.push(Op::Get);
            Some(self.cur_uv)
        }
        fn status(&mut self) -> Option<pmu_volt::RailStatus> {
            self.ops.push(Op::Status);
            if self.no_status {
                return None;
            }
            pmu_volt::parse_volt_rail_status_entry(&self.status_entry())
        }
        fn set(&mut self, target: u32) -> bool {
            self.ops.push(Op::Set(target));
            let count = self.sets().len();
            if count != self.stuck_on {
                let uv = target.min(self.ceiling).clamp(self.device.0, self.device.1);
                self.cur_uv = uv;
                self.pwm =
                    Pwm::decode(&self.board, 160, self.pwm.expected(&self.board, uv)).unwrap();
            }
            count != self.fail_on
        }
    }

    const LOAD: [Op; 7] = [
        Op::Group(pmu_volt::CLASS_VOLT_DEVICE),
        Op::Group(pmu_volt::CLASS_VOLT_RAIL),
        Op::Group(pmu_volt::CLASS_VOLT_RAIL),
        Op::Group(pmu_volt::CLASS_VOLT_POLICY),
        Op::Load,
        Op::Get,
        Op::Status,
    ];

    fn setup() -> (Board, Rail, Fw) {
        let b = board();
        let boot = Pwm::decode(&b, 160, 67).unwrap();
        let rail = Rail {
            boot: Some(boot),
            ..Rail::default()
        };
        (
            b,
            rail,
            Fw {
                board: b,
                pwm: boot,
                ops: Vec::new(),
                device: (0, 0),
                rail_sets: 0,
                ceiling: 0,
                cur_uv: 0,
                refuse_class: 0,
                no_update: false,
                no_status: false,
                fail_on: 0,
                stuck_on: 0,
            },
        )
    }

    fn dwell(rail: &mut Rail, b: &Board, hw: &mut Fw) {
        for _ in 0..DWELL_TICKS {
            rail.settle(b, hw.sample(), true);
        }
    }

    #[test]
    fn requires_measured_bracket_and_clock_acknowledgement_before_restore() {
        let (b, mut rail, mut hw) = setup();
        for bad in [718749, 825001, 910000] {
            rail.request(&mut hw, &b, bad);
            assert!(!rail.raise(&mut hw, &b, bad));
            assert!(hw.ops.is_empty() && !rail.load_attempted);
        }
        rail.request(&mut hw, &b, 0);
        assert!(hw.ops.is_empty());
        assert!(rail.boot.unwrap().accepts(&b, 718750));
        assert!(rail.boot.unwrap().accepts(&b, 825000));
        assert_eq!(rail.ceiling(&b, hw.sample(), 781250), 172);
        rail.request(&mut hw, &b, 781250);
        assert!(rail.holds(781250) && rail.verified());
        assert_eq!(hw.sets(), [743750, 768750, 781250]);
        // Load, then the ceiling is read back again before the first SET.
        assert_eq!(hw.ops[..7], LOAD);
        assert_eq!(hw.ops[7], Op::Status);
        dwell(&mut rail, &b, &mut hw);
        assert_eq!(rail.ceiling(&b, hw.sample(), 781250), 184);
        assert_eq!(rail.ceiling(&b, Pwm::decode(&b, 160, 76), 781250), 183);
        assert_eq!(rail.ceiling(&b, None, 781250), 172);
        assert_eq!(rail.ceiling(&b, hw.sample(), 0), 172);
        assert!(!rail.restore_after_clocks(&mut hw, &b, false));
        assert_eq!(hw.sets().len(), 3);
        assert!(rail.restore_pending);
        assert!(rail.restore_after_clocks(&mut hw, &b, true));
        assert_eq!(&hw.sets()[3..], [756250, 731250, 718750]);
        assert_eq!(hw.sample(), rail.boot);
        assert!(!rail.restore_pending);
        // The groups are sent once per attachment.
        rail.request(&mut hw, &b, 775000);
        assert_eq!(hw.ops.iter().filter(|op| **op == Op::Load).count(), 1);
        assert!(rail.holds(775000));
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
                rail.request(&mut hw, &b, 781250);
                assert!(rail.inhibited && !rail.holds(781250));
                assert_eq!(hw.sample(), rail.boot);
                assert!(!rail.restore_pending);
                dwell(&mut rail, &b, &mut hw);
                assert_eq!(rail.ceiling(&b, hw.sample(), 781250), 172);
                assert!(hw
                    .sets()
                    .windows(2)
                    .all(|uv| uv[0].abs_diff(uv[1]) <= 25000));
            }
        }
    }

    #[test]
    fn failed_restore_keeps_ownership_and_clock_ack_is_required_on_retry() {
        let (b, mut rail, mut hw) = setup();
        rail.request(&mut hw, &b, 781250);
        assert!(rail.holds(781250));
        hw.stuck_on = hw.sets().len() + 1;
        assert!(!rail.restore_after_clocks(&mut hw, &b, true));
        assert!(rail.inhibited && rail.restore_pending);
        let count = hw.sets().len();
        assert!(!rail.restore_after_clocks(&mut hw, &b, false));
        assert_eq!(count, hw.sets().len());
        assert!(rail.restore_after_clocks(&mut hw, &b, true));
        assert_eq!(hw.sample(), rail.boot);
        assert!(!rail.restore_pending);
        assert!(!rail.can_raise(&b, 781250));
    }

    #[test]
    fn eligibility_separates_probe_raise_and_clock_bins() {
        let (b, mut rail, _) = setup();
        for uv in [0, 700000, 718749, 825001, 910000] {
            assert!(!rail.can_raise(&b, uv) && !rail.wants(&b, uv) && !rail.probe_only(&b, uv));
            assert_eq!(rail.requested_ceiling(&b, uv), BOOT_NDIV);
        }
        // The boot voltage is a probe, never a raise.
        assert!(rail.probe_only(&b, 718750) && rail.wants(&b, 718750));
        assert!(!rail.can_raise(&b, 718750));
        assert_eq!(rail.requested_ceiling(&b, 718750), BOOT_NDIV);
        // Below the sustained bin the rail may rise but the clocks may not.
        for uv in [725000, 743750, 768750] {
            assert!(rail.can_raise(&b, uv) && rail.wants(&b, uv) && !rail.probe_only(&b, uv));
            assert_eq!(rail.requested_ceiling(&b, uv), BOOT_NDIV);
        }
        for (uv, ndiv) in [(775000, 183), (781250, 184), (825000, 184)] {
            assert!(rail.can_raise(&b, uv));
            assert_eq!(rail.requested_ceiling(&b, uv), ndiv);
        }
        rail.boot = None;
        assert!(!rail.can_raise(&b, 781250) && !rail.wants(&b, 718750));
        assert_eq!(rail.requested_ceiling(&b, 781250), BOOT_NDIV);
        assert!(!rail.at_boot(None));
    }

    #[test]
    fn device_cage_is_boot_to_ceiling_and_rejects_out_of_range_boot_or_board() {
        let (b, rail, _) = setup();
        let boot = rail.boot.unwrap();
        assert_eq!((b.min_uv, b.max_uv), (300000, 1300000));
        assert_eq!(
            pmu_volt::pg500_device_cage(&b, boot.uv),
            Some((718750, 825000))
        );
        // The ROM maximum wins when it is the lower one.
        let low = Board {
            max_uv: 800000,
            ..b
        };
        assert_eq!(
            pmu_volt::pg500_device_cage(&low, boot.uv),
            Some((718750, 800000))
        );
        for (board, uv) in [
            (
                Board {
                    min_uv: 718751,
                    ..b
                },
                718750,
            ),
            (
                Board {
                    max_uv: 718749,
                    ..b
                },
                718750,
            ),
            (b, 825001),
            (b, 299999),
        ] {
            assert_eq!(pmu_volt::pg500_device_cage(&board, uv), None);
        }
        assert_eq!(
            pmu_volt::pg500_device_cage(&b, 825000),
            Some((825000, 825000))
        );
        // A boot PWM above the ceiling uploads nothing.
        let (mut dev, mut logic, mut policy) = ([0; 64], [0; 80], [0; 32]);
        let high = Pwm::decode(&b, 160, 85).unwrap();
        assert_eq!(high.uv, 831250);
        assert!(!pmu_volt::pg500_entries(
            &b,
            high,
            &mut dev,
            &mut logic,
            &mut policy
        ));
        assert_eq!((dev, logic, policy), ([0; 64], [0; 80], [0; 32]));
        let (_, mut rail, mut hw) = setup();
        rail.boot = Some(high);
        hw.pwm = high;
        assert_eq!(
            pmu_volt::pg500_load(&mut hw, &b, high),
            pmu_volt::LOAD_BAD_BOOT
        );
        assert!(hw.ops.is_empty());
    }

    #[test]
    fn load_sends_the_rail_group_twice_before_policy_and_load() {
        let (b, rail, mut hw) = setup();
        let boot = rail.boot.unwrap();
        assert_eq!(pmu_volt::pg500_load(&mut hw, &b, boot), 0);
        assert_eq!(hw.ops, LOAD[..5]);
        // Only the second rail SET makes the firmware write its ceiling.
        assert_eq!((hw.rail_sets, hw.ceiling), (2, u32::MAX));
        assert_eq!(hw.device, (718750, 825000));
        for class in [
            pmu_volt::CLASS_VOLT_DEVICE,
            pmu_volt::CLASS_VOLT_RAIL,
            pmu_volt::CLASS_VOLT_POLICY,
        ] {
            let (_, _, mut hw) = setup();
            hw.refuse_class = class;
            assert_eq!(
                pmu_volt::pg500_load(&mut hw, &b, boot),
                pmu_volt::LOAD_NOT_ISSUED
            );
            assert_eq!(hw.ops.last(), Some(&Op::Group(class)));
            assert!(!hw.ops.contains(&Op::Load));
        }
    }

    #[test]
    fn probe_only_loads_and_reads_back_without_a_set() {
        let (b, mut rail, mut hw) = setup();
        assert!(rail.serve_now(&b, 718750, true, true));
        rail.request(&mut hw, &b, 718750);
        assert_eq!(hw.ops, LOAD);
        assert!(rail.loaded && rail.load_attempted && rail.verified());
        assert!(!rail.inhibited && !rail.restore_pending && rail.target.is_none());
        assert_eq!(
            rail.status,
            Some(pmu_volt::RailStatus {
                cur_uv: 718750,
                max_uv: u32::MAX
            })
        );
        assert_eq!(hw.sample(), rail.boot);
        // The probe is not repeated, moves no clock bin and owes no restore.
        assert!(!rail.wants(&b, 718750) && !rail.serve_now(&b, 718750, true, true));
        rail.request(&mut hw, &b, 718750);
        rail.request(&mut hw, &b, 0);
        assert_eq!(hw.ops, LOAD);
        dwell(&mut rail, &b, &mut hw);
        assert_eq!(rail.ceiling(&b, hw.sample(), 718750), BOOT_NDIV);
        assert!(!rail.lower_now(0, true, true));
        // A later raise reuses the load and reads the ceiling again first.
        rail.request(&mut hw, &b, 743750);
        assert_eq!(hw.ops[7..], [Op::Status, Op::Set(743750)]);
        assert!(rail.holds(743750));
    }

    #[test]
    fn unverified_ceiling_refuses_every_set() {
        // (ceiling the firmware reports, status reply present, current µV skew)
        for (ceiling, no_status, skew) in [
            (0, false, 0),
            (300000, false, 0),
            (781250, false, 0),
            (824999, false, 0),
            (u32::MAX, true, 0),
            (u32::MAX, false, 6251),
        ] {
            for target in [718750, 743750, 781250, 825000] {
                let (b, mut rail, mut hw) = setup();
                rail.request(&mut hw, &b, target);
                assert!(rail.verified() && !rail.inhibited);
                // Start again with the same load but the faulty read-back.
                let (b, mut rail, mut hw) = (
                    b,
                    Rail {
                        boot: rail.boot,
                        ..Rail::default()
                    },
                    {
                        let (_, _, hw) = setup();
                        hw
                    },
                );
                hw.no_status = no_status;
                let boot = rail.boot.unwrap();
                assert_eq!(pmu_volt::pg500_load(&mut hw, &b, boot), 0);
                hw.ceiling = ceiling;
                hw.cur_uv += skew;
                hw.ops.clear();
                rail.loaded = true;
                rail.load_attempted = true;
                rail.request(&mut hw, &b, target);
                if target > boot.uv {
                    assert_eq!(hw.ops, [Op::Status]);
                    assert!(rail.inhibited);
                } else {
                    assert!(hw.ops.is_empty());
                }
                assert!(hw.sets().is_empty() && !rail.verified() && !rail.holds(target));
                assert!(!rail.restore_pending && hw.sample() == rail.boot);
                // Not even a restore may SET on an unverified ceiling.
                rail.restore_pending = true;
                hw.pwm = Pwm::decode(&b, 160, 70).unwrap();
                assert!(!rail.restore_after_clocks(&mut hw, &b, true));
                assert!(hw.sets().is_empty() && rail.restore_pending && rail.inhibited);
            }
        }
    }

    #[test]
    fn failed_read_back_at_load_inhibits_before_any_set() {
        // A firmware that never runs the dynamic update, then a lost reply.
        for (no_update, no_status) in [(true, false), (false, true)] {
            for target in [718750, 743750, 825000] {
                let (b, mut rail, mut hw) = setup();
                hw.no_update = no_update;
                hw.no_status = no_status;
                rail.request(&mut hw, &b, target);
                assert_eq!(hw.ops, LOAD);
                assert_eq!(hw.ceiling, if no_update { 0 } else { u32::MAX });
                assert!(rail.loaded && rail.inhibited && !rail.verified());
                assert!(hw.sets().is_empty() && !rail.restore_pending);
                assert!(!rail.wants(&b, target) && !rail.serve_now(&b, target, true, true));
                assert_eq!(rail.requested_ceiling(&b, 781250), BOOT_NDIV);
            }
        }
    }

    #[test]
    fn caged_device_holds_boot_when_the_rail_ceiling_is_zero() {
        // The first PG500 SET met a zero rail ceiling: 743,750 became zero
        // and the ROM device floor of 300,000 µV became the PWM request.
        let (b, rail, mut hw) = setup();
        let boot = rail.boot.unwrap();
        assert_eq!(pmu_volt::pg500_load(&mut hw, &b, boot), 0);
        hw.ceiling = 0;
        for target in [0, 300000, 743750, 825000, 1300000, u32::MAX] {
            assert!(RailIo::set(&mut hw, target));
            assert_eq!(hw.sample(), Some(boot));
        }
        hw.device = (b.min_uv, b.max_uv);
        assert!(RailIo::set(&mut hw, 743750));
        assert_eq!(hw.pwm.uv, 300000);
        // With the ceiling open the cage is the upper bound too.
        hw.device = (718750, 825000);
        hw.ceiling = u32::MAX;
        for (target, uv) in [(0, 718750), (743750, 743750), (1300000, 825000)] {
            assert!(RailIo::set(&mut hw, target));
            assert_eq!(hw.pwm.uv, uv);
        }
    }

    #[test]
    fn rail_raise_and_high_clock_are_separated_by_a_dwell() {
        let (b, mut rail, mut hw) = setup();
        // Served at low clocks whatever the clock request is. It needs the
        // envelope and the supervisor, nothing else.
        assert!(rail.serve_now(&b, 781250, true, true));
        assert!(!rail.serve_now(&b, 781250, false, true));
        assert!(!rail.serve_now(&b, 781250, true, false));
        rail.settle(&b, hw.sample(), true);
        rail.request(&mut hw, &b, 781250);
        assert!(rail.holds(781250));
        // The pass that raised the rail cannot also lift the clocks.
        assert_eq!(rail.stable_ticks(), 0);
        assert_eq!(rail.ceiling(&b, hw.sample(), 781250), BOOT_NDIV);
        // The rail stays up at low clocks while the request stands.
        assert!(!rail.lower_now(781250, true, true));
        for tick in 1..DWELL_TICKS {
            rail.settle(&b, hw.sample(), true);
            assert_eq!(rail.stable_ticks(), tick);
            assert_eq!(rail.ceiling(&b, hw.sample(), 781250), BOOT_NDIV);
        }
        rail.settle(&b, hw.sample(), true);
        assert_eq!(rail.ceiling(&b, hw.sample(), 781250), 184);
        assert!(DWELL_TICKS >= 3);

        // A lost power sample or PMU restarts the whole count. The first
        // good tick after a break only re-establishes the duty to hold.
        rail.settle(&b, hw.sample(), false);
        assert_eq!(rail.stable_ticks(), 0);
        assert_eq!(rail.ceiling(&b, hw.sample(), 781250), BOOT_NDIV);
        dwell(&mut rail, &b, &mut hw);
        assert_eq!(rail.stable_ticks(), DWELL_TICKS - 1);
        assert_eq!(rail.ceiling(&b, hw.sample(), 781250), BOOT_NDIV);
        rail.settle(&b, hw.sample(), true);
        assert_eq!(rail.ceiling(&b, hw.sample(), 781250), 184);
        // So does an unreadable PWM, or a duty that moved inside tolerance.
        rail.settle(&b, None, true);
        assert_eq!(rail.stable_ticks(), 0);
        dwell(&mut rail, &b, &mut hw);
        assert_eq!(rail.stable_ticks(), DWELL_TICKS - 1);
        rail.settle(&b, hw.sample(), true);
        assert_eq!(rail.stable_ticks(), DWELL_TICKS);
        hw.pwm = Pwm::decode(&b, 160, 76).unwrap();
        rail.settle(&b, hw.sample(), true);
        assert_eq!(rail.stable_ticks(), 0);
        assert_eq!(rail.ceiling(&b, hw.sample(), 781250), BOOT_NDIV);
        // The tick that saw the new duty is the one that set it to hold.
        dwell(&mut rail, &b, &mut hw);
        assert_eq!(rail.stable_ticks(), DWELL_TICKS);
        assert_eq!(rail.ceiling(&b, hw.sample(), 781250), 183);
        // Outside tolerance never counts.
        hw.pwm = Pwm::decode(&b, 160, 75).unwrap();
        dwell(&mut rail, &b, &mut hw);
        assert_eq!(rail.stable_ticks(), 0);
        hw.pwm = Pwm::decode(&b, 160, 77).unwrap();

        // A changed or zero request, or supervisor pressure, lowers the rail
        // once the clocks are verified low. Never before.
        for (uv, supervised) in [(0, true), (775000, true), (781250, false)] {
            assert!(rail.lower_now(uv, true, supervised));
            assert!(!rail.lower_now(uv, false, supervised));
            if uv != 781250 {
                assert_eq!(rail.ceiling(&b, hw.sample(), uv), BOOT_NDIV);
            }
        }
        rail.request(&mut hw, &b, 0);
        assert_eq!(hw.sample(), rail.boot);
        assert_eq!(rail.stable_ticks(), 0);
        assert!(!rail.lower_now(0, true, true));
        // A second raise starts a fresh dwell.
        rail.request(&mut hw, &b, 775000);
        assert!(rail.holds(775000));
        assert_eq!(rail.ceiling(&b, hw.sample(), 775000), BOOT_NDIV);
        dwell(&mut rail, &b, &mut hw);
        assert_eq!(rail.ceiling(&b, hw.sample(), 775000), 183);
    }

    #[test]
    fn rail_may_rise_below_the_clock_bins_and_never_lifts_the_clock_ceiling() {
        let (b, mut rail, mut hw) = setup();
        rail.request(&mut hw, &b, 725000);
        assert_eq!(hw.sets(), [725000]);
        assert_eq!(hw.pwm.duty, 68);
        assert!(rail.holds(725000) && rail.restore_pending);
        dwell(&mut rail, &b, &mut hw);
        assert_eq!(rail.stable_ticks(), DWELL_TICKS);
        assert_eq!(rail.ceiling(&b, hw.sample(), 725000), BOOT_NDIV);
        assert_eq!(rail.requested_ceiling(&b, 725000), BOOT_NDIV);
        rail.request(&mut hw, &b, 0);
        assert_eq!(hw.sets(), [725000, 718750]);
        assert_eq!(hw.sample(), rail.boot);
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
        fn word(s: &[u8], i: usize) -> u32 {
            u32::from_le_bytes(s[i..i + 4].try_into().unwrap())
        }
        // The device carries the cage, not the ROM range.
        assert_eq!(
            [
                word(&dev, 8),
                word(&dev, 12),
                word(&dev, 16),
                word(&dev, 20)
            ],
            [128, 718750, 825000, 6250]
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
        // No limit equation, so the dynamic update leaves the rail unlimited.
        assert_eq!(logic[6..16], [0xff; 10]);
        // Device indices: only the boot device at +0x11 is present.
        assert_eq!(logic[0x10..0x14], [0xff, 0, 0xff, 0xff]);
        assert_eq!((word(&logic, 24), word(&logic, 56)), (1, 718750));
        // LOGIC is read from +0x3d. +0x3c is never read and stays clear.
        assert_eq!((logic[0x3c], logic[0x3d]), (0, 1));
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

    #[test]
    fn rail_get_status_request_and_reply_use_the_firmware_offsets() {
        let mut rpc = [0; 20];
        rpc[1] = 14;
        rpc[0x10] = 0x12;
        rpc[0x11] = 1;
        assert_eq!(pmu_volt::build_volt_rail_get_status_rpc(), rpc);
        rpc[0x11] = 0;
        assert_eq!(pmu_volt::build_volt_boardobjgrp_set_rpc(0x12), rpc);
        assert_eq!(
            (
                pmu_volt::SS_OFF_VOLT_RAIL_STATUS,
                pmu_volt::VOLT_RAIL_STATUS_HDR_BYTES,
                pmu_volt::VOLT_RAIL_STATUS_ENTRY_BYTES
            ),
            (0x1e6da0, 0x10, 0x60)
        );
        let mut header = [0xff; 16];
        pmu_volt::write_volt_rail_status_grp_hdr(&mut header, 1);
        assert_eq!(header, [1, 32, 0x12, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0]);

        let (_, _, mut hw) = setup();
        hw.cur_uv = 718750;
        hw.ceiling = u32::MAX;
        let good = hw.status_entry();
        assert_eq!(
            pmu_volt::parse_volt_rail_status_entry(&good),
            Some(pmu_volt::RailStatus {
                cur_uv: 718750,
                max_uv: u32::MAX
            })
        );
        hw.ceiling = 0;
        assert_eq!(
            pmu_volt::parse_volt_rail_status_entry(&hw.status_entry())
                .unwrap()
                .max_uv,
            0
        );
        // An entry the firmware did not rewrite is not a reply.
        let poison = [pmu_volt::STATUS_POISON; 0x60];
        assert_eq!(pmu_volt::parse_volt_rail_status_entry(&poison), None);
        assert_eq!(pmu_volt::parse_volt_rail_status_entry(&[0; 0x60]), None);
        assert_eq!(pmu_volt::parse_volt_rail_status_entry(&[0xff; 0x60]), None);
        for at in [0, 0x0c, 0x10, 0x30, 0x34, 0x3c] {
            let mut bad = good;
            bad[at] ^= 1;
            assert_eq!(
                pmu_volt::parse_volt_rail_status_entry(&bad),
                None,
                "{at:#x}"
            );
        }
        // The limit words around the ceiling do not take its place.
        let mut other = good;
        other[0x14..0x20].fill(0x11);
        other[0x24..0x30].fill(0x22);
        assert_eq!(
            pmu_volt::parse_volt_rail_status_entry(&other),
            pmu_volt::parse_volt_rail_status_entry(&good)
        );
    }
}
