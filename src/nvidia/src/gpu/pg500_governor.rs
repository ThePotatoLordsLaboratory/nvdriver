//! Per-attachment supervisory policy. All time values use the monotonic clock.
use super::gv100_p0_boost::MIN_SAFE_GPC_NDIV;

const SECOND: u64 = 1_000_000_000;
pub const POWER: u32 = 1;
pub const THERMAL: u32 = 2;
pub const SENSOR: u32 = 4;

/// A missed power sample is bridged by the last fresh one for this long. It is shorter than the
/// three seconds after which a late tick, and the hwmon reading, count as lost. The INA3221
/// answers "no new conversion" when it is read twice within one conversion, as the sample taken
/// right after a rail change is; that is not a lost sensor.
const SAMPLE_GRACE: u64 = 2_500_000_000;
/// After a power trip the supervisor stays in `POWER` for at least this long, doubling per trip.
const REARM_BASE: u64 = 30 * SECOND;
const REARM_MAX: u64 = 900 * SECOND;
/// It clears only if the peak power over that hold left room for what a clear supervisor allows
/// (a raised rail costs about 1.3 times the power): at most this share of the limit.
const REARM_HEADROOM_PCT: u64 = 70;
/// A supervisor that stayed clear this long forgets its earlier trips.
const TRIP_FORGET: u64 = 120 * SECOND;

#[derive(Default)]
pub struct Governor {
    ceiling: u16,
    low_since: Option<u64>,
    high_since: Option<u64>,
    last_tick: Option<u64>,
    pub reason: u32,
    last_power: Option<(u32, u64)>,
    rearm_at: u64,
    rearm_peak_mw: u32,
    power_trips: u8,
    clear_since: Option<u64>,
}

pub fn active_limit(limits: [u32; 3], requested: u32) -> u32 {
    if requested == 0 {
        limits[1]
    } else {
        requested.clamp(limits[0], limits[2])
    }
}

impl Governor {
    /// Whether an HBM clock request may stand. Power pressure is shed with the core clock and
    /// the rail; the memory clock adds almost nothing to board power, and dropping it on every
    /// power trip made it jump back in one step under load. Its guards are heat, lost sensors
    /// and, in the caller, ECC.
    pub fn hbm_ok(&self) -> bool {
        self.reason & !POWER == 0
    }

    fn hold_len(&self) -> u64 {
        let shift = u32::from(self.power_trips.saturating_sub(1)).min(5);
        (REARM_BASE << shift).min(REARM_MAX)
    }

    /// The hold of a power trip is over and its window left headroom. A window without headroom
    /// starts another of the same length.
    fn rearmed(&mut self, now: u64, cap: u64) -> bool {
        if now < self.rearm_at {
            return false;
        }
        if u64::from(self.rearm_peak_mw) * 100 <= cap * REARM_HEADROOM_PCT {
            return true;
        }
        self.rearm_at = now + self.hold_len();
        self.rearm_peak_mw = 0;
        false
    }

    /// Returns the maximum permitted clock request and whether the supervisor is clear: no
    /// pressure and live sensors. A clear supervisor is what a rail raise and a clock above the
    /// boot-rail ceiling need. For the HBM clock see [`Governor::hbm_ok`].
    pub fn tick(
        &mut self,
        now: u64,
        request: u16,
        limit: u32,
        mw: Option<u32>,
        core_c: Option<u32>,
        hbm_c: Option<u32>,
    ) -> (u16, bool) {
        let first = self.last_tick.is_none();
        let delayed = self
            .last_tick
            .replace(now)
            .is_some_and(|last| now.saturating_sub(last) > 3 * SECOND);
        // A bridged sample can lower the ceiling. It never raises it and never clears a reason.
        // It still reports a clear supervisor as clear, so that a raised rail is not dropped
        // for one missed sample; the caller must not start a rail raise on it.
        let fresh = mw.is_some();
        if let Some(v) = mw {
            self.last_power = Some((v, now));
        }
        let mw = mw.or_else(|| {
            self.last_power
                .filter(|&(_, at)| now.saturating_sub(at) <= SAMPLE_GRACE)
                .map(|(v, _)| v)
        });
        let hot = core_c.is_some_and(|c| c >= 80) || hbm_c.is_some_and(|c| c >= 80);
        if delayed || limit == 0 || mw.is_none() || core_c.is_none() || hot {
            self.reason = if hot { THERMAL } else { SENSOR };
            self.ceiling = 0;
            self.low_since = None;
            self.high_since = None;
            self.clear_since = None;
            return (0, false);
        }
        let prev = self.reason;
        let mw32 = mw.unwrap_or(0);
        let mw = u64::from(mw32);
        let cap = u64::from(limit);
        self.rearm_peak_mw = self.rearm_peak_mw.max(mw32);
        let warm = core_c.is_some_and(|c| c >= 75) || hbm_c.is_some_and(|c| c >= 75);
        let pressure = mw * 100 >= cap * 95 || warm;
        if pressure && (first || request > self.ceiling) {
            self.reason = if warm { THERMAL } else { POWER };
        }
        if self.reason == 0 && !pressure && fresh {
            self.ceiling = request;
        }
        if pressure {
            self.low_since = None;
            let since = *self.high_since.get_or_insert(now);
            if mw >= cap || now.saturating_sub(since) >= SECOND {
                self.ceiling = self.ceiling.min(request).saturating_sub(8);
                if self.ceiling < MIN_SAFE_GPC_NDIV {
                    self.ceiling = 0;
                }
                self.reason = if warm { THERMAL } else { POWER };
                self.high_since = Some(now);
            }
        } else {
            self.high_since = None;
            let cool = core_c.unwrap_or(80) <= 71 && hbm_c.unwrap_or(0) <= 71;
            if fresh && mw * 100 <= cap * 88 && cool {
                let since = *self.low_since.get_or_insert(now);
                if now.saturating_sub(since) >= 5 * SECOND {
                    self.ceiling = self
                        .ceiling
                        .saturating_add(4)
                        .max(MIN_SAFE_GPC_NDIV)
                        .min(request.max(MIN_SAFE_GPC_NDIV));
                    // A power trip clears only after its hold, and only with headroom: the
                    // power seen at the lowered clocks says nothing about the raised rail.
                    if self.ceiling >= request && (self.reason != POWER || self.rearmed(now, cap)) {
                        self.reason = 0;
                    }
                    self.low_since = Some(now);
                }
            } else {
                self.low_since = None;
            }
        }
        // Any way into `POWER` is a trip and starts its hold, from clear or from another reason.
        if self.reason == POWER && prev != POWER {
            self.power_trips = self.power_trips.saturating_add(1);
            self.rearm_at = now + self.hold_len();
            self.rearm_peak_mw = 0;
        }
        if self.reason == 0 {
            let since = *self.clear_since.get_or_insert(now);
            if now.saturating_sub(since) >= TRIP_FORGET {
                self.power_trips = 0;
            }
        } else {
            self.clear_since = None;
        }
        (request.min(self.ceiling), self.reason == 0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn enforces_rom_and_uses_separate_thresholds_and_dwell() {
        let limits = [100_000, 250_000, 250_000];
        for (r, v) in [
            (0, 250_000),
            (1, 100_000),
            (150_000, 150_000),
            (300_000, 250_000),
        ] {
            assert_eq!(active_limit(limits, r), v);
        }
        let mut g = Governor::default();
        let mut tick = |n, p| g.tick(n * SECOND, 172, 250_000, Some(p), Some(30), None);
        assert_eq!(tick(0, 200_000), (172, true));
        assert_eq!(tick(1, 240_000), (172, true));
        assert_eq!(tick(2, 240_000), (164, false));
        assert_eq!(tick(3, 250_000), (156, false));
        assert_eq!(tick(4, 230_000), (156, false));
        for n in 5..10 {
            assert_eq!(tick(n, 190_000), (156, false));
        }
        assert_eq!(tick(10, 190_000), (160, false));
    }
    #[test]
    fn new_clock_request_cannot_raise_gpc_into_existing_pressure() {
        let mut g = Governor::default();
        assert_eq!(
            g.tick(0, 0, 100_000, Some(20_000), Some(30), None),
            (0, true)
        );
        assert_eq!(
            g.tick(SECOND, 172, 100_000, Some(101_000), Some(30), None),
            (0, false)
        );
        assert_eq!(g.reason, POWER);
    }

    #[test]
    fn sensor_loss_late_ticks_and_hot_hbm_return_to_baseline() {
        let mut g = Governor::default();
        assert_eq!(
            g.tick(0, 172, 250_000, Some(20_000), Some(30), None),
            (172, true)
        );
        assert_eq!(
            g.tick(4 * SECOND, 172, 250_000, Some(20_000), Some(30), None),
            (0, false)
        );
        assert_eq!(g.reason, SENSOR);
        assert_eq!(
            g.tick(5 * SECOND, 172, 250_000, None, Some(30), None),
            (0, false)
        );
        assert_eq!(
            g.tick(6 * SECOND, 172, 250_000, Some(20_000), Some(30), Some(80)),
            (0, false)
        );
        assert_eq!(g.reason, THERMAL);
    }

    /// One tick a second from `from` to `to`, all with the same reading. Returns the last result.
    fn run(g: &mut Governor, from: u64, to: u64, request: u16, mw: Option<u32>) -> (u16, bool) {
        let mut last = (0, false);
        for n in from..=to {
            last = g.tick(n * SECOND, request, 250_000, mw, Some(40), None);
        }
        last
    }

    #[test]
    fn a_missed_power_sample_is_bridged_for_the_grace_only() {
        // The fault of 2026-12-02: one INA3221 "no new conversion" answer right after a rail
        // change sent the card to boot clocks for minutes.
        let mut g = Governor::default();
        assert_eq!(run(&mut g, 0, 0, 184, Some(100_000)), (184, true));
        assert_eq!(run(&mut g, 1, 2, 184, None), (184, true));
        assert_eq!(g.reason, 0);
        // The third second without a fresh sample is a lost sensor, as before.
        assert_eq!(run(&mut g, 3, 3, 184, None), (0, false));
        assert_eq!(g.reason, SENSOR);
        // A first tick without a sample has nothing to bridge with.
        let mut g = Governor::default();
        assert_eq!(run(&mut g, 0, 0, 184, None), (0, false));
        assert_eq!(g.reason, SENSOR);
    }

    #[test]
    fn a_bridged_sample_lowers_but_never_raises_or_clears() {
        let mut g = Governor::default();
        assert_eq!(run(&mut g, 0, 0, 172, Some(100_000)), (172, true));
        // Pressure held by a bridged reading still steps the clock down.
        assert_eq!(run(&mut g, 1, 1, 172, Some(245_000)), (172, true));
        assert_eq!(run(&mut g, 2, 2, 172, None), (164, false));
        assert_eq!(g.reason, POWER);
        // Low readings, every second one missed: the five-second dwell needs fresh samples in
        // a row, so the ceiling stays where it is.
        for n in 3..40 {
            let mw = if n % 2 == 0 { None } else { Some(100_000) };
            assert_eq!(g.tick(n * SECOND, 172, 250_000, mw, Some(40), None), (164, false));
        }
    }

    #[test]
    fn a_power_trip_holds_the_boost_off_for_its_hold() {
        let mut g = Governor::default();
        assert_eq!(run(&mut g, 0, 0, 184, Some(150_000)), (184, true));
        assert_eq!(run(&mut g, 1, 1, 184, Some(240_000)), (184, true));
        // One second of pressure: the trip. The clock request above the boot-rail ceiling
        // and the raised rail go, the memory clock stays.
        assert_eq!(run(&mut g, 2, 2, 184, Some(240_000)), (176, false));
        assert_eq!(g.reason, POWER);
        assert!(g.hbm_ok());
        // Low power brings the ceiling back in ten seconds, but not the clear state: before
        // this fix the boost came back here and tripped again, every thirteen seconds.
        assert_eq!(run(&mut g, 3, 31, 184, Some(150_000)), (184, false));
        assert_eq!(g.reason, POWER);
        // The thirty-second hold ends at second 32; the next five-second step clears.
        assert_eq!(run(&mut g, 32, 37, 184, Some(150_000)), (184, true));
        assert_eq!(g.reason, 0);
    }

    #[test]
    fn no_headroom_keeps_the_boost_off_until_there_is() {
        let mut g = Governor::default();
        run(&mut g, 0, 0, 184, Some(150_000));
        run(&mut g, 1, 2, 184, Some(240_000));
        assert_eq!(g.reason, POWER);
        // 200 W at the lowered clocks is no pressure (80 %), but a raised rail on top of it
        // would be: ten minutes of it never clear, and count as one trip.
        assert_eq!(run(&mut g, 3, 600, 184, Some(200_000)), (184, false));
        assert_eq!(g.reason, POWER);
        assert_eq!(g.power_trips, 1);
        // A quiet window of the hold's length does.
        assert_eq!(run(&mut g, 601, 680, 184, Some(100_000)), (184, true));
        assert_eq!(g.reason, 0);
    }

    #[test]
    fn the_hold_doubles_per_trip_and_is_forgotten_after_a_clear_spell() {
        let mut g = Governor::default();
        run(&mut g, 0, 0, 184, Some(150_000));
        run(&mut g, 1, 2, 184, Some(240_000));
        assert_eq!(run(&mut g, 3, 40, 184, Some(150_000)), (184, true));
        // Second trip, forty seconds after the first: the hold is sixty seconds now.
        run(&mut g, 41, 42, 184, Some(240_000));
        assert_eq!((g.reason, g.power_trips), (POWER, 2));
        assert_eq!(run(&mut g, 43, 101, 184, Some(150_000)), (184, false));
        assert_eq!(run(&mut g, 102, 108, 184, Some(150_000)), (184, true));
        // Two clear minutes forget both trips: the next hold is thirty seconds again.
        run(&mut g, 109, 240, 184, Some(150_000));
        assert_eq!(g.power_trips, 0);
        run(&mut g, 241, 242, 184, Some(240_000));
        assert_eq!((g.reason, g.power_trips), (POWER, 1));
        assert_eq!(run(&mut g, 243, 271, 184, Some(150_000)), (184, false));
        assert_eq!(run(&mut g, 272, 278, 184, Some(150_000)), (184, true));
    }

    #[test]
    fn the_second_call_of_a_rail_change_tick_changes_nothing() {
        // The caller samples again right after a rail change, in the same tick; the INA3221
        // then has no new conversion and the sample is missing.
        let mut g = Governor::default();
        assert_eq!(run(&mut g, 0, 10, 184, Some(150_000)), (184, true));
        let at = 10 * SECOND + 3_000_000;
        assert_eq!(g.tick(at, 184, 250_000, None, Some(40), None), (184, true));
        assert_eq!((g.reason, g.power_trips), (0, 0));
        // The same during a hold: no trip is counted twice and nothing clears.
        run(&mut g, 11, 12, 184, Some(240_000));
        assert_eq!((g.reason, g.power_trips), (POWER, 1));
        let at = 12 * SECOND + 3_000_000;
        assert_eq!(g.tick(at, 184, 250_000, None, Some(40), None), (176, false));
        assert_eq!((g.reason, g.power_trips), (POWER, 1));
    }

    #[test]
    fn a_bridged_sample_does_not_follow_a_raised_request() {
        let mut g = Governor::default();
        assert_eq!(run(&mut g, 0, 0, 172, Some(100_000)), (172, true));
        // The request rises on a tick without a fresh sample: the old ceiling stands.
        assert_eq!(g.tick(SECOND, 184, 250_000, None, Some(40), None), (172, true));
        // The next fresh sample lets it follow.
        assert_eq!(g.tick(2 * SECOND, 184, 250_000, Some(100_000), Some(40), None), (184, true));
    }

    #[test]
    fn a_late_tick_is_a_lost_sensor_even_with_a_sample_to_bridge() {
        let mut g = Governor::default();
        assert_eq!(run(&mut g, 0, 0, 184, Some(100_000)), (184, true));
        // More than three seconds without a tick, then a tick without a sample.
        assert_eq!(g.tick(4 * SECOND, 184, 250_000, None, Some(40), None), (0, false));
        assert_eq!(g.reason, SENSOR);
        // Between the grace and the late-tick bound (2.5 s to 3 s) the sample is too old too.
        let mut g = Governor::default();
        run(&mut g, 0, 0, 184, Some(100_000));
        assert_eq!(g.tick(2_800_000_000, 184, 250_000, None, Some(40), None), (0, false));
        assert_eq!(g.reason, SENSOR);
    }

    #[test]
    fn power_pressure_after_heat_is_a_trip_with_its_hold() {
        let mut g = Governor::default();
        assert_eq!(run(&mut g, 0, 0, 184, Some(150_000)), (184, true));
        // Warm: thermal pressure for two seconds.
        g.tick(SECOND, 184, 250_000, Some(150_000), Some(76), None);
        g.tick(2 * SECOND, 184, 250_000, Some(150_000), Some(76), None);
        assert_eq!((g.reason, g.power_trips), (THERMAL, 0));
        // Cool again, but now power presses: this is a power trip and it arms the hold.
        g.tick(3 * SECOND, 184, 250_000, Some(245_000), Some(60), None);
        assert_eq!((g.reason, g.power_trips), (POWER, 1));
        // Low power does not clear it before the thirty seconds are over.
        assert!(!run(&mut g, 4, 33, 184, Some(100_000)).1);
        assert_eq!(g.reason, POWER);
        assert!(run(&mut g, 34, 40, 184, Some(100_000)).1);
    }

    #[test]
    fn pressure_that_outlasts_the_trip_costs_a_second_window() {
        // The second after the trip is still at the limit: that window has no headroom, so
        // the supervisor clears only after another full window.
        let mut g = Governor::default();
        run(&mut g, 0, 0, 184, Some(150_000));
        run(&mut g, 1, 3, 184, Some(245_000));
        assert_eq!((g.reason, g.power_trips), (POWER, 1));
        assert!(!run(&mut g, 4, 62, 184, Some(100_000)).1);
        assert!(run(&mut g, 63, 72, 184, Some(100_000)).1);
        assert_eq!(g.power_trips, 1);
    }

    #[test]
    fn no_clock_request_still_holds_and_clears() {
        // An HBM-only user asks for no core clock. Pressure at boot clocks sheds nothing more.
        let mut g = Governor::default();
        assert_eq!(run(&mut g, 0, 0, 0, Some(100_000)), (0, true));
        run(&mut g, 1, 2, 0, Some(245_000));
        assert_eq!(g.reason, POWER);
        assert!(g.hbm_ok());
        assert_eq!(run(&mut g, 3, 31, 0, Some(100_000)), (0, false));
        assert_eq!(run(&mut g, 32, 37, 0, Some(100_000)), (0, true));
    }

    #[test]
    fn the_memory_clock_survives_power_pressure_only() {
        let mut g = Governor::default();
        assert!(g.hbm_ok());
        run(&mut g, 0, 0, 172, Some(150_000));
        run(&mut g, 1, 4, 172, Some(250_000));
        assert_eq!(g.reason, POWER);
        assert!(g.hbm_ok());
        // Warm (75 C) is thermal pressure, and a lost sensor is a lost sensor.
        g.tick(5 * SECOND, 172, 250_000, Some(150_000), Some(75), None);
        assert_eq!(g.reason, THERMAL);
        assert!(!g.hbm_ok());
        let mut g = Governor::default();
        g.tick(0, 172, 250_000, None, Some(40), None);
        assert_eq!(g.reason, SENSOR);
        assert!(!g.hbm_ok());
    }
}
