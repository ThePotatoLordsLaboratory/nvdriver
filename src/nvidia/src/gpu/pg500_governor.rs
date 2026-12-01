//! Per-attachment supervisory policy. All time values use the monotonic clock.
use super::gv100_p0_boost::MIN_SAFE_GPC_NDIV;

const SECOND: u64 = 1_000_000_000;
pub const POWER: u32 = 1;
pub const THERMAL: u32 = 2;
pub const SENSOR: u32 = 4;

#[derive(Default)]
pub struct Governor {
    ceiling: u16,
    low_since: Option<u64>,
    high_since: Option<u64>,
    last_tick: Option<u64>,
    pub reason: u32,
}

pub fn active_limit(limits: [u32; 3], requested: u32) -> u32 {
    if requested == 0 {
        limits[1]
    } else {
        requested.clamp(limits[0], limits[2])
    }
}

impl Governor {
    /// Returns the maximum permitted clock request and whether HBM may be raised.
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
        let hot = core_c.is_some_and(|c| c >= 80) || hbm_c.is_some_and(|c| c >= 80);
        if delayed || limit == 0 || mw.is_none() || core_c.is_none() || hot {
            self.reason = if hot { THERMAL } else { SENSOR };
            self.ceiling = 0;
            self.low_since = None;
            self.high_since = None;
            return (0, false);
        }
        let mw = u64::from(mw.unwrap_or(0));
        let cap = u64::from(limit);
        let warm = core_c.is_some_and(|c| c >= 75) || hbm_c.is_some_and(|c| c >= 75);
        let pressure = mw * 100 >= cap * 95 || warm;
        if pressure && (first || request > self.ceiling) {
            self.reason = if warm { THERMAL } else { POWER };
        }
        if self.reason == 0 && !pressure {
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
            if mw * 100 <= cap * 88 && core_c.unwrap_or(80) <= 71 && hbm_c.unwrap_or(0) <= 71 {
                let since = *self.low_since.get_or_insert(now);
                if now.saturating_sub(since) >= 5 * SECOND {
                    self.ceiling = self.ceiling.saturating_add(4).max(MIN_SAFE_GPC_NDIV);
                    if self.ceiling >= request {
                        self.reason = 0;
                    }
                    self.low_since = Some(now);
                }
            } else {
                self.low_since = None;
            }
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
}
