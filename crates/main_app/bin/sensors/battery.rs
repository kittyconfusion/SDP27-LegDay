//! Custom PCB battery divider: R24 = 100 kohm, R25 = 100 kohm.
//! The ADC owner supplies calibrated sense-pin millivolts, not raw counts.
//! Percentage is a generic resting-voltage estimate, not a fuel-gauge reading.
//! Charger status is unavailable: allow increases, and do not infer charging.
//! Low voltage is advisory; SD-safe shutdown needs a separate integration.

pub const REPORT_PERIOD_US: u64 = 5_000_000;
pub const SAMPLE_COUNT: u16 = 32;
/// K * 1,000,000, calibrated for this Nano/divider on 2026-12-03.
/// Fluke: 3861 mV; mean of five matching pre-K reports: 3804 mV.
/// Recalibrate when changing the Nano or divider; keep pre-K logs uncorrected.
pub const BATT_CAL_K_PPM: u32 = 1_014_984;
pub const BATT_CUTOFF_MV: u32 = 3_350;
pub const LOW_CONFIRM_US: u64 = 30_000_000;
pub const FILTER_DIVISOR: u64 = 4; // EMA alpha = 1/4 per completed batch.
const TOP_OHMS: u64 = 100_000;
const BOTTOM_OHMS: u64 = 100_000;
const _: () = assert!(SAMPLE_COUNT > 0 && FILTER_DIVISOR > 0 && BATT_CAL_K_PPM > 0);

// Generic, approximate 1S LiPo curve supplied in battery_soc_spec.md.
// The 100k/100k ratio is nominal: K corrects measured divider/ADC gain error.
const SOC_TABLE: [(u16, u8); 21] = [
    (4200, 100),
    (4150, 95),
    (4110, 90),
    (4080, 85),
    (4020, 80),
    (3980, 75),
    (3950, 70),
    (3910, 65),
    (3870, 60),
    (3850, 55),
    (3840, 50),
    (3820, 45),
    (3800, 40),
    (3790, 35),
    (3770, 30),
    (3750, 25),
    (3730, 20),
    (3710, 15),
    (3690, 10),
    (3610, 5),
    (3270, 0),
];

pub fn lipo_percent(battery_mv: u32) -> u8 {
    if battery_mv >= u32::from(SOC_TABLE[0].0) {
        return 100;
    }
    if battery_mv <= u32::from(SOC_TABLE[SOC_TABLE.len() - 1].0) {
        return 0;
    }
    for pair in SOC_TABLE.windows(2) {
        let (v_hi, p_hi) = pair[0];
        let (v_lo, p_lo) = pair[1];
        if battery_mv >= u32::from(v_lo) {
            let span = u32::from(v_hi - v_lo);
            return p_lo
                + (((battery_mv - u32::from(v_lo)) * u32::from(p_hi - p_lo) + span / 2) / span)
                    as u8;
        }
    }
    0
}

const fn apply_calibration(mv: u32, k_ppm: u32) -> u32 {
    ((mv as u64 * k_ppm as u64 + 500_000) / 1_000_000) as u32
}

#[derive(Clone, Copy, Debug)]
pub struct BatteryReading {
    pub sense_mv: u16,
    /// Nominal divider voltage before K; compare this with the meter for calibration.
    pub uncalibrated_mv: u32,
    pub battery_mv: u32,
}

impl BatteryReading {
    pub const fn from_sense_mv(sense_mv: u16) -> Self {
        Self::with_calibration(sense_mv, BATT_CAL_K_PPM)
    }

    const fn with_calibration(sense_mv: u16, k_ppm: u32) -> Self {
        let uncalibrated_mv =
            ((sense_mv as u64 * (TOP_OHMS + BOTTOM_OHMS) + BOTTOM_OHMS / 2) / BOTTOM_OHMS) as u32;
        Self {
            sense_mv,
            uncalibrated_mv,
            battery_mv: apply_calibration(uncalibrated_mv, k_ppm),
        }
    }
}

/// Latest-only telemetry for serial, future Wi-Fi or a display; not part of SD frames.
#[derive(Clone, Copy, Debug)]
pub struct BatteryStatus {
    pub timestamp_us: u64,
    pub reading: BatteryReading,
    pub filtered_mv: u32,
    pub estimated_percent: u8,
    /// No CHG/PGOOD inputs on this PCB revision; consumers must handle unknown.
    pub charging: Option<bool>,
    /// Filtered voltage below threshold across observed batches for LOW_CONFIRM_US.
    /// This is not proof of cell protection and does not trigger deep sleep.
    pub low_voltage_confirmed: bool,
}

/// Fixed storage, no allocation. Accumulate one ADC sample per acquisition poll
/// during a batch, rather than blocking the 225-Hz loop for 32 conversions at once.
pub struct BatteryMonitor {
    sum_mv: u32,
    samples: u16,
    last_report_us: Option<u64>,
    filtered_q8: Option<u64>,
    low_since_us: Option<u64>,
    k_ppm: u32,
}

impl BatteryMonitor {
    pub const fn new() -> Self {
        Self::with_calibration(BATT_CAL_K_PPM)
    }

    const fn with_calibration(k_ppm: u32) -> Self {
        Self {
            sum_mv: 0,
            samples: 0,
            last_report_us: None,
            filtered_q8: None,
            low_since_us: None,
            k_ppm,
        }
    }

    pub fn sample_due(&self, now_us: u64) -> bool {
        self.samples != 0
            || self
                .last_report_us
                .is_none_or(|last| now_us.saturating_sub(last) >= REPORT_PERIOD_US)
    }

    /// Returns telemetry only when a complete oversampling batch is available.
    pub fn push_sample(&mut self, now_us: u64, sense_mv: u16) -> Option<BatteryStatus> {
        self.sum_mv += u32::from(sense_mv);
        self.samples += 1;
        if self.samples < SAMPLE_COUNT {
            return None;
        }
        let average_mv =
            ((self.sum_mv + u32::from(SAMPLE_COUNT) / 2) / u32::from(SAMPLE_COUNT)) as u16;
        self.sum_mv = 0;
        self.samples = 0;
        let reading = BatteryReading::with_calibration(average_mv, self.k_ppm);
        let target = u64::from(reading.battery_mv) << 8;
        let filtered_q8 = match self.filtered_q8 {
            None => target, // Seed from the first reading, not a fictitious 0 V.
            Some(previous) if target >= previous => previous + (target - previous) / FILTER_DIVISOR,
            Some(previous) => previous - (previous - target) / FILTER_DIVISOR,
        };
        self.filtered_q8 = Some(filtered_q8);
        let filtered_mv = ((filtered_q8 + 128) >> 8) as u32;

        // A stalled/missing update must not count as continuously observed low voltage.
        if self.last_report_us.is_some_and(|last| {
            now_us
                .checked_sub(last)
                .is_none_or(|dt| dt > REPORT_PERIOD_US * 2)
        }) {
            self.low_since_us = None;
        }
        let low_voltage_confirmed = if filtered_mv < BATT_CUTOFF_MV {
            let since = *self.low_since_us.get_or_insert(now_us);
            now_us.saturating_sub(since) >= LOW_CONFIRM_US
        } else {
            self.low_since_us = None;
            false
        };
        self.last_report_us = Some(now_us);
        Some(BatteryStatus {
            timestamp_us: now_us,
            reading,
            filtered_mv,
            estimated_percent: lipo_percent(filtered_mv),
            charging: None,
            low_voltage_confirmed,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reconstructs_nominal_and_full_cell_voltage_from_the_divider() {
        assert_eq!(
            BatteryReading::with_calibration(1_850, 1_000_000).battery_mv,
            3_700
        );
        assert_eq!(
            BatteryReading::with_calibration(2_100, 1_000_000).battery_mv,
            4_200
        );
    }

    #[test]
    fn preserves_zero_and_handles_the_full_input_type_without_overflow() {
        assert_eq!(BatteryReading::with_calibration(0, 1_000_000).battery_mv, 0);
        let reading = BatteryReading::with_calibration(u16::MAX, 1_000_000);
        assert_eq!(reading.sense_mv, u16::MAX);
        assert_eq!(reading.battery_mv, 131_070);
    }

    #[test]
    fn meter_gain_and_rounding_are_applied_once() {
        assert_eq!(apply_calibration(4000, 1_025_000), 4100);
        assert_eq!(apply_calibration(4000, 975_000), 3900);
        assert_eq!(apply_calibration(3701, 1_000_000), 3701);
    }

    #[test]
    fn curve_knots_interpolation_clamps_and_monotonicity() {
        for &(mv, percent) in &SOC_TABLE {
            assert_eq!(lipo_percent(u32::from(mv)), percent);
        }
        assert_eq!(lipo_percent(0), 0);
        assert_eq!(lipo_percent(u32::MAX), 100);
        assert_eq!(lipo_percent(4175), 98); // 97.5 rounds to nearest percent.
        assert!((3000..4500).all(|mv| lipo_percent(mv) <= lipo_percent(mv + 1)));
    }

    fn batch(monitor: &mut BatteryMonitor, now_us: u64, sense_mv: u16) -> BatteryStatus {
        for _ in 1..SAMPLE_COUNT {
            assert!(monitor.push_sample(now_us, sense_mv).is_none());
        }
        monitor.push_sample(now_us, sense_mv).unwrap()
    }

    #[test]
    fn averages_a_complete_batch_then_waits_for_the_next_period() {
        let mut monitor = BatteryMonitor::with_calibration(1_000_000);
        assert!(monitor.sample_due(0));
        for n in 0..SAMPLE_COUNT - 1 {
            assert!(
                monitor
                    .push_sample(0, if n % 2 == 0 { 2000 } else { 2100 })
                    .is_none()
            );
            assert!(monitor.sample_due(0));
        }
        let status = monitor.push_sample(0, 2100).unwrap();
        assert_eq!(status.reading.sense_mv, 2050);
        assert_eq!(status.reading.uncalibrated_mv, 4100);
        assert_eq!(status.charging, None);
        assert!(!monitor.sample_due(REPORT_PERIOD_US - 1));
        assert!(monitor.sample_due(REPORT_PERIOD_US));
    }

    #[test]
    fn filter_starts_at_the_measurement_and_can_follow_rises_and_falls() {
        let mut monitor = BatteryMonitor::with_calibration(1_000_000);
        assert_eq!(batch(&mut monitor, 0, 2000).filtered_mv, 4000);
        assert_eq!(
            batch(&mut monitor, REPORT_PERIOD_US, 1800).filtered_mv,
            3900
        );
        assert_eq!(
            batch(&mut monitor, REPORT_PERIOD_US * 2, 2000).filtered_mv,
            3925
        );
    }

    #[test]
    fn low_voltage_requires_confirmation_and_clears_on_recovery() {
        let mut monitor = BatteryMonitor::with_calibration(1_000_000);
        for t in (0..LOW_CONFIRM_US).step_by(REPORT_PERIOD_US as usize) {
            assert!(!batch(&mut monitor, t, 1650).low_voltage_confirmed);
        }
        assert!(batch(&mut monitor, LOW_CONFIRM_US, 1650).low_voltage_confirmed);
        assert!(
            !batch(&mut monitor, LOW_CONFIRM_US + REPORT_PERIOD_US, 2100).low_voltage_confirmed
        );
    }

    #[test]
    fn missing_reports_reset_the_low_voltage_confirmation_window() {
        let mut monitor = BatteryMonitor::with_calibration(1_000_000);
        assert!(!batch(&mut monitor, 0, 1650).low_voltage_confirmed);
        assert!(!batch(&mut monitor, LOW_CONFIRM_US, 1650).low_voltage_confirmed);
    }

    #[test]
    fn configured_gain_is_used_by_monitor_and_percentage() {
        let mut monitor = BatteryMonitor::with_calibration(1_025_000);
        let status = batch(&mut monitor, 0, 2000);
        assert_eq!(status.reading.uncalibrated_mv, 4000);
        assert_eq!(status.reading.battery_mv, 4100);
        assert_eq!(status.filtered_mv, 4100);
        assert_eq!(status.estimated_percent, lipo_percent(4100));
    }

    #[test]
    fn state_stays_small_without_a_sample_buffer() {
        assert!(core::mem::size_of::<BatteryMonitor>() <= 128);
        assert!(core::mem::size_of::<BatteryStatus>() <= 64);
        eprintln!(
            "Host layout: monitor {} B, snapshot {} B, table {} B",
            core::mem::size_of::<BatteryMonitor>(),
            core::mem::size_of::<BatteryStatus>(),
            core::mem::size_of_val(&SOC_TABLE)
        );
    }
}
