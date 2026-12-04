//! Universal sensorless commutation runner shared across all BLDC topologies
//! (`bldc_foc_3pwm`, `bldc_foc_6pwm`, etc.).
//!
//! Unites Option A (`Bemf6Step`), Option B1 (`OrtegaFluxFoc`), and Option B2
//! (`HybridHfiFoc`) over any [`BLDCDriver`] without using any physical encoder
//! for commutation.

#![allow(dead_code)]

use barefoc_core::math::{normalize_angle, sincos};
use barefoc_core::motor::{
    drive_alpha_beta_voltage, drive_sensorless_output, ActiveFluxOrtegaObserver, EstimatorOutput,
    HfiConfig, HybridHfiObserver, OrtegaConfig, RotorEstimator, SensorlessConfig,
    SensorlessController, SensorlessOutput,
};
use barefoc_core::traits::adc::{BemfSampler, LowSideFocSampler};
use barefoc_core::traits::driver::BLDCDriver;

/// Selectable universal sensorless operating mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorlessMode {
    /// Option A: Sine slow-start -> `Trapezoid_120` BEMF zero-crossing.
    Bemf6Step,
    /// Option B1: Open-loop `I/f` ramp -> Active-Flux Ortega sinusoidal FOC.
    OrtegaFluxFoc,
    /// Option B2: `V0`-synced `HFI_45` + `FI` bias + polarity lock -> Ortega handover.
    HybridHfiFoc,
}

/// Runner-agnostic sensorless commutation state machine shared by 3-PWM and 6-PWM BLDC runners.
pub struct UniversalSensorless {
    pub bemf_ctrl: SensorlessController,
    pub ortega: ActiveFluxOrtegaObserver,
    pub hfi: HybridHfiObserver,
    ol_angle: f32,
    ol_vel: f32,
}

impl UniversalSensorless {
    /// Creates a new [`UniversalSensorless`] with default Option A, B1, and B2 configs.
    pub fn new(
        bemf_cfg: SensorlessConfig,
        ortega_cfg: OrtegaConfig,
        hfi_cfg: HfiConfig,
    ) -> Self {
        Self {
            bemf_ctrl: SensorlessController::new(bemf_cfg),
            ortega: ActiveFluxOrtegaObserver::new(ortega_cfg),
            hfi: HybridHfiObserver::new(hfi_cfg),
            ol_angle: 0.0,
            ol_vel: 0.0,
        }
    }

    /// Resets all sensorless observers and open-loop ramp state.
    pub fn reset(&mut self) {
        self.ortega.reset(0.0, 0.0);
        self.hfi.reset(0.0, 0.0);
        self.ol_angle = 0.0;
        self.ol_vel = 0.0;
    }

    /// Executes one Option A (`Bemf6Step`) tick on any [`BLDCDriver`].
    pub fn step_bemf<D: BLDCDriver>(
        &mut self,
        driver: &mut D,
        now_us: u64,
        target_elec_vel: f32,
        measured_iq_amps: Option<f32>,
        sample: Option<(f32, f32)>,
    ) -> SensorlessOutput {
        let out = self
            .bemf_ctrl
            .step_with_sample(now_us, target_elec_vel, measured_iq_amps, sample);
        drive_sensorless_output(driver, &out);
        out
    }

    /// Executes one Option B1 (`OrtegaFluxFoc`) tick on any [`BLDCDriver`],
    /// ramping open-loop until `lock_confidence > 0.5` before closing on Ortega.
    pub fn step_ortega<D: BLDCDriver>(
        &mut self,
        driver: &mut D,
        target_elec_vel: f32,
        uq_volts: f32,
        i_ab: (f32, f32),
        v_bus: f32,
        dt_s: f32,
    ) -> EstimatorOutput {
        let accel = 200.0 * dt_s;
        let dv = (target_elec_vel - self.ol_vel).clamp(-accel, accel);
        self.ol_vel += dv;
        self.ol_angle = normalize_angle(self.ol_angle + self.ol_vel * dt_s);

        let (sa, ca) = sincos(self.ol_angle);
        let u_ab = (-sa * uq_volts, ca * uq_volts);
        let est = self.ortega.update(u_ab, i_ab, v_bus, dt_s);
        let ea = if est.lock_confidence > 0.5 {
            est.electrical_angle
        } else {
            self.ol_angle
        };
        let (se, ce) = sincos(ea);
        drive_alpha_beta_voltage(driver, -se * uq_volts, ce * uq_volts);
        est
    }

    /// Executes one Option B2 (`HybridHfiFoc`) tick on any [`BLDCDriver`]
    /// using `V0`-synced HFI + `FI` bias + polarity lock + Ortega handover.
    pub fn step_hfi<D: BLDCDriver>(
        &mut self,
        driver: &mut D,
        uq_volts: f32,
        i_ab: (f32, f32),
        v_bus: f32,
        dt_s: f32,
    ) -> EstimatorOutput {
        let est = self.hfi.update((0.0, 0.0), i_ab, v_bus, dt_s);
        let (se, ce) = sincos(est.electrical_angle);
        let (ud_inj, uq_inj) = est.u_dq_injection;
        let u_q = uq_volts + uq_inj;
        let u_d = ud_inj;
        let u_alpha = ce * u_d - se * u_q;
        let u_beta = se * u_d + ce * u_q;
        drive_alpha_beta_voltage(driver, u_alpha, u_beta);
        est
    }

    /// Hardware-agnostic Option A tick reading directly from any [`BemfSampler`].
    pub fn step_bemf_sampled<D: BLDCDriver, S: BemfSampler>(
        &mut self,
        driver: &mut D,
        sampler: &mut S,
        now_us: u64,
        target_elec_vel: f32,
        measured_iq_amps: Option<f32>,
    ) -> SensorlessOutput {
        sampler.set_floating_phase(self.bemf_ctrl.bemf().floating_phase());
        let sample = sampler
            .poll_bemf_sample()
            .map(|s| (s.phase_v, s.common_v));
        self.step_bemf(driver, now_us, target_elec_vel, measured_iq_amps, sample)
    }

    /// Hardware-agnostic Option B1 tick reading directly from any [`LowSideFocSampler`].
    pub fn step_ortega_sampled<D: BLDCDriver, S: LowSideFocSampler>(
        &mut self,
        driver: &mut D,
        sampler: &S,
        target_elec_vel: f32,
        uq_volts: f32,
        fallback_vbus: f32,
        dt_s: f32,
    ) -> EstimatorOutput {
        let (i_ab, v_bus) = match sampler.poll_foc_sample() {
            Some(s) => (s.i_ab, s.v_bus),
            None => ((0.0, 0.0), fallback_vbus),
        };
        self.step_ortega(driver, target_elec_vel, uq_volts, i_ab, v_bus, dt_s)
    }

    /// Hardware-agnostic Option B2 tick reading directly from any [`LowSideFocSampler`].
    pub fn step_hfi_sampled<D: BLDCDriver, S: LowSideFocSampler>(
        &mut self,
        driver: &mut D,
        sampler: &S,
        uq_volts: f32,
        fallback_vbus: f32,
        dt_s: f32,
    ) -> EstimatorOutput {
        let (i_ab, v_bus) = match sampler.poll_foc_sample() {
            Some(s) => (s.i_ab, s.v_bus),
            None => ((0.0, 0.0), fallback_vbus),
        };
        self.step_hfi(driver, uq_volts, i_ab, v_bus, dt_s)
    }
}
