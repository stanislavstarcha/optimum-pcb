//! Closed-loop speed controllers.
//!
//! Each controller maps the measured state (target/actual RPM, current duty) to
//! a new raw PWM duty. The implementation is chosen at construction from
//! [`SpeedControllerKind`] in the config, so multiple strategies can coexist and
//! be swapped without touching the motor driver.

use crate::config::{
    MOTOR_MAX_DUTY_RAW, MOTOR_MAX_RPM, MOTOR_MIN_RPM, MOTOR_PID_GAINS, PidGains,
    SpeedControllerKind,
};

/// Inputs to a controller for one update step.
pub struct ControlCtx {
    pub target_rpm: i16,
    pub actual_rpm: i16,
    /// Duty currently driving the motor, in raw timer counts.
    pub duty: u32,
    /// Upper bound for the returned duty, in raw counts. The caller lowers this
    /// (e.g. to the current duty) to forbid speeding up under an overcurrent.
    pub max_duty: u32,
    /// Time since the previous update, in seconds.
    pub dt: f32,
}

/// A closed-loop speed controller: returns the new raw duty for this cycle.
pub trait SpeedController {
    /// Compute the new raw duty, clamped to `[0, ctx.max_duty]`. The caller is
    /// guaranteed to pass `target_rpm > 0`.
    fn compute(&mut self, ctx: &ControlCtx) -> u32;

    /// Drop any accumulated state (called when the motor stops or the target
    /// reaches zero) so the next run starts clean.
    fn reset(&mut self);
}

/// Gains for `rpm` from MOTOR_PID_GAINS: the rpm is placed in the
/// MOTOR_MIN_RPM..MOTOR_MAX_RPM range as a percentage, then interpolated
/// linearly between rows (clamped to the first / last row outside the table).
fn scheduled_gains(rpm: i16) -> (f32, f32, f32) {
    let pct = (rpm as i32 - MOTOR_MIN_RPM) as f32 * 100.0 / (MOTOR_MAX_RPM - MOTOR_MIN_RPM) as f32;
    let first = &MOTOR_PID_GAINS[0];
    let last = &MOTOR_PID_GAINS[MOTOR_PID_GAINS.len() - 1];
    let row = |g: &PidGains| (g.kp, g.ki, g.kd);
    if pct <= first.pct {
        return row(first);
    }
    if pct >= last.pct {
        return row(last);
    }
    for pair in MOTOR_PID_GAINS.windows(2) {
        let (lo, hi) = (&pair[0], &pair[1]);
        if pct <= hi.pct {
            let t = (pct - lo.pct) / (hi.pct - lo.pct);
            let lerp = |a: f32, b: f32| a + (b - a) * t;
            return (lerp(lo.kp, hi.kp), lerp(lo.ki, hi.ki), lerp(lo.kd, hi.kd));
        }
    }
    row(last)
}

/// Textbook PI(D) controller, normalized: the error is a fraction of
/// MOTOR_MAX_RPM and the output a fraction of MOTOR_MAX_DUTY_RAW (1.0 = 100%),
/// so the gains don't depend on the motor's RPM range or the PWM period.
/// Output = `Kp*error + Ki*∫error dt + Kd*d(measurement)/dt`.
///
/// The integral term is what removes the steady-state error; it's clamped so
/// it can't wind up past the duty range while the output is saturated. The
/// gains come from the MOTOR_PID_GAINS schedule each cycle; the integral is
/// stored already multiplied by Ki, so a change of Ki doesn't jump the output. The derivative acts on the measurement (not the error)
/// so a change of target doesn't produce a derivative "kick".
pub struct PidController {
    /// Integral term: Σ Ki·error·dt, as a fraction of the max duty.
    integral: f32,
    prev_actual: i16,
    /// Set on the first update after a reset so the derivative term doesn't see
    /// a bogus jump from the stale `prev_actual`.
    primed: bool,
}

impl PidController {
    pub fn new() -> Self {
        Self {
            integral: 0.0,
            prev_actual: 0,
            primed: false,
        }
    }
}

impl SpeedController for PidController {
    fn compute(&mut self, ctx: &ControlCtx) -> u32 {
        let rpm_scale = MOTOR_MAX_RPM as f32;
        let duty_scale = MOTOR_MAX_DUTY_RAW as f32;
        let error = (ctx.target_rpm - ctx.actual_rpm) as f32 / rpm_scale;
        // The caller's ceiling (lowered under overcurrent) as a fraction too.
        let max = ctx.max_duty as f32 / duty_scale;

        let (kp, ki, kd) = scheduled_gains(ctx.target_rpm.max(ctx.actual_rpm));

        let proportional = kp * error;

        // Integrate, then clamp so the integral term alone stays within the duty
        // range — simple, effective anti-windup for a unidirectional drive.
        self.integral = (self.integral + ki * error * ctx.dt).clamp(0.0, max);
        let integral = self.integral;

        // Derivative on measurement (avoids setpoint-change kick). Skipped on the
        // first cycle after a reset, while prev_actual is not yet meaningful.
        let derivative = if self.primed {
            -kd * (ctx.actual_rpm - self.prev_actual) as f32 / rpm_scale / ctx.dt
        } else {
            0.0
        };
        self.prev_actual = ctx.actual_rpm;
        self.primed = true;

        let output = (proportional + integral + derivative).clamp(0.0, max);
        ((output * duty_scale + 0.5) as u32).min(ctx.max_duty)
    }

    fn reset(&mut self) {
        self.integral = 0.0;
        self.prev_actual = 0;
        self.primed = false;
    }
}

/// No feedback: the target RPM maps linearly onto the duty range, so the pot
/// effectively becomes a throttle. `actual_rpm` is ignored entirely, which is
/// what makes this usable with no hall sensor wired up. Stateless.
///
/// The overcurrent ceiling still applies — the caller lowers `ctx.max_duty` and
/// the result is clamped to it.
#[derive(Default)]
pub struct OpenLoopController;

impl SpeedController for OpenLoopController {
    fn compute(&mut self, ctx: &ControlCtx) -> u32 {
        let fraction = (ctx.target_rpm.max(0) as f32 / MOTOR_MAX_RPM as f32).clamp(0.0, 1.0);
        let duty = (MOTOR_MAX_DUTY_RAW as f32 * fraction + 0.5) as u32;
        duty.min(ctx.max_duty)
    }

    fn reset(&mut self) {}
}

/// Static dispatch over the available controllers, selected by config.
pub enum Controller {
    Pid(PidController),
    OpenLoop(OpenLoopController),
}

impl Controller {
    pub fn new(kind: SpeedControllerKind) -> Self {
        match kind {
            SpeedControllerKind::Pid => Controller::Pid(PidController::new()),
            SpeedControllerKind::OpenLoop => Controller::OpenLoop(OpenLoopController),
        }
    }
}

impl SpeedController for Controller {
    fn compute(&mut self, ctx: &ControlCtx) -> u32 {
        match self {
            Controller::Pid(c) => c.compute(ctx),
            Controller::OpenLoop(c) => c.compute(ctx),
        }
    }

    fn reset(&mut self) {
        match self {
            Controller::Pid(c) => c.reset(),
            Controller::OpenLoop(c) => c.reset(),
        }
    }
}
