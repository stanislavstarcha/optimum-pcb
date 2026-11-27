//! Closed-loop speed controllers.
//!
//! Each controller maps the measured state (target/actual RPM, current duty) to
//! a new raw PWM duty. The implementation is chosen at construction from
//! [`SpeedControllerKind`] in the config, so multiple strategies can coexist and
//! be swapped without touching the motor driver.

use crate::config::{
    MOTOR_ADJUST_COEFFICIENT, MOTOR_DEVIATION_PERCENT, MOTOR_KICK_DUTY, MOTOR_MAX_DUTY_RAW,
    MOTOR_MAX_RPM, MOTOR_PID_KD, MOTOR_PID_KI, MOTOR_PID_KP, SpeedControllerKind,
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

/// Speed error mapped into a duty step, proportional to the operating point.
///
/// Computes the error as a fraction of the target, scales the current duty by it
/// (the "ideal" correction), then damps by `coefficient`. Signed: positive
/// speeds up, negative slows down.
fn duty_step(current_rpm: i16, target_rpm: i16, current_duty: u32, coefficient: f32) -> f32 {
    if target_rpm == 0 {
        return 0.0;
    }
    let error = (target_rpm - current_rpm) as f32 / target_rpm as f32;
    current_duty as f32 * error * coefficient
}

/// The original heuristic: nudge the duty toward the target each cycle, holding
/// inside a deadband and kicking off standstill. Stateless.
#[derive(Default)]
pub struct LegacyController;

impl SpeedController for LegacyController {
    fn compute(&mut self, ctx: &ControlCtx) -> u32 {
        // Speed error as a percentage of the target.
        let error = (ctx.target_rpm - ctx.actual_rpm) as f32 / ctx.target_rpm as f32 * 100.0;
        if error.abs() <= MOTOR_DEVIATION_PERCENT {
            // Holding inside the deadband: leave the duty untouched.
            return ctx.duty;
        }

        // The step is proportional to the current duty, so a duty of 0 is a dead
        // point — kick the motor off standstill with MOTOR_KICK_DUTY.
        let step = if error > 0.0 && ctx.duty == 0 {
            MOTOR_KICK_DUTY as f32
        } else {
            let s = duty_step(ctx.actual_rpm, ctx.target_rpm, ctx.duty, MOTOR_ADJUST_COEFFICIENT);
            // Guarantee at least one raw count of movement, otherwise small
            // steps round to 0 and the loop stalls outside the deadband.
            if s.abs() < 1.0 {
                if error > 0.0 { 1.0 } else { -1.0 }
            } else {
                s
            }
        };

        let new_duty = (ctx.duty as f32 + step).clamp(0.0, ctx.max_duty as f32);
        (new_duty + 0.5) as u32
    }

    fn reset(&mut self) {}
}

/// Textbook PI(D) controller. The output (raw duty) is
/// `Kp*error + Ki*∫error dt + Kd*d(measurement)/dt`, with error in RPM.
///
/// The integral term is what removes the steady-state error (and the need for a
/// deadband); it's clamped so it can't wind up past the duty range while the
/// output is saturated. The derivative acts on the measurement (not the error)
/// so a change of target doesn't produce a derivative "kick".
pub struct PidController {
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
        let error = (ctx.target_rpm - ctx.actual_rpm) as f32;
        let max = ctx.max_duty as f32;

        let proportional = MOTOR_PID_KP * error;

        // Integrate, then clamp so the integral term alone stays within the duty
        // range — simple, effective anti-windup for a unidirectional drive.
        self.integral += error * ctx.dt;
        if MOTOR_PID_KI > 0.0 {
            self.integral = self.integral.clamp(0.0, max / MOTOR_PID_KI);
        }
        let integral = MOTOR_PID_KI * self.integral;

        // Derivative on measurement (avoids setpoint-change kick). Skipped on the
        // first cycle after a reset, while prev_actual is not yet meaningful.
        let derivative = if self.primed {
            -MOTOR_PID_KD * (ctx.actual_rpm - self.prev_actual) as f32 / ctx.dt
        } else {
            0.0
        };
        self.prev_actual = ctx.actual_rpm;
        self.primed = true;

        let output = (proportional + integral + derivative).clamp(0.0, max);
        (output + 0.5) as u32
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
    Legacy(LegacyController),
    Pid(PidController),
    OpenLoop(OpenLoopController),
}

impl Controller {
    pub fn new(kind: SpeedControllerKind) -> Self {
        match kind {
            SpeedControllerKind::Legacy => Controller::Legacy(LegacyController),
            SpeedControllerKind::Pid => Controller::Pid(PidController::new()),
            SpeedControllerKind::OpenLoop => Controller::OpenLoop(OpenLoopController),
        }
    }
}

impl SpeedController for Controller {
    fn compute(&mut self, ctx: &ControlCtx) -> u32 {
        match self {
            Controller::Legacy(c) => c.compute(ctx),
            Controller::Pid(c) => c.compute(ctx),
            Controller::OpenLoop(c) => c.compute(ctx),
        }
    }

    fn reset(&mut self) {
        match self {
            Controller::Legacy(c) => c.reset(),
            Controller::Pid(c) => c.reset(),
            Controller::OpenLoop(c) => c.reset(),
        }
    }
}
