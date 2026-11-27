// App / shared
pub const APP_HEAP_SIZE: usize = 65536;
pub const APP_I2C_FREQ_KHZ: u32 = 400;

// Encoder
// Set to `false` when no hall sensor is wired up: the encoder task isn't
// spawned and the motor runs open-loop (see MOTOR_CONTROLLER below).
pub const ENCODER_ENABLED: bool = false;
pub const ENCODER_PPR: i16 = 16;
pub const ENCODER_TICKER_MS: u64 = 100;
// PCNT glitch filter, in APB clock cycles. ~12.5µs at 80MHz APB — wide enough
// to swallow PWM noise, narrow enough to never reject a real hall pulse.
pub const ENCODER_PCNT_FILTER: u16 = 1000;
// Planetary gearbox reduction ratio: motor revolutions per output shaft revolution.
pub const GEARBOX_RATIO: f32 = 5.2;

// Motor
pub const MOTOR_PWM_FREQ_HZ: u32 = 20_000;
// LEDC timer duty resolution in bits — full-scale raw duty is 2^bits. MUST match
// the `timer::config::Duty` set on the motor timer in app.rs (Duty11Bit). The
// controller works directly in raw duty counts (0..2^bits) via `set_duty_hw`, so
// low duties aren't quantised to whole percents.
pub const MOTOR_PWM_DUTY_BITS: u32 = 11;
// Motor nameplate: 3.9 A max, 5600 RPM.
pub const MOTOR_MAX_CURRENT: i16 = 3900;
pub const MOTOR_MAX_RPM: i32 = 5600;
// Largest allowed duty as a fraction of full scale (0.0..1.0). The raw ceiling
// is 2^MOTOR_PWM_DUTY_BITS * MOTOR_MAX_DUTY (e.g. 0.5 -> half of 2^11 = 1024).
pub const MOTOR_MAX_DUTY: f32 = 1.0;
/// That ceiling in raw timer counts — the value the controllers work in.
pub const MOTOR_MAX_DUTY_RAW: u32 = ((1u32 << MOTOR_PWM_DUTY_BITS) as f32 * MOTOR_MAX_DUTY) as u32;
// Closed-loop RPM control runs every MOTOR_ADJUST_PERIOD_MS. Which algorithm
// computes the duty is selected by MOTOR_CONTROLLER (see drivers::control).
pub const MOTOR_ADJUST_PERIOD_MS: u64 = 30;

/// Selects the closed-loop speed controller implementation.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SpeedControllerKind {
    /// Heuristic: nudge the duty by a fraction of `duty * error`, with a
    /// deadband and a standstill kick. Simple but needs hand-tuning and can
    /// chatter near the target.
    Legacy,
    /// PI(D) controller — integral term drives the steady-state error to zero,
    /// no deadband needed. The recommended default.
    Pid,
    /// No feedback at all: the target maps straight onto the duty range. Used
    /// automatically when ENCODER_ENABLED is false.
    OpenLoop,
}
/// Closed-loop controller to use *when the encoder is enabled*. With
/// ENCODER_ENABLED = false this is ignored and OpenLoop is used instead.
pub const MOTOR_CONTROLLER: SpeedControllerKind = SpeedControllerKind::Pid;

// --- Legacy controller ------------------------------------------------------
// Nudges the duty toward the target each cycle: outside a MOTOR_DEVIATION_PERCENT
// deadband it adds a fraction (MOTOR_ADJUST_COEFFICIENT) of `duty * error`. A
// duty of 0 is a dead point, so MOTOR_KICK_DUTY (raw counts) kicks it off rest.
pub const MOTOR_KICK_DUTY: u32 = 40;
pub const MOTOR_DEVIATION_PERCENT: f32 = 4.0;
pub const MOTOR_ADJUST_COEFFICIENT: f32 = 0.1;

// --- PID controller ---------------------------------------------------------
// Output (raw duty) = Kp*error + Ki*∫error dt + Kd*d(measurement)/dt, where
// error is in RPM. The integral has anti-windup clamping. Start with PI (Kd=0)
// and add Kd only if it overshoots; these are starting points — tune per motor.
// Scaled down from the 1600 RPM motor's (1.0, 1.5) by 1600/5600: the error is
// in RPM, so a 3.5x wider speed range needs 3.5x smaller gains for the same
// duty response. Retune once the hall sensor is back on this motor.
pub const MOTOR_PID_KP: f32 = 0.3;
pub const MOTOR_PID_KI: f32 = 0.45;
pub const MOTOR_PID_KD: f32 = 0.0;

// OLED
pub const OLED_I2C_ADDR: u8 = 0x3C;
pub const OLED_RENDER_MS: u64 = 100;

// Monitor (telemetry stream over UART0: GPIO16 TX / GPIO17 RX)
pub const MONITOR_BAUD: u32 = 115_200;
// Cadence at which the last known state is re-emitted when no event arrives.
pub const MONITOR_FRAME_MS: u64 = 50;
// Frame start marker, sent before the metric payload.
pub const MONITOR_HEADER: [u8; 2] = [0xEA, 0xBC];

// Sense (ADS1115)
pub const SENSE_I2C_ADDR: u8 = 0x48;
pub const SENSE_REG_CONVERSION: u8 = 0x00;
pub const SENSE_REG_CONFIG: u8 = 0x01;
pub const SENSE_CONVERSION_DELAY_MS: u64 = 10;
pub const SENSE_LOOP_MS: u64 = 100;
// Raw ADS1115 counts at 3.3V with ±4.096V PGA: 3.3 / 4.096 * 32767 ≈ 26384.
pub const SENSE_POT_MAX_COUNTS: i16 = 26384;
// ADS1115 PGA ±4.096V => 4_096_000 µV / 32_767 ≈ 125 µV per count.
pub const SENSE_ADS_UV_PER_COUNT: i32 = 125;
// ACS723LLCTR-20AU-T2 (unidirectional, 0-20A, Vcc=5V):
//   Viout(Q) = 0.5V at 0A (typical), sensitivity = 200 mV/A.
// Hardware divider: 10k (sensor side) / 22k (to GND) => ratio 11/16.
// To undo: V_sensor = V_adc * 16 / 11.
// Offset is empirically calibrated: 0A measured at count ≈ 2878
//   => V_sensor = 2878 * 125 * 16 / 11 ≈ 523_272 µV
//   (within ACS723 quiescent voltage tolerance).
pub const SENSE_CURRENT_DIVIDER_NUM: i32 = 16;
pub const SENSE_CURRENT_DIVIDER_DEN: i32 = 11;
pub const SENSE_CURRENT_OFFSET_UV: i32 = 523_272;
pub const SENSE_CURRENT_SENSITIVITY_UV_PER_MA: i32 = 200;
