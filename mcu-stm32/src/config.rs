// App / clocks
// 24 MHz crystal (Y1) / 2 * 6 = 72 MHz SYSCLK. APB1 runs at 36 MHz, so its
// timers (TIM2, TIM3) are clocked at 2 * 36 = 72 MHz.
pub const APP_HSE_HZ: u32 = 24_000_000;
pub const APP_TIMER_CLOCK_HZ: u32 = 72_000_000;
pub const APP_I2C_FREQ_HZ: u32 = 400_000;

// Pins (DRIVE-ON/OFF, DIR-L/R). Every line has an external 4.7k pull-up to
// 3.3V and a 100nF cap, so a pressed button / closed switch reads LOW.
// Polled rather than EXTI: PB13 (DRIVE-OFF) and PC13 (DIR-R) share EXTI13.
pub const PIN_POLL_MS: u64 = 10;

// Encoder (single hall sensor, TIM2_CH1 input capture on PA15)
// Set to `false` when no encoder is wired up: the encoder task isn't spawned
// and the motor runs open-loop (see MOTOR_CONTROLLER below).
pub const ENCODER_ENABLED: bool = true;
// Whether the measured RPM feeds the speed controller. Set to `false` to only
// read the encoder (RPM still shows on the OLED / telemetry) while the motor
// runs open-loop — handy for checking the sensor without it touching the duty.
pub const ENCODER_CLOSED_LOOP: bool = true;
/// The controller closes the loop only with a working encoder that's allowed to.
pub const MOTOR_CLOSED_LOOP: bool = ENCODER_ENABLED && ENCODER_CLOSED_LOOP;
// Single hall sensor on PA15 (TIM2_CH1); the speed is measured from the time
// between pulses. ENCODER_PPR = pulses per encoder-shaft revolution (magnets
// seen by the sensor): test motor 11 (channel A of its encoder), mill 6.
pub const ENCODER_PPR: i32 = 11;
// How often the measured speed is published to the controller / display.
pub const ENCODER_TICKER_MS: u64 = 10;
// No pulse for this long means the shaft has stopped (0 RPM).
pub const ENCODER_STOP_MS: u64 = 500;
// Encoder shaft revolutions per output shaft revolution. Every RPM in the
// firmware (target, actual, MOTOR_MIN/MAX_RPM) is output shaft RPM.
//   Test motor: encoder on the motor shaft, 35:1 gearbox  -> 35.0
//   Mill:       encoder on the spindle, after the belt    -> 1.0
pub const GEARBOX_RATIO: f32 = 35.0;

// Motor (TIM3_CH4 on PB1 -> TLP250 -> IR2127 -> high-side MOSFET Q1)
pub const MOTOR_PWM_FREQ_HZ: u32 = 20_000;
// Timer counts per PWM period: 72 MHz / 20 kHz = 3600. The controllers work
// directly in these raw counts. Checked against the timer at boot.
pub const MOTOR_PWM_PERIOD: u32 = APP_TIMER_CLOCK_HZ / MOTOR_PWM_FREQ_HZ;
// Max current: motor nameplate. Max RPM: output shaft at full duty (the
// open-loop controller scales the duty by target / MOTOR_MAX_RPM).
pub const MOTOR_MAX_CURRENT: i16 = 3900;
pub const MOTOR_MAX_RPM: i32 = 2500;
// Target at the pot's bottom end (0V); full travel spans MIN..MAX.
pub const MOTOR_MIN_RPM: i32 = 500;
// Largest allowed duty as a fraction of full scale (0.0..1.0). The high-side
// driver has its own isolated supply (U2), so 100% duty is allowed.
pub const MOTOR_MAX_DUTY: f32 = 1.0;
/// That ceiling in raw timer counts — the value the controllers work in.
pub const MOTOR_MAX_DUTY_RAW: u32 = (MOTOR_PWM_PERIOD as f32 * MOTOR_MAX_DUTY) as u32;
// Closed-loop RPM control runs every MOTOR_ADJUST_PERIOD_MS. Which algorithm
// computes the duty is selected by MOTOR_CONTROLLER (see drivers::control).
pub const MOTOR_ADJUST_PERIOD_MS: u64 = 30;

/// Selects the closed-loop speed controller implementation.
#[derive(Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum SpeedControllerKind {
    /// PI(D) controller — integral term drives the steady-state error to zero.
    Pid,
    /// No feedback at all: the target maps straight onto the duty range. Used
    /// automatically when MOTOR_CLOSED_LOOP is false.
    OpenLoop,
}
/// Closed-loop controller to use *when MOTOR_CLOSED_LOOP is true*. Otherwise
/// this is ignored and OpenLoop is used instead.
pub const MOTOR_CONTROLLER: SpeedControllerKind = SpeedControllerKind::Pid;

// --- PID controller ---------------------------------------------------------
// Normalized: error is a fraction of MOTOR_MAX_RPM, output a fraction of the
// max duty (1.0 = 100%), so the same gains suit any RPM range / PWM period.
//   Kp: duty added per unit of error.      0.5 -> 10% behind = +5% duty now.
//   Ki: duty added per second per error.   1.0 -> 10% behind = +10% duty/s.
//   Kd: damps overshoot; acts on the measured speed. Start at 0.
// Hunting -> lower Ki first, then Kp. Sluggish -> raise Ki.
//
// Gain schedule: the gains are picked from this table by speed, given as a
// percentage of the MOTOR_MIN_RPM..MOTOR_MAX_RPM range (0 = min, 100 = max),
// linearly interpolated between rows and held at the first / last row outside.
// The lookup speed is max(target, actual): speeding up uses the gains of the
// target, slowing down starts with the high-speed gains and softens as the
// motor approaches the target. Rows must be sorted by pct (checked at build).
pub struct PidGains {
    pub pct: f32,
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
}
pub const MOTOR_PID_GAINS: &[PidGains] = &[
    PidGains {
        pct: 0.0,
        kp: 0.02,
        ki: 0.02,
        kd: 0.0,
    },
    PidGains {
        pct: 10.0,
        kp: 0.05,
        ki: 0.05,
        kd: 0.0,
    },
    PidGains {
        pct: 30.0,
        kp: 0.2,
        ki: 0.3,
        kd: 0.0,
    },
    PidGains {
        pct: 100.0,
        kp: 0.5,
        ki: 1.0,
        kd: 0.0,
    },
];
const _: () = {
    assert!(!MOTOR_PID_GAINS.is_empty());
    let mut i = 1;
    while i < MOTOR_PID_GAINS.len() {
        assert!(MOTOR_PID_GAINS[i - 1].pct < MOTOR_PID_GAINS[i].pct);
        i += 1;
    }
};

// OLED (I2C1: PB8 SCL / PB9 SDA)
pub const OLED_I2C_ADDR: u8 = 0x3C;
pub const OLED_RENDER_MS: u64 = 100;

// Monitor (telemetry stream over USART1: PA9 TX / PA10 RX)
pub const MONITOR_BAUD: u32 = 115_200;
// Cadence at which the last known state is re-emitted when no event arrives.
pub const MONITOR_FRAME_MS: u64 = 50;
// Frame start marker, sent before the metric payload.
pub const MONITOR_HEADER: [u8; 2] = [0xEA, 0xBC];

// Sense (internal ADC1: PA0 = IN1 motor current, PA1 = IN2 RPM pot)
pub const SENSE_LOOP_MS: u64 = 50;
// Conversions averaged per reading. The inputs are RC-filtered on the board
// (100nF), so this only smooths what is left of the PWM / mains ripple.
pub const SENSE_OVERSAMPLE: u32 = 16;
// 12-bit ADC, referenced to VDDA = 3.3V.
pub const SENSE_ADC_MAX_COUNTS: i32 = 4095;
pub const SENSE_ADC_VREF_UV: i32 = 3_300_000;
// Pot voltage at full travel (measured on the board). 0V..this maps onto
// MOTOR_MIN_RPM..MOTOR_MAX_RPM; anything above is clamped to the max.
pub const SENSE_POT_MAX_UV: i32 = 3_200_000;
// ACS723LLCTR-20AU-T2 (unidirectional, 0-20A, Vcc=5V):
//   Viout(Q) = 0.5V at 0A (typical), sensitivity = 200 mV/A.
// Hardware divider: R7 10k (sensor side) / R12 20k (to GND) => ratio 2/3.
// To undo: V_sensor = V_adc * 3 / 2.
// Offset is the datasheet typical — calibrate it on the board: read the
// motor-current counts at 0A and set V_sensor = counts * 3.3V / 4095 * 3 / 2.
pub const SENSE_CURRENT_DIVIDER_NUM: i32 = 3;
pub const SENSE_CURRENT_DIVIDER_DEN: i32 = 2;
pub const SENSE_CURRENT_OFFSET_UV: i32 = 523_000;
pub const SENSE_CURRENT_SENSITIVITY_UV_PER_MA: i32 = 200;
// Auto-zero: while the motor is stopped after boot, average the first
// SENSE_ZERO_SAMPLES readings (one per SENSE_LOOP_MS) and use that as the 0A
// offset instead of SENSE_CURRENT_OFFSET_UV. A result further than
// SENSE_ZERO_MAX_DEVIATION_UV from the configured offset is rejected (sensor
// missing, motor still coasting) and the configured value is kept.
pub const SENSE_ZERO_ENABLED: bool = true;
pub const SENSE_ZERO_SAMPLES: u32 = 20;
pub const SENSE_ZERO_MAX_DEVIATION_UV: i32 = 150_000;
// Diagnostics: log min/max/avg of the individual motor-current conversions
// (before oversampling) every SENSE_STATS_MS — the real spread at the ADC pin.
pub const SENSE_STATS_ENABLED: bool = false;
pub const SENSE_STATS_MS: u64 = 500;
