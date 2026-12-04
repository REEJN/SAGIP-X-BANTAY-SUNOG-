#pragma once

#include <Arduino.h>

// =============================================================================
// BANTAY-SUNOG ESP32 CONFIGURATION & PINOUT
// Hardware: ESP32-WROOM-32 (38-pin / 30-pin)
// =============================================================================

// -----------------------------------------------------------------------------
// 1. UART Communication (UART2 with Raspberry Pi 3B)
// -----------------------------------------------------------------------------
#define UART_PI_BAUD                115200
#define PIN_UART2_RX                16       // Connected to Pi GPIO 14 (TXD)
#define PIN_UART2_TX                17       // Connected to Pi GPIO 15 (RXD)

// -----------------------------------------------------------------------------
// 2. TB6612FNG Dual H-Bridge Motor Driver
// Controls 4 DC Drive Motors (Left pair on Chan A, Right pair on Chan B)
// -----------------------------------------------------------------------------
#define PIN_MOTOR_PWMA              25       // Left motors speed (PWM)
#define PIN_MOTOR_AIN1              26       // Left motors direction 1
#define PIN_MOTOR_AIN2              27       // Left motors direction 2

#define PIN_MOTOR_PWMB              18       // Right motors speed (PWM)
#define PIN_MOTOR_BIN1              19       // Right motors direction 1
#define PIN_MOTOR_BIN2              21       // Right motors direction 2

#define PIN_MOTOR_STBY              22       // Standby pin (HIGH = enabled)

// Motor Polarity Inversion (Set true if wheel rotates in reverse during forward command)
#define INVERT_LEFT_MOTOR           true     // Inverted: forward command drives left wheels forward
#define INVERT_RIGHT_MOTOR          false    // Inverted: forward command drives right wheels forward

// Motor PWM Parameters (LEDC Peripheral)
#define MOTOR_PWM_FREQ_HZ           20000    // 20 kHz (silent, above audible range)
#define MOTOR_PWM_RESOLUTION_BITS   8        // 8-bit resolution (0 - 255)
#define MOTOR_PWM_CHAN_LEFT         0        // LEDC channel for Left
#define MOTOR_PWM_CHAN_RIGHT        1        // LEDC channel for Right

// Motor Speeds (0 - 255) — Calibrated for ~2 kg payload skid-steer chassis
#define SPEED_SEARCH_ROAM           135      // Controlled patrol speed for 2kg stopping margin
#define SPEED_APPROACH_BASE         145      // Controlled approach speed towards fire
#define SPEED_PIVOT_ALIGN           140      // Max proportional optical alignment pivot speed
#define SPEED_OBSTACLE_TURN         175      // Skid-steer pivot speed (clears 2kg floor friction smoothly)
#define SPEED_MIN_THRESHOLD         95       // Minimum duty cycle to overcome 2kg static friction without judder

// Smooth Slew-Rate Ramping & Reversal Dead-Time (eliminates 2kg turning shake/jerk)
#define MOTOR_RAMP_STEP             14       // Max PWM change per ramp tick (~340ms 0->255)
#define MOTOR_RAMP_INTERVAL_MS      20       // 50 Hz motor slew-rate update period
#define MOTOR_REVERSE_DEADTIME_MS   45       // Pause at 0 PWM before flipping H-bridge direction

// -----------------------------------------------------------------------------
// 3. Aiming Turret & Fire Extinguisher Can Actuators
// -----------------------------------------------------------------------------
#define PIN_SERVO_TILT              13       // Tilt servo for Webcam + Co-axial Turret + Flame sensor
#define PIN_SERVO_TRIGGER           23       // Extinguisher trigger servo (TowerPro MG996R)

// Tilt Servo Angles (Degrees)
// Verified on physical MG90S mount: larger PWM angle pitches camera DOWN, smaller angle pitches UP.
#define SERVO_TILT_MIN              55       // Look upward toward elevated targets
#define SERVO_TILT_MAX              135      // Look downward toward close ground
#define SERVO_TILT_HOME             100      // Calibrated slightly-downward horizon (cuts ceiling glare)
#define SERVO_TILT_INVERT_DEFAULT   false    // false: angle+ = DOWN, angle- = UP; set true only if horn reversed
#define SERVO_TILT_SMOOTH_DELAY_MS  15       // Milliseconds per degree step

// Fire Extinguisher Canister Servo Trigger Parameters (TowerPro MG996R on GPIO 23)
#define SERVO_TRIGGER_RELEASED      90       // Idle center angle (lever released, valve closed)
#define SERVO_TRIGGER_ENGAGED       -40      // Engaged offset (-40 -> 90-40 = 50 deg PWM reverse pull; supports -90..180)
#define EXTINGUISHER_MAX_BURST_MS   3000     // Maximum continuous discharge burst (3.0s)
#define COOLDOWN_DURATION_MS        2000     // Wait for extinguishing aerosol/powder settling (2.0s)

// -----------------------------------------------------------------------------
// 4. Ultrasonic Sensors (HC-SR04)
// Note: Echo outputs must be 3.3V safe (via 1k/2k resistor divider or 3.3V sensors)
// GPIO 2 and GPIO 12 are boot strapping pins (must remain LOW at boot; HC-SR04 ECHO idles LOW).
// -----------------------------------------------------------------------------
#define PIN_TRIG_FRONT              4
#define PIN_ECHO_FRONT              5

#define PIN_TRIG_LEFT               32
#define PIN_ECHO_LEFT               2

#define PIN_TRIG_RIGHT              33
#define PIN_ECHO_RIGHT              12

// Robot Chassis Geometry & Ultrasonic Distance Limits (Centimeters)
#define ROBOT_RADIUS_MM             160      // Outer robot footprint radius (16.0 cm)
#define ULTRASONIC_MAX_DIST_CM      300.0f
#define ULTRASONIC_TIMEOUT_US       15000    // ~255 cm round-trip timeout (fast loop response)

#define OBSTACLE_THRESHOLD_FRONT_CM 36.0f    // 16cm radius + 20cm 2kg stopping & swing margin
#define OBSTACLE_THRESHOLD_SIDE_CM  28.0f    // +/-60 deg side sensors detect wall/corner before 16cm radius hits
#define OBSTACLE_CRITICAL_STOP_CM   20.0f    // Immediate back-off + pivot if any sensor <= 20cm

// -----------------------------------------------------------------------------
// 5. Hardware Flame Sensor (Secondary Physical Validation)
// Mounted on the tilt assembly co-aligned with webcam optical axis
// -----------------------------------------------------------------------------
#define PIN_FLAME_DO                34       // Input Only (LM393 D0 comparator out)
#define FLAME_SENSOR_ACTIVE_LOW     true     // Most IR flame modules output LOW on fire

// If true, extinguisher will ONLY trigger if both vision confirmed AND flame sensor triggers.
// Set false during bench testing if hardware flame module is disconnected.
#define REQUIRE_HARDWARE_FLAME_VERIFICATION true

// -----------------------------------------------------------------------------
// 6. MPU-6050 6-Axis Inertial Measurement Unit (IMU via I2C)
// -----------------------------------------------------------------------------
#define PIN_I2C_SDA                 14       // I2C Data Pin (MPU-6050 SDA)
#define PIN_I2C_SCL                 15       // I2C Clock Pin (MPU-6050 SCL)
#define MPU6050_I2C_ADDR            0x68     // Default I2C address (AD0 = GND)
#define MPU6050_I2C_FREQ_HZ         400000   // 400 kHz Fast I2C Bus Speed
#define ENABLE_MPU6050              true     // Enable MPU-6050 polling if hardware present
#define MPU6050_POLL_INTERVAL_MS    20       // 50 Hz IMU sampling rate

// -----------------------------------------------------------------------------
// 6. Navigation, Visual Servoing & Approach Parameters
// -----------------------------------------------------------------------------
#define EXTINGUISH_DISTANCE_CM      30.0f    // Target distance to stop and spray (cm)
#define MIN_APPROACH_DISTANCE_CM    20.0f    // Absolute minimum safety standoff distance (cm)

// Optical Center Align Tolerances (Normalized Coordinates 0.0 - 1.0)
#define OPTICAL_CENTER_X            0.50f
#define OPTICAL_CENTER_Y            0.50f
#define X_ALIGN_TOLERANCE           0.07f    // Center band: 0.43 to 0.57
#define Y_ALIGN_TOLERANCE           0.08f    // Center band: 0.42 to 0.58

// Visual Servoing Gains (Proportional steering)
#define KP_CHASSIS_YAW              180.0f   // Multiplier for X-offset to differential speed
#define KP_SERVO_PITCH              25.0f    // Multiplier for Y-offset to servo degrees

// Timeouts (Milliseconds)
#define TARGET_LOSS_TIMEOUT_MS      2500     // Revert to SEARCHING if no message for 2.5s
#define TELEMETRY_SEND_INTERVAL_MS  200      // Transmit robot status back to Pi every 200ms
#define SENSOR_READ_INTERVAL_MS     40       // Read ultrasonic sensors round-robin every 40ms (120ms full sweep)

// -----------------------------------------------------------------------------
// 7. TinyML Neural Local Navigation Model
// -----------------------------------------------------------------------------
#define USE_TINYML_NAV              true     // Enable continuous TinyML neural navigation policy

