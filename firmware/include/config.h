#ifndef CONFIG_H
#define CONFIG_H

// Debug mode: print IMU/encoder values to serial (disable for production)
#define DEBUG_MODE 1

// =============================================================================
// PIN CONFIGURATION - Adjust for your wiring
// =============================================================================

// Left motor (JGA25-371)
#define LEFT_MOTOR_PWM    25
#define LEFT_MOTOR_DIR_A  26
#define LEFT_MOTOR_DIR_B  27
#define LEFT_ENC_A        34
#define LEFT_ENC_B        35

// Right motor (JGA25-371)
#define RIGHT_MOTOR_PWM   32
#define RIGHT_MOTOR_DIR_A 33
#define RIGHT_MOTOR_DIR_B 14
#define RIGHT_ENC_A       36
#define RIGHT_ENC_B       39

// I2C for MPU6050
#define I2C_SDA           21
#define I2C_SCL           22

// =============================================================================
// MOTOR CONFIGURATION
// =============================================================================

// JGA25-371 encoder: 11 PPR on motor shaft
#define ENCODER_PPR       11

// Gear ratio (check your specific motor variant)
#define GEAR_RATIO        21.3f

// Quadrature encoding multiplier
#define ENCODER_MULT      4

// Ticks per wheel revolution
#define TICKS_PER_REV     (ENCODER_PPR * ENCODER_MULT * GEAR_RATIO)

// Conversion factors
#define TICKS_TO_RAD      (2.0f * PI / TICKS_PER_REV)
#define RAD_TO_TICKS      (TICKS_PER_REV / (2.0f * PI))

// PWM configuration
#define PWM_FREQ          20000
#define PWM_RESOLUTION    8
#define PWM_MAX           255

// Maximum motor speed (rad/s) - for normalization
#define MAX_MOTOR_RAD_S   15.0f

// =============================================================================
// CONTROL CONFIGURATION
// =============================================================================

// Main loop frequency (Hz)
#define LOOP_FREQ_HZ      1000
#define LOOP_PERIOD_US    (1000000 / LOOP_FREQ_HZ)

// Velocity calculation period (Hz)
#define VEL_CALC_FREQ_HZ  100

// Communication timeout (ms) - stop motors if no command received
#define COMM_TIMEOUT_MS   200

// =============================================================================
// IMU CONFIGURATION
// =============================================================================

// Complementary filter coefficient for orientation
#define IMU_ALPHA         0.98f

// IMU calibration offsets (set after calibration)
#define GYRO_OFFSET_X     0.0f
#define GYRO_OFFSET_Y     0.0f
#define GYRO_OFFSET_Z     0.0f
#define ACCEL_OFFSET_X    0.0f
#define ACCEL_OFFSET_Y    0.0f
#define ACCEL_OFFSET_Z    0.0f

// =============================================================================
// SERIAL PROTOCOL
// =============================================================================

#define SERIAL_BAUD       115200
#define PROTOCOL_HEADER   0xAA

// Commands
#define CMD_SET_EFFORT    0x01
#define CMD_GET_STATE     0x02
#define CMD_CALIBRATE_IMU 0x03
#define CMD_SET_PID       0x04  // Optional: low-level PID tuning

#endif // CONFIG_H
