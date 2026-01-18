#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "config.h"

// Motor PWM channels
#define LEFT_PWM_CHANNEL  0
#define RIGHT_PWM_CHANNEL 1

// Global state
volatile int32_t left_encoder_ticks = 0;
volatile int32_t right_encoder_ticks = 0;

int32_t prev_left_ticks = 0;
int32_t prev_right_ticks = 0;

float left_wheel_vel = 0.0f;
float right_wheel_vel = 0.0f;

float left_effort = 0.0f;
float right_effort = 0.0f;

uint32_t last_vel_calc_time = 0;
uint32_t last_comm_time = 0;
uint32_t last_loop_time = 0;

Adafruit_MPU6050 mpu;
sensors_event_t accel, gyro, temp;

float gyro_offset[3] = {GYRO_OFFSET_X, GYRO_OFFSET_Y, GYRO_OFFSET_Z};
float accel_offset[3] = {ACCEL_OFFSET_X, ACCEL_OFFSET_Y, ACCEL_OFFSET_Z};

// Serial protocol buffer
uint8_t rx_buffer[32];
uint8_t rx_index = 0;

// Encoder ISRs
void IRAM_ATTR left_encoder_isr() {
    int a = digitalRead(LEFT_ENC_A);
    int b = digitalRead(LEFT_ENC_B);
    if (a == b) {
        left_encoder_ticks++;
    } else {
        left_encoder_ticks--;
    }
}

void IRAM_ATTR right_encoder_isr() {
    int a = digitalRead(RIGHT_ENC_A);
    int b = digitalRead(RIGHT_ENC_B);
    if (a == b) {
        right_encoder_ticks++;
    } else {
        right_encoder_ticks--;
    }
}

void setup_motors() {
    pinMode(LEFT_MOTOR_DIR_A, OUTPUT);
    pinMode(LEFT_MOTOR_DIR_B, OUTPUT);
    pinMode(RIGHT_MOTOR_DIR_A, OUTPUT);
    pinMode(RIGHT_MOTOR_DIR_B, OUTPUT);

    ledcSetup(LEFT_PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(RIGHT_PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(LEFT_MOTOR_PWM, LEFT_PWM_CHANNEL);
    ledcAttachPin(RIGHT_MOTOR_PWM, RIGHT_PWM_CHANNEL);

    ledcWrite(LEFT_PWM_CHANNEL, 0);
    ledcWrite(RIGHT_PWM_CHANNEL, 0);
}

void setup_encoders() {
    pinMode(LEFT_ENC_A, INPUT);
    pinMode(LEFT_ENC_B, INPUT);
    pinMode(RIGHT_ENC_A, INPUT);
    pinMode(RIGHT_ENC_B, INPUT);

    attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), left_encoder_isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), right_encoder_isr, CHANGE);
}

bool setup_imu() {
    Wire.begin(I2C_SDA, I2C_SCL);

    if (!mpu.begin()) {
        return false;
    }

    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    return true;
}

void set_motor(int pwm_channel, int dir_a, int dir_b, float effort) {
    float clamped = constrain(effort, -1.0f, 1.0f);
    int pwm_value = abs(clamped) * PWM_MAX;

    if (clamped > 0.01f) {
        digitalWrite(dir_a, HIGH);
        digitalWrite(dir_b, LOW);
    } else if (clamped < -0.01f) {
        digitalWrite(dir_a, LOW);
        digitalWrite(dir_b, HIGH);
    } else {
        digitalWrite(dir_a, LOW);
        digitalWrite(dir_b, LOW);
        pwm_value = 0;
    }

    ledcWrite(pwm_channel, pwm_value);
}

void apply_efforts() {
    float left_norm = left_effort / 10.0f;
    float right_norm = right_effort / 10.0f;

    set_motor(LEFT_PWM_CHANNEL, LEFT_MOTOR_DIR_A, LEFT_MOTOR_DIR_B, left_norm);
    set_motor(RIGHT_PWM_CHANNEL, RIGHT_MOTOR_DIR_A, RIGHT_MOTOR_DIR_B, right_norm);
}

void calculate_velocities() {
    noInterrupts();
    int32_t left_ticks = left_encoder_ticks;
    int32_t right_ticks = right_encoder_ticks;
    interrupts();

    int32_t left_delta = left_ticks - prev_left_ticks;
    int32_t right_delta = right_ticks - prev_right_ticks;

    prev_left_ticks = left_ticks;
    prev_right_ticks = right_ticks;

    float dt = 1.0f / VEL_CALC_FREQ_HZ;
    left_wheel_vel = (left_delta * TICKS_TO_RAD) / dt;
    right_wheel_vel = (right_delta * TICKS_TO_RAD) / dt;
}

void process_serial_command() {
    if (rx_index < 3) return;

    if (rx_buffer[0] != PROTOCOL_HEADER) {
        rx_index = 0;
        return;
    }

    uint8_t cmd = rx_buffer[1];
    uint8_t len = rx_buffer[2];

    if (rx_index < 3 + len) return;

    switch (cmd) {
        case CMD_SET_EFFORT: {
            if (len == 8) {
                memcpy(&left_effort, &rx_buffer[3], 4);
                memcpy(&right_effort, &rx_buffer[7], 4);
                last_comm_time = millis();
            }
            break;
        }
        case CMD_GET_STATE: {
            send_state();
            break;
        }
        case CMD_CALIBRATE_IMU: {
            calibrate_imu();
            break;
        }
    }

    rx_index = 0;
}

void send_state() {
    mpu.getEvent(&accel, &gyro, &temp);

    float gx = gyro.gyro.x - gyro_offset[0];
    float gy = gyro.gyro.y - gyro_offset[1];
    float gz = gyro.gyro.z - gyro_offset[2];

    float ax = accel.acceleration.x - accel_offset[0];
    float ay = accel.acceleration.y - accel_offset[1];
    float az = accel.acceleration.z - accel_offset[2];

    noInterrupts();
    int32_t left_ticks = left_encoder_ticks;
    int32_t right_ticks = right_encoder_ticks;
    interrupts();

    float left_pos = left_ticks * TICKS_TO_RAD;
    float right_pos = right_ticks * TICKS_TO_RAD;

    uint8_t tx_buffer[64];
    int idx = 0;

    tx_buffer[idx++] = PROTOCOL_HEADER;
    tx_buffer[idx++] = CMD_GET_STATE;
    tx_buffer[idx++] = 40;

    memcpy(&tx_buffer[idx], &left_pos, 4); idx += 4;
    memcpy(&tx_buffer[idx], &right_pos, 4); idx += 4;
    memcpy(&tx_buffer[idx], &left_wheel_vel, 4); idx += 4;
    memcpy(&tx_buffer[idx], &right_wheel_vel, 4); idx += 4;

    memcpy(&tx_buffer[idx], &ax, 4); idx += 4;
    memcpy(&tx_buffer[idx], &ay, 4); idx += 4;
    memcpy(&tx_buffer[idx], &az, 4); idx += 4;
    memcpy(&tx_buffer[idx], &gx, 4); idx += 4;
    memcpy(&tx_buffer[idx], &gy, 4); idx += 4;
    memcpy(&tx_buffer[idx], &gz, 4); idx += 4;

    Serial.write(tx_buffer, idx);
}

void calibrate_imu() {
    const int samples = 500;
    float gx_sum = 0, gy_sum = 0, gz_sum = 0;
    float ax_sum = 0, ay_sum = 0, az_sum = 0;

    for (int i = 0; i < samples; i++) {
        mpu.getEvent(&accel, &gyro, &temp);
        gx_sum += gyro.gyro.x;
        gy_sum += gyro.gyro.y;
        gz_sum += gyro.gyro.z;
        ax_sum += accel.acceleration.x;
        ay_sum += accel.acceleration.y;
        az_sum += accel.acceleration.z;
        delay(2);
    }

    gyro_offset[0] = gx_sum / samples;
    gyro_offset[1] = gy_sum / samples;
    gyro_offset[2] = gz_sum / samples;

    accel_offset[0] = ax_sum / samples;
    accel_offset[1] = ay_sum / samples;
    accel_offset[2] = (az_sum / samples) - 9.81f;

    uint8_t response[4] = {PROTOCOL_HEADER, CMD_CALIBRATE_IMU, 1, 0x01};
    Serial.write(response, 4);
}

void setup() {
    Serial.begin(SERIAL_BAUD);

    setup_motors();
    setup_encoders();

    if (!setup_imu()) {
        while (1) {
            delay(100);
        }
    }

    last_vel_calc_time = micros();
    last_comm_time = millis();
    last_loop_time = micros();
}

void loop() {
    uint32_t now = micros();

    if (now - last_loop_time < LOOP_PERIOD_US) {
        return;
    }
    last_loop_time = now;

    while (Serial.available()) {
        if (rx_index < sizeof(rx_buffer)) {
            rx_buffer[rx_index++] = Serial.read();
        } else {
            rx_index = 0;
        }
    }
    process_serial_command();

    static uint32_t vel_calc_counter = 0;
    vel_calc_counter++;
    if (vel_calc_counter >= LOOP_FREQ_HZ / VEL_CALC_FREQ_HZ) {
        calculate_velocities();
        vel_calc_counter = 0;
    }

    if (millis() - last_comm_time > COMM_TIMEOUT_MS) {
        left_effort = 0.0f;
        right_effort = 0.0f;
    }

    apply_efforts();

#if DEBUG_MODE
    static uint32_t last_debug_time = 0;
    if (millis() - last_debug_time > 100) {  // Print every 100ms
        mpu.getEvent(&accel, &gyro, &temp);

        Serial.print("IMU: ax=");
        Serial.print(accel.acceleration.x, 2);
        Serial.print(" ay=");
        Serial.print(accel.acceleration.y, 2);
        Serial.print(" az=");
        Serial.print(accel.acceleration.z, 2);
        Serial.print(" | gx=");
        Serial.print(gyro.gyro.x, 2);
        Serial.print(" gy=");
        Serial.print(gyro.gyro.y, 2);
        Serial.print(" gz=");
        Serial.print(gyro.gyro.z, 2);
        Serial.print(" | Enc L=");
        Serial.print(left_encoder_ticks);
        Serial.print(" R=");
        Serial.println(right_encoder_ticks);

        last_debug_time = millis();
    }
#endif
}
