# ESP32 Firmware

Real-time motor control firmware for the self-balancing robot.

## Hardware

- **MCU**: ESP32 DevKit
- **Motors**: JGA25-371 with encoder (11 PPR)
- **IMU**: MPU6050

## Pin Configuration

Edit `include/config.h` to match your wiring:

| Function | GPIO |
|----------|------|
| Left Motor PWM | 25 |
| Left Motor DIR A | 26 |
| Left Motor DIR B | 27 |
| Left Encoder A | 34 |
| Left Encoder B | 35 |
| Right Motor PWM | 32 |
| Right Motor DIR A | 33 |
| Right Motor DIR B | 14 |
| Right Encoder A | 36 |
| Right Encoder B | 39 |
| I2C SDA | 21 |
| I2C SCL | 22 |

## Build & Upload

```bash
# Install PlatformIO CLI
pip install platformio

# Build
cd firmware
pio run

# Upload to ESP32
pio run -t upload

# Monitor serial output
pio device monitor
```

## Serial Protocol

Baud rate: 115200

### Packet Format

```
[HEADER: 0xAA] [CMD: 1 byte] [LEN: 1 byte] [DATA: LEN bytes]
```

### Commands

| CMD | Name | Data (TX to ESP32) | Data (RX from ESP32) |
|-----|------|--------------------|-----------------------|
| 0x01 | SET_EFFORT | left_effort (f32) + right_effort (f32) | - |
| 0x02 | GET_STATE | - | See state format below |
| 0x03 | CALIBRATE_IMU | - | 0x01 on success |

### State Format (40 bytes)

| Offset | Size | Field |
|--------|------|-------|
| 0 | 4 | left_position (rad) |
| 4 | 4 | right_position (rad) |
| 8 | 4 | left_velocity (rad/s) |
| 12 | 4 | right_velocity (rad/s) |
| 16 | 4 | accel_x (m/s²) |
| 20 | 4 | accel_y (m/s²) |
| 24 | 4 | accel_z (m/s²) |
| 28 | 4 | gyro_x (rad/s) |
| 32 | 4 | gyro_y (rad/s) |
| 36 | 4 | gyro_z (rad/s) |

## Safety

- Motors stop automatically if no command received for 200ms
- Effort values are clamped to ±10 Nm (normalized to PWM)
