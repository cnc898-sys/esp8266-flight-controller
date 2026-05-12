# ESP8266 Fixed-Wing Flight Controller

A complete autopilot system for fixed-wing UAVs based on ESP8266 microcontroller.

## Hardware Configuration

### PWM Output Channels
| Channel | GPIO | Function |
|---------|------|----------|
| CH1 | GPIO12 (D6) | Aileron (副翼) |
| CH2 | GPIO13 (D7) | Elevator (升降舵) |
| CH3 | GPIO16 (D0) | Throttle (油门) |
| CH4 | GPIO14 (D5) | Rudder (方向舵) |

### Communication Interfaces
| Interface | Pin | Config |
|-----------|-----|--------|
| SBUS RX | RXD0 | 100000 baud, 8E2 |
| Debug TX | TXD0 | 115200 baud |
| MPU6050 SDA | GPIO4 (D2) | Software I2C |
| MPU6050 SCL | GPIO5 (D1) | Software I2C |

## Flight Modes

### Mode 1: Manual (CH5 < 1500)
- Direct passthrough of RC input to servos
- Useful for baseline servo testing and aerobatic flight

### Mode 2: Stabilize (CH5 ≥ 1500)
- PID-based attitude stabilization
- Roll angle range: ±45°
- Pitch angle range: ±45°
- Automatic leveling when stick centered

## System Architecture

```
┌─────────────┐
│ SBUS RX     │ 100kHz 16-channel input
└──────┬──────┘
       │
       ├──────────────────┐
       │                  │
    ┌──▼──┐      ┌────────▼────┐
    │ RC  │      │ IMU Handler  │ 200Hz
    │Vals │      │ (MPU6050)    │
    └──┬──┘      └────────┬─────┘
       │                  │
       └────────┬─────────┘
                │
         ┌──────▼──────┐
         │ Flight Ctrl │ 50Hz PID
         │ (Attitude)  │
         └──────┬──────┘
                │
      ┌─────────┴─────────┐
      │                   │
   ┌──▼──┐  ┌──────┐ ┌────▼─┐
   │CH1  │  │CH2   │ │CH3,4 │ 50Hz PWM
   │PWM  │  │PWM   │ │PWM   │
   └─────┘  └──────┘ └──────┘
```

## Compilation & Upload

```bash
# Install PlatformIO
pip install platformio

# Compile
platformio run

# Upload
platformio run --target upload

# Monitor serial output
platformio device monitor --baud 115200
```

## Initial Calibration

1. **Power on** aircraft with level placement
2. **Wait 3 seconds** for gyro zero-point calibration
3. **Check serial output** for gyro/accel offsets
4. **Verify RC channels** in manual mode before flight

## Tuning Guidelines

### PID Parameters (in flight_controller.cpp)

```cpp
// Roll PID (副翼)
Roll_PID.Kp = 4.5;   // Proportional gain
Roll_PID.Ki = 0.1;   // Integral gain
Roll_PID.Kd = 2.0;   // Derivative gain

// Pitch PID (升降舵)
Pitch_PID.Kp = 4.5;
Pitch_PID.Ki = 0.1;
Pitch_PID.Kd = 2.0;
```

### Adjustment Strategy
1. **Too oscillatory** → Decrease Kp, increase Kd
2. **Too sluggish** → Increase Kp
3. **Drifting** → Increase Ki slightly
4. **Overshoot** → Increase Kd

## Debugging

### Serial Log Format
```
[IMU]  Roll:  5.2°  Pitch:  -2.1°  Yaw:  45.3°
[RC]   CH1: 1502  CH2: 1495  CH3: 1200  CH4: 1500  CH5: 1800
[FC]   Roll_Target:  5.0°  Pitch_Target:  -2.0°
[SRV]  CH1: 1510  CH2: 1490  CH3: 1200  CH4: 1500
```

### Common Issues

| Issue | Cause | Solution |
|-------|-------|----------|
| Roll drift | Gyro offset | Recalibrate on level surface |
| Oscillation | PID too aggressive | Decrease Kp, increase Kd |
| Servo jitter | PWM timing conflict | Check GPIO availability |
| SBUS loss | Baud rate mismatch | Verify 100000 baud config |

## Safety Warnings ⚠️

- **REMOVE PROPELLERS** during initial testing
- Start with conservative PID gains
- Test in manual mode first
- Use failsafe settings on transmitter
- Never test indoors or near people/objects

## Performance Specs

| Metric | Value |
|--------|-------|
| IMU Update Rate | 200 Hz |
| Flight Control Loop | 50 Hz |
| Sensor Latency | <25 ms |
| Servo Response Time | ~20 ms |
| Max Roll Rate | ~180°/s |
| Max Pitch Rate | ~180°/s |
| Stabilization Time | 2-3 seconds |

## Dependencies

- Arduino ESP8266 Core
- Adafruit MPU6050 Library
- Adafruit Unified Sensor Library

## License

MIT License
