#include "sensor_manager.h"
#include <Wire.h>
#include <math.h>

// Map upright vertical GY-521 sensor axes (+X_chip=Up, -Y_chip=Forward, -Z_chip=Left)
// into Robot Body Frame (+X_body=Forward, +Y_body=Left, +Z_body=Up).
static inline void mapChipToBodyFrame(float cx, float cy, float cz, float& bx, float& by, float& bz) {
    bx = -cy;
    by = -cz;
    bz = cx;
}

SensorManager::SensorManager()
    : _distFront(100.0f), _distLeft(100.0f), _distRight(100.0f),
      _frontTimeoutCount(0), _leftTimeoutCount(0), _rightTimeoutCount(0),
      _activeSensorIndex(0), _lastSensorPollMs(0),
      _solenoidActive(false), _solenoidStartTimeMs(0),
      _mpuConnected(false), _mpuAddr(MPU6050_I2C_ADDR),
      _accelX(0.0f), _accelY(0.0f), _accelZ(1.0f),
      _gravX(0.0f), _gravY(0.0f), _gravZ(1.0f),
      _gyroX(0.0f), _gyroY(0.0f), _gyroZ(0.0f),
      _gyroZZeroFallback(0.0f), _gyroXZeroFallback(0.0f), _gyroYZeroFallback(0.0f),
      _yawRateDeg(0.0f),
      _pitchDeg(0.0f), _rollDeg(0.0f), _yawDeg(0.0f), _tempC(25.0f),
      _lastMpuPollMs(0) {}

void SensorManager::begin() {
    // Ultrasonic Trigger pins (Outputs)
    pinMode(PIN_TRIG_FRONT, OUTPUT);
    pinMode(PIN_TRIG_LEFT, OUTPUT);
    pinMode(PIN_TRIG_RIGHT, OUTPUT);

    digitalWrite(PIN_TRIG_FRONT, LOW);
    digitalWrite(PIN_TRIG_LEFT, LOW);
    digitalWrite(PIN_TRIG_RIGHT, LOW);

    // Ultrasonic Echo pins (Inputs)
    pinMode(PIN_ECHO_FRONT, INPUT);
    pinMode(PIN_ECHO_LEFT, INPUT);
    pinMode(PIN_ECHO_RIGHT, INPUT);

    // Hardware IR Flame Sensor (Input)
    pinMode(PIN_FLAME_DO, INPUT);

    // Initialize MPU-6050 6-Axis IMU
    _initMpu6050();
}

void SensorManager::update() {
    uint32_t now = millis();

    // Ultrasonic round-robin sampling (prevents echo crosstalk between sensors)
    if (now - _lastSensorPollMs >= SENSOR_READ_INTERVAL_MS) {
        _lastSensorPollMs = now;

        float reading = 0.0f;
        switch (_activeSensorIndex) {
            case 0: {
                reading = _measureDistanceCm(PIN_TRIG_FRONT, PIN_ECHO_FRONT);
                if (reading > 0.0f) {
                    _frontTimeoutCount = 0;
                    float calReading = (reading * calMgr.config.us_front_scale) + calMgr.config.us_front_offset;
                    if (calReading < 2.0f) calReading = 2.0f;
                    _distFront = (_distFront * 0.3f) + (calReading * 0.7f);
                } else {
                    // Do not let a single oblique wall echo miss wipe out a close wall reading.
                    if (_frontTimeoutCount < 10) _frontTimeoutCount++;
                    if (_frontTimeoutCount >= 3) {
                        _distFront = min(_distFront + 18.0f, ULTRASONIC_MAX_DIST_CM);
                    }
                }
                _activeSensorIndex = 1;
                break;
            }
            case 1: {
                reading = _measureDistanceCm(PIN_TRIG_LEFT, PIN_ECHO_LEFT);
                if (reading > 0.0f) {
                    _leftTimeoutCount = 0;
                    float calReading = (reading * calMgr.config.us_left_scale) + calMgr.config.us_left_offset;
                    if (calReading < 2.0f) calReading = 2.0f;
                    _distLeft = (_distLeft * 0.3f) + (calReading * 0.7f);
                } else {
                    if (_leftTimeoutCount < 10) _leftTimeoutCount++;
                    if (_leftTimeoutCount >= 3) {
                        _distLeft = min(_distLeft + 18.0f, ULTRASONIC_MAX_DIST_CM);
                    }
                }
                _activeSensorIndex = 2;
                break;
            }
            case 2: {
                reading = _measureDistanceCm(PIN_TRIG_RIGHT, PIN_ECHO_RIGHT);
                if (reading > 0.0f) {
                    _rightTimeoutCount = 0;
                    float calReading = (reading * calMgr.config.us_right_scale) + calMgr.config.us_right_offset;
                    if (calReading < 2.0f) calReading = 2.0f;
                    _distRight = (_distRight * 0.3f) + (calReading * 0.7f);
                } else {
                    if (_rightTimeoutCount < 10) _rightTimeoutCount++;
                    if (_rightTimeoutCount >= 3) {
                        _distRight = min(_distRight + 18.0f, ULTRASONIC_MAX_DIST_CM);
                    }
                }
                _activeSensorIndex = 0;
                break;
            }
            default:
                _activeSensorIndex = 0;
                break;
        }
    }

    // MPU-6050 IMU Periodic Polling (50 Hz / 20ms)
    if (_mpuConnected) {
        if (now - _lastMpuPollMs >= MPU6050_POLL_INTERVAL_MS) {
            float dt = (_lastMpuPollMs > 0) ? ((float)(now - _lastMpuPollMs) / 1000.0f) : 0.02f;
            _lastMpuPollMs = now;
            _pollMpu6050(dt);
        }
    } else {
        if (now - _lastMpuPollMs >= 5000) {
            _lastMpuPollMs = now;
            _initMpu6050();
        }
    }
}

float SensorManager::_measureDistanceCm(uint8_t trigPin, uint8_t echoPin) {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(4);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    unsigned long duration = pulseIn(echoPin, HIGH, ULTRASONIC_TIMEOUT_US);
    if (duration == 0) {
        return -1.0f;
    }

    float distanceCm = (float)duration / 58.2f;
    if (distanceCm > ULTRASONIC_MAX_DIST_CM) {
        return ULTRASONIC_MAX_DIST_CM;
    }
    return distanceCm;
}

bool SensorManager::isFlameDetected() const {
    int rawVal = digitalRead(PIN_FLAME_DO);
    if (calMgr.config.flame_active_low) {
        return rawVal == LOW;
    } else {
        return rawVal == HIGH;
    }
}

void SensorManager::activateSolenoid() {
    _solenoidActive = true;
    _solenoidStartTimeMs = millis();
}

void SensorManager::deactivateSolenoid() {
    _solenoidActive = false;
    _solenoidStartTimeMs = 0;
}

uint32_t SensorManager::getSolenoidElapsedMs() const {
    if (!_solenoidActive) return 0;
    return millis() - _solenoidStartTimeMs;
}

bool SensorManager::_initMpu6050() {
#if defined(ENABLE_MPU6050) && ENABLE_MPU6050
    pinMode(PIN_I2C_SDA, INPUT_PULLUP);
    pinMode(PIN_I2C_SCL, INPUT_PULLUP);
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, MPU6050_I2C_FREQ_HZ);

    uint8_t addrs[2] = {0x68, 0x69};
    bool found = false;

    for (int i = 0; i < 2; i++) {
        uint8_t testAddr = addrs[i];
        Wire.beginTransmission(testAddr);
        Wire.write(0x6B); // PWR_MGMT_1
        Wire.write(0x00); // Wake up MPU-6050
        byte err = Wire.endTransmission();
        if (err == 0) {
            _mpuAddr = testAddr;
            found = true;
            break;
        }
    }

    if (!found) {
        _mpuConnected = false;
        return false;
    }

    // Configure DLPF (~44Hz low-pass filter to reject chassis vibration)
    Wire.beginTransmission(_mpuAddr);
    Wire.write(0x1A);
    Wire.write(0x03);
    Wire.endTransmission();

    // Gyro config: ±500 deg/s (65.5 LSB / deg/s)
    Wire.beginTransmission(_mpuAddr);
    Wire.write(0x1B);
    Wire.write(0x08);
    Wire.endTransmission();

    // Accel config: ±2g (16384 LSB / g)
    Wire.beginTransmission(_mpuAddr);
    Wire.write(0x1C);
    Wire.write(0x00);
    Wire.endTransmission();

    _mpuConnected = true;

    // Seed gravity vector and fallback gyro zero bias (works cleanly regardless of PCB mounting angle)
    float sAx = 0.0f, sAy = 0.0f, sAz = 0.0f;
    float sGx = 0.0f, sGy = 0.0f, sGz = 0.0f;
    int validBoot = 0;
    for (int i = 0; i < 20; i++) {
        Wire.beginTransmission(_mpuAddr);
        Wire.write(0x3B);
        if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)_mpuAddr, (uint8_t)14) == 14) {
            int16_t rawAx = (Wire.read() << 8) | Wire.read();
            int16_t rawAy = (Wire.read() << 8) | Wire.read();
            int16_t rawAz = (Wire.read() << 8) | Wire.read();
            Wire.read(); Wire.read();
            int16_t rawGx = (Wire.read() << 8) | Wire.read();
            int16_t rawGy = (Wire.read() << 8) | Wire.read();
            int16_t rawGz = (Wire.read() << 8) | Wire.read();
            float cax = (float)rawAx / 16384.0f;
            float cay = (float)rawAy / 16384.0f;
            float caz = (float)rawAz / 16384.0f;
            float cgx = (float)rawGx / 65.5f;
            float cgy = (float)rawGy / 65.5f;
            float cgz = (float)rawGz / 65.5f;
            float bax, bay, baz, bgx, bgy, bgz;
            mapChipToBodyFrame(cax, cay, caz, bax, bay, baz);
            mapChipToBodyFrame(cgx, cgy, cgz, bgx, bgy, bgz);
            sAx += bax;
            sAy += bay;
            sAz += baz;
            sGx += bgx;
            sGy += bgy;
            sGz += bgz;
            validBoot++;
        }
        delay(8);
    }
    if (validBoot > 0) {
        float gx = sAx / validBoot, gy = sAy / validBoot, gz = sAz / validBoot;
        float gmag = sqrtf(gx * gx + gy * gy + gz * gz);
        if (gmag > 0.5f) {
            _gravX = gx / gmag;
            _gravY = gy / gmag;
            _gravZ = gz / gmag;
        }
        _gyroXZeroFallback = sGx / validBoot;
        _gyroYZeroFallback = sGy / validBoot;
        _gyroZZeroFallback = sGz / validBoot;
    }

    Serial.printf("[MPU6050] Connected & initialized on I2C (SDA=%d, SCL=%d, Addr=0x%02X)\n",
                  PIN_I2C_SDA, PIN_I2C_SCL, _mpuAddr);
    return true;
#else
    _mpuConnected = false;
    return false;
#endif
}

void SensorManager::_pollMpu6050(float dt) {
    if (!_mpuConnected) return;

    Wire.beginTransmission(_mpuAddr);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) {
        _mpuConnected = false;
        return;
    }

    if (Wire.requestFrom((uint8_t)_mpuAddr, (uint8_t)14) == 14) {
        int16_t rawAx = (Wire.read() << 8) | Wire.read();
        int16_t rawAy = (Wire.read() << 8) | Wire.read();
        int16_t rawAz = (Wire.read() << 8) | Wire.read();
        int16_t rawTemp = (Wire.read() << 8) | Wire.read();
        int16_t rawGx = (Wire.read() << 8) | Wire.read();
        int16_t rawGy = (Wire.read() << 8) | Wire.read();
        int16_t rawGz = (Wire.read() << 8) | Wire.read();

        mapChipToBodyFrame(
            (float)rawAx / 16384.0f, (float)rawAy / 16384.0f, (float)rawAz / 16384.0f,
            _accelX, _accelY, _accelZ
        );
        _tempC = ((float)rawTemp / 340.0f) + 36.53f;

        // Apply persistent gyro offsets in Robot Body Frame (or boot bias fallback if NVS offsets are zero)
        bool hasSavedGyroCal = (fabsf(calMgr.config.gyro_x_offset) > 0.01f ||
                                fabsf(calMgr.config.gyro_y_offset) > 0.01f ||
                                fabsf(calMgr.config.gyro_z_offset) > 0.01f);
        float offGx = hasSavedGyroCal ? calMgr.config.gyro_x_offset : _gyroXZeroFallback;
        float offGy = hasSavedGyroCal ? calMgr.config.gyro_y_offset : _gyroYZeroFallback;
        float offGz = hasSavedGyroCal ? calMgr.config.gyro_z_offset : _gyroZZeroFallback;

        float bodyGx, bodyGy, bodyGz;
        mapChipToBodyFrame(
            (float)rawGx / 65.5f, (float)rawGy / 65.5f, (float)rawGz / 65.5f,
            bodyGx, bodyGy, bodyGz
        );
        _gyroX = bodyGx - offGx;
        _gyroY = bodyGy - offGy;
        _gyroZ = bodyGz - offGz;

        // Slowly refine gravity unit vector only when linear acceleration is minimal (~1g)
        float accMag = sqrtf(_accelX * _accelX + _accelY * _accelY + _accelZ * _accelZ);
        if (accMag >= 0.88f && accMag <= 1.12f) {
            float nx = _accelX / accMag;
            float ny = _accelY / accMag;
            float nz = _accelZ / accMag;
            _gravX = _gravX * 0.96f + nx * 0.04f;
            _gravY = _gravY * 0.96f + ny * 0.04f;
            _gravZ = _gravZ * 0.96f + nz * 0.04f;
            float gm = sqrtf(_gravX * _gravX + _gravY * _gravY + _gravZ * _gravZ);
            if (gm > 0.5f) {
                _gravX /= gm; _gravY /= gm; _gravZ /= gm;
            }
        }

        // Compute Pitch and Roll tilt from accelerometer, applying offsets
        float pitchRad = atan2(-_accelX, sqrt(_accelY * _accelY + _accelZ * _accelZ));
        float rollRad = atan2(_accelY, _accelZ);
        _pitchDeg = (pitchRad * (180.0f / 3.14159265f)) - calMgr.config.pitch_offset;
        _rollDeg = (rollRad * (180.0f / 3.14159265f)) - calMgr.config.roll_offset;

        // Horizontal floor yaw rate = projection of gyro vector along gravity axis (supports flat or vertical IMU mounting)
        float rawYawRate = (_gyroX * _gravX) + (_gyroY * _gravY) + (_gyroZ * _gravZ);
        _yawRateDeg = (_yawRateDeg * 0.65f) + (rawYawRate * 0.35f);
        float yawRate = (fabsf(_yawRateDeg) > 1.5f) ? _yawRateDeg : 0.0f;
        if (dt > 0.0f && dt < 1.0f) {
            _yawDeg += yawRate * dt;
            while (_yawDeg >= 360.0f) _yawDeg -= 360.0f;
            while (_yawDeg < 0.0f) _yawDeg += 360.0f;
        }
    }
}

void SensorManager::calibrateImu(int samples) {
    if (!_mpuConnected) {
        Serial.println("[CAL IMU] Error: MPU-6050 not connected!");
        return;
    }
    Serial.printf("[CAL IMU] Starting stationary IMU zeroing (%d samples)... Keep robot still!\n", samples);

    float sumGx = 0, sumGy = 0, sumGz = 0;
    float sumPitch = 0, sumRoll = 0;
    int validCount = 0;

    for (int i = 0; i < samples; i++) {
        Wire.beginTransmission(_mpuAddr);
        Wire.write(0x3B);
        if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)_mpuAddr, (uint8_t)14) == 14) {
            int16_t rawAx = (Wire.read() << 8) | Wire.read();
            int16_t rawAy = (Wire.read() << 8) | Wire.read();
            int16_t rawAz = (Wire.read() << 8) | Wire.read();
            Wire.read(); Wire.read();
            int16_t rawGx = (Wire.read() << 8) | Wire.read();
            int16_t rawGy = (Wire.read() << 8) | Wire.read();
            int16_t rawGz = (Wire.read() << 8) | Wire.read();

            float ax, ay, az, gx, gy, gz;
            mapChipToBodyFrame(
                (float)rawAx / 16384.0f, (float)rawAy / 16384.0f, (float)rawAz / 16384.0f,
                ax, ay, az
            );
            mapChipToBodyFrame(
                (float)rawGx / 65.5f, (float)rawGy / 65.5f, (float)rawGz / 65.5f,
                gx, gy, gz
            );

            float pitchRad = atan2(-ax, sqrt(ay * ay + az * az));
            float rollRad = atan2(ay, az);

            sumGx += gx;
            sumGy += gy;
            sumGz += gz;
            sumPitch += (pitchRad * (180.0f / 3.14159265f));
            sumRoll += (rollRad * (180.0f / 3.14159265f));
            validCount++;
        }
        delay(20);
    }

    if (validCount > 10) {
        calMgr.config.gyro_x_offset = sumGx / validCount;
        calMgr.config.gyro_y_offset = sumGy / validCount;
        calMgr.config.gyro_z_offset = sumGz / validCount;
        calMgr.config.pitch_offset = sumPitch / validCount;
        calMgr.config.roll_offset = sumRoll / validCount;
        calMgr.save();
        _yawDeg = 0.0f;
        Serial.printf("[CAL IMU] Calibration DONE & SAVED! GxOff=%.2f, GyOff=%.2f, GzOff=%.2f, PitchOff=%.2f, RollOff=%.2f\n",
                      calMgr.config.gyro_x_offset, calMgr.config.gyro_y_offset, calMgr.config.gyro_z_offset,
                      calMgr.config.pitch_offset, calMgr.config.roll_offset);
        Serial2.println("{\"type\":\"ESP32_ACK\",\"msg\":\"IMU_CALIBRATED\",\"status\":\"SAVED_TO_NVS\"}");
        Serial2.println(calMgr.toJson());
    } else {
        Serial.println("[CAL IMU] Failed to read IMU samples.");
    }
}
