#pragma once

#include <Arduino.h>
#include "config.h"
#include "calibration_manager.h"

/**
 * Sensor and Actuator Manager.
 * Orchestrates Front/Left/Right Ultrasonic distance sensors,
 * physical IR flame sensor validation, and suppression solenoid valve timing.
 * Fully integrates with persistent NVS CalibrationManager.
 */
class SensorManager {
public:
    SensorManager();

    /**
     * Configure sensor and solenoid GPIOs.
     */
    void begin();

    /**
     * Periodic sensor polling and safety watchdog.
     * Call inside main loop().
     */
    void update();

    // Ultrasonic Distance Getters (Centimeters)
    float getFrontDistance() const { return _distFront; }
    float getLeftDistance() const { return _distLeft; }
    float getRightDistance() const { return _distRight; }

    bool isFrontBlocked() const { return _distFront > 0.0f && _distFront <= calMgr.config.obstacle_front_cm; }
    bool isLeftBlocked() const { return _distLeft > 0.0f && _distLeft <= calMgr.config.obstacle_side_cm; }
    bool isRightBlocked() const { return _distRight > 0.0f && _distRight <= calMgr.config.obstacle_side_cm; }

    // Physical Flame Sensor
    bool isFlameDetected() const;

    // MPU-6050 6-Axis Motion & Attitude Getters
    bool isMpuConnected() const { return _mpuConnected; }
    float getAccelX() const { return _accelX; }
    float getAccelY() const { return _accelY; }
    float getAccelZ() const { return _accelZ; }
    float getGyroX() const { return _gyroX; }
    float getGyroY() const { return _gyroY; }
    float getGyroZ() const { return _gyroZ; }
    float getPitch() const { return _pitchDeg; }
    float getRoll() const { return _rollDeg; }
    float getYaw() const { return _yawDeg; }
    float getYawRateDeg() const { return _yawRateDeg; }
    float getTemperature() const { return _tempC; }

    // IMU Zeroing / Auto-Calibration Routine
    void calibrateImu(int samples = 60);

    // Fire Extinguisher Solenoid Valve Control
    void activateSolenoid();
    void deactivateSolenoid();
    bool isSolenoidActive() const { return _solenoidActive; }
    uint32_t getSolenoidElapsedMs() const;

private:
    float _measureDistanceCm(uint8_t trigPin, uint8_t echoPin);
    bool _initMpu6050();
    void _pollMpu6050(float dt);

    float _distFront;
    float _distLeft;
    float _distRight;
    uint8_t _frontTimeoutCount;
    uint8_t _leftTimeoutCount;
    uint8_t _rightTimeoutCount;

    uint8_t _activeSensorIndex;
    uint32_t _lastSensorPollMs;

    bool _solenoidActive;
    uint32_t _solenoidStartTimeMs;

    // MPU-6050 State
    bool _mpuConnected;
    uint8_t _mpuAddr;
    float _accelX;
    float _accelY;
    float _accelZ;
    float _gravX;
    float _gravY;
    float _gravZ;
    float _gyroX;
    float _gyroY;
    float _gyroZ;
    float _gyroZZeroFallback;
    float _gyroXZeroFallback;
    float _gyroYZeroFallback;
    float _yawRateDeg;
    float _pitchDeg;
    float _rollDeg;
    float _yawDeg;
    float _tempC;
    uint32_t _lastMpuPollMs;
};
