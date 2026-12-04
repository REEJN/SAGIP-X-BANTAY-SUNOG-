#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include "config.h"

#define CALIBRATION_MAGIC 0xB447A108

struct CalibrationConfig {
    uint32_t magic;

    // 1. Ultrasonic Distance Offsets (cm) and Multipliers
    float us_front_offset;
    float us_left_offset;
    float us_right_offset;
    float us_front_scale;
    float us_left_scale;
    float us_right_scale;
    float obstacle_front_cm;
    float obstacle_side_cm;

    // 2. MPU-6050 Gyro & Accel Offsets
    float gyro_x_offset;
    float gyro_y_offset;
    float gyro_z_offset;
    float pitch_offset;
    float roll_offset;

    // 3. Aiming Turret & Trigger Servos
    int16_t tilt_home;
    int16_t tilt_min;
    int16_t tilt_max;
    int16_t trigger_released;
    int16_t trigger_engaged;
    bool tilt_invert;
    float opt_center_y;

    // 4. Motor Balance & Trim
    float motor_left_trim;
    float motor_right_trim;

    // 5. Flame Sensor
    bool flame_active_low;
    bool require_hw_flame;
};

class CalibrationManager {
public:
    CalibrationManager();
    void begin();
    bool load();
    bool save();
    void resetDefaults();

    bool setParam(const String& key, float val);
    bool setParam(const String& key, const String& val);

    String toJson() const;

    CalibrationConfig config;

private:
    Preferences _prefs;
    bool _isLoaded;
};

extern CalibrationManager calMgr;
