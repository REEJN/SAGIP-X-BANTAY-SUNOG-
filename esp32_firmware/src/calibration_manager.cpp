#include "calibration_manager.h"
#include <nvs_flash.h>

CalibrationManager calMgr;

static bool ensureNvsReady() {
    static bool nvsReady = false;
    if (nvsReady) return true;
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        Serial.println("[CAL] NVS partition needs recovery; erasing NVS flash...");
        if (nvs_flash_erase() == ESP_OK) {
            err = nvs_flash_init();
        }
    }
    if (err == ESP_OK) {
        nvsReady = true;
        return true;
    }
    Serial.printf("[CAL ERROR] nvs_flash_init failed (err=0x%X)\n", (unsigned)err);
    return false;
}

CalibrationManager::CalibrationManager() : _isLoaded(false) {
    resetDefaults();
}

void CalibrationManager::resetDefaults() {
    config.magic = CALIBRATION_MAGIC;

    // Ultrasonics defaults
    config.us_front_offset = 0.0f;
    config.us_left_offset = 0.0f;
    config.us_right_offset = 0.0f;
    config.us_front_scale = 1.0f;
    config.us_left_scale = 1.0f;
    config.us_right_scale = 1.0f;
    config.obstacle_front_cm = OBSTACLE_THRESHOLD_FRONT_CM;
    config.obstacle_side_cm = OBSTACLE_THRESHOLD_SIDE_CM;

    // MPU-6050 defaults
    config.gyro_x_offset = 0.0f;
    config.gyro_y_offset = 0.0f;
    config.gyro_z_offset = 0.0f;
    config.pitch_offset = 0.0f;
    config.roll_offset = 0.0f;

    // Servos defaults
    config.tilt_home = SERVO_TILT_HOME;
    config.tilt_min = SERVO_TILT_MIN;
    config.tilt_max = SERVO_TILT_MAX;
    config.trigger_released = SERVO_TRIGGER_RELEASED;
    config.trigger_engaged = SERVO_TRIGGER_ENGAGED;
    config.tilt_invert = SERVO_TILT_INVERT_DEFAULT;
    config.opt_center_y = OPTICAL_CENTER_Y;

    // Motor balance
    config.motor_left_trim = 1.0f;
    config.motor_right_trim = 1.0f;

    // Flame sensor
    config.flame_active_low = FLAME_SENSOR_ACTIVE_LOW;
    config.require_hw_flame = REQUIRE_HARDWARE_FLAME_VERIFICATION;
}

void CalibrationManager::begin() {
    if (!load()) {
        Serial.println("[CAL] No valid calibration found in NVS flash. Writing factory defaults to flash.");
        resetDefaults();
        save();
    } else {
        Serial.println("[CAL] Successfully loaded persistent calibration parameters from NVS flash!");
    }
}

bool CalibrationManager::load() {
    if (!ensureNvsReady()) {
        return false;
    }
    if (!_prefs.begin("bantay_cal", true)) {
        Serial.println("[CAL] NVS namespace 'bantay_cal' not found yet (first boot).");
        return false;
    }
    CalibrationConfig temp;
    size_t readBytes = _prefs.getBytes("config", &temp, sizeof(CalibrationConfig));
    _prefs.end();

    if (readBytes == sizeof(CalibrationConfig) && temp.magic == CALIBRATION_MAGIC) {
        config = temp;
        _isLoaded = true;
        return true;
    }
    Serial.printf("[CAL] NVS load mismatch (read=%u, expected=%u, magic=0x%08X)\n",
                  (unsigned)readBytes, (unsigned)sizeof(CalibrationConfig), (unsigned)temp.magic);
    return false;
}

bool CalibrationManager::save() {
    if (!ensureNvsReady()) {
        return false;
    }
    config.magic = CALIBRATION_MAGIC;
    if (!_prefs.begin("bantay_cal", false)) {
        Serial.println("[CAL ERROR] Preferences::begin('bantay_cal', RW) failed!");
        return false;
    }
    size_t written = _prefs.putBytes("config", &config, sizeof(CalibrationConfig));
    _prefs.end();
    if (written == sizeof(CalibrationConfig)) {
        _isLoaded = true;
        Serial.printf("[CAL] Calibration successfully SAVED to ESP32 NVS Flash (%u bytes).\n", (unsigned)written);
        return true;
    }
    Serial.printf("[CAL ERROR] Preferences::putBytes wrote %u/%u bytes!\n",
                  (unsigned)written, (unsigned)sizeof(CalibrationConfig));
    return false;
}

bool CalibrationManager::setParam(const String& key, float val) {
    if (key.equalsIgnoreCase("us_front_offset") || key.equalsIgnoreCase("front_offset")) {
        config.us_front_offset = val;
    } else if (key.equalsIgnoreCase("us_left_offset") || key.equalsIgnoreCase("left_offset")) {
        config.us_left_offset = val;
    } else if (key.equalsIgnoreCase("us_right_offset") || key.equalsIgnoreCase("right_offset")) {
        config.us_right_offset = val;
    } else if (key.equalsIgnoreCase("us_front_scale") || key.equalsIgnoreCase("front_scale")) {
        config.us_front_scale = (val > 0.1f) ? val : 1.0f;
    } else if (key.equalsIgnoreCase("us_left_scale") || key.equalsIgnoreCase("left_scale")) {
        config.us_left_scale = (val > 0.1f) ? val : 1.0f;
    } else if (key.equalsIgnoreCase("us_right_scale") || key.equalsIgnoreCase("right_scale")) {
        config.us_right_scale = (val > 0.1f) ? val : 1.0f;
    } else if (key.equalsIgnoreCase("obstacle_front_cm") || key.equalsIgnoreCase("obs_front")) {
        config.obstacle_front_cm = val;
    } else if (key.equalsIgnoreCase("obstacle_side_cm") || key.equalsIgnoreCase("obs_side")) {
        config.obstacle_side_cm = val;
    } else if (key.equalsIgnoreCase("gyro_x_offset") || key.equalsIgnoreCase("gx")) {
        config.gyro_x_offset = val;
    } else if (key.equalsIgnoreCase("gyro_y_offset") || key.equalsIgnoreCase("gy")) {
        config.gyro_y_offset = val;
    } else if (key.equalsIgnoreCase("gyro_z_offset") || key.equalsIgnoreCase("gz")) {
        config.gyro_z_offset = val;
    } else if (key.equalsIgnoreCase("pitch_offset") || key.equalsIgnoreCase("pitch")) {
        config.pitch_offset = val;
    } else if (key.equalsIgnoreCase("roll_offset") || key.equalsIgnoreCase("roll")) {
        config.roll_offset = val;
    } else if (key.equalsIgnoreCase("tilt_home") || key.equalsIgnoreCase("home") || key.equalsIgnoreCase("center_aim")) {
        config.tilt_home = (int16_t)constrain((int)val, 20, 165);
    } else if (key.equalsIgnoreCase("tilt_min") || key.equalsIgnoreCase("top_max") || key.equalsIgnoreCase("top_max_aim")) {
        config.tilt_min = (int16_t)constrain((int)val, 20, 165);
    } else if (key.equalsIgnoreCase("tilt_max") || key.equalsIgnoreCase("below_max") || key.equalsIgnoreCase("bellow_max") ||
               key.equalsIgnoreCase("below_max_aim") || key.equalsIgnoreCase("bellow_max_aim")) {
        config.tilt_max = (int16_t)constrain((int)val, 20, 165);
    } else if (key.equalsIgnoreCase("tilt_invert") || key.equalsIgnoreCase("invert_tilt")) {
        config.tilt_invert = (val != 0.0f);
    } else if (key.equalsIgnoreCase("opt_center_y") || key.equalsIgnoreCase("center_y")) {
        config.opt_center_y = constrain(val, 0.20f, 0.80f);
    } else if (key.equalsIgnoreCase("trigger_released") || key.equalsIgnoreCase("trig_rel")) {
        config.trigger_released = (int16_t)constrain((int)val, 0, 180);
    } else if (key.equalsIgnoreCase("trigger_engaged") || key.equalsIgnoreCase("trig_eng")) {
        config.trigger_engaged = (int16_t)constrain((int)val, -90, 180);
    } else if (key.equalsIgnoreCase("motor_left_trim") || key.equalsIgnoreCase("m_left")) {
        config.motor_left_trim = constrain(val, 0.5f, 1.5f);
    } else if (key.equalsIgnoreCase("motor_right_trim") || key.equalsIgnoreCase("m_right")) {
        config.motor_right_trim = constrain(val, 0.5f, 1.5f);
    } else if (key.equalsIgnoreCase("flame_active_low")) {
        config.flame_active_low = (val != 0.0f);
    } else if (key.equalsIgnoreCase("require_hw_flame")) {
        config.require_hw_flame = (val != 0.0f);
    } else {
        return false;
    }
    return true;
}

bool CalibrationManager::setParam(const String& key, const String& val) {
    if (val.equalsIgnoreCase("true") || val.equalsIgnoreCase("on") || val.equalsIgnoreCase("1")) {
        return setParam(key, 1.0f);
    } else if (val.equalsIgnoreCase("false") || val.equalsIgnoreCase("off") || val.equalsIgnoreCase("0")) {
        return setParam(key, 0.0f);
    }
    return setParam(key, val.toFloat());
}

String CalibrationManager::toJson() const {
    String json = "{";
    json += "\"type\":\"CAL_DATA\",";
    json += "\"us_front_offset\":" + String(config.us_front_offset, 2) + ",";
    json += "\"us_left_offset\":" + String(config.us_left_offset, 2) + ",";
    json += "\"us_right_offset\":" + String(config.us_right_offset, 2) + ",";
    json += "\"us_front_scale\":" + String(config.us_front_scale, 3) + ",";
    json += "\"us_left_scale\":" + String(config.us_left_scale, 3) + ",";
    json += "\"us_right_scale\":" + String(config.us_right_scale, 3) + ",";
    json += "\"obstacle_front_cm\":" + String(config.obstacle_front_cm, 1) + ",";
    json += "\"obstacle_side_cm\":" + String(config.obstacle_side_cm, 1) + ",";
    json += "\"gyro_x_offset\":" + String(config.gyro_x_offset, 2) + ",";
    json += "\"gyro_y_offset\":" + String(config.gyro_y_offset, 2) + ",";
    json += "\"gyro_z_offset\":" + String(config.gyro_z_offset, 2) + ",";
    json += "\"pitch_offset\":" + String(config.pitch_offset, 2) + ",";
    json += "\"roll_offset\":" + String(config.roll_offset, 2) + ",";
    json += "\"tilt_home\":" + String(config.tilt_home) + ",";
    json += "\"tilt_min\":" + String(config.tilt_min) + ",";
    json += "\"tilt_max\":" + String(config.tilt_max) + ",";
    json += "\"tilt_invert\":" + String(config.tilt_invert ? "true" : "false") + ",";
    json += "\"opt_center_y\":" + String(config.opt_center_y, 3) + ",";
    json += "\"trigger_released\":" + String(config.trigger_released) + ",";
    json += "\"trigger_engaged\":" + String(config.trigger_engaged) + ",";
    json += "\"motor_left_trim\":" + String(config.motor_left_trim, 3) + ",";
    json += "\"motor_right_trim\":" + String(config.motor_right_trim, 3) + ",";
    json += "\"flame_active_low\":" + String(config.flame_active_low ? "true" : "false") + ",";
    json += "\"require_hw_flame\":" + String(config.require_hw_flame ? "true" : "false");
    json += "}";
    return json;
}
