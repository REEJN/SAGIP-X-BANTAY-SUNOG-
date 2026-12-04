#include "servo_controller.h"
#include "calibration_manager.h"

ServoController::ServoController()
    : _currentAngle(SERVO_TILT_HOME), _sweepDirection(1), _lastSweepMs(0), _lastPitchAdjustMs(0),
      _triggerActive(false), _triggerStartTimeMs(0) {}

void ServoController::begin() {
    // Allocate timers for ESP32Servo
    ESP32PWM::allocateTimer(2);
    ESP32PWM::allocateTimer(3);

    // 1. Tilt Servo (TowerPro MG90S on GPIO 13)
    _tiltServo.setPeriodHertz(50);
    _tiltServo.attach(PIN_SERVO_TILT, 500, 2400);
    home();

    // 2. Extinguisher Trigger Servo (TowerPro MG996R on GPIO 23)
    _triggerServo.setPeriodHertz(50);
    _triggerServo.attach(PIN_SERVO_TRIGGER, 500, 2400);
    releaseExtinguisher();
}

void ServoController::update() {
    // Unconditional fail-safe watchdog: release trigger if burst exceeds maximum duration
    if (_triggerActive) {
        if (millis() - _triggerStartTimeMs >= EXTINGUISHER_MAX_BURST_MS) {
            releaseExtinguisher();
        }
    }
}

void ServoController::setAngle(int angleDeg) {
    int lo = min((int)calMgr.config.tilt_min, (int)calMgr.config.tilt_max);
    int hi = max((int)calMgr.config.tilt_min, (int)calMgr.config.tilt_max);
    _currentAngle = constrain(angleDeg, lo, hi);
    _tiltServo.write(_currentAngle);
}

void ServoController::stepTiltUp(int stepDeg) {
    // Physical upward pitch decreases angle unless tilt_invert is true.
    int upDir = calMgr.config.tilt_invert ? 1 : -1;
    setAngle(_currentAngle + upDir * abs(stepDeg));
}

void ServoController::stepTiltDown(int stepDeg) {
    // Physical downward pitch increases angle unless tilt_invert is true.
    int downDir = calMgr.config.tilt_invert ? -1 : 1;
    setAngle(_currentAngle + downDir * abs(stepDeg));
}

void ServoController::home() {
    setAngle(calMgr.config.tilt_home);
}

bool ServoController::adjustPitch(float targetY) {
    float yError = targetY - calMgr.config.opt_center_y;

    if (fabs(yError) <= Y_ALIGN_TOLERANCE) {
        return true;
    }

    uint32_t now = millis();
    if (now - _lastPitchAdjustMs < 45) {
        return false;
    }
    _lastPitchAdjustMs = now;

    // targetY > opt_center_y means flame is BELOW optical center -> must pitch DOWN (+angle when !tilt_invert).
    int downDir = calMgr.config.tilt_invert ? -1 : 1;
    int angleDelta = downDir * (int)round(yError * 10.0f);
    if (angleDelta == 0) {
        angleDelta = downDir * ((yError > 0.0f) ? 1 : -1);
    }
    angleDelta = constrain(angleDelta, -3, 3);

    int prevAngle = _currentAngle;
    setAngle(prevAngle + angleDelta);
    // If already saturated at servo end-stop, do not freeze alignment forever.
    return (_currentAngle == prevAngle);
}

void ServoController::_stepSweep(int minAngle, int maxAngle, uint32_t intervalMs, int stepDeg) {
    uint32_t now = millis();
    if (now - _lastSweepMs < intervalMs) {
        return;
    }
    _lastSweepMs = now;

    int minBound = min((int)calMgr.config.tilt_min, (int)calMgr.config.tilt_max);
    int maxBound = max((int)calMgr.config.tilt_min, (int)calMgr.config.tilt_max);
    int lo = max(minBound, minAngle);
    int hi = min(maxBound, maxAngle);
    if (lo >= hi) {
        setAngle(lo);
        return;
    }

    int newAngle = _currentAngle + (_sweepDirection * stepDeg);
    if (newAngle >= hi) {
        newAngle = hi;
        _sweepDirection = -1;
    } else if (newAngle <= lo) {
        newAngle = lo;
        _sweepDirection = 1;
    }
    setAngle(newAngle);
}

void ServoController::updateSearchSweep() {
    int homeA = calMgr.config.tilt_home;
    _stepSweep(homeA - 12, homeA + 20, 80, 1);
}

void ServoController::updateLocalSweep(int centerAngle, int halfSpanDeg, uint32_t intervalMs) {
    _stepSweep(centerAngle - halfSpanDeg, centerAngle + halfSpanDeg, intervalMs, 2);
}

void ServoController::triggerExtinguisher() {
    _triggerActive = true;
    _triggerStartTimeMs = millis();
    int rel = constrain(calMgr.config.trigger_released, 0, 180);
    int eng = calMgr.config.trigger_engaged;
    int targetPwmDeg = (eng < 0) ? constrain(rel + eng, 0, 180) : constrain(eng, 0, 180);
    _triggerServo.write(targetPwmDeg);
}

void ServoController::releaseExtinguisher() {
    _triggerActive = false;
    _triggerStartTimeMs = 0;
    _triggerServo.write(constrain(calMgr.config.trigger_released, 0, 180));
}

uint32_t ServoController::getExtinguisherElapsedMs() const {
    if (!_triggerActive) return 0;
    return millis() - _triggerStartTimeMs;
}
