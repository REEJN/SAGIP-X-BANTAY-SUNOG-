#include <Arduino.h>
#include "config.h"
#include "calibration_manager.h"
#include "types.h"
#include "motor_controller.h"
#include "servo_controller.h"
#include "sensor_manager.h"
#include "telemetry_parser.h"
#include "telemetry_reporter.h"
#include "navigation_model.h"

// Subsystem instances
static MotorController motorCtrl;
static ServoController servoCtrl;
static SensorManager sensorMgr;
static TelemetryParser parser;
static TelemetryReporter reporter;

// State machine tracker
static RobotState currentState = STATE_INIT;
static uint32_t stateEnterMs = 0;
static uint32_t lastRoamTurnMs = 0;
static bool roamingTurnLeft = true;
static bool avoidingObstacle = false;
static bool avoidReversing = false;
static uint32_t avoidStartMs = 0;
static uint32_t lastAvoidEndMs = 0;
static float avoidStartYawDeg = 0.0f;
static uint32_t lastTinyMlMs = 0;
static int16_t lastTinyMlLeft = SPEED_SEARCH_ROAM;
static int16_t lastTinyMlRight = SPEED_SEARCH_ROAM;
static int8_t lastAlignDir = 0;
static uint32_t alignSwitchHoldUntilMs = 0;
static bool hwFlameRejected = false;
static bool forceTurnAfterReject = false;
static uint32_t visionIgnoreUntilMs = 0;
static float lastKnownFireX = 0.50f;
static int lastKnownFireTilt = SERVO_TILT_HOME;
static uint32_t reacquireUntilMs = 0;
static int8_t reacquireYawDir = 1;
static uint32_t fireHoldEnterMs = 0;

static float angleDiffDeg(float a, float b) {
    float d = fabsf(a - b);
    while (d > 360.0f) d -= 360.0f;
    return (d > 180.0f) ? (360.0f - d) : d;
}

void transitionTo(RobotState newState) {
    if (currentState != newState) {
        Serial.printf("[FSM] State Change: %s -> %s\n",
                      robotStateToString(currentState),
                      robotStateToString(newState));
        currentState = newState;
        stateEnterMs = millis();
        avoidingObstacle = false;
        avoidReversing = false;
        lastAlignDir = 0;
        alignSwitchHoldUntilMs = 0;
        fireHoldEnterMs = 0;
        if (newState == STATE_IDLE || newState == STATE_BOOT_WAIT_PI) {
            motorCtrl.stop();
            servoCtrl.home();
            hwFlameRejected = false;
            forceTurnAfterReject = false;
            visionIgnoreUntilMs = 0;
            reacquireUntilMs = 0;
        } else if (newState == STATE_ALIGNING || newState == STATE_APPROACHING || newState == STATE_EXTINGUISHING) {
            reacquireUntilMs = 0;
        }
    }
}

// -----------------------------------------------------------------------------
// Interactive Serial Monitor Test & Diagnostics Engine
// -----------------------------------------------------------------------------
static bool streamSensorsActive = false;
static uint32_t lastSensorStreamMs = 0;
static uint32_t lastManualCmdMs = 0;
static String serialInputBuffer = "";

void printTestMenu() {
    Serial.println("\n=======================================================");
    Serial.println("         BANTAY-SUNOG SERIAL TEST & DIAGNOSTICS        ");
    Serial.println("=======================================================");
    Serial.println(" [MOTORS & DRIVER CHECKS]");
    Serial.println("   check  : Run FULL TB6612FNG Driver Diagnostic Check (AO1/AO2 & BO1/BO2)");
    Serial.println("   pins   : Test raw ESP32 GPIO blink (PWMA/AIN1/AIN2/PWMB/BIN1/BIN2/STBY)");
    Serial.println("   w      : Drive Forward (1.0 sec test)");
    Serial.println("   s      : Drive Reverse (1.0 sec test)");
    Serial.println("   a      : Pivot Left (0.8 sec test)");
    Serial.println("   d      : Pivot Right (0.8 sec test)");
    Serial.println("   x      : Emergency STOP motors");
    Serial.println(" [TILT SERVO]");
    Serial.println("   u      : Tilt UP (-10 deg physical pitch, or + if tilt_invert)");
    Serial.println("   j      : Tilt DOWN (+10 deg physical pitch, or - if tilt_invert)");
    Serial.printf("   h      : Tilt Level / HOME (%d degrees)\n", SERVO_TILT_HOME);
    Serial.println("   sweep  : Test smooth servo sweep (tilt_min to tilt_max)");
    Serial.println(" [SUPPRESSION]");
    Serial.println("   f      : Trigger Extinguisher Can Servo (1.0 sec test burst)");
    Serial.println(" [SENSORS]");
    Serial.println("   r      : Snapshot read of all sensors");
    Serial.println("   t      : Toggle continuous live sensor stream (250ms)");
    Serial.println(" [SENSOR & ACTUATOR CALIBRATION (NVS PERSISTENT)]");
    Serial.println("   cal / cal get           : View current calibration config JSON");
    Serial.println("   cal imu                 : Auto-zero stationary IMU (gyro & pitch/roll offsets)");
    Serial.println("   cal us <f|l|r> <offset> : Set ultrasonic offset cm (e.g. 'cal us f -2.0')");
    Serial.println("   cal tilt <angle>        : Set tilt servo level home angle (e.g. 'cal tilt 88')");
    Serial.println("   cal motor <l> <r>       : Set motor balance trims (e.g. 'cal motor 1.0 0.95')");
    Serial.println("   cal set <key> <val>     : Set any calibration parameter");
    Serial.println("   cal save                : Commit calibration to ESP32 Flash NVS");
    Serial.println("   cal reset               : Factory reset calibration & save to NVS");
    Serial.println(" [SIMULATE VISION PACKETS (BENCH TEST)]");
    Serial.println("   sim    : Inject FIRE_CONFIRMED centered (x=0.50, y=0.50)");
    Serial.println("   simL   : Inject FIRE_CONFIRMED on LEFT  (x=0.20, y=0.50)");
    Serial.println("   simR   : Inject FIRE_CONFIRMED on RIGHT (x=0.80, y=0.50)");
    Serial.println("   simU   : Inject FIRE_CONFIRMED ELEVATED (x=0.50, y=0.20)");
    Serial.println("   simD   : Inject FIRE_CONFIRMED LOW      (x=0.50, y=0.80)");
    Serial.println("   clear  : Clear vision target (inject NO_FIRE)");
    Serial.println(" [OPERATING MODE]");
    Serial.println("   test   : Enter Manual Bench Test Mode (pauses autonomous roam)");
    Serial.println("   auto   : Resume Autonomous Firefighting Operation");
    Serial.println("   help/m : Show this diagnostic menu");
    Serial.println("=======================================================\n");
}

void executeCommand(String cmd) {
    cmd.trim();
    if (cmd.length() == 0) return;

    if (cmd.equalsIgnoreCase("help") || cmd.equalsIgnoreCase("m") || cmd.equals("?")) {
        printTestMenu();
    } else if (cmd.equalsIgnoreCase("check us") || cmd.equalsIgnoreCase("diag us") || cmd.equalsIgnoreCase("us")) {
        Serial.println("\n========== HC-SR04 ULTRASONIC SENSOR HARDWARE PIN DIAGNOSTIC ==========");
        uint8_t trigs[3] = {PIN_TRIG_FRONT, PIN_TRIG_LEFT, PIN_TRIG_RIGHT};
        uint8_t echos[3] = {PIN_ECHO_FRONT, PIN_ECHO_LEFT, PIN_ECHO_RIGHT};
        const char* names[3] = {"FRONT (Trig 4 / Echo 5)", "LEFT (Trig 32 / Echo 2)", "RIGHT (Trig 33 / Echo 12)"};

        for (int i = 0; i < 3; i++) {
            uint8_t tPin = trigs[i];
            uint8_t ePin = echos[i];
            int initialEcho = digitalRead(ePin);
            Serial.printf("\n[%s]\n  Trig Pin: %d | Echo Pin: %d\n  Initial Echo Level: %s (%d)\n",
                          names[i], tPin, ePin, initialEcho ? "HIGH (WARNING: STUCK HIGH?)" : "LOW (NORMAL)", initialEcho);

            // Manual pulse and microsecond capture
            digitalWrite(tPin, LOW);
            delayMicroseconds(5);
            digitalWrite(tPin, HIGH);
            delayMicroseconds(10);
            digitalWrite(tPin, LOW);

            uint32_t tStart = micros();
            uint32_t tHigh = 0;
            uint32_t tLow = 0;
            bool sawHigh = false;

            // Wait up to 35ms (35000 us)
            while ((micros() - tStart) < 35000) {
                if (!sawHigh && digitalRead(ePin) == HIGH) {
                    sawHigh = true;
                    tHigh = micros();
                } else if (sawHigh && digitalRead(ePin) == LOW) {
                    tLow = micros();
                    break;
                }
            }

            if (sawHigh && tLow > tHigh) {
                uint32_t dur = tLow - tHigh;
                float cm = (float)dur / 58.2f;
                Serial.printf("  RESULT: Echo Pulse DETECTED! Width = %u us -> Distance = %.1f cm\n", dur, cm);
            } else if (sawHigh && tLow == 0) {
                Serial.printf("  RESULT: Echo went HIGH after %u us but NEVER went LOW (stuck HIGH!)\n", tHigh - tStart);
            } else {
                Serial.printf("  RESULT: Echo NEVER went HIGH (No return pulse detected within 35ms)\n");
            }

            // Also test pulseIn
            digitalWrite(tPin, LOW);
            delayMicroseconds(5);
            digitalWrite(tPin, HIGH);
            delayMicroseconds(10);
            digitalWrite(tPin, LOW);
            unsigned long pInDur = pulseIn(ePin, HIGH, 35000);
            Serial.printf("  pulseIn() test: duration = %lu us (%.1f cm)\n", pInDur, pInDur > 0 ? (pInDur / 58.2f) : -1.0f);
            delay(80);
        }
        Serial.println("========================================================================\n");
    } else if (cmd.equalsIgnoreCase("check") || cmd.equalsIgnoreCase("c")) {
        transitionTo(STATE_MANUAL_TEST);
        motorCtrl.runDriverCheck();
    } else if (cmd.equalsIgnoreCase("pins") || cmd.equalsIgnoreCase("p")) {
        transitionTo(STATE_MANUAL_TEST);
        motorCtrl.testDirectGpios();
    } else if (cmd.equalsIgnoreCase("w")) {
        transitionTo(STATE_MANUAL_TEST);
        lastManualCmdMs = millis();
        motorCtrl.forward(SPEED_APPROACH_BASE);
        Serial.println("[CMD] Moving FORWARD (Continuous Teleop)");
    } else if (cmd.equalsIgnoreCase("s")) {
        transitionTo(STATE_MANUAL_TEST);
        lastManualCmdMs = millis();
        motorCtrl.reverse(SPEED_APPROACH_BASE);
        Serial.println("[CMD] Moving REVERSE (Continuous Teleop)");
    } else if (cmd.equalsIgnoreCase("a")) {
        transitionTo(STATE_MANUAL_TEST);
        lastManualCmdMs = millis();
        motorCtrl.pivotLeft(SPEED_PIVOT_ALIGN);
        Serial.println("[CMD] Pivoting LEFT (Continuous Teleop)");
    } else if (cmd.equalsIgnoreCase("d")) {
        transitionTo(STATE_MANUAL_TEST);
        lastManualCmdMs = millis();
        motorCtrl.pivotRight(SPEED_PIVOT_ALIGN);
        Serial.println("[CMD] Pivoting RIGHT (Continuous Teleop)");
    } else if (cmd.equalsIgnoreCase("x")) {
        transitionTo(STATE_MANUAL_TEST);
        motorCtrl.stop();
        servoCtrl.releaseExtinguisher();
        Serial.println("[CMD] STOP: All actuators halted.");
    } else if (cmd.equalsIgnoreCase("u")) {
        servoCtrl.stepTiltUp(10);
        Serial.printf("[CMD] Tilt UP: %d deg\n", servoCtrl.getAngle());
    } else if (cmd.equalsIgnoreCase("j")) {
        servoCtrl.stepTiltDown(10);
        Serial.printf("[CMD] Tilt DOWN: %d deg\n", servoCtrl.getAngle());
    } else if (cmd.equalsIgnoreCase("h")) {
        servoCtrl.home();
        Serial.printf("[CMD] Tilt HOME: %d deg (level)\n", servoCtrl.getAngle());
    } else if (cmd.startsWith("tilt ") || cmd.startsWith("TILT ")) {
        int newAngle = cmd.substring(5).toInt();
        servoCtrl.setAngle(newAngle);
        Serial.printf("[CMD] Tilt turret set to %d deg\n", servoCtrl.getAngle());
    } else if (cmd.equalsIgnoreCase("sweep")) {
        Serial.println("[TEST] Executing full servo sweep...");
        for (int a = calMgr.config.tilt_home; a >= calMgr.config.tilt_min; a -= 2) { servoCtrl.setAngle(a); delay(20); }
        for (int a = calMgr.config.tilt_min; a <= calMgr.config.tilt_max; a += 2) { servoCtrl.setAngle(a); delay(20); }
        for (int a = calMgr.config.tilt_max; a >= calMgr.config.tilt_home; a -= 2) { servoCtrl.setAngle(a); delay(20); }
        Serial.printf("[TEST] Sweep complete. Restored to %d deg.\n", servoCtrl.getAngle());
    } else if (cmd.equalsIgnoreCase("f")) {
        transitionTo(STATE_MANUAL_TEST);
        Serial.println("[TEST] Squeezing Fire Extinguisher Can Trigger (MG996R on GPIO 23) for 1.0 second...");
        servoCtrl.triggerExtinguisher();
        delay(1000);
        servoCtrl.releaseExtinguisher();
        Serial.println("[TEST] Extinguisher trigger released.");
    } else if (cmd.equalsIgnoreCase("start") || cmd.equalsIgnoreCase("patrol") || cmd.equalsIgnoreCase("g")) {
        transitionTo(STATE_SEARCHING);
        Serial.println("[CMD] Autonomous patrol started (STATE_SEARCHING).");
        Serial2.println("{\"type\":\"ESP32_ACK\",\"msg\":\"PATROL_STARTED\",\"new_state\":\"SEARCHING\"}");
    } else if (cmd.equalsIgnoreCase("pause") || cmd.equalsIgnoreCase("idle") || cmd.equalsIgnoreCase("stop")) {
        motorCtrl.stop();
        servoCtrl.home();
        transitionTo(STATE_IDLE);
        Serial.println("[CMD] Robot halted in safe standby (STATE_IDLE).");
        Serial2.println("{\"type\":\"ESP32_ACK\",\"msg\":\"PAUSE_CONFIRMED\",\"new_state\":\"IDLE\"}");
    } else if (cmd.equalsIgnoreCase("handshake") || cmd.equalsIgnoreCase("ready") || cmd.equalsIgnoreCase("PI_READY")) {
        transitionTo(STATE_IDLE);
        Serial.println("[HANDSHAKE] Pi handshake confirmed! Robot armed in STATE_IDLE.");
        Serial2.println("{\"type\":\"ESP32_ACK\",\"msg\":\"HANDSHAKE_CONFIRMED\",\"new_state\":\"IDLE\"}");
    } else if (cmd.equalsIgnoreCase("r")) {
        Serial.printf("[SENSORS] Front: %.1f cm | Left: %.1f cm | Right: %.1f cm | Flame Sensor: [%s]\n",
                      sensorMgr.getFrontDistance(),
                      sensorMgr.getLeftDistance(),
                      sensorMgr.getRightDistance(),
                      sensorMgr.isFlameDetected() ? "FIRE DETECTED!" : "CLEAR");
    } else if (cmd.equalsIgnoreCase("t")) {
        streamSensorsActive = !streamSensorsActive;
        Serial.printf("[TEST] Continuous sensor stream: %s\n",
                      streamSensorsActive ? "ENABLED (Type 't' to stop)" : "DISABLED");
    } else if (cmd.equalsIgnoreCase("sim")) {
        parser.injectTarget(EVENT_FIRE_CONFIRMED, 0.95f, 0.50f, 0.50f);
        Serial.println("[SIM] Injected FIRE_CONFIRMED centered (x=0.50, y=0.50)");
        if (currentState == STATE_MANUAL_TEST) {
            Serial.println("[SIM] Note: Type 'auto' to enable autonomous tracking!");
        }
    } else if (cmd.equalsIgnoreCase("simL")) {
        parser.injectTarget(EVENT_FIRE_CONFIRMED, 0.92f, 0.20f, 0.50f);
        Serial.println("[SIM] Injected FIRE_CONFIRMED on LEFT (x=0.20, y=0.50)");
        if (currentState == STATE_MANUAL_TEST) {
            Serial.println("[SIM] Note: Type 'auto' to enable autonomous tracking!");
        }
    } else if (cmd.equalsIgnoreCase("simR")) {
        parser.injectTarget(EVENT_FIRE_CONFIRMED, 0.92f, 0.80f, 0.50f);
        Serial.println("[SIM] Injected FIRE_CONFIRMED on RIGHT (x=0.80, y=0.50)");
        if (currentState == STATE_MANUAL_TEST) {
            Serial.println("[SIM] Note: Type 'auto' to enable autonomous tracking!");
        }
    } else if (cmd.equalsIgnoreCase("simU")) {
        parser.injectTarget(EVENT_FIRE_CONFIRMED, 0.90f, 0.50f, 0.20f);
        Serial.println("[SIM] Injected FIRE_CONFIRMED ELEVATED (x=0.50, y=0.20)");
    } else if (cmd.equalsIgnoreCase("simD")) {
        parser.injectTarget(EVENT_FIRE_CONFIRMED, 0.90f, 0.50f, 0.80f);
        Serial.println("[SIM] Injected FIRE_CONFIRMED LOW (x=0.50, y=0.80)");
    } else if (cmd.equalsIgnoreCase("clear")) {
        parser.injectTarget(EVENT_NO_FIRE, 0.0f, 0.5f, 0.5f);
        Serial.println("[SIM] Injected NO_FIRE target cleared.");
    } else if (cmd.equalsIgnoreCase("test")) {
        transitionTo(STATE_MANUAL_TEST);
        motorCtrl.stop();
        servoCtrl.releaseExtinguisher();
        Serial.println("[MODE] Entered MANUAL_TEST mode. Autonomous navigation paused.");
        Serial.println("       Type 'help' or 'm' to see all test commands.");
    } else if (cmd.equalsIgnoreCase("auto")) {
        transitionTo(STATE_SEARCHING);
        Serial.println("[MODE] Resumed AUTONOMOUS firefighting operation.");
    } else if (cmd.equalsIgnoreCase("cal") || cmd.equalsIgnoreCase("cal get")) {
        Serial.println(calMgr.toJson());
        Serial2.println(calMgr.toJson());
    } else if (cmd.equalsIgnoreCase("cal imu")) {
        transitionTo(STATE_MANUAL_TEST);
        sensorMgr.calibrateImu(60);
    } else if (cmd.equalsIgnoreCase("cal save")) {
        if (calMgr.save()) {
            servoCtrl.home();
            Serial.println("[CAL] Successfully committed to NVS flash memory.");
            Serial2.println("{\"type\":\"ESP32_ACK\",\"msg\":\"CAL_SAVED\"}");
            Serial2.println(calMgr.toJson());
        } else {
            Serial.println("[CAL ERROR] Failed to commit calibration to NVS flash!");
            Serial2.println("{\"type\":\"ESP32_ERR\",\"msg\":\"CAL_SAVE_FAILED\"}");
        }
    } else if (cmd.equalsIgnoreCase("cal reset")) {
        calMgr.resetDefaults();
        if (calMgr.save()) {
            servoCtrl.home();
            Serial.println("[CAL] Restored factory defaults & saved to NVS flash.");
            Serial2.println("{\"type\":\"ESP32_ACK\",\"msg\":\"CAL_RESET\"}");
            Serial2.println(calMgr.toJson());
        } else {
            Serial.println("[CAL ERROR] Failed to save reset defaults to NVS flash!");
            Serial2.println("{\"type\":\"ESP32_ERR\",\"msg\":\"CAL_SAVE_FAILED\"}");
        }
    } else if (cmd.startsWith("cal stage ") || cmd.startsWith("CAL STAGE ")) {
        String rest = cmd.substring(10);
        rest.trim();
        int spaceIdx = rest.indexOf(' ');
        if (spaceIdx > 0) {
            String key = rest.substring(0, spaceIdx);
            String val = rest.substring(spaceIdx + 1);
            key.trim(); val.trim();
            if (calMgr.setParam(key, val)) {
                Serial.printf("[CAL] Staged '%s' = '%s' (awaiting cal save)\n", key.c_str(), val.c_str());
            } else {
                Serial.printf("[CAL] Failed to stage: Unknown key '%s'\n", key.c_str());
            }
        }
    } else if (cmd.startsWith("cal set ") || cmd.startsWith("CAL SET ")) {
        String rest = cmd.substring(8);
        rest.trim();
        int spaceIdx = rest.indexOf(' ');
        if (spaceIdx > 0) {
            String key = rest.substring(0, spaceIdx);
            String val = rest.substring(spaceIdx + 1);
            key.trim(); val.trim();
            if (calMgr.setParam(key, val)) {
                if (calMgr.save()) {
                    servoCtrl.home();
                    Serial.printf("[CAL] Parameter '%s' set to '%s' (SAVED TO NVS)\n", key.c_str(), val.c_str());
                    Serial2.printf("{\"type\":\"ESP32_ACK\",\"msg\":\"CAL_PARAM_SET\",\"key\":\"%s\",\"val\":%s}\n", key.c_str(), val.c_str());
                    Serial2.println(calMgr.toJson());
                } else {
                    Serial.printf("[CAL ERROR] Parameter '%s' updated in RAM but NVS save failed!\n", key.c_str());
                    Serial2.println("{\"type\":\"ESP32_ERR\",\"msg\":\"CAL_SAVE_FAILED\"}");
                }
            } else {
                Serial.printf("[CAL] Failed: Unknown key '%s'\n", key.c_str());
            }
        }
    } else if (cmd.startsWith("cal us ") || cmd.startsWith("CAL US ")) {
        String rest = cmd.substring(7);
        rest.trim();
        int spaceIdx = rest.indexOf(' ');
        if (spaceIdx > 0) {
            char which = rest.charAt(0);
            float off = rest.substring(spaceIdx + 1).toFloat();
            if (which == 'f' || which == 'F') calMgr.config.us_front_offset = off;
            else if (which == 'l' || which == 'L') calMgr.config.us_left_offset = off;
            else if (which == 'r' || which == 'R') calMgr.config.us_right_offset = off;
            calMgr.save();
            Serial.printf("[CAL] Ultrasonic sensor '%c' offset set to %.2f cm (SAVED TO NVS)\n", which, off);
            Serial2.println(calMgr.toJson());
        }
    } else if (cmd.startsWith("cal tilt ") || cmd.startsWith("CAL TILT ")) {
        int angle = cmd.substring(9).toInt();
        int lo = min((int)calMgr.config.tilt_min, (int)calMgr.config.tilt_max);
        int hi = max((int)calMgr.config.tilt_min, (int)calMgr.config.tilt_max);
        calMgr.config.tilt_home = constrain(angle, lo, hi);
        calMgr.save();
        servoCtrl.home();
        Serial.printf("[CAL] Tilt home angle set to %d deg (SAVED TO NVS)\n", calMgr.config.tilt_home);
        Serial2.println(calMgr.toJson());
    } else if (cmd.startsWith("cal motor ") || cmd.startsWith("CAL MOTOR ")) {
        String rest = cmd.substring(10);
        rest.trim();
        int spaceIdx = rest.indexOf(' ');
        if (spaceIdx > 0) {
            float lTrim = rest.substring(0, spaceIdx).toFloat();
            float rTrim = rest.substring(spaceIdx + 1).toFloat();
            calMgr.config.motor_left_trim = constrain(lTrim, 0.5f, 1.5f);
            calMgr.config.motor_right_trim = constrain(rTrim, 0.5f, 1.5f);
            calMgr.save();
            Serial.printf("[CAL] Motor balance trims set: Left=%.3f, Right=%.3f (SAVED TO NVS)\n", lTrim, rTrim);
            Serial2.println(calMgr.toJson());
        }
    } else {
        Serial.printf("Unknown command '%s'. Type 'help' or 'm' for menu.\n", cmd.c_str());
    }
}

void handleSerialCommands() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r' || c == '\n') {
            serialInputBuffer.trim();
            if (serialInputBuffer.length() > 0) {
                if (serialInputBuffer.startsWith("{")) {
                    parser.parseLine(serialInputBuffer.c_str());
                    if (parser.hasCommand()) {
                        executeCommand(parser.getCommand());
                    }
                } else {
                    executeCommand(serialInputBuffer);
                }
                serialInputBuffer = "";
            }
        } else {
            serialInputBuffer += c;
        }
    }

    if (streamSensorsActive) {
        uint32_t now = millis();
        if (now - lastSensorStreamMs >= 250) {
            lastSensorStreamMs = now;
            Serial.printf("[STREAM] Front: %5.1f cm | Left: %5.1f cm | Right: %5.1f cm | Flame: [%s]\n",
                          sensorMgr.getFrontDistance(),
                          sensorMgr.getLeftDistance(),
                          sensorMgr.getRightDistance(),
                          sensorMgr.isFlameDetected() ? "FIRE DETECTED!" : "CLEAR");
        }
    }
}

void setup() {
    // 1. Hardware debug serial over USB
    Serial.begin(115200);
    delay(500);
    Serial.println("\n==============================================");
    Serial.println("   BANTAY-SUNOG: ESP32 Actuation Controller   ");
    Serial.println("==============================================");

    // Load persistent calibration from ESP32 NVS Flash
    Serial.println("[INIT] Loading persistent calibration from NVS flash...");
    calMgr.begin();

    // 2. Initialize subsystems
    Serial.println("[INIT] Initializing UART2 communication with Pi...");
    parser.begin();

    Serial.println("[INIT] Initializing TB6612FNG motor driver...");
    motorCtrl.begin();

    Serial.println("[INIT] Initializing tilt servo turret...");
    servoCtrl.begin();

    Serial.println("[INIT] Initializing ultrasonic & flame sensors...");
    sensorMgr.begin();

    Serial.println("[SYSTEM] ESP32 Firefighting Controller READY.");
    Serial.println("[INFO] >> Waiting for Raspberry Pi 3B Linux boot & vision ready... <<");
    motorCtrl.stop();
    servoCtrl.home();
    transitionTo(STATE_BOOT_WAIT_PI);
}

void loop() {
    uint32_t now = millis();

    // Handle interactive test commands from Serial Monitor
    handleSerialCommands();

    // 1. Process incoming messages from Raspberry Pi
    parser.update();
    if (parser.hasCommand()) {
        executeCommand(parser.getCommand());
    }

    // 2. Poll sensors (ultrasonic round-robin, flame sensor) and update servos/motors
    sensorMgr.update();
    servoCtrl.update();
    motorCtrl.update();

    const VisionTarget& target = parser.getTarget();
    bool targetFresh = parser.isTargetFresh();

    // Global Command & Handshake Intercepts
    if (targetFresh) {
        if (target.event == EVENT_PI_READY && currentState == STATE_BOOT_WAIT_PI) {
            Serial.println("[HANDSHAKE] Raspberry Pi 3B vision engine CONFIRMED online!");
            Serial2.println("{\"type\":\"ESP32_ACK\",\"msg\":\"HANDSHAKE_CONFIRMED\",\"new_state\":\"IDLE\"}");
            transitionTo(STATE_IDLE);
        } else if (target.event == EVENT_START_PATROL && (currentState == STATE_IDLE || currentState == STATE_BOOT_WAIT_PI)) {
            Serial.println("[CMD] Mission START received -> Entering STATE_SEARCHING");
            transitionTo(STATE_SEARCHING);
        } else if (target.event == EVENT_PAUSE_STANDBY) {
            Serial.println("[CMD] Mission PAUSE received -> Entering STATE_IDLE");
            motorCtrl.stop();
            servoCtrl.home();
            transitionTo(STATE_IDLE);
        }
    }

    // -------------------------------------------------------------------------
    // 3. Finite State Machine
    // -------------------------------------------------------------------------
    switch (currentState) {

        // =====================================================================
        // STATE_BOOT_WAIT_PI: Halted at Boot, Waiting for Pi Linux Boot & Vision
        // =====================================================================
        case STATE_BOOT_WAIT_PI: {
            motorCtrl.stop();
            servoCtrl.home();

            static uint32_t lastBootBeaconMs = 0;
            if (now - lastBootBeaconMs >= 1000) {
                lastBootBeaconMs = now;
                Serial2.println("{\"type\":\"ESP32_BOOT\",\"state\":\"WAITING_FOR_PI\"}");
                Serial.println("[BOOT] Waiting for Raspberry Pi 3B bridge ready...");
            }
            break;
        }

        // =====================================================================
        // STATE_IDLE: Safe Standby, Subsystems Armed, Awaiting Start Command
        // =====================================================================
        case STATE_IDLE: {
            motorCtrl.stop();
            break;
        }

        // =====================================================================
        // STATE_SEARCHING: Autonomous Patrol & Room Sweep with Obstacle Avoidance
        // =====================================================================
        case STATE_SEARCHING: {
            bool visionIgnored = ((int32_t)(visionIgnoreUntilMs - now) > 0);
            if (forceTurnAfterReject) {
                forceTurnAfterReject = false;
                avoidingObstacle = true;
                avoidReversing = false;
                avoidStartMs = now;
                avoidStartYawDeg = sensorMgr.getYaw();
                roamingTurnLeft = (sensorMgr.getLeftDistance() >= sensorMgr.getRightDistance());
                Serial.printf("[NAV] False target rejected -> Turning %s & resuming patrol (ignoring camera for 5s)\n",
                              roamingTurnLeft ? "LEFT" : "RIGHT");
            }

            // Check for confirmed/held fire target from vision subsystem (skip during post-rejection backoff)
            if (!visionIgnored && targetFresh && (target.event == EVENT_FIRE_CONFIRMED || target.event == EVENT_FIRE_HOLD)) {
                motorCtrl.stop();
                reacquireUntilMs = 0;
                transitionTo(STATE_ALIGNING);
                break;
            } else if (!visionIgnored && targetFresh && target.event == EVENT_FIRE_CANDIDATE) {
                reacquireUntilMs = 0;
                transitionTo(STATE_TRACKING_CANDIDATE);
                break;
            }

            // Local target recovery window after transient vision drop: pause wheels & scan near last fire angle
            if (!visionIgnored && !avoidingObstacle && (int32_t)(reacquireUntilMs - now) > 0) {
                float fD = sensorMgr.getFrontDistance();
                float lD = sensorMgr.getLeftDistance();
                float rD = sensorMgr.getRightDistance();
                bool crit = (fD > 0.0f && fD <= OBSTACLE_CRITICAL_STOP_CM) ||
                            (lD > 0.0f && lD <= OBSTACLE_CRITICAL_STOP_CM) ||
                            (rD > 0.0f && rD <= OBSTACLE_CRITICAL_STOP_CM);
                if (crit) {
                    reacquireUntilMs = 0;
                } else {
                    uint32_t rem = reacquireUntilMs - now;
                    if (rem > 1500) {
                        // First 700ms: hold stationary and sweep tilt around last known fire pitch
                        motorCtrl.stop();
                        servoCtrl.updateLocalSweep(lastKnownFireTilt, 12, 65);
                    } else {
                        // Remaining 1500ms: gentle pulsed turn toward last known fire azimuth
                        uint32_t phase = (now / 260) % 2;
                        if (phase == 0) {
                            if (reacquireYawDir < 0) motorCtrl.pivotLeft(SPEED_MIN_THRESHOLD);
                            else motorCtrl.pivotRight(SPEED_MIN_THRESHOLD);
                        } else {
                            motorCtrl.stop();
                        }
                        servoCtrl.updateLocalSweep(lastKnownFireTilt, 10, 75);
                    }
                    break;
                }
            }

            // 1. Committed 160mm-Radius & 2kg-Calibrated Obstacle Avoidance
            // Catches front walls, BOTH-side walls, critical proximity, or >=2 sensors seeing a corner/wall
            float frontDist = sensorMgr.getFrontDistance();
            float leftDist = sensorMgr.getLeftDistance();
            float rightDist = sensorMgr.getRightDistance();
            float obsFrontThresh = max(calMgr.config.obstacle_front_cm, 34.0f);
            float obsSideThresh = max(calMgr.config.obstacle_side_cm, 26.0f);

            bool frontBlocked = (frontDist > 0.0f && frontDist <= obsFrontThresh);
            bool leftBlocked = (leftDist > 0.0f && leftDist <= obsSideThresh);
            bool rightBlocked = (rightDist > 0.0f && rightDist <= obsSideThresh);
            bool bothSidesBlocked = (leftBlocked && rightBlocked);
            bool criticalBlocked = (frontDist > 0.0f && frontDist <= OBSTACLE_CRITICAL_STOP_CM) ||
                                   (leftDist > 0.0f && leftDist <= OBSTACLE_CRITICAL_STOP_CM) ||
                                   (rightDist > 0.0f && rightDist <= OBSTACLE_CRITICAL_STOP_CM);
            int closeCount = (frontDist > 0.0f && frontDist <= obsFrontThresh + 6.0f ? 1 : 0) +
                             (leftDist > 0.0f && leftDist <= obsSideThresh + 6.0f ? 1 : 0) +
                             (rightDist > 0.0f && rightDist <= obsSideThresh + 6.0f ? 1 : 0);

            if (!avoidingObstacle && (frontBlocked || bothSidesBlocked || criticalBlocked || closeCount >= 2)) {
                avoidingObstacle = true;
                avoidStartMs = now;
                avoidStartYawDeg = sensorMgr.getYaw();
                // Reverse first if wall is already near the 160mm radius so chassis has room to swing
                avoidReversing = (criticalBlocked || bothSidesBlocked || frontDist <= 24.0f);
                // Keep turn direction locked across back-to-back obstacle retries to prevent Left/Right shaking
                if (now - lastAvoidEndMs > 1600) {
                    roamingTurnLeft = (leftDist >= rightDist);
                }
                motorCtrl.stop();
                Serial.printf("[NAV] Wall guard (F=%.1f L=%.1f R=%.1f) -> %sPivot %s\n",
                              frontDist, leftDist, rightDist,
                              avoidReversing ? "Reverse + " : "",
                              roamingTurnLeft ? "LEFT" : "RIGHT");
            }

            if (avoidingObstacle) {
                uint32_t elapsed = now - avoidStartMs;
                if (avoidReversing && elapsed < 280) {
                    motorCtrl.reverse(SPEED_SEARCH_ROAM);
                    break;
                }
                if (avoidReversing) {
                    avoidReversing = false;
                    avoidStartMs = now;
                    avoidStartYawDeg = sensorMgr.getYaw();
                    motorCtrl.stop();
                }

                float yawDelta = angleDiffDeg(sensorMgr.getYaw(), avoidStartYawDeg);
                bool minTimeMet = (now - avoidStartMs >= 450);
                bool yawMet = (!sensorMgr.isMpuConnected() || yawDelta >= 35.0f);
                bool pathClear = (frontDist > obsFrontThresh + 14.0f) && !bothSidesBlocked && !criticalBlocked;

                if ((minTimeMet && yawMet && pathClear) || (now - avoidStartMs >= 2400)) {
                    avoidingObstacle = false;
                    lastAvoidEndMs = now;
                } else {
                    if (roamingTurnLeft) {
                        motorCtrl.pivotLeft(SPEED_OBSTACLE_TURN);
                    } else {
                        motorCtrl.pivotRight(SPEED_OBSTACLE_TURN);
                    }
                    break;
                }
            }

            // 2. Single-Side +/-60 deg Clearance Guard (slow down & steer cleanly away before 160mm radius scrapes)
            if (leftBlocked && !rightBlocked) {
                motorCtrl.driveSteer(110, 55);
                servoCtrl.updateSearchSweep();
                break;
            } else if (rightBlocked && !leftBlocked) {
                motorCtrl.driveSteer(110, -55);
                servoCtrl.updateSearchSweep();
                break;
            }

            // 3. Open-Space Roaming: Rate-limited TinyML Policy (20Hz) with anti-oscillation guard
            #if USE_TINYML_NAV
            if (now - lastTinyMlMs >= 50) {
                lastTinyMlMs = now;
                int16_t pwm_l = 0;
                int16_t pwm_r = 0;
                float gyroZRad = sensorMgr.getYawRateDeg() * (3.14159265f / 180.0f);
                nav_model_predict_from_sensors(
                    frontDist / 100.0f,
                    leftDist / 100.0f,
                    rightDist / 100.0f,
                    0.0f, 5.0f, false, gyroZRad,
                    &pwm_l, &pwm_r
                );
                // Prevent TinyML gyro noise from commanding sudden reverse/twitch while open space is clear
                if (frontDist > (obsFrontThresh + 14.0f)) {
                    if (pwm_l < 0) pwm_l = 0;
                    if (pwm_r < 0) pwm_r = 0;
                    if (abs(pwm_l - pwm_r) < 28) {
                        pwm_l = SPEED_SEARCH_ROAM;
                        pwm_r = SPEED_SEARCH_ROAM;
                    } else if (pwm_l < SPEED_SEARCH_ROAM || pwm_r < SPEED_SEARCH_ROAM) {
                        int16_t boost = SPEED_SEARCH_ROAM - min(pwm_l, pwm_r);
                        pwm_l = constrain(pwm_l + boost, SPEED_MIN_THRESHOLD, 210);
                        pwm_r = constrain(pwm_r + boost, SPEED_MIN_THRESHOLD, 210);
                    }
                }
                lastTinyMlLeft = pwm_l;
                lastTinyMlRight = pwm_r;
            }
            motorCtrl.setRawMotors(lastTinyMlLeft, lastTinyMlRight);
            servoCtrl.updateSearchSweep();
            #else
            // Path clear - proceed forward and sweep tilt servo to look for flames
            motorCtrl.forward(SPEED_SEARCH_ROAM);
            servoCtrl.updateSearchSweep();
            #endif
            break;
        }

        // =====================================================================
        // STATE_TRACKING_CANDIDATE: Decelerate and Observe
        // =====================================================================
        case STATE_TRACKING_CANDIDATE: {
            if (!targetFresh || ((int32_t)(visionIgnoreUntilMs - now) > 0)) {
                transitionTo(STATE_SEARCHING);
                break;
            }
            if (target.event == EVENT_FIRE_CONFIRMED || target.event == EVENT_FIRE_HOLD) {
                lastKnownFireX = target.x;
                lastKnownFireTilt = servoCtrl.getAngle();
                motorCtrl.stop();
                transitionTo(STATE_ALIGNING);
                break;
            }

            // Slow down and steer tentatively toward candidate
            int steer = round((target.x - OPTICAL_CENTER_X) * (KP_CHASSIS_YAW * 0.7f));
            motorCtrl.driveSteer(SPEED_SEARCH_ROAM - 20, steer);
            servoCtrl.adjustPitch(target.y);
            break;
        }

        // =====================================================================
        // STATE_ALIGNING: In-Place Yaw (Chassis) & Pitch (Servo) Optical Centering
        // =====================================================================
        case STATE_ALIGNING: {
            if (!targetFresh || target.event == EVENT_NO_FIRE || target.event == EVENT_FIRE_LOST) {
                motorCtrl.stop();
                reacquireUntilMs = now + 2200;
                reacquireYawDir = (lastKnownFireX < OPTICAL_CENTER_X) ? -1 : 1;
                Serial.println("[RECOVERY] Target lost during align -> Holding & scanning near last fire azimuth");
                transitionTo(STATE_SEARCHING);
                break;
            }

            if (target.event == EVENT_FIRE_HOLD) {
                motorCtrl.stop();
                if (fireHoldEnterMs == 0) fireHoldEnterMs = now;
                if (now - fireHoldEnterMs >= 300) {
                    servoCtrl.updateLocalSweep(lastKnownFireTilt, 8, 80);
                }
                break;
            }
            fireHoldEnterMs = 0;
            lastKnownFireX = target.x;
            lastKnownFireTilt = servoCtrl.getAngle();

            float xError = target.x - OPTICAL_CENTER_X;
            bool xAligned = fabs(xError) <= X_ALIGN_TOLERANCE;
            bool yAligned = servoCtrl.adjustPitch(target.y);

            if (!xAligned) {
                int8_t desiredDir = (xError < 0) ? -1 : 1;
                if (lastAlignDir != 0 && desiredDir != lastAlignDir) {
                    motorCtrl.stop();
                    alignSwitchHoldUntilMs = now + 120;
                }
                lastAlignDir = desiredDir;

                if ((int32_t)(alignSwitchHoldUntilMs - now) > 0) {
                    motorCtrl.stop();
                } else {
                    int alignSpeed = constrain(
                        (int)round(SPEED_MIN_THRESHOLD + (fabs(xError) - X_ALIGN_TOLERANCE) * 140.0f),
                        SPEED_MIN_THRESHOLD,
                        SPEED_PIVOT_ALIGN
                    );
                    if (desiredDir < 0) {
                        motorCtrl.pivotLeft((uint8_t)alignSpeed);
                    } else {
                        motorCtrl.pivotRight((uint8_t)alignSpeed);
                    }
                }
            } else {
                lastAlignDir = 0;
                motorCtrl.stop();
            }

            // Once both X (body) and Y (servo) are centered on target, or after 1.5s pitch-align timeout once X is centered
            if (xAligned && (yAligned || (now - stateEnterMs >= 1500))) {
                motorCtrl.stop();
                transitionTo(STATE_APPROACHING);
            }
            break;
        }

        // =====================================================================
        // STATE_APPROACHING: Drive Toward Flame While Maintaining Visual Center
        // =====================================================================
        case STATE_APPROACHING: {
            if (!targetFresh || target.event == EVENT_NO_FIRE || target.event == EVENT_FIRE_LOST) {
                motorCtrl.stop();
                reacquireUntilMs = now + 2200;
                reacquireYawDir = (lastKnownFireX < OPTICAL_CENTER_X) ? -1 : 1;
                Serial.println("[RECOVERY] Target lost during approach -> Holding & scanning near last fire azimuth");
                transitionTo(STATE_SEARCHING);
                break;
            }

            if (target.event == EVENT_FIRE_HOLD) {
                motorCtrl.stop();
                if (fireHoldEnterMs == 0) fireHoldEnterMs = now;
                if (now - fireHoldEnterMs >= 300) {
                    servoCtrl.updateLocalSweep(lastKnownFireTilt, 8, 80);
                }
                break;
            }
            fireHoldEnterMs = 0;
            lastKnownFireX = target.x;
            lastKnownFireTilt = servoCtrl.getAngle();

            float frontDist = sensorMgr.getFrontDistance();
            float leftDist = sensorMgr.getLeftDistance();
            float rightDist = sensorMgr.getRightDistance();

            // Check if we have arrived at extinguishing standoff distance
            if ((frontDist > 0.0f && frontDist <= EXTINGUISH_DISTANCE_CM) ||
                (leftDist > 0.0f && leftDist <= OBSTACLE_CRITICAL_STOP_CM && rightDist > 0.0f && rightDist <= OBSTACLE_CRITICAL_STOP_CM) ||
                (target.bbox[2] > 200 && (frontDist <= 0.0f || frontDist <= 55.0f || sensorMgr.isFlameDetected())))
            {
                motorCtrl.stop();
                transitionTo(STATE_EXTINGUISHING);
                break;
            }

            // Emergency stop if dangerously close on front or 160mm side perimeter
            if ((frontDist > 0.0f && frontDist <= MIN_APPROACH_DISTANCE_CM) ||
                (leftDist > 0.0f && leftDist <= 18.0f) ||
                (rightDist > 0.0f && rightDist <= 18.0f)) {
                motorCtrl.stop();
                transitionTo(STATE_EXTINGUISHING);
                break;
            }

            // Check if flame has drifted significantly off-center
            if (fabs(target.x - OPTICAL_CENTER_X) > (X_ALIGN_TOLERANCE * 2.2f)) {
                motorCtrl.stop();
                transitionTo(STATE_ALIGNING);
                break;
            }

            // Proportional visual steering while advancing
            int steer = round((target.x - OPTICAL_CENTER_X) * KP_CHASSIS_YAW);
            motorCtrl.driveSteer(SPEED_APPROACH_BASE, steer);
            servoCtrl.adjustPitch(target.y);
            break;
        }

        // =====================================================================
        // STATE_EXTINGUISHING: Flame Verification & Fire Extinguisher Can Suppression
        // =====================================================================
        case STATE_EXTINGUISHING: {
            motorCtrl.stop();

            // Secondary verification via physical IR flame sensor (controlled by NVS require_hw_flame)
            bool flameVerified = sensorMgr.isFlameDetected();

            if (calMgr.config.require_hw_flame && !flameVerified && !servoCtrl.isExtinguisherActive()) {
                // If flame sensor hasn't triggered yet, allow up to 600ms for fine adjustment
                if (now - stateEnterMs > 600) {
                    Serial.println("[EXTINGUISH] Hardware flame sensor did not verify flame. Ignoring target & resuming patrol.");
                    hwFlameRejected = true;
                    transitionTo(STATE_COOLDOWN);
                    break;
                }
                break;
            }

            // Trigger fire extinguisher can via TowerPro MG996R high-torque servo
            if (!servoCtrl.isExtinguisherActive()) {
                hwFlameRejected = false;
                Serial.println("[EXTINGUISH] Fire verified! Squeezing fire extinguisher can trigger lever...");
                servoCtrl.triggerExtinguisher();
            }

            // Check if burst duration has concluded
            if (servoCtrl.getExtinguisherElapsedMs() >= EXTINGUISHER_MAX_BURST_MS) {
                servoCtrl.releaseExtinguisher();
                Serial.println("[EXTINGUISH] Extinguisher burst completed. Releasing trigger lever.");
                transitionTo(STATE_COOLDOWN);
            }
            break;
        }

        // =====================================================================
        // STATE_COOLDOWN: Settle Agent/Smoke & Evaluate Extinguishment Success
        // =====================================================================
        case STATE_COOLDOWN: {
            motorCtrl.stop();
            servoCtrl.releaseExtinguisher();

            if (hwFlameRejected) {
                // Brief settle, then ignore false camera detection for 5s and turn away to patrol
                if (now - stateEnterMs >= 350) {
                    hwFlameRejected = false;
                    forceTurnAfterReject = true;
                    visionIgnoreUntilMs = now + 5000;
                    parser.invalidateTarget();
                    servoCtrl.home();
                    transitionTo(STATE_SEARCHING);
                }
                break;
            }

            // Wait for extinguisher aerosol/powder to clear
            if (now - stateEnterMs >= COOLDOWN_DURATION_MS) {
                if (!targetFresh || target.event == EVENT_NO_FIRE || target.event == EVENT_FIRE_LOST) {
                    Serial.println("[COOLDOWN] Target extinguished successfully! Resuming patrol.");
                    parser.invalidateTarget();
                    transitionTo(STATE_SEARCHING);
                } else if (targetFresh && target.event == EVENT_FIRE_CONFIRMED) {
                    Serial.println("[COOLDOWN] Flame still persistent. Re-aligning for second pass.");
                    transitionTo(STATE_ALIGNING);
                } else {
                    transitionTo(STATE_SEARCHING);
                }
            }
            break;
        }

        // =====================================================================
        // STATE_MANUAL_TEST: Interactive bench test mode (motors idle unless commanded)
        // =====================================================================
        case STATE_MANUAL_TEST: {
            // Autonomous state machine paused; manual test & teleop active
            // Safety watchdog: stop motors if manual movement commanded but no command for 1.8s
            if (motorCtrl.getLeftPwm() != 0 || motorCtrl.getRightPwm() != 0) {
                if (now - lastManualCmdMs > 1800) {
                    motorCtrl.stop();
                    Serial.println("[WATCHDOG] Manual command timeout: motors halted.");
                }
            }
            break;
        }

        default:
            transitionTo(STATE_SEARCHING);
            break;
    }

    // -------------------------------------------------------------------------
    // 4. Bidirectional Telemetry: Transmit Robot Status Back to Raspberry Pi
    // -------------------------------------------------------------------------
    RobotTelemetry telemetry;
    telemetry.state = currentState;
    telemetry.dist_front_cm = sensorMgr.getFrontDistance();
    telemetry.dist_left_cm = sensorMgr.getLeftDistance();
    telemetry.dist_right_cm = sensorMgr.getRightDistance();
    telemetry.flame_sensor_triggered = sensorMgr.isFlameDetected();
    telemetry.tilt_angle_deg = servoCtrl.getAngle();
    telemetry.solenoid_active = servoCtrl.isExtinguisherActive();
    telemetry.left_motor_pwm = motorCtrl.getLeftPwm();
    telemetry.right_motor_pwm = motorCtrl.getRightPwm();
    telemetry.uptime_ms = now;

    // MPU-6050 6-Axis Motion & Attitude
    telemetry.mpu_connected = sensorMgr.isMpuConnected();
    telemetry.accel_x = sensorMgr.getAccelX();
    telemetry.accel_y = sensorMgr.getAccelY();
    telemetry.accel_z = sensorMgr.getAccelZ();
    telemetry.gyro_x = sensorMgr.getGyroX();
    telemetry.gyro_y = sensorMgr.getGyroY();
    telemetry.gyro_z = sensorMgr.getGyroZ();
    telemetry.pitch_deg = sensorMgr.getPitch();
    telemetry.roll_deg = sensorMgr.getRoll();
    telemetry.yaw_deg = sensorMgr.getYaw();
    telemetry.temp_c = sensorMgr.getTemperature();

    reporter.sendTelemetry(telemetry);

    delay(5); // Cooperative yield
}
