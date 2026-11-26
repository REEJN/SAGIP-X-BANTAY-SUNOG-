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

void transitionTo(RobotState newState) {
    if (currentState != newState) {
        Serial.printf("[FSM] State Change: %s -> %s\n",
                      robotStateToString(currentState),
                      robotStateToString(newState));
        currentState = newState;
        stateEnterMs = millis();
        if (newState == STATE_IDLE || newState == STATE_BOOT_WAIT_PI) {
            motorCtrl.stop();
            servoCtrl.home();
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
    Serial.println("   u      : Tilt UP (+10 degrees)");
    Serial.println("   j      : Tilt DOWN (-10 degrees)");
    Serial.println("   h      : Tilt Level / HOME (90 degrees)");
    Serial.println("   sweep  : Test smooth servo sweep (45 to 135 deg)");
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
        const char* names[3] = {"FRONT (Trig 4 / Echo 36 VP)", "LEFT (Trig 32 / Echo 39 VN)", "RIGHT (Trig 33 / Echo 35)"};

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
        int newAngle = servoCtrl.getAngle() + 10;
        servoCtrl.setAngle(newAngle);
        Serial.printf("[CMD] Tilt UP: %d deg\n", servoCtrl.getAngle());
    } else if (cmd.equalsIgnoreCase("j")) {
        int newAngle = servoCtrl.getAngle() - 10;
        servoCtrl.setAngle(newAngle);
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
        for (int a = 90; a >= SERVO_TILT_MIN; a -= 2) { servoCtrl.setAngle(a); delay(20); }
        for (int a = SERVO_TILT_MIN; a <= SERVO_TILT_MAX; a += 2) { servoCtrl.setAngle(a); delay(20); }
        for (int a = SERVO_TILT_MAX; a >= SERVO_TILT_HOME; a -= 2) { servoCtrl.setAngle(a); delay(20); }
        Serial.println("[TEST] Sweep complete. Restored to 90 deg.");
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
        calMgr.save();
        Serial.println("[CAL] Successfully committed to NVS flash memory.");
        Serial2.println("{\"type\":\"ESP32_ACK\",\"msg\":\"CAL_SAVED\"}");
        Serial2.println(calMgr.toJson());
    } else if (cmd.equalsIgnoreCase("cal reset")) {
        calMgr.resetDefaults();
        calMgr.save();
        servoCtrl.home();
        Serial.println("[CAL] Restored factory defaults & saved to NVS flash.");
        Serial2.println("{\"type\":\"ESP32_ACK\",\"msg\":\"CAL_RESET\"}");
        Serial2.println(calMgr.toJson());
    } else if (cmd.startsWith("cal set ") || cmd.startsWith("CAL SET ")) {
        String rest = cmd.substring(8);
        rest.trim();
        int spaceIdx = rest.indexOf(' ');
        if (spaceIdx > 0) {
            String key = rest.substring(0, spaceIdx);
            String val = rest.substring(spaceIdx + 1);
            key.trim(); val.trim();
            if (calMgr.setParam(key, val)) {
                calMgr.save();
                Serial.printf("[CAL] Parameter '%s' set to '%s' (SAVED TO NVS)\n", key.c_str(), val.c_str());
                Serial2.printf("{\"type\":\"ESP32_ACK\",\"msg\":\"CAL_PARAM_SET\",\"key\":\"%s\",\"val\":%s}\n", key.c_str(), val.c_str());
                Serial2.println(calMgr.toJson());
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
        calMgr.config.tilt_home = constrain(angle, 45, 135);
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
                executeCommand(serialInputBuffer);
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

    // 2. Poll sensors (ultrasonic round-robin, flame sensor) and update servos
    sensorMgr.update();
    servoCtrl.update();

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
            // Check for confirmed fire target from vision subsystem
            if (targetFresh && target.event == EVENT_FIRE_CONFIRMED) {
                motorCtrl.stop();
                transitionTo(STATE_ALIGNING);
                break;
            } else if (targetFresh && target.event == EVENT_FIRE_CANDIDATE) {
                transitionTo(STATE_TRACKING_CANDIDATE);
                break;
            }

            // TinyML Neural Navigation Policy vs Legacy Rule-Based FSM
            #if USE_TINYML_NAV
            int16_t pwm_l = 0;
            int16_t pwm_r = 0;
            nav_model_predict_from_sensors(
                sensorMgr.getFrontDistance() / 100.0f,
                sensorMgr.getLeftDistance() / 100.0f,
                sensorMgr.getRightDistance() / 100.0f,
                0.0f, 5.0f, false, 0.0f,
                &pwm_l, &pwm_r
            );
            motorCtrl.setRawMotors(pwm_l, pwm_r);
            servoCtrl.updateSearchSweep();
            #else
            // Obstacle Avoidance Navigation
            if (sensorMgr.isFrontBlocked()) {
                // Front obstacle detected! Decide which way to turn
                if (now - lastRoamTurnMs > 600) {
                    roamingTurnLeft = (sensorMgr.getLeftDistance() >= sensorMgr.getRightDistance());
                    lastRoamTurnMs = now;
                }
                if (roamingTurnLeft) {
                    motorCtrl.pivotLeft(SPEED_OBSTACLE_TURN);
                } else {
                    motorCtrl.pivotRight(SPEED_OBSTACLE_TURN);
                }
            } else if (sensorMgr.isLeftBlocked()) {
                // Steer slightly away from left wall
                motorCtrl.driveSteer(SPEED_SEARCH_ROAM, 40);
            } else if (sensorMgr.isRightBlocked()) {
                // Steer slightly away from right wall
                motorCtrl.driveSteer(SPEED_SEARCH_ROAM, -40);
            } else {
                // Path clear - proceed forward and sweep tilt servo to look for flames
                motorCtrl.forward(SPEED_SEARCH_ROAM);
                servoCtrl.updateSearchSweep();
            }
            #endif
            break;
        }

        // =====================================================================
        // STATE_TRACKING_CANDIDATE: Decelerate and Observe
        // =====================================================================
        case STATE_TRACKING_CANDIDATE: {
            if (!targetFresh) {
                transitionTo(STATE_SEARCHING);
                break;
            }
            if (target.event == EVENT_FIRE_CONFIRMED) {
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
            if (!targetFresh) {
                transitionTo(STATE_SEARCHING);
                break;
            }

            float xError = target.x - OPTICAL_CENTER_X;
            bool xAligned = fabs(xError) <= X_ALIGN_TOLERANCE;
            bool yAligned = servoCtrl.adjustPitch(target.y);

            if (!xAligned) {
                if (xError < 0) {
                    motorCtrl.pivotLeft(SPEED_PIVOT_ALIGN);
                } else {
                    motorCtrl.pivotRight(SPEED_PIVOT_ALIGN);
                }
            } else {
                motorCtrl.stop();
            }

            // Once both X (body) and Y (servo) are centered on target
            if (xAligned && yAligned) {
                motorCtrl.stop();
                transitionTo(STATE_APPROACHING);
            }
            break;
        }

        // =====================================================================
        // STATE_APPROACHING: Drive Toward Flame While Maintaining Visual Center
        // =====================================================================
        case STATE_APPROACHING: {
            if (!targetFresh) {
                motorCtrl.stop();
                transitionTo(STATE_SEARCHING);
                break;
            }

            float frontDist = sensorMgr.getFrontDistance();

            // Check if we have arrived at extinguishing standoff distance
            if ((frontDist > 0.0f && frontDist <= EXTINGUISH_DISTANCE_CM) ||
                (target.bbox[2] > 200)) // Bounding box width > 200px also indicates close proximity
            {
                motorCtrl.stop();
                transitionTo(STATE_EXTINGUISHING);
                break;
            }

            // Emergency stop if dangerously close
            if (frontDist > 0.0f && frontDist <= MIN_APPROACH_DISTANCE_CM) {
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

            // Secondary verification via physical IR flame sensor
            bool flameVerified = sensorMgr.isFlameDetected();

#if REQUIRE_HARDWARE_FLAME_VERIFICATION
            if (!flameVerified && !servoCtrl.isExtinguisherActive()) {
                // If flame sensor hasn't triggered yet, allow up to 600ms for fine adjustment
                if (now - stateEnterMs > 600) {
                    Serial.println("[EXTINGUISH] Hardware flame sensor did not verify flame. Aborting suppression.");
                    transitionTo(STATE_COOLDOWN);
                    break;
                }
                break;
            }
#endif

            // Trigger fire extinguisher can via TowerPro MG996R high-torque servo
            if (!servoCtrl.isExtinguisherActive()) {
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
