#include "telemetry_parser.h"

TelemetryParser::TelemetryParser() : _rxIndex(0), _newMsgParsed(false), _hasCommand(false), _pendingCommand("") {
    _currentTarget.reset();
}

void TelemetryParser::begin() {
    // Configure UART2 with Pi baud rate and GPIO pins (expanded RX buffer to avoid packet drops)
    Serial2.setRxBufferSize(1024);
    Serial2.begin(UART_PI_BAUD, SERIAL_8N1, PIN_UART2_RX, PIN_UART2_TX);
}

bool TelemetryParser::update() {
    _newMsgParsed = false;

    while (Serial2.available() > 0) {
        char c = (char)Serial2.read();

        if (c == '\n' || c == '\r') {
            if (_rxIndex > 0) {
                _rxBuffer[_rxIndex] = '\0';
                _parseJsonLine(_rxBuffer);
                _rxIndex = 0;
                // Yield immediately so loop() executes each queued command without overwriting _pendingCommand
                if (_hasCommand) {
                    break;
                }
            }
        } else {
            if (_rxIndex < sizeof(_rxBuffer) - 1) {
                _rxBuffer[_rxIndex++] = c;
            } else {
                // Buffer overflow protection: reset buffer
                _rxIndex = 0;
            }
        }
    }

    return _newMsgParsed;
}

bool TelemetryParser::parseLine(const char* line) {
    _newMsgParsed = false;
    _parseJsonLine(line);
    return _newMsgParsed;
}

void TelemetryParser::_parseJsonLine(const char* line) {
    if (!line || !line[0]) return;

    // 1. Raw bench / teleop / FSM commands (case-insensitive resilient parsing)
    String raw = String(line);
    raw.trim();

    if (raw.equalsIgnoreCase("START") || raw.equalsIgnoreCase("START_PATROL") || raw.equalsIgnoreCase("patrol") || raw.equalsIgnoreCase("g")) {
        _currentTarget.event = EVENT_START_PATROL;
        _currentTarget.last_update_ms = millis();
        _currentTarget.valid = true;
        _pendingCommand = "start";
        _hasCommand = true;
        _newMsgParsed = true;
        return;
    }
    if (raw.equalsIgnoreCase("PAUSE") || raw.equalsIgnoreCase("IDLE") || raw.equalsIgnoreCase("STANDBY") || raw.equalsIgnoreCase("stop")) {
        _currentTarget.event = EVENT_PAUSE_STANDBY;
        _currentTarget.last_update_ms = millis();
        _currentTarget.valid = true;
        _pendingCommand = "pause";
        _hasCommand = true;
        _newMsgParsed = true;
        return;
    }
    if (raw.equalsIgnoreCase("PI_READY") || raw.equalsIgnoreCase("handshake") || raw.equalsIgnoreCase("ready")) {
        _currentTarget.event = EVENT_PI_READY;
        _currentTarget.last_update_ms = millis();
        _currentTarget.valid = true;
        _pendingCommand = "handshake";
        _hasCommand = true;
        _newMsgParsed = true;
        return;
    }

    // Direct motion / actuation / diagnostics commands (w, s, a, d, x, u, j, h, sweep, f, r, t, check, pins, cal)
    if (raw.equalsIgnoreCase("w") || raw.equalsIgnoreCase("s") || raw.equalsIgnoreCase("a") || raw.equalsIgnoreCase("d") ||
        raw.equalsIgnoreCase("x") || raw.equalsIgnoreCase("u") || raw.equalsIgnoreCase("j") || raw.equalsIgnoreCase("h") ||
        raw.equalsIgnoreCase("sweep") || raw.equalsIgnoreCase("f") || raw.equalsIgnoreCase("r") || raw.equalsIgnoreCase("t") ||
        raw.equalsIgnoreCase("check") || raw.equalsIgnoreCase("pins") || raw.startsWith("tilt ") || raw.startsWith("TILT ") ||
        raw.startsWith("cal") || raw.startsWith("CAL")) {
        _pendingCommand = raw;
        _hasCommand = true;
        _newMsgParsed = true;
        return;
    }

    // 2. JSON structured messages
#if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument doc;
#else
    StaticJsonDocument<384> doc;
#endif

    DeserializationError error = deserializeJson(doc, line);
    if (error) {
        // Not valid JSON, and not a known raw command - ignore
        return;
    }

    uint32_t now = millis();

    // Check type or cmd fields for handshake/mission control
    const char* typeStr = doc["type"] | doc["cmd"] | "";
    if (strcasecmp(typeStr, "PI_READY") == 0 || strcasecmp(typeStr, "handshake") == 0) {
        _currentTarget.event = EVENT_PI_READY;
        _currentTarget.last_update_ms = now;
        _currentTarget.valid = true;
        _pendingCommand = "handshake";
        _hasCommand = true;
        _newMsgParsed = true;
        return;
    }
    if (strcasecmp(typeStr, "START_PATROL") == 0 || strcasecmp(typeStr, "START") == 0 || strcasecmp(typeStr, "patrol") == 0) {
        _currentTarget.event = EVENT_START_PATROL;
        _currentTarget.last_update_ms = now;
        _currentTarget.valid = true;
        _pendingCommand = "start";
        _hasCommand = true;
        _newMsgParsed = true;
        return;
    }
    if (strcasecmp(typeStr, "PAUSE") == 0 || strcasecmp(typeStr, "IDLE") == 0 || strcasecmp(typeStr, "STANDBY") == 0 || strcasecmp(typeStr, "stop") == 0) {
        _currentTarget.event = EVENT_PAUSE_STANDBY;
        _currentTarget.last_update_ms = now;
        _currentTarget.valid = true;
        _pendingCommand = "pause";
        _hasCommand = true;
        _newMsgParsed = true;
        return;
    }

    // Calibration JSON commands
    if (strcasecmp(typeStr, "cal_get") == 0 || strcasecmp(typeStr, "get_cal") == 0) {
        _pendingCommand = "cal get";
        _hasCommand = true;
        _newMsgParsed = true;
        return;
    }
    if (strcasecmp(typeStr, "cal_imu") == 0) {
        _pendingCommand = "cal imu";
        _hasCommand = true;
        _newMsgParsed = true;
        return;
    }
    if (strcasecmp(typeStr, "cal_save") == 0) {
        _pendingCommand = "cal save";
        _hasCommand = true;
        _newMsgParsed = true;
        return;
    }
    if (strcasecmp(typeStr, "cal_reset") == 0) {
        _pendingCommand = "cal reset";
        _hasCommand = true;
        _newMsgParsed = true;
        return;
    }
    if (strcasecmp(typeStr, "cal_set") == 0) {
        const char* key = doc["key"] | "";
        float val = doc["val"] | 0.0f;
        if (key && key[0]) {
            _pendingCommand = "cal set " + String(key) + " " + String(val);
            _hasCommand = true;
            _newMsgParsed = true;
            return;
        }
    }

    // Direct JSON cmd field (e.g. {"cmd":"w"} or {"cmd":"sweep"})
    if (doc["cmd"].is<const char*>()) {
        _pendingCommand = String(doc["cmd"].as<const char*>());
        _hasCommand = true;
        _newMsgParsed = true;
    }

    const char* eventStr = doc["event"];
    if (!eventStr) {
        return;
    }

    if (strcmp(eventStr, "FIRE_CONFIRMED") == 0) {
        _currentTarget.event = EVENT_FIRE_CONFIRMED;
        _currentTarget.confidence = doc["confidence"] | 0.0f;
        _currentTarget.x = doc["x"] | 0.5f;
        _currentTarget.y = doc["y"] | 0.5f;

        JsonArray bbox = doc["bbox"];
        if (bbox && bbox.size() == 4) {
            _currentTarget.bbox[0] = bbox[0];
            _currentTarget.bbox[1] = bbox[1];
            _currentTarget.bbox[2] = bbox[2];
            _currentTarget.bbox[3] = bbox[3];
        }

        JsonArray frame = doc["frame"];
        if (frame && frame.size() == 2) {
            _currentTarget.frame_dims[0] = frame[0];
            _currentTarget.frame_dims[1] = frame[1];
        }

        _currentTarget.last_update_ms = now;
        _currentTarget.valid = true;
        _newMsgParsed = true;

    } else if (strcmp(eventStr, "FIRE_HOLD") == 0) {
        _currentTarget.event = EVENT_FIRE_HOLD;
        if (doc["confidence"].is<float>()) _currentTarget.confidence = doc["confidence"].as<float>();
        if (doc["x"].is<float>()) _currentTarget.x = doc["x"].as<float>();
        if (doc["y"].is<float>()) _currentTarget.y = doc["y"].as<float>();
        _currentTarget.last_update_ms = now;
        _currentTarget.valid = true;
        _newMsgParsed = true;

    } else if (strcmp(eventStr, "FIRE_CANDIDATE") == 0) {
        _currentTarget.event = EVENT_FIRE_CANDIDATE;
        _currentTarget.confidence = doc["confidence"] | 0.0f;
        _currentTarget.x = doc["x"] | 0.5f;
        _currentTarget.y = doc["y"] | 0.5f;
        _currentTarget.last_update_ms = now;
        _currentTarget.valid = true;
        _newMsgParsed = true;

    } else if (strcmp(eventStr, "NO_FIRE") == 0) {
        _currentTarget.event = EVENT_NO_FIRE;
        _currentTarget.valid = false;
        _newMsgParsed = true;

    } else if (strcmp(eventStr, "FIRE_LOST") == 0) {
        _currentTarget.event = EVENT_FIRE_LOST;
        _currentTarget.valid = false;
        _newMsgParsed = true;

    } else if (strcmp(eventStr, "ERROR") == 0) {
        _currentTarget.event = EVENT_ERROR;
        _currentTarget.valid = false;
        _newMsgParsed = true;
    }
}

bool TelemetryParser::isTargetFresh() const {
    if (!_currentTarget.valid) {
        return false;
    }
    return (millis() - _currentTarget.last_update_ms) <= TARGET_LOSS_TIMEOUT_MS;
}

void TelemetryParser::invalidateTarget() {
    _currentTarget.valid = false;
}

void TelemetryParser::injectTarget(VisionEvent evt, float conf, float x, float y) {
    _currentTarget.event = evt;
    _currentTarget.confidence = conf;
    _currentTarget.x = x;
    _currentTarget.y = y;
    _currentTarget.bbox[0] = 160;
    _currentTarget.bbox[1] = 120;
    _currentTarget.bbox[2] = 120;
    _currentTarget.bbox[3] = 160;
    _currentTarget.frame_dims[0] = 640;
    _currentTarget.frame_dims[1] = 480;
    _currentTarget.last_update_ms = millis();
    _currentTarget.valid = (evt == EVENT_FIRE_CONFIRMED || evt == EVENT_FIRE_CANDIDATE);
    _newMsgParsed = true;
}
