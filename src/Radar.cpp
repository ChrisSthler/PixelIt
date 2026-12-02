#include "FirmwareState.h"
#include "Tools.h"

// HLK-LD2450 mmWave presence radar on a UART RX pin (sensor TX -> ESP RX).
// The radar is read-only: no commands are sent, so no TX pin is required.
// Reading is non-blocking and bounded per loop pass to protect playback.

namespace
{
#if defined(ESP8266)
SoftwareSerial *radarSerial = nullptr;
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
HardwareSerial radarSerial(1);
#else
HardwareSerial radarSerial(2);
#endif

constexpr uint16_t RADAR_READ_BUDGET = 96;          // bytes per loop pass
constexpr uint32_t RADAR_TIMEOUT = 2000;            // ms without frames -> offline
constexpr uint32_t RADAR_MIN_PUBLISH_GAP = 250;     // ms between state publishes
constexpr uint32_t RADAR_WEBSOCKET_INTERVAL = 500;  // ms between live position updates

LD2450Parser parser;
bool serialActive = false;
bool restartRequested = true;
uint32_t lastFrameMillis = 0;
uint32_t lastDetectionMillis = 0;
uint32_t absenceStartMillis = 0;
bool detectedOnce = false;
bool presence = false;
bool moving = false;
bool connected = false;
uint8_t targetCount = 0;
uint16_t nearestDistance = 0;
bool radarSleeping = false;
bool previousSleepMode = false;

// Publication state
bool sentPresence = false, sentMoving = false, sentConnected = false;
uint8_t sentTargetCount = 0;
bool publishedOnce = false;
bool framesSinceMqtt = false, framesSinceSocket = false;
uint32_t lastMqttMillis = 0, lastSocketMillis = 0;
bool forceSend = false;

bool CountsTarget(const LD2450Target &t)
{
    return t.valid && (radarMaxDistance == 0 || t.distance() <= radarMaxDistance);
}

void StopSerial()
{
    if (!serialActive) return;
#if defined(ESP8266)
    radarSerial->end();
    delete radarSerial;
    radarSerial = nullptr;
#else
    radarSerial.end();
#endif
    serialActive = false;
}

void StartSerial()
{
    StopSerial();
    connected = false;
    detectedOnce = presence = moving = false;
    lastFrameMillis = 0;
    targetCount = 0;
    nearestDistance = 0;
    if (!radarEnabled) return;
    const uint8_t rx = TranslatePin(radarRXPin);
#if defined(ESP8266)
    radarSerial = new (std::nothrow) SoftwareSerial();
    if (!radarSerial)
    {
        Log(F("Radar"), F("Insufficient memory for serial port"));
        return;
    }
    radarSerial->begin(radarBaud, SWSERIAL_8N1, rx, -1, false, 128);
#else
    radarSerial.setRxBufferSize(256);
    radarSerial.begin(radarBaud, SERIAL_8N1, rx, -1);
#endif
    serialActive = true;
    lastDetectionMillis = absenceStartMillis = millis();
    Log(F("Radar"), "LD2450 listening on " + radarRXPin + " @ " + String(radarBaud) + " baud");
}

void UpdateFromFrame(uint32_t now)
{
    uint8_t count = 0;
    bool anyMoving = false;
    uint16_t nearest = 0;
    for (uint8_t i = 0; i < LD2450Parser::MaxTargets; ++i)
    {
        const LD2450Target &t = parser.targets[i];
        if (!CountsTarget(t)) continue;
        ++count;
        if (t.speed != 0) anyMoving = true;
        const uint16_t d = t.distance();
        if (!nearest || d < nearest) nearest = d;
    }
    targetCount = count;
    moving = anyMoving;
    if (count)
    {
        detectedOnce = true;
        lastDetectionMillis = now;
        nearestDistance = nearest;
    }
}

void ServiceSleepOnAbsence(uint32_t now)
{
    // A wake-up by any other source starts a new absence period.
    if (previousSleepMode && !sleepMode)
    {
        absenceStartMillis = now;
        radarSleeping = false;
    }
    if (!sleepMode) radarSleeping = false;
    if (presence) absenceStartMillis = now;

    const bool active = radarEnabled && radarSleepOnAbsence && connected;
    if (active && !sleepMode && !presence && now - absenceStartMillis >= uint32_t(radarSleepDelay) * 1000UL)
    {
        Log(F("Radar"), F("Nobody present, switching display off"));
        sleepMode = true;
        SleepScreen(true, false);
        radarSleeping = true;
        SendMatrixInfo();
    }
    // Never leave the display dark because the sensor failed or the feature was disabled.
    else if (sleepMode && radarSleeping && (presence || !active))
    {
        Log(F("Radar"), presence ? F("Presence detected, switching display on") : F("Radar unavailable, switching display on"));
        sleepMode = false;
        radarSleeping = false;
        SleepScreen(false, true);
        SendMatrixInfo();
    }
    previousSleepMode = sleepMode;
}
}

void RequestRadarRestart()
{
    restartRequested = true;
}

void RequestRadarState()
{
    forceSend = true;
}

bool RadarConnected()
{
    return serialActive && connected;
}

void ServiceRadar()
{
    const uint32_t now = millis();
    if (restartRequested)
    {
        restartRequested = false;
        StartSerial();
        forceSend = true;
    }

    if (serialActive)
    {
        bool frame = false;
#if defined(ESP8266)
        Stream &port = *radarSerial;
#else
        Stream &port = radarSerial;
#endif
        for (uint16_t n = 0; n < RADAR_READ_BUDGET && port.available() > 0; ++n)
        {
            if (parser.push(uint8_t(port.read())))
                frame = true;
        }
        if (frame)
        {
            lastFrameMillis = now;
            UpdateFromFrame(now);
            framesSinceMqtt = framesSinceSocket = true;
        }
        connected = lastFrameMillis && now - lastFrameMillis < RADAR_TIMEOUT;
        if (!connected)
        {
            targetCount = 0;
            moving = false;
        }
        // Hold presence briefly: the radar can miss a person standing still.
        presence = connected && (targetCount > 0 ||
                   (detectedOnce && now - lastDetectionMillis < uint32_t(radarHoldTime) * 1000UL));
        if (!presence) nearestDistance = 0;
    }
    else
    {
        connected = presence = moving = false;
        targetCount = 0;
    }

    ServiceSleepOnAbsence(now);

    // Publish state changes promptly and positions at bounded intervals.
    const bool stateChanged = !publishedOnce || presence != sentPresence || moving != sentMoving ||
                              connected != sentConnected || targetCount != sentTargetCount;
    const bool mqttReady = mqttAktiv && client.connected();
    const bool socketReady = webSocket.connectedClients() > 0;
    if (!radarEnabled && !forceSend) return;

    bool mqttDue = false, socketDue = false;
    if (forceSend || (stateChanged && now - lastMqttMillis >= RADAR_MIN_PUBLISH_GAP))
    {
        mqttDue = socketDue = true;
    }
    else
    {
        mqttDue = radarUpdateInterval && targetCount && framesSinceMqtt &&
                  now - lastMqttMillis >= uint32_t(radarUpdateInterval) * 1000UL;
        socketDue = targetCount && framesSinceSocket && now - lastSocketMillis >= RADAR_WEBSOCKET_INTERVAL;
    }
    mqttDue &= mqttReady;
    socketDue &= socketReady;
    if (!mqttDue && !socketDue)
    {
        if (forceSend && !mqttReady && !socketReady) forceSend = false;
        return;
    }

    const String json = GetRadar();
    if (mqttDue)
    {
        bool sent = PublishMqtt((mqttMasterTopic + "radar").c_str(), json.c_str(), true);
        if (MqttDeviceTopicsEnabled())
            sent = PublishMqtt((mqttDeviceTopic + "radar").c_str(), json.c_str(), true) && sent;
        if (sent)
        {
            lastMqttMillis = now;
            framesSinceMqtt = false;
        }
    }
    if (socketDue)
    {
        for (uint i = 0; i < sizeof websocketConnection / sizeof websocketConnection[0]; i++)
            SendWebSocketJson(i, "{\"radar\":" + json + "}");
        lastSocketMillis = now;
        framesSinceSocket = false;
    }
    if (mqttDue || socketDue)
    {
        sentPresence = presence;
        sentMoving = moving;
        sentConnected = connected;
        sentTargetCount = targetCount;
        publishedOnce = true;
        forceSend = false;
    }
}

String GetRadar()
{
    DynamicJsonBuffer jsonBuffer;
    JsonObject &root = jsonBuffer.createObject();
    root["installed"] = radarEnabled;
    root["connected"] = RadarConnected();
    root["presence"] = presence;
    root["moving"] = moving;
    root["targetCount"] = targetCount;
    root["distance"] = nearestDistance;
    root["sleepOnAbsence"] = radarSleepOnAbsence;
    JsonArray &targets = root.createNestedArray("targets");
    if (RadarConnected())
    {
        for (uint8_t i = 0; i < LD2450Parser::MaxTargets; ++i)
        {
            const LD2450Target &t = parser.targets[i];
            if (!CountsTarget(t)) continue;
            JsonObject &target = targets.createNestedObject();
            target["x"] = t.x;
            target["y"] = t.y;
            target["speed"] = t.speed;
            target["distance"] = t.distance();
            target["angle"] = t.angle();
        }
    }
    root["frames"] = parser.frames;
    root["frameErrors"] = parser.errors;
    root["hostname"] = hostname;

    String json;
    root.printTo(json);
    return json;
}

void HandleGetRadar()
{
    server.sendHeader(F("Connection"), F("close"));
    server.send(200, F("application/json"), GetRadar());
}
