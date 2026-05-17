// =============================================================
// LIGHT CONTROLLER
// ESP32-C3 | WiFi + MQTT + ESP-NOW Receiver
// Pins: COOL_WHITE=GPIO5, WARM_WHITE=GPIO6
// =============================================================

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <esp_wifi.h>
#include <Preferences.h>

// ── CCT PWM Pins ─────────────────────────────────────────────
#define PIN_COOL_WHITE  16
#define PIN_WARM_WHITE  17
#define PWM_FREQ        5000
#define PWM_BITS        8      // 0–255 resolution

// ── WiFi Credentials ─────────────────────────────────────────
const char* WIFI_SSID = "";
const char* WIFI_PASS = "";

// ── MQTT Broker ──────────────────────────────────────────────
const char* MQTT_HOST      = "192.168.0.1";   // Your broker IP
const int   MQTT_PORT      = 1883;
const char* MQTT_USER      = "mqtt_user";    // Leave "" if no auth
const char* MQTT_PASSWORD  = "password";    // Leave "" if no auth
const char* MQTT_CLIENT_ID = "monitor_led_light_bar";

// ── MQTT Topics ───────────────────────────────────────────────
const char* TOPIC_DISCOVERY          = "homeassistant/light/monitor_light_bar/config";
const char* TOPIC_STATE              = "home/monitor_light/state";
const char* TOPIC_COMMAND            = "home/monitor_light/set";
const char* TOPIC_AVAIL              = "home/monitor_light/availability";
const char* TOPIC_BATT_DISCOVERY_PCT = "homeassistant/sensor/jog_wheel_battery_pct/config";
const char* TOPIC_BATT_DISCOVERY_V   = "homeassistant/sensor/jog_wheel_battery_v/config";
const char* TOPIC_BATT_STATE         = "home/monitor_light/jog_wheel/battery";

// ── CCT Range ─────────────────────────────────────────────────
#define CCT_MIN_K  2700
#define CCT_MAX_K  6500
// Home Assistant uses mireds (1,000,000 / K)
// 6500K = 153 mireds (coolest)
// 2700K = 370 mireds (warmest)
#define MIRED_COOL  153
#define MIRED_WARM  370

// ── Shared Packet (must match jog wheel exactly) ─────────────
typedef struct __attribute__((packed)) {
    uint8_t  command;       // 0=value update, 1=power toggle, 2=state request
    uint8_t  brightness;
    uint16_t colorTemp;
    uint8_t  lightOn;
    uint8_t  senderMAC[6]; // So light controller can reply
} JogPacket;

typedef struct __attribute__((packed)) {
    uint8_t  brightness;
    uint16_t colorTemp;
    uint8_t  lightOn;
} StatePacket;

// Jog wheel → Light controller (battery data)
typedef struct __attribute__((packed)) {
    uint8_t  command;       // 3 = battery update
    uint8_t  percent;       // 0–100
    uint16_t millivolts;    // Raw millivolts e.g. 3800
    uint8_t  senderMAC[6];
} BatteryPacket;

// ── Light State ───────────────────────────────────────────────
struct LightState {
    bool     on         = true;
    uint8_t  brightness = 128;
    uint16_t colorTemp  = 4600;  // Kelvin
};

LightState state;
LightState lastPublishedState;
bool       stateChanged = false;
// Dynamically learned jog wheel MAC (populated when first packet arrives)
uint8_t  jogWheelMAC[6]    = {0};
bool     jogWheelKnown     = false;
bool     pendingStateSync  = false;  // Send state to jog wheel on next loop

WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);
Preferences  prefs;

// Battery monitoring
uint8_t  jogBatteryPercent  = 0;
uint16_t jogBatteryMV       = 0;
bool     batteryDataReceived = false;

// ─────────────────────────────────────────────────────────────
// CCT Mixing
//
// Linear mix: at 2700K → warm=brightness, cool=0
//             at 6500K → warm=0,          cool=brightness
//             at mid   → equal mix
//
// This maintains consistent total lumen output across the range.
// ─────────────────────────────────────────────────────────────
void applyCCT() {
    if (!state.on) {
        ledcWrite(PIN_COOL_WHITE, 0);
        ledcWrite(PIN_WARM_WHITE, 0);
        return;
    }

    float t = (float)(state.colorTemp - CCT_MIN_K)
            / (float)(CCT_MAX_K - CCT_MIN_K);
    t = constrain(t, 0.0f, 1.0f);

    uint8_t cool = (uint8_t)((float)state.brightness * t);
    uint8_t warm = (uint8_t)((float)state.brightness * (1.0f - t));

    ledcWrite(PIN_COOL_WHITE, cool);
    ledcWrite(PIN_WARM_WHITE, warm);

    Serial.printf("[CCT] Brightness=%d  Temp=%dK  Cool=%d  Warm=%d\n",
        state.brightness, state.colorTemp, cool, warm);
}

// ─────────────────────────────────────────────────────────────
// Persist state to flash so it survives power cycles
// ─────────────────────────────────────────────────────────────
void saveState() {
    prefs.begin("light", false);
    prefs.putBool("on",         state.on);
    prefs.putUChar("bright",    state.brightness);
    prefs.putUShort("ctemp",    state.colorTemp);
    prefs.end();
}

void loadState() {
    prefs.begin("light", true);
    state.on          = prefs.getBool("on",       true);
    state.brightness  = prefs.getUChar("bright",  128);
    state.colorTemp   = prefs.getUShort("ctemp",  4600);
    prefs.end();
    Serial.printf("[STATE] Loaded: on=%d bright=%d temp=%d\n",
        state.on, state.brightness, state.colorTemp);
}

// ─────────────────────────────────────────────────────────────
// MQTT: Publish current state
// ─────────────────────────────────────────────────────────────
void publishState() {
    if (!mqtt.connected()) return;

    JsonDocument doc;
    doc["state"]      = state.on ? "ON" : "OFF";
    doc["brightness"] = state.brightness;
    doc["color_temp"] = 1000000 / state.colorTemp;

    char buf[256];
    serializeJson(doc, buf);
    mqtt.publish(TOPIC_STATE, buf, true);

    lastPublishedState = state;
    Serial.printf("[MQTT] State published: %s\n", buf);
}

// ─────────────────────────────────────────────────────────────
// MQTT: Publish Home Assistant auto-discovery config
// ─────────────────────────────────────────────────────────────
void publishDiscovery() {
    if (!mqtt.connected()) return;

    JsonDocument doc;
    doc["name"]               = "Monitor Light Bar";
    doc["unique_id"]          = "monitor_light_bar_esp32c3";
    doc["schema"]             = "json";
    doc["state_topic"]        = TOPIC_STATE;
    doc["command_topic"]      = TOPIC_COMMAND;
    doc["availability_topic"] = TOPIC_AVAIL;
    doc["payload_available"]  = "online";
    doc["payload_not_available"] = "offline";
    doc["brightness"]         = true;
    doc["brightness_scale"]   = 255;
    doc["color_mode"]         = true;

    // Supported color modes
    JsonArray modes = doc["supported_color_modes"].to<JsonArray>();
    modes.add("color_temp");

    doc["min_mireds"]         = MIRED_COOL;   // 6500K
    doc["max_mireds"]         = MIRED_WARM;   // 2700K
    doc["retain"]             = true;
    doc["optimistic"]         = false;

    // Device block
    JsonObject device = doc["device"].to<JsonObject>();
    device["identifiers"][0] = "monitor_light_bar_esp32c3";
    device["name"]           = "Monitor Light Bar";
    device["model"]          = "CCT LED Controller";
    device["manufacturer"]   = "DIY ESP32-C3";
    device["sw_version"]     = "1.0.0";

    char buf[1024];
    size_t len = serializeJson(doc, buf);

    mqtt.setBufferSize(1200);
    bool ok = mqtt.publish(TOPIC_DISCOVERY, buf, true);
    Serial.printf("[MQTT] Discovery published (%d bytes): %s\n",
        len, ok ? "OK" : "FAILED");
}

void publishBatteryDiscovery() {
    if (!mqtt.connected()) return;

    // ── Percent sensor ────────────────────────────────────────
    {
        JsonDocument doc;
        doc["name"]               = "Jog Wheel Battery";
        doc["unique_id"]          = "jog_wheel_battery_pct";
        doc["state_topic"]        = TOPIC_BATT_STATE;
        doc["value_template"]     = "{{ value_json.percent }}";
        doc["unit_of_measurement"] = "%";
        doc["device_class"]       = "battery";
        doc["state_class"]        = "measurement";
        doc["availability_topic"] = TOPIC_AVAIL;
        doc["entity_category"]    = "diagnostic";

        JsonObject device = doc["device"].to<JsonObject>();
        device["identifiers"][0] = "monitor_light_bar_esp32c3";
        device["name"]           = "Monitor Light Bar";

        char buf[512];
        serializeJson(doc, buf);
        mqtt.setBufferSize(600);
        mqtt.publish(TOPIC_BATT_DISCOVERY_PCT, buf, true);
        Serial.println("[MQTT] Battery percent discovery published");
    }

    // ── Voltage sensor ────────────────────────────────────────
    {
        JsonDocument doc;
        doc["name"]               = "Jog Wheel Battery Voltage";
        doc["unique_id"]          = "jog_wheel_battery_voltage";
        doc["state_topic"]        = TOPIC_BATT_STATE;
        doc["value_template"]     = "{{ value_json.voltage }}";
        doc["unit_of_measurement"] = "V";
        doc["device_class"]       = "voltage";
        doc["state_class"]        = "measurement";
        doc["availability_topic"] = TOPIC_AVAIL;
        doc["entity_category"]    = "diagnostic";

        JsonObject device = doc["device"].to<JsonObject>();
        device["identifiers"][0] = "monitor_light_bar_esp32c3";
        device["name"]           = "Monitor Light Bar";

        char buf[512];
        serializeJson(doc, buf);
        mqtt.setBufferSize(600);
        mqtt.publish(TOPIC_BATT_DISCOVERY_V, buf, true);
        Serial.println("[MQTT] Battery voltage discovery published");
    }
}

void publishBatteryState() {
    if (!mqtt.connected() || !batteryDataReceived) return;

    JsonDocument doc;
    doc["percent"] = jogBatteryPercent;
    doc["voltage"] = serialized(
        String(jogBatteryMV / 1000.0f, 3));  // e.g. "3.842"

    char buf[128];
    serializeJson(doc, buf);
    mqtt.publish(TOPIC_BATT_STATE, buf, true);

    Serial.printf("[MQTT] Battery published: %d%%  %.3fV\n",
        jogBatteryPercent, jogBatteryMV / 1000.0f);
}

// ─────────────────────────────────────────────────────────────
// MQTT: Incoming command callback
// Handles Home Assistant light commands (JSON schema)
// ─────────────────────────────────────────────────────────────
void onMqttMessage(char* topic, byte* payload, unsigned int length) {
    char msg[length + 1];
    memcpy(msg, payload, length);
    msg[length] = '\0';

    Serial.printf("[MQTT] Received on %s: %s\n", topic, msg);

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, msg);
    if (err) {
        Serial.printf("[MQTT] JSON parse error: %s\n", err.c_str());
        return;
    }

    if (doc["state"].is<const char*>()) {
        state.on = (strcmp(doc["state"].as<const char*>(), "ON") == 0);
    }
    if (doc["brightness"].is<int>()) {
        state.brightness = (uint8_t)constrain(
            doc["brightness"].as<int>(), 0, 255);
    }
    if (doc["color_temp"].is<int>()) {
        int mireds = doc["color_temp"].as<int>();
        mireds = constrain(mireds, MIRED_COOL, MIRED_WARM);
        state.colorTemp = (uint16_t)constrain(
            1000000 / mireds, CCT_MIN_K, CCT_MAX_K);
    }

    applyCCT();
    saveState();
    publishState();

    pendingStateSync = true;  // ← Moved to here
}
// ─────────────────────────────────────────────────────────────
// Get Jog Wheel Information
// ─────────────────────────────────────────────────────────────
void registerJogWheelPeer(const uint8_t *mac) {
    // Check if already registered
    if (esp_now_is_peer_exist(mac)) return;

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = WiFi.channel();
    peer.encrypt = false;

    if (esp_now_add_peer(&peer) == ESP_OK) {
        memcpy(jogWheelMAC, mac, 6);
        jogWheelKnown = true;
        Serial.printf("[ESP-NOW] Jog wheel registered: "
            "%02X:%02X:%02X:%02X:%02X:%02X\n",
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    } else {
        Serial.println("[ESP-NOW] Failed to register jog wheel peer");
    }
}

// ─────────────────────────────────────────────────────────────
// Send stat to Jog Wheel
// ─────────────────────────────────────────────────────────────
void sendStateToJogWheel() {
    if (!jogWheelKnown) return;

    StatePacket pkt;
    pkt.brightness = state.brightness;
    pkt.colorTemp  = state.colorTemp;
    pkt.lightOn    = state.on ? 1 : 0;

    esp_err_t result = esp_now_send(
        jogWheelMAC, (uint8_t *)&pkt, sizeof(pkt));

    if (result == ESP_OK) {
        Serial.printf("[ESP-NOW] State sent to jog wheel: "
            "bright=%d temp=%d on=%d\n",
            pkt.brightness, pkt.colorTemp, pkt.lightOn);
    } else {
        Serial.printf("[ESP-NOW] Failed to send state: %s\n",
            esp_err_to_name(result));
    }
}

// ─────────────────────────────────────────────────────────────
// ESP-NOW: Incoming packet from jog wheel
// ─────────────────────────────────────────────────────────────
void onESPNowReceive(const esp_now_recv_info_t *info,
                     const uint8_t *data, int len) {

    // Accept both JogPacket and BatteryPacket sizes
    if (len != sizeof(JogPacket) && len != sizeof(BatteryPacket)) {
        Serial.printf("[ESP-NOW] Bad packet size: %d\n", len);
        return;
    }

    // Read command byte first to route correctly
    uint8_t command = data[0];

    // Register sender as peer regardless of packet type
    if (len == sizeof(JogPacket)) {
        JogPacket pkt;
        memcpy(&pkt, data, sizeof(pkt));
        registerJogWheelPeer(pkt.senderMAC);
    } else if (len == sizeof(BatteryPacket)) {
        BatteryPacket pkt;
        memcpy(&pkt, data, sizeof(pkt));
        registerJogWheelPeer(pkt.senderMAC);
    }

    if (command == 2) {
        Serial.println("[ESP-NOW] State request — replying");
        pendingStateSync = true;
        return;
    }

    if (command == 3) {
        BatteryPacket bpkt;
        memcpy(&bpkt, data, sizeof(bpkt));
        jogBatteryPercent   = bpkt.percent;
        jogBatteryMV        = bpkt.millivolts;
        batteryDataReceived = true;
        Serial.printf("[BATT] Received: %d%%  %.3fV\n",
            jogBatteryPercent, jogBatteryMV / 1000.0f);
        publishBatteryState();
        return;
    }

    // Command 0 or 1 — normal light control
    JogPacket pkt;
    memcpy(&pkt, data, sizeof(pkt));
    state.on         = pkt.lightOn != 0;
    state.brightness = pkt.brightness;
    state.colorTemp  = constrain(pkt.colorTemp, CCT_MIN_K, CCT_MAX_K);
    applyCCT();
    stateChanged = true;
}

// ─────────────────────────────────────────────────────────────
// WiFi connection
// ─────────────────────────────────────────────────────────────
void connectWiFi() {
    if (WiFi.isConnected()) return;

    Serial.printf("[WiFi] Connecting to %s...\n", WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASS);

    uint8_t attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 40) {
        delay(500);
        Serial.print(".");
        attempts++;
    }

    if (WiFi.isConnected()) {
        Serial.printf("\n[WiFi] Connected! IP: %s  Channel: %d\n",
            WiFi.localIP().toString().c_str(),
            WiFi.channel());
        Serial.printf("[WiFi] MAC Address: %s\n",
            WiFi.macAddress().c_str());
    } else {
        Serial.println("\n[WiFi] Connection failed — will retry");
    }
}

// ─────────────────────────────────────────────────────────────
// MQTT connection + subscriptions
// ─────────────────────────────────────────────────────────────
void connectMQTT() {
    if (mqtt.connected()) return;

    Serial.printf("[MQTT] Connecting to %s:%d...\n", MQTT_HOST, MQTT_PORT);

    // Will message marks device offline if connection drops
    bool ok = mqtt.connect(
        MQTT_CLIENT_ID,
        MQTT_USER,
        MQTT_PASSWORD,
        TOPIC_AVAIL,     // LWT topic
        1,               // LWT QoS
        true,            // LWT retain
        "offline"        // LWT payload
    );

    if (ok) {
        Serial.println("[MQTT] Connected");
        mqtt.publish(TOPIC_AVAIL, "online", true);
        mqtt.subscribe(TOPIC_COMMAND);
        publishDiscovery();
        publishBatteryDiscovery();  // ← Add this
        publishState();
    } else {
        Serial.printf("[MQTT] Failed, rc=%d\n", mqtt.state());
    }
}

// ─────────────────────────────────────────────────────────────
// SETUP
// ─────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println("\n[LIGHT CTRL] Starting...");

    // PWM setup — new API for Arduino-ESP32 3.x
    ledcAttach(PIN_COOL_WHITE, PWM_FREQ, PWM_BITS);
    ledcAttach(PIN_WARM_WHITE, PWM_FREQ, PWM_BITS);

    // Start with lights off until state loads
    ledcWrite(PIN_COOL_WHITE, 0);
    ledcWrite(PIN_WARM_WHITE, 0);

    loadState();

    // WiFi must be in STA mode for both WiFi and ESP-NOW to coexist
    WiFi.mode(WIFI_STA);
    connectWiFi();

    // Init ESP-NOW AFTER WiFi connects (shares same radio)
    if (esp_now_init() != ESP_OK) {
        Serial.println("[ESP-NOW] Init failed!");
    } else {
        esp_now_register_recv_cb(onESPNowReceive);
        Serial.println("[ESP-NOW] Receiver ready");
        Serial.printf("[ESP-NOW] Jog wheel must use channel %d\n",
            WiFi.channel());
    }

    mqtt.setServer(MQTT_HOST, MQTT_PORT);
    mqtt.setCallback(onMqttMessage);
    mqtt.setBufferSize(1200);
    mqtt.setKeepAlive(30);

    connectMQTT();

    applyCCT();
    Serial.println("[LIGHT CTRL] Ready");
}

// ─────────────────────────────────────────────────────────────
// LOOP
// ─────────────────────────────────────────────────────────────
void loop() {
    // Maintain WiFi
    if (!WiFi.isConnected()) {
        connectWiFi();
        delay(1000);
        return;
    }

    // Maintain MQTT
    if (!mqtt.connected()) {
        connectMQTT();
        delay(500);
        return;
    }

    mqtt.loop();

    // Publish state updates triggered by ESP-NOW (done outside ISR)
    if (stateChanged) {
        stateChanged = false;
        saveState();
        publishState();
    }

    // Send state to jog wheel outside of ESP-NOW callback
    if (pendingStateSync) {
        pendingStateSync = false;
        sendStateToJogWheel();  // ← Add this
    }

    delay(10);
}