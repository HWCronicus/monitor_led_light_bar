// =============================================================
// JOG WHEEL CONTROLLER
// ESP32-C3 | Battery Powered | ESP-NOW Transmitter
// Pins: CLK=GPIO2, DT=GPIO3, SW=GPIO4, LED_RING=GPIO1
// =============================================================

#include <Arduino.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFi.h>
#include <Adafruit_NeoPixel.h>
#include <esp_sleep.h>
#include <driver/gpio.h>

// ── Pin Definitions ──────────────────────────────────────────
#define PIN_ENC_CLK   2
#define PIN_ENC_DT    3
#define PIN_ENC_SW    4
#define PIN_LED_RING  7
#define PIN_BATTERY_ADC     0         // GPIO0 via voltage divider
#define LED_COUNT     24

// ── Timing Constants ─────────────────────────────────────────
#define LONG_PRESS_MS     1500UL
#define SLEEP_TIMEOUT_MS  6000UL
#define DEBOUNCE_MS       30UL
#define SEND_INTERVAL_MS  25UL   // Throttle ESP-NOW sends
#define ANIM_STEP_MS      20UL   // LED animation tick

// ── Battery Monitoring ───────────────────────────────────────
#define R1_KOHM             47.0f    // Resistor R1 in kΩ
#define R2_KOHM             100.0f    // Resistor R2 in kΩ
#define BATT_FULL_V         4.20f     // 18650 full voltage
#define BATT_EMPTY_V        3.00f     // 18650 empty voltage
#define BATT_READ_INTERVAL  30000UL   // Read every 30 seconds
#define BATT_SAMPLES        64        // Samples to average per reading
#define ADC_REF_MV          3300.0f   // ADC reference in millivolts
#define BATT_VOLTAGE_OFFSET 0.195f
#define BATT_SLEEP_REPORT_US  (3ULL * 60 * 60 * 1000000) // 3 Hours

uint8_t  batteryPercent   = 0;
float    batteryVoltage   = 0.0f;
uint32_t lastBatteryRead  = 0;

// ── ESP-NOW Channel ──────────────────────────────────────────
// IMPORTANT: Set this to match your WiFi router channel.
#define ESPNOW_WIFI_CHANNEL  2

// ── Light Controller MAC Address ─────────────────────────────
uint8_t lightMAC[] = {0x48, 0x9D, 0x31, 0xC7, 0x2B, 0xB4};

// ── Shared Data Packets ──
typedef struct __attribute__((packed)) {
    uint8_t  command;     // 0 = value update, 1 = power toggle
    uint8_t  brightness;  // 0–255
    uint16_t colorTemp;   // 2700–6500 K
    uint8_t  lightOn;     // 0 = off, 1 = on
    uint8_t  senderMAC[6]; // So light controller can reply
} JogPacket;

typedef struct __attribute__((packed)) {
    uint8_t  brightness;
    uint16_t colorTemp;
    uint8_t  lightOn;
} StatePacket;

typedef struct __attribute__((packed)) {
    uint8_t  command;       // 3 = battery update
    uint8_t  percent;       // 0–100
    uint16_t millivolts;    // Raw millivolts e.g. 3800
    uint8_t  senderMAC[6];
} BatteryPacket;

// ── Modes ─────────────────────────────────────────────────────
enum Mode { MODE_BRIGHTNESS, MODE_COLORTEMP };

// ── State ─────────────────────────────────────────────────────
Mode     currentMode     = MODE_BRIGHTNESS;
uint8_t  brightness      = 128;
uint16_t colorTemp       = 4600;
bool     lightOn         = true;
bool     pendingSend     = false;
uint8_t  pendingCommand  = 0;
uint32_t modeFlashStart  = 0;
bool     modeFlashing    = false;
bool     stateReceived   = false;

// ── Encoder ──────────────────────────────────────────────────
volatile int32_t encoderCount     = 0;
volatile uint8_t lastEncoded      = 0;
int32_t          lastEncoderCount = 0;

// ── Button ───────────────────────────────────────────────────
bool     lastBtnRaw        = HIGH;
bool     btnState          = HIGH;
bool     lastBtnState      = HIGH;
uint32_t btnPressTime      = 0;
bool     longPressHandled  = false;
uint32_t lastDebounceTime  = 0;

// ── Timers ───────────────────────────────────────────────────
uint32_t lastActivityTime = 0;
uint32_t lastSendTime     = 0;

// ── LED Animation ────────────────────────────────────────────
float    ledAnimCurrent   = 0.0f;  // fractional lit pixels
float    ledAnimTarget    = 0.0f;
uint32_t lastAnimTick     = 0;

Adafruit_NeoPixel ring(LED_COUNT, PIN_LED_RING, NEO_GRB + NEO_KHZ800);

// ─────────────────────────────────────────────────────────────
// Color Temperature → RGB helper
// Maps 2700K (warm amber) to 6500K (cool blue-white)
// ─────────────────────────────────────────────────────────────
uint32_t kelvinToRGB(uint16_t kelvin, uint8_t scaleBrightness = 200) {
    float t = (float)(kelvin - 2700) / (6500.0f - 2700.0f);
    t = constrain(t, 0.0f, 1.0f);

    // Warm: (255, 160, 50)  →  Cool: (180, 215, 255)
    uint8_t r = (uint8_t)(255  - t * 75.0f);
    uint8_t g = (uint8_t)(160  + t * 55.0f);
    uint8_t b = (uint8_t)(50   + t * 205.0f);

    // Scale to ring brightness
    float s = scaleBrightness / 255.0f;
    return ring.Color((uint8_t)(r * s), (uint8_t)(g * s), (uint8_t)(b * s));
}

void flashModeIndicator() {
    modeFlashStart = millis();
    modeFlashing   = true;
}

// ─────────────────────────────────────────────────────────────
// Update LED ring with animated fill
// ledAnimCurrent is updated in animateLEDs()
// ─────────────────────────────────────────────────────────────
void renderLEDRing() {
    ring.clear();

    if (!lightOn) {
        // Pulse a single dim pixel to show the controller is awake
        ring.setPixelColor(0, ring.Color(10, 10, 10));
        ring.show();
        return;
    }

    int    fullPixels = (int)ledAnimCurrent;
    float  partial    = ledAnimCurrent - fullPixels;
    uint32_t color;

    if (currentMode == MODE_BRIGHTNESS) {
        // Soft white in brightness mode
        color = ring.Color(220, 220, 200);
    } else {
        // Color-matched to current temperature
        color = kelvinToRGB(colorTemp);
    }

    // Fill fully lit pixels
    for (int i = 0; i < fullPixels && i < LED_COUNT; i++) {
        ring.setPixelColor(i, color);
    }

    // Partially fade the next pixel for smooth animation
    if (fullPixels < LED_COUNT && partial > 0.01f) {
        uint8_t r = (uint8_t)(((color >> 16) & 0xFF) * partial);
        uint8_t g = (uint8_t)(((color >> 8)  & 0xFF) * partial);
        uint8_t b = (uint8_t)(( color        & 0xFF) * partial);
        ring.setPixelColor(fullPixels, ring.Color(r, g, b));
    }

    // Mode indicator: small marker at position 23 (top of dial)
    // Brightness mode = dim white dot, Color temp = dim colored dot
    if (modeFlashing) {
        uint32_t elapsed = millis() - modeFlashStart;
        //  0–100ms  : flash 1 ON
        // 100–200ms : flash 1 OFF
        // 200–300ms : flash 2 ON
        // 300–400ms : flash 2 OFF → done
        // bool flashOn = (elapsed < 100) || (elapsed >= 200 && elapsed < 300);
        bool flashOn = (elapsed < 100);

        if (elapsed >= 200) {
            modeFlashing = false;
            ledAnimCurrent = 0.0f;
        } else if (flashOn) {
            for (int i = 0; i < LED_COUNT; i++) {
                ring.setPixelColor(i, ring.Color(50, 50, 50));
            }
        } else {
            ring.clear();
        }
    }

    ring.show();
}

// ─────────────────────────────────────────────────────────────
// Smooth animation towards target
// ─────────────────────────────────────────────────────────────
void animateLEDs() {
    if (millis() - lastAnimTick < ANIM_STEP_MS) return;
    lastAnimTick = millis();

    if (fabsf(ledAnimCurrent - ledAnimTarget) < 0.05f) {
        ledAnimCurrent = ledAnimTarget;

        // Don't exit early if a flash is in progress
        if (modeFlashing) {
            renderLEDRing();
        }
        return;
    }

    float speed = 0.8f;
    if (ledAnimTarget > ledAnimCurrent) {
        ledAnimCurrent = min(ledAnimCurrent + speed, ledAnimTarget);
    } else {
        ledAnimCurrent = max(ledAnimCurrent - speed, ledAnimTarget);
    }

    renderLEDRing();
}

// ─────────────────────────────────────────────────────────────
// Recalculate target pixel count from current mode/values
// ─────────────────────────────────────────────────────────────
void refreshLEDTarget() {
    if (!lightOn) {
        ledAnimTarget = 0.0f;
        renderLEDRing();
        return;
    }

    if (currentMode == MODE_BRIGHTNESS) {
        // 1 pixel minimum so dial is never completely empty
        ledAnimTarget = mapf(brightness, 0, 255, 1.0f, (float)LED_COUNT);
    } else {
        ledAnimTarget = mapf(colorTemp, 6500, 2700, 1.0f, (float)LED_COUNT);
    }
}

// Arduino doesn't have mapf — simple float version
float mapf(float x, float in_min, float in_max, float out_min, float out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// ─────────────────────────────────────────────────────────────
// Encoder ISR — quadrature decode
// ─────────────────────────────────────────────────────────────
void IRAM_ATTR encoderISR() {
    uint8_t msb = digitalRead(PIN_ENC_CLK);
    uint8_t lsb = digitalRead(PIN_ENC_DT);
    uint8_t encoded = (msb << 1) | lsb;
    uint8_t sum = (lastEncoded << 2) | encoded;

    if (sum == 0b1101 || sum == 0b0100 ||
        sum == 0b0010 || sum == 0b1011) encoderCount++;

    if (sum == 0b1110 || sum == 0b0111 ||
        sum == 0b0001 || sum == 0b1000) encoderCount--;

    lastEncoded = encoded;
}

// ─────────────────────────────────────────────────────────────
// ESP-NOW send callback
// ─────────────────────────────────────────────────────────────
void onSent(const wifi_tx_info_t *txInfo, esp_now_send_status_t status) {
    if (status != ESP_NOW_SEND_SUCCESS) {
        Serial.println("[ESP-NOW] Send failed");
    }
}

void onESPNowReceive(const esp_now_recv_info_t *info,
                     const uint8_t *data, int len) {
    if (len != sizeof(StatePacket)) {
        Serial.printf("[ESP-NOW] Bad state packet size: %d\n", len);
        return;
    }

    StatePacket pkt;
    memcpy(&pkt, data, sizeof(pkt));

    Serial.printf("[ESP-NOW] State received: bright=%d temp=%d on=%d\n",
        pkt.brightness, pkt.colorTemp, pkt.lightOn);

    brightness = pkt.brightness;
    colorTemp  = (uint16_t)constrain(pkt.colorTemp, 2700, 6500);
    lightOn    = pkt.lightOn != 0;

    // Trigger grow-in animation to new position
    // ledAnimCurrent = 0.0f;
    refreshLEDTarget();

    stateReceived    = true;
    lastActivityTime = millis();
}

void setupESPNow() {
    WiFi.mode(WIFI_STA);
    esp_wifi_set_channel(ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ESP-NOW] Init failed!");
        return;
    }

    esp_now_register_send_cb(onSent);
    esp_now_register_recv_cb(onESPNowReceive);  // ← New

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, lightMAC, 6);
    peer.channel = ESPNOW_WIFI_CHANNEL;
    peer.encrypt = false;

    if (esp_now_add_peer(&peer) != ESP_OK) {
        Serial.println("[ESP-NOW] Failed to add peer — check MAC address!");
    } else {
        Serial.println("[ESP-NOW] Peer added OK");
    }
}

void sendPacket(uint8_t command) {
    JogPacket pkt;
    pkt.command    = command;
    pkt.brightness = brightness;
    pkt.colorTemp  = colorTemp;
    pkt.lightOn    = lightOn ? 1 : 0;

    // Include our own MAC so light controller can reply
    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    memcpy(pkt.senderMAC, mac, 6);

    esp_err_t result = esp_now_send(lightMAC, (uint8_t *)&pkt, sizeof(pkt));
    if (result != ESP_OK) {
        Serial.printf("[ESP-NOW] Send error: %s\n", esp_err_to_name(result));
    }
}

void requestCurrentState() {
    Serial.println("[ESP-NOW] Requesting current state from light controller");
    sendPacket(2);  // Command 2 = state request
}

// ─────────────────────────────────────────────────────────────
// 18650 discharge curve lookup table
// More accurate than a simple linear map
// ─────────────────────────────────────────────────────────────
uint8_t voltageToPercent(float voltage) {
    // Voltage : Percent pairs (descending)
    const float curve[][2] = {
        {4.20f, 100},
        {4.10f, 95},
        {4.00f, 90},
        {3.90f, 80},
        {3.80f, 70},
        {3.70f, 60},
        {3.60f, 50},
        {3.50f, 37},
        {3.40f, 25},
        {3.30f, 15},
        {3.20f, 8},
        {3.10f, 4},
        {3.00f, 0}
    };

    const int count = sizeof(curve) / sizeof(curve[0]);

    if (voltage >= curve[0][0])       return 100;
    if (voltage <= curve[count-1][0]) return 0;

    // Linear interpolate between two nearest points
    for (int i = 0; i < count - 1; i++) {
        if (voltage <= curve[i][0] && voltage > curve[i+1][0]) {
            float t = (voltage - curve[i+1][0])
                    / (curve[i][0] - curve[i+1][0]);
            return (uint8_t)(curve[i+1][1]
                + t * (curve[i][1] - curve[i+1][1]));
        }
    }
    return 0;
}

// ─────────────────────────────────────────────────────────────
// Read and average ADC samples, return actual battery voltage
// ─────────────────────────────────────────────────────────────
float readBatteryVoltage() {
    // Oversample and average
    uint32_t sum = 0;
    for (int i = 0; i < BATT_SAMPLES; i++) {
        sum += analogReadMilliVolts(PIN_BATTERY_ADC);
        delay(2);
    }
    float avgMV = (float)sum / BATT_SAMPLES;

    // ESP32-C3 ADC non-linearity correction
    // Measured error increases toward top of range
    // This polynomial correction improves accuracy significantly
    float correctedMV = avgMV;
    if (avgMV > 2500.0f) {
        correctedMV = avgMV + (avgMV - 2500.0f) * 0.08f;
    }

    // Scale back through voltage divider ratio
    float ratio   = (R1_KOHM + R2_KOHM) / R2_KOHM;
    float battMV  = correctedMV * ratio;
    float battV   = (battMV / 1000.0f) + BATT_VOLTAGE_OFFSET;

    Serial.printf("[BATT] ADC avg: %.1f mV  Corrected: %.1f mV  "
                  "Battery: %.3f V\n", avgMV, correctedMV, battV);

    return battV;
}

// ─────────────────────────────────────────────────────────────
// Take a reading and send to light controller
// ─────────────────────────────────────────────────────────────
void readAndSendBattery() {
    batteryVoltage = readBatteryVoltage();
    batteryPercent = voltageToPercent(batteryVoltage);

    Serial.printf("[BATT] %.3fV  %d%%\n", batteryVoltage, batteryPercent);

    BatteryPacket pkt;
    pkt.command    = 3;
    pkt.percent    = batteryPercent;
    pkt.millivolts = (uint16_t)(batteryVoltage * 1000.0f);

    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    memcpy(pkt.senderMAC, mac, 6);

    esp_err_t result = esp_now_send(
        lightMAC, (uint8_t *)&pkt, sizeof(pkt));

    if (result != ESP_OK) {
        Serial.printf("[BATT] Send error: %s\n", esp_err_to_name(result));
    }
}

// ─────────────────────────────────────────────────────────────
// Light sleep — GPIO wakeup on encoder movement or button press
// State is preserved; ESP-NOW reinitializes automatically
// ─────────────────────────────────────────────────────────────
void enterLightSleep(bool timerWakeEnabled = true) {
    Serial.println("[SLEEP] Entering light sleep...");
    Serial.flush();

    ring.clear();
    ring.show();
    delay(10);

    // GPIO wakeup on encoder movement or button press
    gpio_wakeup_enable((gpio_num_t)PIN_ENC_CLK, GPIO_INTR_LOW_LEVEL);
    gpio_wakeup_enable((gpio_num_t)PIN_ENC_SW,  GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();

    // Timer wakeup for periodic battery reporting
    if (timerWakeEnabled) {
        esp_sleep_enable_timer_wakeup(BATT_SLEEP_REPORT_US);
        Serial.println("[SLEEP] Timer wakeup set for 3 hours");
    }

    esp_light_sleep_start();

    // ── Execution resumes here after any wakeup ──
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();

    if (cause == ESP_SLEEP_WAKEUP_TIMER) {
        // ── Timer wakeup — battery report only ───────────────
        Serial.println("[SLEEP] Timer wakeup — sending battery report");

        // Re-init ESP-NOW just long enough to send
        esp_now_deinit();
        setupESPNow();
        delay(100);

        readAndSendBattery();
        delay(200);  // Give ESP-NOW time to transmit before sleeping again

        Serial.println("[SLEEP] Battery report sent — returning to sleep");
        Serial.flush();

        // Clean up and go straight back to sleep
        esp_now_deinit();
        ring.clear();
        ring.show();

        // Re-enter sleep with timer reset for another 3 hours
        enterLightSleep(true);
        return;
    }

    // ── GPIO wakeup — normal operation ───────────────────────
    Serial.println("[SLEEP] GPIO wakeup — resuming normal operation");

    // Disable timer wakeup now that user is active
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);

    // Re-init ESP-NOW
    esp_now_deinit();
    setupESPNow();

    lastActivityTime = millis();
    ledAnimCurrent   = 0.0f;
    refreshLEDTarget();
    renderLEDRing();

    // Request fresh state from light controller
    delay(100);
    requestCurrentState();
}

// ─────────────────────────────────────────────────────────────
// SETUP
// ─────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println("\n[JOG WHEEL] Starting...");

    pinMode(PIN_ENC_CLK, INPUT_PULLUP);
    pinMode(PIN_ENC_DT,  INPUT_PULLUP);
    pinMode(PIN_ENC_SW,  INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(PIN_ENC_CLK), encoderISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_DT),  encoderISR, CHANGE);

    ring.begin();
    ring.setBrightness(80);
    ring.clear();
    ring.show();

    setupESPNow();

    lastActivityTime = millis();
    lastAnimTick     = millis();

    refreshLEDTarget();
    ledAnimCurrent = 0.0f;

    // Battery ADC setup
    pinMode(PIN_BATTERY_ADC, INPUT);
    analogSetPinAttenuation(PIN_BATTERY_ADC, (adc_attenuation_t)3);
    delay(200);

    // Take initial reading on boot
    readAndSendBattery();
    lastBatteryRead = millis();

    Serial.println("[JOG WHEEL] Ready");

    delay(100);  // Brief delay to let ESP-NOW settle
    requestCurrentState();
}

// ─────────────────────────────────────────────────────────────
// LOOP
// ─────────────────────────────────────────────────────────────
void loop() {
    uint32_t now = millis();

    // ── Encoder Handling ──────────────────────────────────────
    int32_t currentCount = encoderCount;
    if (currentCount != lastEncoderCount) {
        int32_t delta = currentCount - lastEncoderCount;
        lastEncoderCount = currentCount;
        lastActivityTime = now;

        if (currentMode == MODE_BRIGHTNESS) {
            int newBright = (int)brightness + (delta * 2);
            brightness = (uint8_t)constrain(newBright, 0, 255);
        } else {
            int newTemp = (int)colorTemp - (delta * 38);
            colorTemp = (uint16_t)constrain(newTemp, 2700, 6500);
        }

        refreshLEDTarget();
        pendingSend    = true;
        pendingCommand = 0;
    }

    // ── Button Debounce ───────────────────────────────────────
    bool rawBtn = digitalRead(PIN_ENC_SW);
    if (rawBtn != lastBtnRaw) {
        lastDebounceTime = now;
        lastBtnRaw = rawBtn;
    }
    if ((now - lastDebounceTime) > DEBOUNCE_MS) {
        btnState = rawBtn;
    }

    // ── Button Logic ──────────────────────────────────────────
    if (btnState == LOW && lastBtnState == HIGH) {
        // Pressed
        btnPressTime     = now;
        longPressHandled = false;
        lastActivityTime = now;
    }

    if (btnState == LOW && !longPressHandled) {
        if ((now - btnPressTime) >= LONG_PRESS_MS) {
            // ── Long Press: Toggle power ──────────────────────
            lightOn          = !lightOn;
            longPressHandled = true;
            lastActivityTime = now;
            refreshLEDTarget();
            pendingSend    = true;
            pendingCommand = 1;
            Serial.printf("[BTN] Long press — light %s\n", lightOn ? "ON" : "OFF");
        }
    }

    if (btnState == HIGH && lastBtnState == LOW) {
        // Released
        if (!longPressHandled && (now - btnPressTime) < LONG_PRESS_MS) {
            // ── Short Press: Toggle mode ──────────────────────
            currentMode = (currentMode == MODE_BRIGHTNESS)
                ? MODE_COLORTEMP
                : MODE_BRIGHTNESS;
            lastActivityTime = now;
            refreshLEDTarget();
            flashModeIndicator();
            Serial.printf("[BTN] Mode → %s\n",
                currentMode == MODE_BRIGHTNESS ? "BRIGHTNESS" : "COLOR TEMP");
        }
    }
    lastBtnState = btnState;

    // ── Throttled ESP-NOW Send ────────────────────────────────
    if (pendingSend && (now - lastSendTime) >= SEND_INTERVAL_MS) {
        sendPacket(pendingCommand);
        pendingSend  = false;
        lastSendTime = now;
    }

    // ── LED Animation ─────────────────────────────────────────
    animateLEDs();

    // ── Sleep Timeout ─────────────────────────────────────────
    if ((now - lastActivityTime) >= SLEEP_TIMEOUT_MS) {
        enterLightSleep();
    }

    // ── Battery Monitoring ────────────────────────────────────────
    if ((now - lastBatteryRead) >= BATT_READ_INTERVAL) {
        lastBatteryRead = now;
        readAndSendBattery();
        lastActivityTime = now;   // Prevent sleep during ADC read
    }

    delay(5);
}