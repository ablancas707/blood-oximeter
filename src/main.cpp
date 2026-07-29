/*
 * Optical Pulse Oximeter — ESP32-C3 + MAX30102
 * ============================================
 * Measures heart rate and blood-oxygen saturation via photoplethysmography.
 * Results are shown on an SSD1306 OLED and served over Wi-Fi.
 *
 * Hardware (both peripherals share one I2C bus):
 *   MAX30102  VIN -> 3V3 | GND -> GND | SCL -> GPIO 6 | SDA -> GPIO 7  (addr 0x57)
 *   SSD1306   VCC -> 3V3 | GND -> GND | SCL -> GPIO 6 | SDA -> GPIO 7  (addr 0x3C)
 *
 * Dependencies (platformio.ini):
 *   sparkfun/SparkFun MAX3010x Pulse and Proximity Sensor Library@^1.1.2
 *   adafruit/Adafruit SSD1306@^2.5.13
 *   adafruit/Adafruit GFX Library@^1.11.11
 *
 * Not a medical device.
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"

// ---------------------------------------------------------------- config ---

const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

#define DEBUG_SERIAL 0          // 1 = print per-sample diagnostics

#define I2C_SCL 6
#define I2C_SDA 7

#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_ADDR     0x3C

// The Maxim algorithm expects a 100-sample window. With sampleRate 100 Hz and
// sampleAverage 4, the effective output rate is 25 Hz, so the window spans 4 s
// and advancing by 25 samples refreshes the reading roughly once per second.
#define WINDOW_SIZE   100
#define WINDOW_STRIDE 25

// Finger detection uses two thresholds rather than one. A single threshold
// chatters when the IR reading hovers near it; separate assert/release levels
// mean the state only changes on a decisive crossing.
#define FINGER_ON_THRESH  50000
#define FINGER_OFF_THRESH 30000

// Physiological bounds. The library's validHeartRate flag is not reliable on
// its own — it has reported "valid" for readings of 23 and 250 BPM — so
// readings are gated on plausibility before entering the filter.
#define BPM_MIN 40
#define BPM_MAX 180

#define MEDIAN_WINDOW    5      // samples fed to the median filter
#define STABILITY_SPREAD 15     // BPM tolerance for the quality indicator

// ----------------------------------------------------------------- state ---

MAX30105         sensor;
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
WebServer        server(80);

uint32_t irBuffer[WINDOW_SIZE];
uint32_t redBuffer[WINDOW_SIZE];

int32_t spo2 = 0;       int8_t validSpO2 = 0;
int32_t heartRate = 0;  int8_t validHeartRate = 0;

int32_t medianWindow[MEDIAN_WINDOW] = {0};
int     sampleCount = 0;

int  displayBPM = 0, displaySpO2 = 0;
bool fingerPresent = false, readingValid = false, readingStable = false;

// ------------------------------------------------------------- filtering ---

static bool plausible(int32_t bpm) { return bpm >= BPM_MIN && bpm <= BPM_MAX; }

static int32_t medianOf(const int32_t* src, int n) {
    int32_t tmp[MEDIAN_WINDOW];
    for (int i = 0; i < n; i++) tmp[i] = src[i];
    for (int i = 1; i < n; i++) {                 // insertion sort
        int32_t key = tmp[i];
        int j = i - 1;
        while (j >= 0 && tmp[j] > key) { tmp[j + 1] = tmp[j]; j--; }
        tmp[j + 1] = key;
    }
    return tmp[n / 2];
}

/*
 * Accepts a raw heart-rate estimate and decides whether a trustworthy value
 * is available for display.
 *
 * Implausible values are discarded outright rather than averaged in. Once the
 * window is full, the reported value is its median, which is unaffected by a
 * minority of outliers — unlike a mean, a single spurious 214 BPM reading
 * cannot drag the result.
 *
 * Window agreement is tracked separately as a quality indicator. It annotates
 * the reading rather than suppressing it, so the display stays responsive
 * while still signalling confidence.
 */
static bool updateReading(int32_t rawBPM) {
    if (!plausible(rawBPM)) return readingValid;   // discard; hold prior state

    medianWindow[sampleCount % MEDIAN_WINDOW] = rawBPM;
    sampleCount++;
    if (sampleCount < MEDIAN_WINDOW) return false;

    displayBPM = medianOf(medianWindow, MEDIAN_WINDOW);

    int agree = 0;
    for (int i = 0; i < MEDIAN_WINDOW; i++)
        if (abs(medianWindow[i] - displayBPM) <= STABILITY_SPREAD) agree++;
    readingStable = (agree >= 3);

    return true;
}

// --------------------------------------------------------------- display ---

static void renderOLED() {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);

    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("Pulse Oximeter");
    display.drawLine(0, 10, SCREEN_WIDTH - 1, 10, SSD1306_WHITE);

    if (!fingerPresent) {
        display.setCursor(10, 28); display.println("Place finger");
        display.setCursor(20, 40); display.println("gently...");
    } else if (!readingValid) {
        display.setCursor(15, 28); display.println("Acquiring...");
        display.setCursor(20, 40); display.println("hold still");
    } else {
        display.setCursor(0, 16);  display.print("BPM");
        display.setTextSize(3);
        display.setCursor(0, 26);  display.print(displayBPM);

        display.setTextSize(1);    // '.' = stable, '~' = still settling
        display.setCursor(58, 34); display.print(readingStable ? "." : "~");

        display.setCursor(75, 16); display.print("SpO2");
        display.setTextSize(2);
        display.setCursor(75, 30); display.print(displaySpO2); display.print("%");
    }
    display.display();
}

static String buildPage() {
    String html =
      "<!DOCTYPE html><html><head><meta charset='utf-8'>"
      "<meta name='viewport' content='width=device-width,initial-scale=1'>"
      "<meta http-equiv='refresh' content='1'>"
      "<title>Pulse Oximeter</title><style>"
      "body{font-family:system-ui;background:#0f1117;color:#e6e6e6;display:flex;"
      "flex-direction:column;align-items:center;padding:40px 20px}"
      "h1{font-weight:500;font-size:20px;color:#9aa0aa}"
      ".card{background:#1a1d27;border-radius:16px;padding:24px 40px;margin:8px;"
      "text-align:center;border:1px solid #2a2e3a}"
      ".label{font-size:13px;color:#6b7280;letter-spacing:1px}"
      ".value{font-size:52px;font-weight:600;margin-top:6px}"
      ".bpm{color:#ef4444}.spo2{color:#3b82f6}"
      ".warn{color:#f59e0b;font-size:14px;margin-top:16px}"
      "</style></head><body><h1>Optical Pulse Oximeter (PPG)</h1>";

    if (fingerPresent && readingValid) {
        html += "<div class='card'><div class='label'>HEART RATE</div>"
                "<div class='value bpm'>" + String(displayBPM) + "</div>"
                "<div class='label'>BPM</div></div>"
                "<div class='card'><div class='label'>BLOOD OXYGEN</div>"
                "<div class='value spo2'>" + String(displaySpO2) + "%</div>"
                "<div class='label'>SpO2</div></div>";
    } else if (fingerPresent) {
        html += "<div class='warn'>Acquiring signal, hold still...</div>";
    } else {
        html += "<div class='warn'>Place a fingertip gently on the sensor...</div>";
    }
    return html + "</body></html>";
}

// ----------------------------------------------------------------- setup ---

static void fillWindow(int from) {
    for (int i = from; i < WINDOW_SIZE; i++) {
        while (!sensor.available()) { sensor.check(); server.handleClient(); }
        redBuffer[i] = sensor.getRed();
        irBuffer[i]  = sensor.getIR();
        sensor.nextSample();
    }
}



void setup() {
    Serial.begin(115200);
    delay(2000);
    Serial.println("\nOptical Pulse Oximeter");

    Wire.begin(I2C_SDA, I2C_SCL);

    if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        Serial.println("OLED not found at 0x3C — check wiring.");
    }

    if (!sensor.begin(Wire, I2C_SPEED_FAST)) {
        Serial.println("MAX30102 not found — check wiring.");
        while (true) delay(1000);
    }

    /*
     * LED drive current is tuned to keep the DC baseline near mid-scale.
     * The pulsatile component of a PPG signal is only 1-2% of the DC level,
     * so headroom matters: at 0x2F the IR reading sat near 220k of the 18-bit
     * full scale (262143), clipping the AC swing and degrading heart-rate
     * output to noise. At 0x1A it fell to ~50k and grazed the finger-detect
     * threshold. 0x24 places it around 90-150k, or 35-55% of full scale.
     */
    sensor.setup(/*ledBrightness*/ 0x24, /*sampleAverage*/ 4, /*ledMode*/ 2,
                 /*sampleRate*/ 100, /*pulseWidth*/ 411, /*adcRange*/ 4096);

    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(500);

    if (WiFi.status() == WL_CONNECTED) {
        Serial.print("Dashboard: http://");
        Serial.println(WiFi.localIP());
    } else {
        Serial.println("Wi-Fi unavailable — serial and OLED only.");
    }

    server.on("/", []() { server.send(200, "text/html", buildPage()); });
    server.begin();

    fillWindow(0);
    maxim_heart_rate_and_oxygen_saturation(irBuffer, WINDOW_SIZE, redBuffer,
        &spo2, &validSpO2, &heartRate, &validHeartRate);
}

// ------------------------------------------------------------------ loop ---

void loop() {
    // Slide the window forward: retain the newest samples, acquire the rest.
    for (int i = WINDOW_STRIDE; i < WINDOW_SIZE; i++) {
        redBuffer[i - WINDOW_STRIDE] = redBuffer[i];
        irBuffer[i  - WINDOW_STRIDE] = irBuffer[i];
    }
    fillWindow(WINDOW_SIZE - WINDOW_STRIDE);

    maxim_heart_rate_and_oxygen_saturation(irBuffer, WINDOW_SIZE, redBuffer,
        &spo2, &validSpO2, &heartRate, &validHeartRate);

    uint32_t ir = irBuffer[WINDOW_SIZE - 1];
    if (!fingerPresent && ir > FINGER_ON_THRESH)       fingerPresent = true;
    else if (fingerPresent && ir < FINGER_OFF_THRESH)  fingerPresent = false;

#if DEBUG_SERIAL
    Serial.printf("IR=%lu finger=%d HR=%ld(%d) SpO2=%ld(%d)\n",
                  (unsigned long)ir, fingerPresent,
                  (long)heartRate, validHeartRate, (long)spo2, validSpO2);
#endif

    if (fingerPresent) {
        if (validHeartRate) readingValid = updateReading(heartRate);
        if (readingValid && validSpO2 && spo2 > 70 && spo2 <= 100) {
            displaySpO2 = spo2;
        }
    } else {
        readingValid = readingStable = false;
        sampleCount = 0;
        displaySpO2 = 0;
    }

    renderOLED();
    server.handleClient();
}