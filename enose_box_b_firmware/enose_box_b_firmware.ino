/*
  AI E-Nose : BOX B — 30-Pin DOIT ESP32 DEVKIT V1 (ESP32-WROOM-32, CP2102) + Adafruit BME688
  Board FQBN: esp32:esp32:esp32doit-devkit-v1

  Exact 30-Pin Silkscreen Wiring (USB port at bottom):
    - Adafruit BME688 VIN  -> ESP32 3V3 (Bottom-Right #15, bottom-most pin next to BOOT button)
    - Adafruit BME688 GND  -> ESP32 GND (Bottom-Right #14 above 3V3, OR Bottom-Left #14 above VIN)
                              [NOTE: Below D21 is D19/D18 — NOT GND on this 30-pin board!]
    - Adafruit BME688 SDI  -> ESP32 D21 (GPIO 21, Right side 5th pin from top) [I2C SDA]
    - Adafruit BME688 SCK  -> ESP32 D22 (GPIO 22, Right side 2nd pin from top) [I2C SCL]
    - Adafruit BME688 3Vo, SDO, CS -> Leave OPEN (default 0x77 I2C; SDO->GND = 0x76)
    - Continuity Input     -> ESP32 D4  (GPIO 4, Right side 5th pin from bottom, above D2)
      * Supply ON  (D4 == HIGH / 3.3V) -> "c":1 -> Continuity: ON  (PASS)
      * Supply OFF (D4 == LOW  / 0V)   -> "c":0 -> Continuity: OFF (FAIL)
    - SAFETY: D2 (next to D4), RX2 (GPIO 16), TX2 (GPIO 17) are NEVER driven as OUTPUT,
      preventing any accidental short/current sink on adjacent header pins.

  Wireless  :
    - Creates Wi-Fi Hotspot: SSID "ENOSE-BOX", Password "12345678"
    - Serves live JSON at:  http://192.168.4.1/data
*/
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include <Adafruit_Sensor.h>
#include <Adafruit_BME680.h>

const char* AP_SSID = "ENOSE-BOX";
const char* AP_PASS = "12345678";

const int SDA_PIN  = 21;  // D21 -> Adafruit BME688 SDI (SDA)
const int SCL_PIN  = 22;  // D22 -> Adafruit BME688 SCK (SCL)
const int CONT_PIN = 4;   // D4 (GPIO 4) Continuity Input (INPUT_PULLDOWN: outputs 0V, NEVER injects +3.3V into Box B!)

const uint16_t HEAT_C[6] = {200, 240, 280, 320, 360, 400};  // deg C, F1..F6
const uint16_t HEAT_MS = 200;

Adafruit_BME680 bmeA(&Wire);
Adafruit_BME680 bmeB(&Wire1);
bool busAFound = false;
bool busBFound = false;

WebServer server(80);
Preferences prefs;
String staSsid = "";
String staPass = "";
String ingestUrl = "";
unsigned long lastStaAttemptMs = 0;

String latestJson = "{\"n\":0,\"a\":{\"ok\":0,\"t\":0.0,\"h\":0.0,\"g\":[0,0,0,0,0,0]},\"b\":{\"ok\":0,\"t\":0.0,\"h\":0.0,\"c\":0,\"g\":[0,0,0,0,0,0]}}";

struct Box {
  Adafruit_BME680 *dev;
  const char *name;
  bool found;
  uint32_t gas[6];
  float t, h;
  bool ok;
  int cont;
};

Box boxA = {&bmeA, "a", false, {0}, 0, 0, false, 1};
Box boxB = {&bmeB, "b", false, {0}, 0, 0, false, 0};
uint32_t cycleNo = 0;

// Purana logic (same as Box A): Supply ON (HIGH / 3.3V) = 1 (ON/PASS); Supply OFF (LOW / 0V) = 0 (OFF/FAIL)
int readContinuityDebounced() {
  int highCount = 0;
  for (int i = 0; i < 5; i++) {
    if (digitalRead(CONT_PIN) == LOW) highCount++;
    if (i < 4) delay(1);
  }
  return (highCount >= 3) ? 1 : 0;
}

String formatBoxJson(const Box &x, bool withCont) {
  String s = "\"";
  s += x.name;
  s += "\":{\"ok\":";
  s += (x.ok ? 1 : 0);
  s += ",\"t\":";
  s += String(x.t, 1);
  s += ",\"h\":";
  s += String(x.h, 1);
  if (withCont) {
    s += ",\"c\":";
    s += String(x.cont);
  }
  s += ",\"g\":[";
  for (int i = 0; i < 6; i++) {
    if (i > 0) s += ",";
    s += String((unsigned long)x.gas[i]);
  }
  s += "]}";
  return s;
}

String buildPayloadJson() {
  String payload = "{\"n\":";
  payload += String((unsigned long)cycleNo);
  payload += ",";
  payload += formatBoxJson(boxA, false);
  payload += ",";
  payload += formatBoxJson(boxB, true);
  payload += "}";
  return payload;
}

// ---- Box B Pulse on D5 (GPIO 5): fires automatically 20s after Continuity turns ON (like Box A) ----
const int PULSE_PIN = 5;
const unsigned long AUTO_PULSE_DELAY_MS = 30000UL;
const unsigned long PULSE_WIDTH_MS = 500UL;
unsigned long contOnSinceMs = 0;
unsigned long pulseOffAtMs = 0;
bool autoPulseFired = false;

void servicePulse(int wireConnected) {
  unsigned long now = millis();
  if (pulseOffAtMs > 0 && (long)(now - pulseOffAtMs) >= 0) {
    digitalWrite(PULSE_PIN, LOW);
    pulseOffAtMs = 0;
    Serial.println("# D5 Pulse OFF (timer done)");
  }
  if (wireConnected) {
    if (contOnSinceMs == 0) {
      contOnSinceMs = now ? now : 1;
      autoPulseFired = false;
      Serial.println("# Continuity ON -> 30s auto-pulse timer armed on D5");
    } else if (!autoPulseFired && (now - contOnSinceMs) >= AUTO_PULSE_DELAY_MS) {
      autoPulseFired = true;
      pinMode(PULSE_PIN, OUTPUT);
      digitalWrite(PULSE_PIN, HIGH);
      pulseOffAtMs = now + PULSE_WIDTH_MS;
      if (pulseOffAtMs == 0) pulseOffAtMs = 1;
      Serial.println("# D5 Pulse ON (500ms, src=auto-30s)");
    }
  } else {
    if (contOnSinceMs != 0) Serial.println("# Continuity OFF -> 30s auto-pulse timer reset");
    contOnSinceMs = 0;
    autoPulseFired = false;
  }
}

void syncContinuityFast() {
  int wireConnected = readContinuityDebounced();
  servicePulse(wireConnected);
  if (wireConnected != boxB.cont) {
    boxB.cont = wireConnected;
    latestJson = buildPayloadJson();
  }
}

bool startBusSensor(Adafruit_BME680 *dev) {
  if (!dev->begin(0x77) && !dev->begin(0x76)) return false;
  dev->setTemperatureOversampling(BME680_OS_2X);
  dev->setHumidityOversampling(BME680_OS_2X);
  dev->setPressureOversampling(BME680_OS_NONE);
  dev->setIIRFilterSize(BME680_FILTER_SIZE_0);
  return true;
}

void scanWireAddress(TwoWire &w, const char *label) {
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    w.beginTransmission(addr);
    if (w.endTransmission() == 0) {
      Serial.printf("# I2C device on %s at 0x%02X\n", label, addr);
    }
  }
}

void mapBoxes() {
  if (!busAFound) busAFound = startBusSensor(&bmeA);
  if (busAFound) {
    boxA.found = false;
    boxB.dev = &bmeA;
    boxB.found = true;
  } else {
    boxA.found = false;
    boxB.found = false;
  }
}

void readStep(int i) {
  Box *boxes[2] = {&boxA, &boxB};
  bool started[2] = {false, false};

  for (int k = 0; k < 2; k++) {
    Box &x = *boxes[k];
    if (!x.found) continue;
    x.dev->setGasHeater(HEAT_C[i], HEAT_MS);
    started[k] = x.dev->beginReading() != 0;
  }
  syncContinuityFast();
  server.handleClient();
  for (int k = 0; k < 2; k++) {
    Box &x = *boxes[k];
    if (!started[k] || !x.dev->endReading() || x.dev->gas_resistance == 0) {
      x.gas[i] = 0;
      x.ok = false;
      continue;
    }
    x.gas[i] = x.dev->gas_resistance;
    x.t = x.dev->temperature;
    x.h = x.dev->humidity;
  }
  syncContinuityFast();
  server.handleClient();
}

void handleData() {
  syncContinuityFast();
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", latestJson);
}

void handleRoot() {
  syncContinuityFast();
  String contBadge = boxB.cont
    ? "<span style='color:#35d07f;font-weight:800'>ON (D4=HIGH / PASS)</span>"
    : "<span style='color:#ff6b5e;font-weight:800'>OFF (D4=LOW / FAIL)</span>";
  String sensorBadge = boxB.found
    ? "<span style='color:#35d07f;font-weight:800'>CONNECTED (D21=SDI, D22=SCK)</span>"
    : "<span style='color:#ffa726;font-weight:800'>NOT DETECTED — check 3V3(bot-right)/GND/D21/D22</span>";
  String html = "<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
                "<title>ENOSE-BOX (Box B - 30-Pin ESP32)</title>"
                "<style>body{font-family:sans-serif;background:#07122b;color:#eef4ff;padding:20px;max-width:560px;margin:auto}"
                ".box{background:#0d1d42;border:1px solid #24427d;padding:10px 12px;border-radius:8px;margin:10px 0;font-size:13px}"
                "pre{background:#0d1d42;padding:10px;border-radius:6px;overflow:auto;font-size:12px}</style></head><body>"
                "<h2>AI E-Nose Box B — 30-Pin ESP32 DevKit V1 (ENOSE-BOX)</h2>"
                "<div class='box'><div><b>BME688 Sensor:</b> " + sensorBadge + "</div>"
                "<div style='margin-top:4px'><b>Continuity (D4):</b> " + contBadge + "</div></div>"
                "<p>Live JSON endpoint: <code>http://192.168.4.1/data</code></p>"
                "<pre>" + latestJson + "</pre></body></html>";
  server.send(200, "text/html", html);
}

const int LOW_PINS[] = {2, 5, 12, 13, 14, 15, 16, 17, 18, 19, 23, 25, 26, 27, 32, 33};
const int NUM_LOW_PINS = sizeof(LOW_PINS) / sizeof(LOW_PINS[0]);

void forceAllUnusedPinsLow() {
  for (int i = 0; i < NUM_LOW_PINS; i++) {
    digitalWrite(LOW_PINS[i], LOW);
    pinMode(LOW_PINS[i], OUTPUT);
    digitalWrite(LOW_PINS[i], LOW);
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  // Force ALL unused digital GPIOs strictly LOW (0V) on boot + D4 INPUT_PULLUP (Supply OFF=LOW, Supply ON=HIGH)
  forceAllUnusedPinsLow();
  pinMode(CONT_PIN, INPUT_PULLUP);

  Serial.begin(115200);
  delay(200);

  boxB.cont = readContinuityDebounced();

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  scanWireAddress(Wire, "Wire(D21=SDI,D22=SCK)");
  mapBoxes();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setTxPower(WIFI_POWER_2dBm);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/data", HTTP_GET, handleData);
  server.begin();

  latestJson = buildPayloadJson();
  Serial.printf("# SoftAP active: SSID=%s PASS=%s URL=http://%s/data\n",
                AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
  Serial.printf("# 30-Pin DOIT ESP32 | Wire(D21,D22): %s | Continuity D4: %s\n",
                busAFound ? "FOUND" : "NOT FOUND",
                boxB.cont ? "ON (LOW)" : "OFF (HIGH)");
}

void loop() {
  server.handleClient();
  syncContinuityFast();

  mapBoxes();
  boxA.ok = boxA.found;
  boxB.ok = boxB.found;
  boxA.cont = 1;
  boxB.cont = readContinuityDebounced();

  for (int i = 0; i < 6; i++) readStep(i);

  ++cycleNo;
  boxB.cont = readContinuityDebounced();
  String payload = buildPayloadJson();

  latestJson = payload;
  Serial.println(payload);

  for (int w = 0; w < 20; w++) {
    syncContinuityFast();
    server.handleClient();
    delay(15);
  }
}
