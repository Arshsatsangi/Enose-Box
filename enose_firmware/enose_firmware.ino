/*
  AI E-Nose : BOX A Controller — 38-Pin NodeMCU ESP-32S
  Features  :
    1. Continuity Check on P4 (GPIO 4, INPUT_PULLUP):
       - Supply OFF (P4 held LOW / 0V) -> "c":0 -> Continuity: OFF (FAIL)
       - Supply ON  (P4 HIGH / 3.3V)   -> "c":1 -> Continuity: ON  (PASS), Blue LED (P2) ON
    2. Reliable Pulse Output on P16 (GPIO 16, 500ms HIGH -> LOW):
       - Autonomous Hardware 30-Second Timer: fires automatically 30s after Continuity turns ON,
         and automatically re-arms every time Continuity turns OFF -> ON!
       - Instant Trigger (<10ms) via USB Serial ("PULSE") or Wi-Fi ("ENOSE-BOX-A" -> /pulse),
         zero blocking I2C retries so pulse works 100% of the time!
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

const char* AP_SSID = "ENOSE-BOX-A";
const char* AP_PASS = "12345678";

const int SDA_PIN   = 21;  // Optional BME688 SDI -> P21
const int SCL_PIN   = 22;  // Optional BME688 SCK -> P22
const int SDA1_PIN  = 25;  // Optional 2nd BME688 SDI -> P25
const int SCL1_PIN  = 26;  // Optional 2nd BME688 SCK -> P26
const int CONT_PIN  = 4;   // Box A Continuity Probe on P4 (GPIO 4, INPUT_PULLUP: HIGH=ON, LOW=OFF)
const int PULSE_PIN = 16;  // Box A Pulse Output on P16 (GPIO 16)
const int LED_PIN   = 2;   // P2 onboard blue LED mirrors Continuity ON/OFF

const unsigned long AUTO_PULSE_DELAY_MS = 30000UL;  // 30-second hardware timer after Continuity ON
const unsigned long DEFAULT_PULSE_MS    = 500UL;    // Solid 500ms pulse width for 100% relay/trigger reliability
const unsigned long PULSE_DEDUP_MS      = 800UL;    // Ignore duplicate burst lines within 800ms

const uint16_t HEAT_C[6] = {200, 240, 280, 320, 360, 400};
const uint16_t HEAT_MS = 200;

Adafruit_BME680 bmeA(&Wire);
Adafruit_BME680 bmeB(&Wire1);
bool busAFound = false;
bool busBFound = false;
unsigned long lastSensorProbeMs = 0;

WebServer server(80);
Preferences prefs;
String staSsid = "";
String staPass = "";
String ingestUrl = "";
unsigned long lastStaAttemptMs = 0;

String latestJson = "{\"n\":0,\"a\":{\"ok\":0,\"t\":0.0,\"h\":0.0,\"c\":0,\"g\":[0,0,0,0,0,0]},\"b\":{\"ok\":0,\"t\":0.0,\"h\":0.0,\"c\":0,\"g\":[0,0,0,0,0,0]}}";

struct Box {
  Adafruit_BME680 *dev;
  const char *name;
  bool found;
  uint32_t gas[6];
  float t, h;
  bool ok;
  int cont;
};

Box boxA = {&bmeA, "a", false, {0}, 0, 0, false, 0};
Box boxB = {&bmeB, "b", false, {0}, 0, 0, false, 0};
uint32_t cycleNo = 0;

unsigned long pulseOffAtMs = 0;
unsigned long lastPulseTriggerMs = 0;
unsigned long contOnSinceMs = 0;
bool autoPulseFired = false;
String serialCmdBuf = "";

int readContinuityDebounced() {
  int highCount = 0;
  for (int i = 0; i < 5; i++) {
    if (digitalRead(CONT_PIN) == HIGH) highCount++;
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
  payload += formatBoxJson(boxA, true);
  payload += ",";
  payload += formatBoxJson(boxB, true);
  payload += "}";
  return payload;
}

void triggerP16Pulse(unsigned long widthMs = DEFAULT_PULSE_MS, const char* src = "cmd") {
  unsigned long now = millis();
  if (lastPulseTriggerMs > 0 && (now - lastPulseTriggerMs) < PULSE_DEDUP_MS && pulseOffAtMs > 0) {
    return;  // Already pulsing from an earlier burst retry
  }
  if (widthMs < 80) widthMs = 80;
  if (widthMs > 1500) widthMs = 1500;
  pinMode(PULSE_PIN, OUTPUT);
  digitalWrite(PULSE_PIN, HIGH);
  lastPulseTriggerMs = now;
  pulseOffAtMs = now + widthMs;
  if (pulseOffAtMs == 0) pulseOffAtMs = 1;
  Serial.printf("# P16 Pulse ON (%lums timer, src=%s)\n", widthMs, src);
}

void servicePulseAndCmd() {
  unsigned long now = millis();
  if (pulseOffAtMs > 0 && (long)(now - pulseOffAtMs) >= 0) {
    digitalWrite(PULSE_PIN, LOW);
    pulseOffAtMs = 0;
    Serial.println("# P16 Pulse OFF (timer done)");
  }
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      serialCmdBuf.trim();
      if (serialCmdBuf.equalsIgnoreCase("PULSE")) {
        autoPulseFired = true;
        triggerP16Pulse(DEFAULT_PULSE_MS, "serial");
      }
      serialCmdBuf = "";
    } else if (serialCmdBuf.length() < 32) {
      serialCmdBuf += c;
    }
  }
}

void handlePulse() {
  unsigned long ms = server.hasArg("ms") ? (unsigned long)server.arg("ms").toInt() : DEFAULT_PULSE_MS;
  autoPulseFired = true;
  triggerP16Pulse(ms, "http");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", "{\"ok\":1,\"pin\":16,\"pulse\":\"sent\",\"ms\":" + String(ms) + "}");
}

void syncContinuityFast() {
  servicePulseAndCmd();
  int wireConnected = readContinuityDebounced();
  digitalWrite(LED_PIN, wireConnected ? HIGH : LOW);

  unsigned long now = millis();
  if (wireConnected) {
    if (contOnSinceMs == 0) {
      contOnSinceMs = now ? now : 1;
      autoPulseFired = false;
      Serial.println("# Continuity ON -> 30s auto-pulse timer armed on P16");
    } else if (!autoPulseFired && (now - contOnSinceMs) >= AUTO_PULSE_DELAY_MS) {
      autoPulseFired = true;
      triggerP16Pulse(DEFAULT_PULSE_MS, "auto-30s");
    }
  } else {
    if (contOnSinceMs != 0) {
      Serial.println("# Continuity OFF -> 30s auto-pulse timer reset");
    }
    contOnSinceMs = 0;
    autoPulseFired = false;
  }

  if (wireConnected != boxB.cont || wireConnected != boxA.cont) {
    boxA.cont = wireConnected;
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

void mapBoxesThrottled(bool force = false) {
  unsigned long now = millis();
  // Never block loop with repeated failed I2C probes while pulse or 30s countdown is running
  if (!force && !busAFound && !busBFound) {
    if (pulseOffAtMs > 0 || (contOnSinceMs > 0 && !autoPulseFired)) return;
    if ((now - lastSensorProbeMs) < 15000UL) return;
  }
  lastSensorProbeMs = now;
  if (!busAFound) busAFound = startBusSensor(&bmeA);
  if (!busBFound) busBFound = startBusSensor(&bmeB);

  if (busAFound && busBFound) {
    boxA.dev = &bmeA;
    boxA.found = true;
    boxB.dev = &bmeB;
    boxB.found = true;
  } else if (busAFound) {
    boxA.found = false;
    boxB.dev = &bmeA;
    boxB.found = true;
  } else if (busBFound) {
    boxA.found = false;
    boxB.dev = &bmeB;
    boxB.found = true;
  } else {
    boxA.found = false;
    boxB.found = false;
  }
}

void readStep(int i) {
  if (!boxA.found && !boxB.found) return;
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
  String contBadge = boxA.cont
    ? "<span style='color:#35d07f;font-weight:800'>ON (P4=HIGH / PASS)</span>"
    : "<span style='color:#ff6b5e;font-weight:800'>OFF (P4=LOW / FAIL)</span>";
  String html = "<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
                "<title>ENOSE-BOX-A (Box A)</title>"
                "<style>body{font-family:sans-serif;background:#07122b;color:#eef4ff;padding:20px;max-width:560px;margin:auto}"
                "button{background:#35d07f;color:#07122b;border:0;padding:10px 16px;border-radius:6px;font-weight:700;cursor:pointer}"
                ".box{background:#0d1d42;border:1px solid #24427d;padding:10px 12px;border-radius:8px;margin:10px 0;font-size:13px}"
                "pre{background:#0d1d42;padding:10px;border-radius:6px;overflow:auto;font-size:12px}</style></head><body>"
                "<h2>AI E-Nose Box A Controller (ENOSE-BOX-A)</h2>"
                "<div class='box'><div><b>Continuity (P4):</b> " + contBadge + "</div>"
                "<div style='margin-top:4px'><b>Pulse Pin:</b> P16 (500ms, Auto 30s + Instant Trigger)</div></div>"
                "<form method='POST' action='/pulse'><button type='submit'>Fire P16 Pulse Now (500ms)</button></form>"
                "<pre>" + latestJson + "</pre></body></html>";
  server.send(200, "text/html", html);
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(250);

  pinMode(PULSE_PIN, OUTPUT);
  digitalWrite(PULSE_PIN, LOW);
  pinMode(CONT_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);

  int initCont = readContinuityDebounced();
  boxA.cont = initCont;
  boxB.cont = initCont;
  digitalWrite(LED_PIN, initCont ? HIGH : LOW);
  if (initCont) {
    contOnSinceMs = millis() ? millis() : 1;
    autoPulseFired = false;
  }

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire1.begin(SDA1_PIN, SCL1_PIN);
  Wire1.setClock(100000);
  mapBoxesThrottled(true);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setTxPower(WIFI_POWER_11dBm);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/data", HTTP_GET, handleData);
  server.on("/pulse", HTTP_GET, handlePulse);
  server.on("/pulse", HTTP_POST, handlePulse);
  server.begin();

  latestJson = buildPayloadJson();
  Serial.printf("# SoftAP active: SSID=%s PASS=%s URL=http://%s/data\n",
                AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
  Serial.printf("# BOX_A Ready | Continuity P4: %s | P16 Auto-Pulse: 30s (500ms)\n",
                initCont ? "ON (HIGH)" : "OFF (LOW)");
}

void loop() {
  server.handleClient();
  syncContinuityFast();

  mapBoxesThrottled(false);
  boxA.ok = boxA.found;
  boxB.ok = boxB.found;

  if (boxA.found || boxB.found) {
    for (int i = 0; i < 6; i++) readStep(i);
  } else {
    // Fast responsive loop (~20ms slices over 600ms) so Serial/HTTP pulse responds in <20ms every time!
    for (int w = 0; w < 30; w++) {
      syncContinuityFast();
      server.handleClient();
      delay(20);
    }
  }

  ++cycleNo;
  syncContinuityFast();
  String payload = buildPayloadJson();
  latestJson = payload;
  Serial.println(payload);
}
