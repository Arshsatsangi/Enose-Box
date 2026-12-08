/*
  AI E-Nose : ESP32 + BME688 + Continuity Switch (Wireless SoftAP/Wi-Fi + USB Serial)
  Library   : "Adafruit BME680 Library" (works with BME688), install all dependencies
              (WiFi.h, WebServer.h, HTTPClient.h, Preferences.h are built into ESP32 core)
  Wireless  :
    - Automatically creates Wi-Fi Hotspot: SSID "ENOSE-BOX", Password "12345678"
    - Serves live JSON at:  http://192.168.4.1/data
    - Optional Wi-Fi setup page at: http://192.168.4.1/
  Wiring    :
    - BME688 (Part B): SDA=21, SCL=22 (auto-detects 0x76/0x77; also scans common pins)
    - Continuity switch: GPIO 4 <-> GND (LOW = ON/Connected, HIGH = OFF/Disconnected)
  Output    : Prints JSON on USB serial (115200 baud) AND serves live JSON over Wi-Fi.

  F1..F6 on the chart = gas resistance at six heater temperatures.
  They are NOT six different chemicals.
*/
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME680.h>

// SoftAP Hotspot created by ESP32 (no router or external SSID needed)
const char* AP_SSID = "ENOSE-BOX";
const char* AP_PASS = "12345678";

const uint16_t HEAT_C[6] = {200, 240, 280, 320, 360, 400};  // deg C, F1..F6
const uint16_t HEAT_MS = 200;
const int CONT_PIN = 4;  // Connect test wire/switch between GPIO 4 and GND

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
Box boxB = {&bmeB, "b", false, {0}, 0, 0, false, 1};
uint32_t cycleNo = 0;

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

bool autoFindSingleSensorOnWire() {
  const int pairs[][2] = {
    {21, 22}, {22, 21},
    {25, 26}, {26, 25},
    {16, 17}, {17, 16},
    {18, 19}, {19, 18},
    {13, 14}, {14, 13},
    {32, 33}, {33, 32},
    {27, 14}, {14, 27},
    {25, 33}, {26, 27}
  };
  const int count = sizeof(pairs) / sizeof(pairs[0]);
  for (int i = 0; i < count; i++) {
    int sda = pairs[i][0];
    int scl = pairs[i][1];
    Wire.end();
    delay(5);
    if (!Wire.begin(sda, scl)) continue;
    delay(10);
    if (startBusSensor(&bmeA)) {
      Serial.printf("# Auto-detected BME68x on SDA=%d, SCL=%d\n", sda, scl);
      return true;
    }
  }
  Wire.end();
  Wire.begin(21, 22);
  return false;
}

void mapBoxes() {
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
  Box *boxes[2] = {&boxA, &boxB};
  bool started[2] = {false, false};

  for (int k = 0; k < 2; k++) {
    Box &x = *boxes[k];
    if (!x.found) continue;
    x.dev->setGasHeater(HEAT_C[i], HEAT_MS);
    started[k] = x.dev->beginReading() != 0;
  }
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
  server.handleClient();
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

void handleData() {
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", latestJson);
}

void handleRoot() {
  String html = "<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
                "<title>ENOSE-BOX Wireless Node</title>"
                "<style>body{font-family:sans-serif;background:#07122b;color:#eef4ff;padding:20px;max-width:540px;margin:auto}"
                "input{width:100%;padding:8px;margin:6px 0 12px;border-radius:6px;border:1px solid #24427d;background:#0d1d42;color:#fff}"
                "button{background:#35d07f;color:#07122b;border:0;padding:10px 16px;border-radius:6px;font-weight:700;cursor:pointer}"
                "pre{background:#0d1d42;padding:10px;border-radius:6px;overflow:auto;font-size:12px}</style></head><body>"
                "<h2>AI E-Nose Wireless Node (ENOSE-BOX)</h2>"
                "<p>Live JSON endpoint: <code>http://192.168.4.1/data</code></p>"
                "<pre>" + latestJson + "</pre>"
                "<h3>Optional: Forward to Phone Hotspot / Router</h3>"
                "<form method='POST' action='/save'>"
                "<label>Wi-Fi / Hotspot SSID (2.4 GHz):</label><input name='ssid' value='" + staSsid + "'>"
                "<label>Password:</label><input name='pass' type='password' value='" + staPass + "'>"
                "<label>Dashboard Ingest URL:</label><input name='ingest' value='" + ingestUrl + "' placeholder='http://172.20.10.2:8000/ingest'>"
                "<button type='submit'>Save &amp; Connect</button></form></body></html>";
  server.send(200, "text/html", html);
}

void handleSave() {
  staSsid = server.arg("ssid");
  staPass = server.arg("pass");
  ingestUrl = server.arg("ingest");
  prefs.begin("enose", false);
  prefs.putString("ssid", staSsid);
  prefs.putString("pass", staPass);
  prefs.putString("ingest", ingestUrl);
  prefs.end();
  server.send(200, "text/plain", "Saved. Connecting to Wi-Fi SSID: " + staSsid);
  if (staSsid.length() > 0) {
    WiFi.begin(staSsid.c_str(), staPass.c_str());
  }
}

void postToIngestIfConfigured(const String &payload) {
  if (staSsid.length() == 0 || ingestUrl.length() == 0 || WiFi.status() != WL_CONNECTED) return;
  HTTPClient http;
  http.setTimeout(1500);
  if (http.begin(ingestUrl)) {
    http.addHeader("Content-Type", "application/json");
    http.POST(payload);
    http.end();
  }
}

void setup() {
  Serial.begin(115200);
  delay(400);
  pinMode(CONT_PIN, INPUT_PULLUP);
  Wire.begin(21, 22);
  Wire1.begin(25, 26);
  scanWireAddress(Wire, "Wire(21,22)");
  scanWireAddress(Wire1, "Wire1(25,26)");
  mapBoxes();
  if (!busAFound && !busBFound) {
    busAFound = autoFindSingleSensorOnWire();
    mapBoxes();
  }

  prefs.begin("enose", true);
  staSsid = prefs.getString("ssid", "");
  staPass = prefs.getString("pass", "");
  ingestUrl = prefs.getString("ingest", "");
  prefs.end();

  WiFi.mode(staSsid.length() > 0 ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  if (staSsid.length() > 0) {
    WiFi.begin(staSsid.c_str(), staPass.c_str());
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/data", HTTP_GET, handleData);
  server.on("/save", HTTP_POST, handleSave);
  server.begin();

  Serial.printf("# SoftAP active: SSID=%s PASS=%s URL=http://%s/data\n",
                AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
  Serial.printf("# Wire(21,22): %s | Wire1(25,26): %s | Continuity GPIO %d (LOW=ON, HIGH=OFF)\n",
                busAFound ? "FOUND" : "NOT FOUND",
                busBFound ? "FOUND" : "NOT FOUND",
                CONT_PIN);
}

void loop() {
  server.handleClient();

  if (staSsid.length() > 0 && WiFi.status() != WL_CONNECTED) {
    unsigned long now = millis();
    if (now - lastStaAttemptMs > 20000) {
      lastStaAttemptMs = now;
      WiFi.begin(staSsid.c_str(), staPass.c_str());
    }
  }

  mapBoxes();
  int wireConnected = (digitalRead(CONT_PIN) == LOW) ? 1 : 0;

  boxA.ok = boxA.found;
  boxB.ok = boxB.found;
  boxA.cont = 1;
  boxB.cont = wireConnected;

  for (int i = 0; i < 6; i++) readStep(i);

  String payload = "{\"n\":";
  payload += String((unsigned long)++cycleNo);
  payload += ",";
  payload += formatBoxJson(boxA, false);
  payload += ",";
  payload += formatBoxJson(boxB, true);
  payload += "}";

  latestJson = payload;
  Serial.println(payload);
  postToIngestIfConfigured(payload);

  Box *boxes[2] = {&boxA, &boxB};
  for (int k = 0; k < 2; k++) {
    if (!boxes[k]->found) continue;
    bool any = false;
    for (int i = 0; i < 6; i++) any = any || boxes[k]->gas[i] > 0;
    if (!any) {
      if (boxes[k]->dev == &bmeA) busAFound = false;
      if (boxes[k]->dev == &bmeB) busBFound = false;
      boxes[k]->found = false;
    }
  }

  for (int w = 0; w < 20; w++) {
    server.handleClient();
    delay(15);
  }
}
