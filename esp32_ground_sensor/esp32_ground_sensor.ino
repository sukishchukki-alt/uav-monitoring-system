/*
  ESP32 + MQ-137 GROUND SENSOR NODE  (for the real plant deployment)
  -----------------------------------------------------------------
  Reads the MQ-137 every few seconds, converts it to NH3 ppm with the SAME
  calibration formula as the drone (ppm = A * (Rs/R0)^B) and sends it to the
  dashboard:  POST http://<pi-ip>:5000/api/ground-sensor/report  {"sensor_id":"S1","ppm":4.2}
  The dashboard raises the leak alert when ppm >= GROUND_ALARM_PPM (config.py).

  Wiring:  MQ-137 AO -> 10k/10k divider -> ESP32 GPIO34   (ESP32 ADC max 3.3 V!)
           MQ-137 VCC -> 5 V (VIN), GND -> GND
  Arduino IDE: board "ESP32 Dev Module", no extra libraries needed.
  Calibrate R0 for EACH node in clean air (each MQ-137 is different).
*/
#include <WiFi.h>
#include <HTTPClient.h>

const char* WIFI_SSID     = "PLANT_WIFI";
const char* WIFI_PASSWORD = "password";
const char* SERVER        = "http://192.168.1.50:5000/api/ground-sensor/report";
const char* SENSOR_ID     = "S1";            // must match ground_sensors.json

const int   MQ_PIN        = 34;
const float DIVIDER_RATIO = 2.0;             // 10k/10k
const float VC            = 5.0;             // MQ-137 supply
const float RL            = 47000.0;         // load resistor on the module
const float R0            = 30000.0;         // <- measure in clean air
const float CAL_A         = 102.2;           // <- your calibration curve
const float CAL_B         = -2.473;
const unsigned long INTERVAL_MS = 5000;

float readPpm() {
  long sum = 0;
  for (int i = 0; i < 20; i++) { sum += analogReadMilliVolts(MQ_PIN); delay(10); }
  float vout = (sum / 20.0) / 1000.0 * DIVIDER_RATIO;     // module output voltage
  if (vout < 0.01) return -1;                              // wiring / heater problem
  float rs = RL * (VC - vout) / vout;
  float ppm = CAL_A * pow(rs / R0, CAL_B);
  return constrain(ppm, 0, 500);
}

void setup() {
  Serial.begin(115200);
  analogSetPinAttenuation(MQ_PIN, ADC_11db);               // 0 - ~3.1 V range
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.printf("\nWi-Fi connected, IP %s\n", WiFi.localIP().toString().c_str());
}

void loop() {
  float ppm = readPpm();
  if (ppm >= 0 && WiFi.status() == WL_CONNECTED) {
    HTTPClient http;
    http.begin(SERVER);
    http.addHeader("Content-Type", "application/json");
    String body = String("{\"sensor_id\":\"") + SENSOR_ID + "\",\"ppm\":" + String(ppm, 1) + "}";
    int code = http.POST(body);
    Serial.printf("NH3 %.1f ppm -> HTTP %d %s\n", ppm, code, http.getString().c_str());
    http.end();
  } else if (WiFi.status() != WL_CONNECTED) {
    WiFi.reconnect();
  }
  delay(INTERVAL_MS);
}
