#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266HTTPClient.h>
#include <WiFiClient.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <time.h>
#include <EEPROM.h>

//User config 
const char* WIFI_SSID     = "<OMITTED>";
const char* WIFI_PASS     = "<OMITTED>";
const char* TS_WRITE_KEY_MAIN = "<OMITTED>";
const char* TS_WRITE_KEY_REMOTE = "<OMITTED>";
const long  TS_CHANNEL_MAIN   = 0;
const long  TS_CHANNEL_REMOTE = 0;

#define TS_INTERVAL_MS    20000UL
#define UART_BAUD     115200

// NTP config
#define NTP_SERVER    "time.google.com"
#define NTP_TZ_OFFSET_SEC   (8 * 3600)// UTC+8
#define NTP_DST_SEC     0 //No DST in UTC+8
#define NTP_RESYNC_MS   3600000UL// Re-sync NTP every hour

// OLED (I2C: D1/D2)
#define OLED_SCL      5  // GPIO5  = D1
#define OLED_SDA      4  // GPIO4  = D2
#define OLED_RESET    -1

// Timing
#define SLAVE_TIMEOUT_MS 10000UL
#define REMOTE_TIMEOUT_MS 15000UL
#define TIME_BROADCAST_MS 5000UL// how often to send RTC time to Slave

// Buffers
#define LOG_MAX_ROWS    50
#define MAX_REMOTE_UNITS  10

// EEPROM
#define EEPROM_MAGIC    0xA5
#define EEPROM_SIZE     16
#define EEPROM_ADDR_MAGIC   0
#define EEPROM_ADDR_TEMP  1
#define EEPROM_ADDR_FLOAT   2
#define EEPROM_ADDR_RELAY   3
#define EEPROM_ADDR_TIMER_PIN 4
#define EEPROM_ADDR_ON_H  5
#define EEPROM_ADDR_ON_M  6
#define EEPROM_ADDR_OFF_H   7
#define EEPROM_ADDR_OFF_M   8
#define EEPROM_ADDR_T_ENABLED 9
#define EEPROM_ADDR_EN_TEMP 10
#define EEPROM_ADDR_EN_FLOAT  11
#define EEPROM_ADDR_EN_SOIL 12
#define EEPROM_ADDR_EN_RELAY  13
#define EEPROM_ADDR_EN_TIMER  14

// Slave GPIO list
static const uint8_t SAFE_GPIOS[]  = {14, 12, 13, 0, 2, 15};
static const char* SAFE_GPIO_NAMES[] = {
  "D5/GPIO14","D6/GPIO12","D7/GPIO13",
  "D3/GPIO0*","D4/GPIO2*","D8/GPIO15*"
};
static const int SAFE_GPIO_COUNT = 6;

// PIN CONFIG
struct PinConfig {
  uint8_t tempPin  = 14;
  uint8_t floatPin = 12;
  uint8_t relayPin = 0;
  uint8_t timerPin = 2;
};
PinConfig cfg;

// Per-device enabled flags — all enabled by default
struct DeviceEnabled {
  bool temp  = true;
  bool Float = true;
  bool soil  = true;
  bool relay = true;
  bool timer = true;
};
DeviceEnabled devEn;

// TIMER SCHEDULE
struct TimerSchedule {
  uint8_t  onHour = 8;
  uint8_t  onMin  = 0;
  uint8_t  offHour  = 22;
  uint8_t  offMin = 0;
  bool   enabled  = false;
};
TimerSchedule timerCfg;

// Timer relay live state
bool timerRelayOn  = false;
String timerReason = "disabled";

// override: "schedule"|"manual_on"|"manual_off"
String timerOverride = "schedule";

bool reconfigPending  = false;
unsigned long reconfigSentAt = 0;
int reconfigRetries  = 0;
#define RECONFIG_TIMEOUT_MS 5000UL
#define RECONFIG_MAX_RETRIES 3 // retry up to 3 times before giving up
#define RECONFIG_BOOT_DELAY_MS 3000UL // wait 3s after boot before first send

void loadConfig() {
  EEPROM.begin(EEPROM_SIZE);
  if (EEPROM.read(EEPROM_ADDR_MAGIC) == EEPROM_MAGIC) {
  cfg.tempPin = EEPROM.read(EEPROM_ADDR_TEMP);
  cfg.floatPin = EEPROM.read(EEPROM_ADDR_FLOAT);
  cfg.relayPin = EEPROM.read(EEPROM_ADDR_RELAY);
  cfg.timerPin = EEPROM.read(EEPROM_ADDR_TIMER_PIN);
  timerCfg.onHour = EEPROM.read(EEPROM_ADDR_ON_H);
  timerCfg.onMin = EEPROM.read(EEPROM_ADDR_ON_M);
  timerCfg.offHour = EEPROM.read(EEPROM_ADDR_OFF_H);
  timerCfg.offMin = EEPROM.read(EEPROM_ADDR_OFF_M);
  timerCfg.enabled = EEPROM.read(EEPROM_ADDR_T_ENABLED);
  devEn.temp = EEPROM.read(EEPROM_ADDR_EN_TEMP)  != 0;
  devEn.Float = EEPROM.read(EEPROM_ADDR_EN_FLOAT) != 0;
  devEn.soil = EEPROM.read(EEPROM_ADDR_EN_SOIL)  != 0;
  devEn.relay = EEPROM.read(EEPROM_ADDR_EN_RELAY) != 0;
  devEn.timer = EEPROM.read(EEPROM_ADDR_EN_TIMER) != 0;
  }
}

void saveConfig() {
  EEPROM.write(EEPROM_ADDR_MAGIC, EEPROM_MAGIC);
  EEPROM.write(EEPROM_ADDR_TEMP, cfg.tempPin);
  EEPROM.write(EEPROM_ADDR_FLOAT, cfg.floatPin);
  EEPROM.write(EEPROM_ADDR_RELAY, cfg.relayPin);
  EEPROM.write(EEPROM_ADDR_TIMER_PIN, cfg.timerPin);
  EEPROM.write(EEPROM_ADDR_ON_H, timerCfg.onHour);
  EEPROM.write(EEPROM_ADDR_ON_M, timerCfg.onMin);
  EEPROM.write(EEPROM_ADDR_OFF_H, timerCfg.offHour);
  EEPROM.write(EEPROM_ADDR_OFF_M, timerCfg.offMin);
  EEPROM.write(EEPROM_ADDR_T_ENABLED, timerCfg.enabled ? 1 : 0);
  EEPROM.write(EEPROM_ADDR_EN_TEMP, devEn.temp ? 1 : 0);
  EEPROM.write(EEPROM_ADDR_EN_FLOAT, devEn.Float ? 1 : 0);
  EEPROM.write(EEPROM_ADDR_EN_SOIL, devEn.soil ? 1 : 0);
  EEPROM.write(EEPROM_ADDR_EN_RELAY, devEn.relay ? 1 : 0);
  EEPROM.write(EEPROM_ADDR_EN_TIMER, devEn.timer ? 1 : 0);
  EEPROM.commit();
}

void sendReconfigToSlave() {
  StaticJsonDocument<128> doc;
  doc["cmd"] = "reconfig";
  doc["temp_pin"] = cfg.tempPin;
  doc["float_pin"]  = cfg.floatPin;
  doc["relay_pin"]  = cfg.relayPin;
  doc["timer_pin"]  = cfg.timerPin;
  doc["en_temp"]  = devEn.temp;
  doc["en_float"] = devEn.Float;
  doc["en_soil"]  = devEn.soil;
  doc["en_relay"] = devEn.relay;
  doc["en_timer"] = devEn.timer;
  serializeJson(doc, Serial);
  Serial.println();
  reconfigPending = true;
  reconfigSentAt  = millis();
}

void sendTimerToSlave(const String& override = "schedule") {
  StaticJsonDocument<128> doc;
  doc["cmd"]  = "timer";
  doc["on_h"]   = timerCfg.onHour;
  doc["on_m"]   = timerCfg.onMin;
  doc["off_h"]  = timerCfg.offHour;
  doc["off_m"]  = timerCfg.offMin;
  doc["enabled"]  = timerCfg.enabled;
  doc["override"] = override;
  serializeJson(doc, Serial);
  Serial.println();
}

// ============================================================
//  HARDWARE OBJECTS
Adafruit_SSD1306 display(128, 64, &Wire, OLED_RESET);

// NTP sync state
bool    ntpSynced  = false;
unsigned long lastNtpSync  = 0;

ESP8266WebServer server(80);

// NTP time state
char masterTimeStr[10] = "--:--:--";
char masterDateStr[12] = "----/--/--";

// Slave state
struct SlaveState {
  float   waterTemp  = 0.0f;
  int     floatState = 0;
  float   soilMoisture = 0.0f;
  bool    pumpState  = false;
  String    pumpReason = "standby";
  bool    timerOn  = false;
  String    timerReason  = "disabled";
  int     meshNodeCount= 0;
  bool    online   = false;
  unsigned long lastRx   = 0;
};
SlaveState slave;

// ---- Remote units ------------------------------------------
struct RemoteUnit {
  String    unitId;
  String    sensor;
  float   value;
  String    unitLabel;
  int     gpio;
  unsigned long lastSeen;
};
RemoteUnit remotes[MAX_REMOTE_UNITS];
int    remoteCount = 0;

// ---- Log buffer --------------------------------------------
String logRows[LOG_MAX_ROWS];
int  logHead = 0;
int  logLen  = 0;

// ---- UART --------------------------------------------------
String uartBuf = "";

// ---- ThingSpeak --------------------------------------------
unsigned long lastTsUpload  = 0;
bool    tsMainPending = false;
String    lastPumpReason= "";

// ---- Reconfig UI status ------------------------------------
int  reconfigStatus = 0;
String reconfigErrMsg = "";

// ---- Time broadcast ----------------------------------------
unsigned long lastTimeBroadcast = 0;

// ---- NTP time helpers --------------------------------------
void updateTimeFromNtp() {
  struct tm ti;
  if (!getLocalTime(&ti)) return; // returns false if not yet synced
  snprintf(masterTimeStr, sizeof(masterTimeStr), "%02d:%02d:%02d",
     ti.tm_hour, ti.tm_min, ti.tm_sec);
  snprintf(masterDateStr, sizeof(masterDateStr), "%04d/%02d/%02d",
     ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday);
  ntpSynced = true;
}

// Trigger an NTP re-sync (non-blocking — SDK handles it async)
void syncNtp() {
  configTime(NTP_TZ_OFFSET_SEC, NTP_DST_SEC, NTP_SERVER);
  lastNtpSync = millis();
}

// Send current time to Slave so it can include it in broadcasts
void broadcastTimeToSlave() {
  updateTimeFromNtp();
  StaticJsonDocument<96> doc;
  doc["cmd"]  = "time";
  doc["time"] = masterTimeStr;
  doc["date"] = masterDateStr;
  serializeJson(doc, Serial);
  Serial.println();
  lastTimeBroadcast = millis();
}

// ---- Setup -------------------------------------------------
void setup() {
  loadConfig();
  Serial.begin(UART_BAUD);

  // OLED on D1(SCL)/D2(SDA) — single Wire bus, no RTC hardware
  Wire.begin(OLED_SDA, OLED_SCL);
  bool oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!oledOk) oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  if (oledOk) oledMsg("Connecting WiFi...");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  int t = 0;
  while (WiFi.status() != WL_CONNECTED && t++ < 40) delay(500);
  if (oledOk) oledMsg(WiFi.status() == WL_CONNECTED
  ? "WiFi OK\n" + WiFi.localIP().toString() : "WiFi FAILED");

  // Start NTP sync — async, time available within a few seconds
  if (WiFi.status() == WL_CONNECTED) syncNtp();

  setupRoutes();
  server.begin();

  // Delay first reconfig send to give Slave time to finish booting.
  // Slave UART and mesh init take ~1-2 seconds; 3s gives comfortable margin.
  // reconfigSentAt is set in sendReconfigToSlave() so the watchdog starts
  // from when the command is actually sent, not from power-on.
  delay(RECONFIG_BOOT_DELAY_MS);
  reconfigRetries = 0;
  sendReconfigToSlave();
  sendTimerToSlave();
}

// ---- Loop --------------------------------------------------
void loop() {
  server.handleClient();
  readUart();
  slave.online = (millis() - slave.lastRx < SLAVE_TIMEOUT_MS);
  updateTimeFromNtp();  // keep masterTimeStr/masterDateStr current
  updateOled();
  handleThingSpeak();

  // Periodic NTP re-sync (every hour)
  if (WiFi.status() == WL_CONNECTED &&
  millis() - lastNtpSync >= NTP_RESYNC_MS)
  syncNtp();

  // Broadcast time to Slave periodically
  if (ntpSynced && millis() - lastTimeBroadcast >= TIME_BROADCAST_MS)
  broadcastTimeToSlave();

  // Reconfig timeout watchdog — retry up to RECONFIG_MAX_RETRIES times
  if (reconfigPending && millis() - reconfigSentAt > RECONFIG_TIMEOUT_MS) {
  reconfigPending = false;
  reconfigRetries++;
  if (reconfigRetries < RECONFIG_MAX_RETRIES) {
  // Slave may still be starting up — wait 2s and try again
  delay(2000);
  sendReconfigToSlave();
  } else {
  // Exhausted retries — report timeout so dashboard shows the issue
  reconfigStatus  = 3;
  reconfigRetries = 0;
  }
  }
}

// ---- UART --------------------------------------------------
void readUart() {
  while (Serial.available()) {
  char c = Serial.read();
  if (c == '\n') {
  uartBuf.trim();
  if (uartBuf.length() > 1) processLine(uartBuf);
  uartBuf = "";
  } else if (c != '\r' && uartBuf.length() < 512) {
  uartBuf += c;
  }
  }
}

void processLine(const String& line) {
  StaticJsonDocument<512> doc;
  if (deserializeJson(doc, line) != DeserializationError::Ok) return;

  // Main sensor broadcast from Slave
  if (doc.containsKey("water_temp")) {
  slave.waterTemp   = doc["water_temp"]  | 0.0f;
  slave.floatState  = doc["float_state"] | 0;
  slave.soilMoisture  = doc["soil_moisture"] | 0.0f;
  slave.pumpState   = doc["pump_state"]  | false;
  slave.pumpReason  = doc["pump_reason"].as<String>();
  slave.meshNodeCount = doc["mesh_node_count"] | 0;
  slave.timerOn   = doc["timer_on"]   | false;
  slave.timerReason = doc["timer_reason"].as<String>();
  slave.lastRx    = millis();
  slave.online    = true;
  if (slave.pumpReason != lastPumpReason) {
  tsMainPending  = true;
  lastPumpReason = slave.pumpReason;
  }
  appendLogRow();
  return;
  }

  // Fast float switch update — sent immediately on state change
  if (doc.containsKey("float_update")) {
  slave.floatState  = doc["float_state"]  | slave.floatState;
  slave.pumpState = doc["pump_state"] | false;
  slave.pumpReason  = doc["pump_reason"].as<String>();
  slave.lastRx  = millis();
  slave.online  = true;
  return;
  }

  // Remote unit relay
  if (doc.containsKey("unit") && doc.containsKey("sensor")) {
  String uid = doc["unit"].as<String>();
  int slot = -1;
  for (int i = 0; i < remoteCount; i++)
  if (remotes[i].unitId == uid) { slot = i; break; }
  if (slot == -1 && remoteCount < MAX_REMOTE_UNITS) slot = remoteCount++;
  if (slot >= 0) {
  remotes[slot].unitId  = uid;
  remotes[slot].sensor  = doc["sensor"].as<String>();
  remotes[slot].value   = doc["value"]   | 0.0f;
  remotes[slot].unitLabel = doc["unit_label"].as<String>();
  remotes[slot].gpio  = doc["gpio"]  | 0;
  remotes[slot].lastSeen  = millis();
  }
  return;
  }

  // Events from Slave
  if (doc.containsKey("event")) {
  String ev = doc["event"].as<String>();
  if (ev == "reconfig_ok") {
  reconfigPending = false;
  reconfigStatus  = 2;
  reconfigRetries = 0;
  } else if (ev == "reconfig_err") {
  reconfigPending = false;
  reconfigStatus  = 4;
  reconfigErrMsg  = doc["reason"].as<String>();
  } else if (ev == "timer_change") {
  slave.timerOn   = doc["timer_on"]  | false;
  slave.timerReason = doc["reason"].as<String>();
  }
  }
}

void appendLogRow() {
  auto badge = [](bool on, const char* a, const char* b,
      const char* ca, const char* cb) -> String {
  return String("<span class='badge ") + (on?ca:cb) + "'>" + (on?a:b) + "</span>";
  };
  String row = "<tr>"
  "<td>" + String(masterTimeStr) + "</td>"
  "<td>" + String(slave.waterTemp, 1) + " &deg;C</td>"
  "<td>" + badge(slave.floatState,"FULL","EMPTY","wet","dry") + "</td>"
  "<td>" + String(slave.soilMoisture, 0) + "%</td>"
  "<td>" + badge(slave.pumpState,"ON","OFF","on","off") + "</td>"
  "</tr>";
  logRows[logHead] = row;
  logHead = (logHead + 1) % LOG_MAX_ROWS;
  if (logLen < LOG_MAX_ROWS) logLen++;
}

// ---- OLED --------------------------------------------------
void oledMsg(const String& msg) {
  display.clearDisplay(); display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE); display.setCursor(0,0);
  display.println("MASTER ESP8266"); display.println("--------------");
  display.println(msg); display.display(); delay(1500);
}

unsigned long lastOledMs = 0;
void updateOled() {
  if (millis() - lastOledMs < 1000) return;
  lastOledMs = millis();
  display.clearDisplay(); display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  display.print("IP:");
  display.println(WiFi.status()==WL_CONNECTED
  ? WiFi.localIP().toString() : "No WiFi");

  display.setCursor(0, 11);
  display.print(masterTimeStr);
  display.print("  ");
  // Show MM/DD from masterDateStr (yyyy/mm/dd -> chars 5..9)
  display.println(String(masterDateStr).substring(5));

  display.setCursor(0, 22);
  display.print("H2O:"); display.print(slave.waterTemp, 1);
  display.print("C S:"); display.print((int)slave.soilMoisture);
  display.println("%");

  display.setCursor(0, 33);
  display.print("Float:");
  display.print(slave.floatState ? "FULL" : "EMPTY");
  display.print(" Net:"); display.println(slave.meshNodeCount);

  display.setCursor(0, 44);
  display.print("Pump:");
  display.println(slave.pumpState ? "ON" : "OFF");

  display.setCursor(0, 55);
  if (!ntpSynced) {
  display.println("NTP: syncing...");
  } else {
  display.print("Slave:");
  display.println(slave.online ? "ONLINE" : "OFFLINE");
  }

  display.display();
}

// ---- ThingSpeak --------------------------------------------
int thingSpeakPost(const char* apiKey, const String& fields) {
  if (WiFi.status() != WL_CONNECTED) return -1;
  WiFiClient wc; HTTPClient http;
  String url = "http://api.thingspeak.com/update?api_key=";
  url += apiKey; url += "&"; url += fields;
  http.begin(wc, url); int code = http.GET(); http.end();
  return code;
}

// Timed upload — temperature and soil moisture only.
// Pump state is captured via event-driven uploads (see handleThingSpeak).
void uploadMainChannel() {
  String f = "field1=" + String(slave.waterTemp, 1)
     + "&field2=" + String(slave.soilMoisture, 1);
  thingSpeakPost(TS_WRITE_KEY_MAIN, f);
}

// Event upload — fires immediately on every pump state change.
// Includes pump state and reason so each event is captured in the feed.
void uploadPumpEvent() {
  String f = "field1=" + String(slave.waterTemp, 1)
     + "&field2=" + String(slave.soilMoisture, 1)
     + "&field3=" + String(slave.pumpState ? 1 : 0);
  String r = slave.pumpReason; r.replace(" ", "%20");
  f += "&status=pump%3A" + r;
  thingSpeakPost(TS_WRITE_KEY_MAIN, f);
}

// Remote channel upload removed — ThingSpeak now logs
// temperature, soil moisture, and pump events only.
// TS_WRITE_KEY_REMOTE is kept for reference but not used.

void handleThingSpeak() {
  unsigned long now = millis();
  // Event-driven: upload immediately on pump state change
  // Uses uploadPumpEvent() which includes pump state + reason
  if (tsMainPending) {
  if (now - lastTsUpload >= 15000UL) {
  uploadPumpEvent();
  lastTsUpload  = now;
  tsMainPending = false;
  }
  return;
  }
  // Timed: upload temperature + soil moisture every 20 seconds
  if (now - lastTsUpload >= TS_INTERVAL_MS) {
  if (slave.online) uploadMainChannel();
  lastTsUpload = now;
  }
}

// ---- HTTP routes -------------------------------------------
void setupRoutes() {
  server.on("/",    HTTP_GET,  handleRoot);
  server.on("/api/state", HTTP_GET,  handleApiState);
  server.on("/api/log",   HTTP_GET,  handleApiLog);
  server.on("/api/remotes", HTTP_GET,  handleApiRemotes);
  server.on("/api/config",  HTTP_GET,  handleApiConfigGet);
  server.on("/api/config",  HTTP_POST, handleApiConfigPost);
  server.on("/api/timer", HTTP_GET,  handleApiTimerGet);
  server.on("/api/timer", HTTP_POST, handleApiTimerPost);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
}

// ---- API: /api/config  GET ---------------------------------
void handleApiConfigGet() {
  StaticJsonDocument<512> doc;
  doc["temp_pin"]    = cfg.tempPin;
  doc["float_pin"]   = cfg.floatPin;
  doc["relay_pin"]   = cfg.relayPin;
  doc["timer_pin"]   = cfg.timerPin;
  doc["en_temp"]   = devEn.temp;
  doc["en_float"]    = devEn.Float;
  doc["en_soil"]   = devEn.soil;
  doc["en_relay"]    = devEn.relay;
  doc["en_timer"]    = devEn.timer;
  doc["reconfig_status"] = reconfigStatus;
  doc["reconfig_err"]  = reconfigErrMsg;
  JsonArray gpios = doc.createNestedArray("safe_gpios");
  for (int i = 0; i < SAFE_GPIO_COUNT; i++) {
  JsonObject g = gpios.createNestedObject();
  g["gpio"] = SAFE_GPIOS[i];
  g["name"] = SAFE_GPIO_NAMES[i];
  }
  String out; serializeJson(doc, out);
  server.sendHeader("Cache-Control","no-cache");
  server.send(200, "application/json", out);
}

// ---- API: /api/config  POST --------------------------------
void handleApiConfigPost() {
  if (!server.hasArg("plain")) {
  server.send(400, "application/json", "{\"ok\":false,\"reason\":\"no body\"}");
  return;
  }
  StaticJsonDocument<320> req;
  if (deserializeJson(req, server.arg("plain")) != DeserializationError::Ok) {
  server.send(400, "application/json", "{\"ok\":false,\"reason\":\"bad json\"}");
  return;
  }
  uint8_t tp  = req["temp_pin"].isNull() ? cfg.tempPin  : (uint8_t)req["temp_pin"];
  uint8_t fp  = req["float_pin"].isNull()  ? cfg.floatPin : (uint8_t)req["float_pin"];
  uint8_t rp  = req["relay_pin"].isNull()  ? cfg.relayPin : (uint8_t)req["relay_pin"];
  uint8_t trp = req["timer_pin"].isNull()  ? cfg.timerPin : (uint8_t)req["timer_pin"];

  bool tpOk=false,fpOk=false,rpOk=false,trpOk=false;
  for (int i=0; i<SAFE_GPIO_COUNT; i++) {
  if (SAFE_GPIOS[i]==tp)  tpOk=true;
  if (SAFE_GPIOS[i]==fp)  fpOk=true;
  if (SAFE_GPIOS[i]==rp)  rpOk=true;
  if (SAFE_GPIOS[i]==trp) trpOk=true;
  }
  if (!tpOk||!fpOk||!rpOk||!trpOk) {
  server.send(400,"application/json","{\"ok\":false,\"reason\":\"invalid gpio value\"}");
  return;
  }
  uint8_t all4[4]={tp,fp,rp,trp};
  bool dup=false;
  for(int i=0;i<4&&!dup;i++) for(int j=i+1;j<4&&!dup;j++) if(all4[i]==all4[j]) dup=true;
  if (dup) {
  server.send(400,"application/json","{\"ok\":false,\"reason\":\"duplicate pins\"}");
  return;
  }
  cfg.tempPin=tp; cfg.floatPin=fp; cfg.relayPin=rp; cfg.timerPin=trp;
  if (req.containsKey("en_temp"))  devEn.temp  = req["en_temp"];
  if (req.containsKey("en_float")) devEn.Float = req["en_float"];
  if (req.containsKey("en_soil"))  devEn.soil  = req["en_soil"];
  if (req.containsKey("en_relay")) devEn.relay = req["en_relay"];
  if (req.containsKey("en_timer")) devEn.timer = req["en_timer"];
  saveConfig();
  reconfigStatus = 1; reconfigErrMsg = "";
  sendReconfigToSlave();
  server.sendHeader("Cache-Control","no-cache");
  server.send(200, "application/json", "{\"ok\":true}");
}

// ---- API: /api/state ---------------------------------------
void handleApiState() {
  StaticJsonDocument<256> doc;
  doc["slave_online"]  = slave.online;
  doc["water_temp"]  = slave.waterTemp;
  doc["float_state"]   = slave.floatState;
  doc["soil_moisture"] = slave.soilMoisture;
  doc["pump_state"]  = slave.pumpState;
  doc["pump_reason"]   = slave.pumpReason;
  doc["time"]    = masterTimeStr;
  doc["date"]    = masterDateStr;
  doc["mesh_node_count"] = slave.meshNodeCount;
  doc["timer_on"]    = slave.timerOn;
  doc["timer_reason"]  = slave.timerReason;
  doc["ntp_synced"]  = ntpSynced;
  String out; serializeJson(doc, out);
  server.sendHeader("Cache-Control","no-cache");
  server.send(200, "application/json", out);
}

// ---- API: /api/log -----------------------------------------
void handleApiLog() {
  DynamicJsonDocument doc(LOG_MAX_ROWS * 200 + 64);
  JsonArray arr = doc.createNestedArray("rows");
  for (int i = 0; i < logLen; i++) {
  int idx = ((logHead-1-i)+LOG_MAX_ROWS)%LOG_MAX_ROWS;
  arr.add(logRows[idx]);
  }
  String out; serializeJson(doc, out);
  server.sendHeader("Cache-Control","no-cache");
  server.send(200, "application/json", out);
}

// ---- API: /api/remotes -------------------------------------
void handleApiRemotes() {
  unsigned long now = millis();
  DynamicJsonDocument doc(512);
  JsonArray arr = doc.createNestedArray("units");
  for (int i = 0; i < remoteCount; i++) {
  JsonObject u = arr.createNestedObject();
  u["unit_id"]  = remotes[i].unitId;
  u["sensor"]   = remotes[i].sensor;
  u["value"]  = remotes[i].value;
  u["unit_label"] = remotes[i].unitLabel;
  u["gpio"]   = remotes[i].gpio;
  u["age_ms"]   = (long)(now - remotes[i].lastSeen);
  }
  String out; serializeJson(doc, out);
  server.sendHeader("Cache-Control","no-cache");
  server.send(200, "application/json", out);
}

// ---- API: /api/timer  GET — return current schedule --------
void handleApiTimerGet() {
  StaticJsonDocument<128> doc;
  doc["on_h"]  = timerCfg.onHour;
  doc["on_m"]  = timerCfg.onMin;
  doc["off_h"]   = timerCfg.offHour;
  doc["off_m"]   = timerCfg.offMin;
  doc["enabled"] = timerCfg.enabled;
  doc["timer_on"]  = slave.timerOn;
  doc["timer_reason"] = slave.timerReason;
  String out; serializeJson(doc, out);
  server.sendHeader("Cache-Control","no-cache");
  server.send(200, "application/json", out);
}

// ---- API: /api/timer  POST — save schedule and push to Slave
//  Body: {"on_h":8,"on_m":0,"off_h":22,"off_m":0,
//   "enabled":true,"override":"schedule"}
//  override: "schedule" | "manual_on" | "manual_off"
void handleApiTimerPost() {
  if (!server.hasArg("plain")) {
  server.send(400,"application/json","{\"ok\":false,\"reason\":\"no body\"}");
  return;
  }
  // 384 bytes: 5 pin keys (int) + 6 en_ keys (bool) + JSON overhead
  StaticJsonDocument<384> req;
  if (deserializeJson(req, server.arg("plain")) != DeserializationError::Ok) {
  server.send(400,"application/json","{\"ok\":false,\"reason\":\"bad json\"}");
  return;
  }
  // Update schedule (only fields present in the body are changed)
  if (req.containsKey("on_h"))  timerCfg.onHour  = req["on_h"]  | timerCfg.onHour;
  if (req.containsKey("on_m"))  timerCfg.onMin = req["on_m"]  | timerCfg.onMin;
  if (req.containsKey("off_h")) timerCfg.offHour = req["off_h"] | timerCfg.offHour;
  if (req.containsKey("off_m")) timerCfg.offMin  = req["off_m"] | timerCfg.offMin;
  if (req.containsKey("enabled")) timerCfg.enabled = req["enabled"];

  // Resolve override string
  String ov = "schedule";
  if (req.containsKey("override")) ov = req["override"].as<String>();

  // Persist schedule changes (not the override — that's transient)
  saveConfig();

  // Push to Slave immediately
  sendTimerToSlave(ov);

  server.sendHeader("Cache-Control","no-cache");
  server.send(200,"application/json","{\"ok\":true}");
}

// ---- Dashboard HTML ----------------------------------------
void handleRoot() {
  server.send(200, "text/html", F(
"<!DOCTYPE html><html lang='en'><head>"
"<meta charset='UTF-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>Sensor Dashboard</title>"
"<style>"
":root{--bg:#0f172a;--card:#1e293b;--bd:#334155;--tx:#e2e8f0;--mu:#94a3b8;"
"--ac:#3b82f6;--gr:#22c55e;--re:#ef4444;--am:#f59e0b;--sk:#38bdf8;}"
"*{box-sizing:border-box;margin:0;padding:0;}"
"body{background:var(--bg);color:var(--tx);font-family:'Segoe UI',sans-serif;font-size:14px;}"
"header{background:var(--card);border-bottom:1px solid var(--bd);"
"padding:12px 20px;display:flex;align-items:center;gap:10px;}"
"header h1{font-size:17px;font-weight:600;}"
".dot{width:9px;height:9px;border-radius:50%;background:var(--gr);flex-shrink:0;}"
".dot.off{background:var(--re);}"
".meta{margin-left:auto;color:var(--mu);font-size:12px;text-align:right;line-height:1.6;}"
"nav{background:var(--card);border-bottom:1px solid var(--bd);display:flex;padding:0 20px;}"
".tab{padding:10px 18px;cursor:pointer;border-bottom:2px solid transparent;"
"color:var(--mu);font-size:13px;user-select:none;}"
".tab.active{border-bottom-color:var(--ac);color:var(--tx);}"
".page{display:none;padding:20px;}.page.active{display:block;}"
".sec{font-size:11px;font-weight:700;color:var(--mu);text-transform:uppercase;"
"letter-spacing:.07em;margin:0 0 10px;}"
".cards{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:12px;margin-bottom:24px;}"
".card{background:var(--card);border:1px solid var(--bd);border-radius:8px;padding:14px;}"
".card .lbl{font-size:10px;color:var(--mu);text-transform:uppercase;letter-spacing:.06em;margin-bottom:5px;}"
".card .val{font-size:26px;font-weight:700;line-height:1.1;}"
".card .sub{font-size:11px;color:var(--mu);margin-top:3px;}"
".card.hi{border-color:var(--gr);}.card.lo{border-color:var(--bd);}"
".card.warn{border-color:var(--am);}.card.err{border-color:var(--re);}"
".wrap{overflow-x:auto;}"
"table{width:100%;border-collapse:collapse;background:var(--card);border-radius:8px;overflow:hidden;font-size:13px;}"
"thead th{background:#0f172a;color:var(--mu);font-size:11px;font-weight:700;"
"text-transform:uppercase;letter-spacing:.05em;padding:10px 14px;text-align:left;}"
"tbody td{padding:8px 14px;border-top:1px solid var(--bd);}"
"tbody tr:hover td{background:rgba(255,255,255,.03);}"
".badge{display:inline-block;padding:2px 8px;border-radius:4px;font-size:11px;font-weight:700;}"
".badge.on{background:rgba(245,158,11,.15);color:var(--am);}"
".badge.off{background:rgba(148,163,184,.1);color:var(--mu);}"
".badge.wet{background:rgba(56,189,248,.15);color:var(--sk);}"
".badge.dry{background:rgba(148,163,184,.1);color:var(--mu);}"
".badge.online{background:rgba(34,197,94,.15);color:var(--gr);}"
".badge.offline{background:rgba(239,68,68,.15);color:var(--re);}"
".cfg-row{display:flex;align-items:center;gap:14px;padding:12px 0;border-bottom:1px solid var(--bd);}"
".cfg-row:last-child{border-bottom:none;}"
".cfg-lbl{width:180px;font-size:13px;color:var(--tx);flex-shrink:0;}"
".cfg-sub{font-size:11px;color:var(--mu);margin-top:2px;}"
"select{background:var(--card);color:var(--tx);border:1px solid var(--bd);"
"border-radius:6px;padding:6px 10px;font-size:13px;cursor:pointer;}"
"select:focus{outline:none;border-color:var(--ac);}"
".btn{padding:9px 22px;border:none;border-radius:6px;font-size:13px;"
"font-weight:600;cursor:pointer;transition:opacity .15s;}"
".btn:hover{opacity:.85;}.btn-save{background:var(--ac);color:#fff;}"
".btn-save:disabled{opacity:.45;cursor:not-allowed;}"
".cfg-status{margin-top:16px;padding:10px 14px;border-radius:6px;"
"font-size:13px;display:none;}"
".cfg-status.ok{background:rgba(34,197,94,.1);border:1px solid var(--gr);color:var(--gr);}"
".cfg-status.err{background:rgba(239,68,68,.1);border:1px solid var(--re);color:var(--re);}"
".cfg-status.wait{background:rgba(59,130,246,.1);border:1px solid var(--ac);color:var(--ac);}"
".timer-card{background:var(--card);border:1px solid var(--bd);border-radius:10px;padding:20px;margin-bottom:18px;}"
".timer-row{display:flex;align-items:center;gap:14px;padding:10px 0;border-bottom:1px solid var(--bd);}"
".timer-row:last-child{border-bottom:none;}"
".timer-lbl{width:160px;font-size:13px;color:var(--tx);flex-shrink:0;}"
".timer-sub{font-size:11px;color:var(--mu);margin-top:2px;}"
"input[type=time]{background:var(--card);color:var(--tx);border:1px solid var(--bd);border-radius:6px;padding:6px 10px;font-size:14px;cursor:pointer;font-family:inherit;}"
"input[type=time]:focus{outline:none;border-color:var(--ac);}"
".toggle{position:relative;display:inline-block;width:42px;height:24px;cursor:pointer;}"
".toggle input{opacity:0;width:0;height:0;}"
".slider{position:absolute;inset:0;background:var(--bd);border-radius:24px;transition:.3s;}"
".toggle input:checked+.slider{background:var(--ac);}"
".status-pill{display:inline-flex;align-items:center;gap:6px;padding:5px 12px;border-radius:20px;font-size:12px;font-weight:600;}"
".pill-on{background:rgba(34,197,94,.12);color:var(--gr);border:1px solid var(--gr);}"
".pill-off{background:rgba(148,163,184,.1);color:var(--mu);border:1px solid var(--bd);}"
".pill-dot{width:7px;height:7px;border-radius:50%;background:currentColor;display:inline-block;}"
".btn-group{display:flex;gap:8px;flex-wrap:wrap;}"
".btn-sm{padding:6px 16px;font-size:12px;border:none;border-radius:6px;font-weight:600;cursor:pointer;}"
".btn-on{background:rgba(34,197,94,.15);color:var(--gr);}"
".btn-off{background:rgba(239,68,68,.15);color:var(--re);}"
".btn-sched{background:rgba(59,130,246,.15);color:var(--ac);}"
"</style></head><body>"
"<header>"
"<div class='dot' id='dot'></div>"
"<h1>Sensor Network Dashboard</h1>"
"<div class='meta' id='meta'>--:--:--</div>"
"</header>"
"<nav>"
"<div class='tab active' onclick=\"showTab('main',this)\">Main Unit</div>"
"<div class='tab' onclick=\"showTab('remote',this)\">Remote Units</div>"
"<div class='tab' onclick=\"showTab('config',this);loadConfig()\">Configuration</div>"
"<div class='tab' onclick=\"showTab('timer',this);loadTimer()\">Timer Relay</div>"
"</nav>"

"<div class='page active' id='tab-main'>"
"<div class='sec' style='margin-top:20px'>Live Readings</div>"
"<div class='cards'>"
"<div class='card' id='c-temp'><div class='lbl'>Water Temp</div><div class='val' id='v-temp'>--</div><div class='sub'>&deg;C</div></div>"
"<div class='card' id='c-float'><div class='lbl'>Float Switch</div><div class='val' id='v-float'>--</div><div class='sub'>tank level</div></div>"
"<div class='card' id='c-soil'><div class='lbl'>Soil Moisture</div><div class='val' id='v-soil'>--</div><div class='sub'>%</div></div>"
"<div class='card' id='c-pump'><div class='lbl'>Pump</div><div class='val' id='v-pump'>--</div><div class='sub' id='v-reason'>&nbsp;</div></div>"
"<div class='card' id='c-net'><div class='lbl'>Remote Units</div><div class='val' id='v-net'>--</div><div class='sub'>mesh</div></div>"
"</div>"
"<div class='sec'>Reading Log</div>"
"<div class='wrap'><table>"
"<thead><tr><th>Time</th><th>Water Temp</th><th>Float</th><th>Soil</th><th>Pump</th></tr></thead>"
"<tbody id='logBody'></tbody></table></div>"
"</div>"

"<div class='page' id='tab-remote'>"
"<div class='sec' style='margin-top:20px'>Connected Remote Units</div>"
"<div class='cards' id='rCards'><div style='color:var(--mu);padding:12px'>Waiting for remote units...</div></div>"
"<div class='sec'>Remote Unit Log</div>"
"<div class='wrap'><table>"
"<thead><tr><th>Unit</th><th>Sensor</th><th>Value</th><th>GPIO</th><th>Last Seen</th><th>Status</th></tr></thead>"
"<tbody id='rBody'></tbody></table></div>"
"</div>"


"<div class='page' id='tab-timer'>"
"<div class='sec' style='margin-top:20px'>Timer Relay Control</div>"
"<p style='font-size:12px;color:var(--mu);margin-bottom:18px'>Sets a daily on/off schedule for the dedicated timer relay on the Slave board (default D4/GPIO2). If the current time is already past the on time the relay activates immediately when saved.</p>"
"<div class='timer-card'>"
"<div class='timer-row'>"
"<div class='timer-lbl'>Status<div class='timer-sub'>Live relay state</div></div>"
"<div id='timerStatus'><span class='status-pill pill-off'><span class='pill-dot'></span> Loading...</span></div>"
"</div>"
"<div class='timer-row'>"
"<div class='timer-lbl'>Enable Timer<div class='timer-sub'>Turn schedule on/off</div></div>"
"<label class='toggle'><input type='checkbox' id='timerEnabled' onchange='onTimerChange()'><span class='slider'></span></label>"
"<span id='timerEnabledLbl' style='font-size:12px;color:var(--mu);margin-left:6px'>Disabled</span>"
"</div>"
"<div class='timer-row'>"
"<div class='timer-lbl'>Turn ON at<div class='timer-sub'>Daily, 24h format</div></div>"
"<input type='time' id='timerOn' onchange='onTimerChange()'>"
"</div>"
"<div class='timer-row'>"
"<div class='timer-lbl'>Turn OFF at<div class='timer-sub'>Daily, 24h format</div></div>"
"<input type='time' id='timerOff' onchange='onTimerChange()'>"
"</div>"
"<div class='timer-row'>"
"<div class='timer-lbl'>Manual Override<div class='timer-sub'>Bypasses schedule until midnight</div></div>"
"<div class='btn-group'>"
"<button class='btn-sm btn-on' onclick='timerOverride(\"manual_on\")'>Force ON</button>"
"<button class='btn-sm btn-off' onclick='timerOverride(\"manual_off\")'>Force OFF</button>"
"<button class='btn-sm btn-sched' onclick='timerOverride(\"schedule\")'>Resume Schedule</button>"
"</div></div>"
"</div>"
"<div style='margin-top:14px;display:flex;gap:10px;align-items:center'>"
"<button class='btn btn-save' id='btnTimerSave' onclick='saveTimer()'>Save Schedule</button>"
"<span class='cfg-status' id='timerSaveStatus' style='display:none;margin-left:10px'></span>"
"</div>"
"<div style='margin-top:20px;padding:12px 14px;background:rgba(245,158,11,.06);border:1px solid rgba(245,158,11,.25);border-radius:6px;font-size:12px;color:var(--mu)'>"
"<strong style='color:var(--am)'>Overnight schedules</strong> are supported: set ON time later than OFF time (e.g. ON 22:00, OFF 06:00). Manual overrides are cleared automatically at midnight."
"</div>"
"</div>"

"<div class='page' id='tab-config'>"
"<div class='sec' style='margin-top:20px'>Slave Pin Assignments</div>"
"<p style='font-size:12px;color:var(--mu);margin-bottom:18px'>"
"Select the GPIO pin each sensor is wired to on the Slave board. "
"Changes are saved to Master EEPROM and applied to the Slave immediately. "
"Soil Moisture is always A0 (only analog pin on ESP8266).</p>"
"<div id='cfgRows'><div style='color:var(--mu);padding:12px;font-size:13px'>Loading...</div></div>"
"<div style='margin-top:20px'>"
"<button class='btn btn-save' id='btnSave' onclick='saveConfig()' disabled>Apply &amp; Save</button>"
"</div>"
"<div class='cfg-status' id='cfgStatus'></div>"
"<div style='margin-top:24px;padding:12px 14px;background:rgba(245,158,11,.06);"
"border:1px solid rgba(245,158,11,.25);border-radius:6px;font-size:12px;color:var(--mu)'>"
"<strong style='color:var(--am)'>Boot-sensitive pins (marked *)</strong> — "
"D3/GPIO0, D4/GPIO2, D8/GPIO15 must be in the correct state at power-on. "
"D3/GPIO0 is the default relay pin and has a 10k pull-down fitted."
"</div>"
"</div>"

"<script>"
"function showTab(id,el){"
"document.querySelectorAll('.page').forEach(p=>p.classList.remove('active'));"
"document.querySelectorAll('.tab').forEach(t=>t.classList.remove('active'));"
"document.getElementById('tab-'+id).classList.add('active');el.classList.add('active');}"
"function sc(id,v){const e=document.getElementById(id);if(e)e.textContent=v;}"
"function si(id,v){const e=document.getElementById(id);if(e)e.innerHTML=v;}"
"function cls(id,c){const e=document.getElementById(id);if(e)e.className='card '+c;}"

"async function fetchState(){"
"try{"
"const d=await(await fetch('/api/state')).json();"
"document.getElementById('dot').className='dot'+(d.slave_online?'':' off');"
"const ntpOk=d.ntp_synced!==false;"
"document.getElementById('meta').textContent=ntpOk?d.time+'  |  '+d.date:'NTP syncing...';"
"document.getElementById('dot').title=ntpOk?'NTP synced':'Waiting for NTP sync';"
"document.getElementById('dot').style.opacity=ntpOk?'1':'0.4';"
"sc('v-temp',d.water_temp.toFixed(1));"
"cls('c-temp',d.water_temp>30?'warn':'hi');"
"sc('v-float',d.float_state?'FULL':'EMPTY');"
"cls('c-float',d.float_state?'hi':'lo');"
"sc('v-soil',d.soil_moisture.toFixed(0)+'%');"
"cls('c-soil',d.soil_moisture<20?'warn':'hi');"
"sc('v-pump',d.pump_state?'ON':'OFF');"
"cls('c-pump',d.pump_state?'warn':'lo');"
"sc('v-reason',d.pump_reason||'standby');"
"sc('v-net',d.mesh_node_count);"
"cls('c-net',d.mesh_node_count>0?'hi':'lo');"
"if(document.getElementById('tab-timer').classList.contains('active'))"
"  updateTimerStatus(d.timer_on,d.timer_reason);"
"}catch(e){}}"

"async function fetchLog(){"
"try{const d=await(await fetch('/api/log')).json();"
"si('logBody',d.rows.join(''));}catch(e){}}"

"async function fetchRemotes(){"
"try{"
"const d=await(await fetch('/api/remotes')).json();"
"const units=d.units||[];"
"if(!units.length){"
"si('rCards','<div style=\"color:var(--mu);padding:12px\">No remote units connected.</div>');"
"si('rBody','');return;}"
"si('rCards',units.map(u=>{"
"const on=u.age_ms<15000;"
"return`<div class='card ${on?'hi':'err'}'>`"
"+`<div class='lbl'>Unit ${u.unit_id}</div>`"
"+`<div class='val'>${u.value.toFixed(1)}<span style='font-size:13px;font-weight:400'> ${u.unit_label}</span></div>`"
"+`<div class='sub'>${u.sensor} &middot; GPIO${u.gpio}</div>`"
"+`<div class='sub' style='margin-top:6px'><span class='badge ${on?'online':'offline'}'>${on?'ONLINE':'OFFLINE'}</span></div>`"
"+'</div>';}).join(''));"
"si('rBody',units.map(u=>{"
"const on=u.age_ms<15000;"
"const s=(u.age_ms/1000).toFixed(0)+'s ago';"
"return`<tr><td><strong>${u.unit_id}</strong></td><td>${u.sensor}</td>`"
"+`<td>${u.value.toFixed(1)} ${u.unit_label}</td><td>GPIO${u.gpio}</td>`"
"+`<td>${s}</td><td><span class='badge ${on?'online':'offline'}'>${on?'ONLINE':'OFFLINE'}</span></td></tr>`;}).join(''));"
"}catch(e){}}"

"let cfgData=null;"
"async function loadConfig(){"
"try{"
"const d=await(await fetch('/api/config')).json();"
"cfgData=d;"
"const SENSORS=["
"  {key:'temp_pin',  en:'en_temp',  label:'DS18B20 Water Temp', sub:'1-Wire data line'},"
"  {key:'float_pin', en:'en_float', label:'Float Switch',    sub:'Digital DO — HIGH=full, LOW=empty'},"
"  {key:'relay_pin', en:'en_relay', label:'Pump Relay / NPN Base', sub:'Transistor base via 1k resistor'},"
"  {key:'timer_pin', en:'en_timer', label:'Timer Relay / NPN Base',sub:'Transistor base via 1k resistor — D4/GPIO2 default'}"
"];"
"const SOIL_EN_KEY='en_soil';"
"const BOOT=[0,2,15];"
"const html=SENSORS.map(s=>{"
"  const opts=d.safe_gpios.map(g=>{"
"  const boot=BOOT.includes(g.gpio);"
"  return`<option value='${g.gpio}'${d[s.key]===g.gpio?' selected':''}>${g.name}${boot?' *':''}</option>`;"
"  }).join('');"
"  const enChk=`<label style='display:flex;align-items:center;gap:5px;font-size:12px;color:var(--mu);cursor:pointer'>`"
"  +`<input type='checkbox' id='chk_${s.en}' onchange='onCfgChange()' style='cursor:pointer'> Connected</label>`;"
"  return`<div class='cfg-row'>`"
"  +`<div class='cfg-lbl'>${s.label}<div class='cfg-sub'>${s.sub}</div></div>`"
"  +`<select id='sel_${s.key}' onchange='onCfgChange()'>${opts}</select>`"
"  +enChk"
"  +'</div>';"
"}).join('')"
"+'<div class=\"cfg-row\"><div class=\"cfg-lbl\">Soil Moisture<div class=\"cfg-sub\">Analog AOUT</div></div>'"
"+'<span style=\"color:var(--mu);font-size:13px\">A0 (fixed)</span>'"
"+'<label style=\"display:flex;align-items:center;gap:5px;font-size:12px;color:var(--mu);cursor:pointer\">'"
"+'<input type=\"checkbox\" id=\"chk_en_soil\" onchange=\"onCfgChange()\" style=\"cursor:pointer\"> Connected</label>'"
"+'</div>';"
"document.getElementById('cfgRows').innerHTML=html;"
"document.getElementById('btnSave').disabled=false;"
"SENSORS.forEach(s=>{"
"  const chk=document.getElementById('chk_'+s.en);"
"  if(chk) chk.checked = d[s.en]!==false;"
"  const sel=document.getElementById('sel_'+s.key);"
"  if(sel) sel.disabled = d[s.en]===false;"
"});"
"const soilChk=document.getElementById('chk_en_soil');"
"if(soilChk) soilChk.checked = d.en_soil!==false;"
"showReconfigStatus(d.reconfig_status,d.reconfig_err);"
"applyDeviceVisibility(d);"
"}catch(e){"
"document.getElementById('cfgRows').innerHTML='<div style=\"color:var(--re);padding:12px\">Failed to load config.</div>';"
"}}"

"function onCfgChange(){"
"if(!cfgData)return;"
"SENSORS.forEach(s=>{"
"  const chk=document.getElementById('chk_'+s.en);"
"  const sel=document.getElementById('sel_'+s.key);"
"  if(chk&&sel) sel.disabled=!chk.checked;"
"});"
"const vals=SENSORS.filter(s=>{"
"  const chk=document.getElementById('chk_'+s.en);"
"  return !chk||chk.checked;"
"}).map(s=>parseInt(document.getElementById('sel_'+s.key).value));"
"const unique=new Set(vals).size===vals.length;"
"document.getElementById('btnSave').disabled=!unique;"
"if(!unique)showStatus('err','Two or more connected devices share the same pin.');else hideStatus();}"

"async function saveConfig(){"
"const payload={};"
"['temp_pin','float_pin','relay_pin','timer_pin'].forEach(k=>{payload[k]=parseInt(document.getElementById('sel_'+k).value);});"
"SENSORS.forEach(s=>{"
"  const chk=document.getElementById('chk_'+s.en);"
"  payload[s.en]=chk?chk.checked:true;"
"});"
"const soilChk=document.getElementById('chk_en_soil');"
"payload.en_soil=soilChk?soilChk.checked:true;"
"showStatus('wait','Saving and applying to Slave...');"
"document.getElementById('btnSave').disabled=true;"
"try{"
"const r=await fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)});"
"const d=await r.json();"
"if(d.ok){showStatus('wait','Waiting for Slave acknowledgement...');setTimeout(()=>pollReconfigStatus(0),1000);}"
"else{showStatus('err','Error: '+(d.reason||'unknown'));document.getElementById('btnSave').disabled=false;}"
"}catch(e){showStatus('err','Network error.');document.getElementById('btnSave').disabled=false;}}"

"async function pollReconfigStatus(attempt){"
"if(attempt>8){showStatus('err','No acknowledgement from Slave. Check UART connection.');return;}"
"try{"
"const d=await(await fetch('/api/config')).json();"
"if(d.reconfig_status===2)showStatus('ok','Slave confirmed — pin config applied.');"
"else if(d.reconfig_status===4)showStatus('err','Slave rejected: '+(d.reconfig_err||'error'));"
"else if(d.reconfig_status===3)showStatus('err','Slave did not respond — check UART wiring and that both boards are powered.');"
"else setTimeout(()=>pollReconfigStatus(attempt+1),800);"
"}catch(e){setTimeout(()=>pollReconfigStatus(attempt+1),800);}}"

"function showReconfigStatus(code,err){"
"if(code===2)showStatus('ok','Last save: Slave confirmed.');"
"else if(code===3)showStatus('err','Slave did not respond (check UART wiring and that both boards are powered). Master will retry automatically on next save.');"
"else if(code===4)showStatus('err','Last save: Slave rejected — '+err);}"
""
"function applyDeviceVisibility(d){"
"const map={"
"  'c-temp':d.en_temp,'c-float':d.en_float,"
"  'c-soil':d.en_soil,'c-pump':d.en_relay"
"};"
"Object.entries(map).forEach(([id,en])=>{"
"  const el=document.getElementById(id);"
"  if(el) el.style.display=(en===false)?'none':'';"
"});"
"}"
"function showStatus(type,msg){const el=document.getElementById('cfgStatus');el.className='cfg-status '+type;el.textContent=msg;el.style.display='block';}"
"function hideStatus(){document.getElementById('cfgStatus').style.display='none';}"


"let timerLoaded=false;"
"async function loadTimer(){"
"try{"
"const d=await(await fetch('/api/timer')).json();"
"document.getElementById('timerEnabled').checked=d.enabled;"
"document.getElementById('timerEnabledLbl').textContent=d.enabled?'Enabled':'Disabled';"
"const pad=n=>String(n).padStart(2,'0');"
"document.getElementById('timerOn').value=pad(d.on_h)+':'+pad(d.on_m);"
"document.getElementById('timerOff').value=pad(d.off_h)+':'+pad(d.off_m);"
"updateTimerStatus(d.timer_on,d.timer_reason);"
"}catch(e){}}"

"function onTimerChange(){"
"const en=document.getElementById('timerEnabled').checked;"
"document.getElementById('timerEnabledLbl').textContent=en?'Enabled':'Disabled';}"

"function updateTimerStatus(on,reason){"
"const el=document.getElementById('timerStatus');"
"const r=reason||'';"
"el.innerHTML=on"
"  ?'<span class=\"status-pill pill-on\"><span class=\"pill-dot\"></span> ON &mdash; '+r+'</span>'"
"  :'<span class=\"status-pill pill-off\"><span class=\"pill-dot\"></span> OFF &mdash; '+r+'</span>';}"

"async function saveTimer(){"
"const tv=document.getElementById('timerOn').value||'08:00';"
"const fv=document.getElementById('timerOff').value||'22:00';"
"const [oh,om]=tv.split(':').map(Number);"
"const [fh,fm]=fv.split(':').map(Number);"
"const en=document.getElementById('timerEnabled').checked;"
"const payload={on_h:oh,on_m:om,off_h:fh,off_m:fm,enabled:en,override:'schedule'};"
"const st=document.getElementById('timerSaveStatus');"
"st.className='cfg-status wait';st.textContent='Saving...';st.style.display='inline-block';"
"try{"
"const r=await fetch('/api/timer',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)});"
"const d=await r.json();"
"if(d.ok){st.className='cfg-status ok';st.textContent='Saved \u2014 relay updated immediately if needed.';}"
"else{st.className='cfg-status err';st.textContent='Error: '+(d.reason||'unknown');}"
"}catch(e){st.className='cfg-status err';st.textContent='Network error.';}"
"setTimeout(()=>loadTimer(),1500);}"

"async function timerOverride(mode){"
"const st=document.getElementById('timerSaveStatus');"
"st.className='cfg-status wait';st.textContent='Applying...';st.style.display='inline-block';"
"try{"
"await fetch('/api/timer',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({override:mode})});"
"setTimeout(()=>{loadTimer();},1000);"
"}catch(e){st.className='cfg-status err';st.textContent='Network error.';}}"

"fetchState();fetchLog();fetchRemotes();"
"setInterval(fetchState,3000);setInterval(fetchLog,3000);setInterval(fetchRemotes,5000);"
"</script></body></html>"
  ));
}
