// ============================================================
//  SLAVE ESP8266 — Mesh Host + Sensor Hub + Timer Relay
//
//  Sensors:
//    DS18B20 waterproof probe  — 1-Wire water temperature
//    Float switch              — digital DO, pump control
//                                HIGH = tank full (float up)
//                                LOW  = tank empty (float down)
//    Capacitive soil sensor    — analog A0, monitoring only
//
//  Relays:
//    Pump relay  — controlled by float switch
//      ON  when float switch LOW  (tank empty — needs filling)
//      OFF when float switch HIGH (tank full)
//      30s hard safety cutoff always active
//
//    Timer relay — controlled by daily schedule from Master
//      ON  at on_hour:on_min each day (or immediately if
//          current time is already past on time)
//      OFF at off_hour:off_min each day
//      Manual override: manual_on / manual_off from dashboard
//      Override cleared at midnight or when timer re-enabled
//
//  UART commands from Master:
//    {"cmd":"time",    "time":"HH:MM:SS","date":"YYYY/MM/DD"}
//    {"cmd":"reconfig","temp_pin":N,"float_pin":N,
//                      "relay_pin":N,"timer_pin":N}
//    {"cmd":"timer",   "on_h":8,"on_m":0,"off_h":22,"off_m":0,
//                      "enabled":true,"override":"schedule"}
//      override values: "schedule" | "manual_on" | "manual_off"
//
//  UART events to Master:
//    {"event":"pump_change",  "pump_state":bool,"reason":"..."}
//    {"event":"timer_change", "timer_on":bool,  "reason":"..."}
//    {"event":"reconfig_ok",  ...}
//    {"event":"reconfig_err", "reason":"duplicate_pins"}
//
//  Libraries:
//    painlessMesh v1.4.7+, ArduinoJson v6.x,
//    OneWire, DallasTemperature
//
//  Default wiring:
//    DS18B20 DATA   -> D5 (GPIO14)  [4.7k pull-up to 3V3]
//    Float switch   -> D6 (GPIO12)  [INPUT_PULLUP; HIGH=full, LOW=empty]
//    Soil AOUT      -> A0           [voltage divider to 1V max]
//    Pump relay NPN -> D3 (GPIO0)   [1k base + 10k pull-down]
//    Timer relay NPN-> D4 (GPIO2)   [1k base + 10k pull-down]
//    Master RX      -> TX (GPIO1)   [disconnect before flashing]
//    Master TX      -> RX (GPIO3)   [disconnect before flashing]
// ============================================================

#include <Arduino.h>
#include <painlessMesh.h>
#include <ArduinoJson.h>
#include <OneWire.h>
#include <DallasTemperature.h>

// ---- Mesh config -------------------------------------------
#define MESH_PREFIX           "SensorMesh"
#define MESH_PASSWORD         "meshpassword"
#define MESH_PORT             5555
#define UART_BAUD             115200

// ---- Default GPIO assignments ------------------------------
#define DEFAULT_TEMP_PIN      14   // GPIO14 = D5
#define DEFAULT_FLOAT_PIN     12   // GPIO12 = D6  float switch
#define DEFAULT_RELAY_PIN     0    // GPIO0  = D3  boot-sensitive
#define DEFAULT_TIMER_PIN     2    // GPIO2  = D4  boot-sensitive

// ---- Pump runtime limit ------------------------------------
#define PUMP_MAX_RUNTIME_MS   30000UL

// ---- Intervals ---------------------------------------------
#define SENSOR_INTERVAL_MS    1000UL
#define BROADCAST_INTERVAL_MS 3000UL

// ---- DS18B20 timing ----------------------------------------
#define DS18B20_RESOLUTION    9
#define DS18B20_CONV_MS       100UL
#define DS18B20_READ_INTERVAL 5000UL

// ---- Soil ADC calibration ----------------------------------
#define SOIL_DRY_ADC          1023
#define SOIL_WET_ADC          400

// ---- Runtime pin config ------------------------------------
struct PinConfig {
  uint8_t tempPin  = DEFAULT_TEMP_PIN;
  uint8_t floatPin = DEFAULT_FLOAT_PIN;
  uint8_t relayPin = DEFAULT_RELAY_PIN;
  uint8_t timerPin = DEFAULT_TIMER_PIN;
};
PinConfig pins;

// Per-device enabled flags — updated via reconfig command from Master
struct DeviceEnabled {
  bool temp  = true;
  bool Float = true;   // float switch (reserved word avoidance: capital F)
  bool soil  = true;
  bool relay = true;
  bool timer = true;
};
DeviceEnabled devEn;

// ---- Timer schedule ----------------------------------------
struct TimerSchedule {
  uint8_t  onHour    = 8;
  uint8_t  onMin     = 0;
  uint8_t  offHour   = 22;
  uint8_t  offMin    = 0;
  bool     enabled   = false;
  // override: 0=schedule, 1=manual_on, 2=manual_off
  uint8_t  override  = 0;
};
TimerSchedule timer;

// ---- Sensor objects ----------------------------------------
OneWire*           oneWireBus  = nullptr;
DallasTemperature* tempSensor  = nullptr;
DeviceAddress      probeAddr;
bool               probeFound  = false;
unsigned long      lastTempReq = 0;
bool               convPending = false;

void initTempSensor() {
  if (tempSensor) { delete tempSensor; tempSensor = nullptr; }
  if (oneWireBus) { delete oneWireBus; oneWireBus = nullptr; }
  probeFound  = false;
  convPending = false;
  lastTempReq = 0;
  oneWireBus  = new OneWire(pins.tempPin);
  tempSensor  = new DallasTemperature(oneWireBus);
  tempSensor->begin();
  if (tempSensor->getDeviceCount() > 0 &&
      tempSensor->getAddress(probeAddr, 0)) {
    probeFound = true;
    tempSensor->setResolution(probeAddr, DS18B20_RESOLUTION);
    tempSensor->setWaitForConversion(false);
    tempSensor->requestTemperaturesByAddress(probeAddr);
    lastTempReq = millis();
    convPending = true;
  }
}

void initFloatPin() {
  // INPUT_PULLUP: switch pulls to GND when open (empty).
  // Float UP (tank full)  = HIGH via pull-up.
  // Float DOWN (tank empty) = LOW  via pull-up.
  pinMode(pins.floatPin, INPUT_PULLUP);
}

void initRelayPin() {
  pinMode(pins.relayPin, OUTPUT);
  digitalWrite(pins.relayPin, HIGH);  // active-LOW: HIGH = relay off at boot
}

void initTimerPin() {
  pinMode(pins.timerPin, OUTPUT);
  digitalWrite(pins.timerPin, HIGH);  // active-LOW: HIGH = relay off at boot
}

// ---- Live state --------------------------------------------
painlessMesh mesh;
Scheduler   scheduler;

struct State {
  float         waterTemp    = 0.0f;
  int           floatState   = 0;    // HIGH=full, LOW=empty
  float         soilMoisture = 0.0f;
  bool          pumpState    = false;
  String        pumpReason   = "standby";
  unsigned long pumpOnAt     = 0;
  bool          timerRelayOn = false;
  String        timerReason  = "disabled";
  // Previous float state — used for change detection
  int           prevFloatState = -1;  // -1 = uninitialised
  // Current time received from Master
  char          timeStr[10]  = "--:--:--";
  char          dateStr[12]  = "----/--/--";
  uint8_t       curHour      = 0;
  uint8_t       curMin       = 0;
  bool          timeValid    = false;
  uint8_t       lastMidnightMin = 255;
};
State state;

const int MAX_RELAY = 8;
String    relayQueue[MAX_RELAY];
int       relayLen  = 0;
String    uartBuf   = "";

// ---- Forward declarations ----------------------------------
void taskSensorsCallback();
void taskBroadcastCallback();
void sendFloatUpdate();
void taskPumpCallback();
void taskTimerCallback();
void setPump(bool on, const char* reason);
void setTimerRelay(bool on, const char* reason);
void evaluateTimer();
void onMeshMsg(uint32_t from, String& msg);
void onMeshJoin(uint32_t nodeId);
void onMeshDrop(uint32_t nodeId);
void readUart();
void applyPinConfig(uint8_t tempPin, uint8_t floatPin,
                    uint8_t relayPin, uint8_t timerPin);

Task taskSensors  (SENSOR_INTERVAL_MS,    TASK_FOREVER, &taskSensorsCallback);
Task taskBroadcast(BROADCAST_INTERVAL_MS, TASK_FOREVER, &taskBroadcastCallback);
Task taskPump     (2000,                  TASK_FOREVER, &taskPumpCallback);
Task taskTimer    (10000,                 TASK_FOREVER, &taskTimerCallback); // check every 10s

// ---- Setup -------------------------------------------------
void setup() {
  Serial.begin(UART_BAUD);
  initFloatPin();
  initRelayPin();
  initTimerPin();
  initTempSensor();

  mesh.setDebugMsgTypes(0);
  mesh.init(MESH_PREFIX, MESH_PASSWORD, &scheduler, MESH_PORT, WIFI_AP_STA);
  mesh.onReceive(&onMeshMsg);
  mesh.onNewConnection(&onMeshJoin);
  mesh.onDroppedConnection(&onMeshDrop);

  scheduler.addTask(taskSensors);
  scheduler.addTask(taskBroadcast);
  scheduler.addTask(taskPump);
  scheduler.addTask(taskTimer);
  taskSensors.enable();
  taskBroadcast.enable();
  taskPump.enable();
  taskTimer.enable();
}

// ---- Loop --------------------------------------------------
void loop() {
  mesh.update();
  readUart();
  if (state.pumpState && millis() - state.pumpOnAt > PUMP_MAX_RUNTIME_MS)
    setPump(false, "safety_timeout");
}

// ---- Sensors -----------------------------------------------
void taskSensorsCallback() {
  unsigned long now = millis();

  // DS18B20 async read (skipped if disabled)
  if (devEn.temp) {
    if (probeFound && convPending && (now - lastTempReq >= DS18B20_CONV_MS)) {
      float t = tempSensor->getTempC(probeAddr);
      if (t > -100.0f) state.waterTemp = t;
      convPending = false;
    }
    if (probeFound && !convPending && (now - lastTempReq >= DS18B20_READ_INTERVAL)) {
      tempSensor->requestTemperaturesByAddress(probeAddr);
      lastTempReq = now;
      convPending = true;
    }
    if (!probeFound && (now - lastTempReq >= DS18B20_READ_INTERVAL))
      initTempSensor();
  }

  int fs = devEn.Float ? digitalRead(pins.floatPin) : LOW;

  // Send an immediate update to Master on state change so the
  // dashboard reflects it within ~1 second rather than waiting
  // up to 3 seconds for the next broadcast cycle.
  if (fs != state.prevFloatState) {
    state.floatState     = fs;
    state.prevFloatState = fs;
    sendFloatUpdate();
  } else {
    state.floatState = fs;
  }

  if (devEn.soil) {
    int raw            = analogRead(A0);
    int pct            = map(raw, SOIL_DRY_ADC, SOIL_WET_ADC, 0, 100);
    state.soilMoisture = (float)constrain(pct, 0, 100);
  }
}

// ---- Immediate float switch update -------------------------
//  Sent to Master as soon as the float switch changes state.
void sendFloatUpdate() {
  StaticJsonDocument<128> doc;
  doc["float_update"] = true;
  doc["float_state"]  = state.floatState;
  doc["pump_state"]   = state.pumpState;
  doc["pump_reason"]  = state.pumpReason;
  serializeJson(doc, Serial);
  Serial.println();
}

// ---- Pump logic --------------------------------------------
//  Float switch wiring:
//    Float UP   (tank full)  = HIGH via INPUT_PULLUP
//    Float DOWN (tank empty) = LOW  via INPUT_PULLUP (pulled to GND)
//
//  Pump ON  when float LOW  (tank empty — needs filling)
//  Pump OFF when float HIGH (tank full)
//  Pump OFF (safety) after PUMP_MAX_RUNTIME_MS (in loop())
void taskPumpCallback() {
  if (!devEn.relay) {
    if (state.pumpState) setPump(false, "relay_disabled");
    return;
  }
  bool tankEmpty = (state.floatState == LOW);
  bool tankFull  = (state.floatState == HIGH);

  if (!state.pumpState && tankEmpty)
    setPump(true,  "float_low");
  if ( state.pumpState && tankFull)
    setPump(false, "float_high");
}

void setPump(bool on, const char* reason) {
  state.pumpState  = on;
  state.pumpReason = reason;
  digitalWrite(pins.relayPin, on ? LOW : HIGH);  // active-LOW relay
  if (on) state.pumpOnAt = millis();
  StaticJsonDocument<96> doc;
  doc["event"]      = "pump_change";
  doc["pump_state"] = on;
  doc["reason"]     = reason;
  serializeJson(doc, Serial); Serial.println();
}

// ---- Timer relay logic (checked every 10 seconds) ----------
void taskTimerCallback() {
  if (!state.timeValid) return;

  // Midnight reset — clear manual override at 00:00
  if (state.curHour == 0 && state.curMin == 0 &&
      state.lastMidnightMin != 0) {
    state.lastMidnightMin = 0;
    if (timer.override != 0) {
      timer.override = 0; // revert to schedule
    }
  } else if (state.curMin != 0) {
    state.lastMidnightMin = state.curMin;
  }

  evaluateTimer();
}

// Convert HH:MM to minutes-since-midnight for easy comparison
static uint16_t toMins(uint8_t h, uint8_t m) { return h * 60 + m; }

void evaluateTimer() {
  if (!devEn.timer) {
    if (state.timerRelayOn) setTimerRelay(false, "relay_disabled");
    return;
  }
  if (!timer.enabled) {
    if (state.timerRelayOn) setTimerRelay(false, "disabled");
    return;
  }

  // Manual override takes priority
  if (timer.override == 1) { // manual_on
    if (!state.timerRelayOn) setTimerRelay(true, "manual_on");
    return;
  }
  if (timer.override == 2) { // manual_off
    if (state.timerRelayOn) setTimerRelay(false, "manual_off");
    return;
  }

  // Schedule mode
  uint16_t now    = toMins(state.curHour, state.curMin);
  uint16_t onMins = toMins(timer.onHour, timer.onMin);
  uint16_t offMins= toMins(timer.offHour, timer.offMin);

  bool shouldBeOn;
  if (onMins < offMins) {
    // Normal day schedule: e.g. on=08:00, off=22:00
    shouldBeOn = (now >= onMins && now < offMins);
  } else {
    // Overnight schedule: e.g. on=22:00, off=06:00
    shouldBeOn = (now >= onMins || now < offMins);
  }

  if (shouldBeOn  && !state.timerRelayOn) setTimerRelay(true,  "schedule");
  if (!shouldBeOn &&  state.timerRelayOn) setTimerRelay(false, "schedule");
}

void setTimerRelay(bool on, const char* reason) {
  state.timerRelayOn = on;
  state.timerReason  = reason;
  digitalWrite(pins.timerPin, on ? LOW : HIGH);  // active-LOW relay
  StaticJsonDocument<96> doc;
  doc["event"]     = "timer_change";
  doc["timer_on"]  = on;
  doc["reason"]    = reason;
  serializeJson(doc, Serial); Serial.println();
}

// ---- Broadcast to Master (every 3 seconds) -----------------
void taskBroadcastCallback() {
  StaticJsonDocument<512> doc;
  doc["water_temp"]      = state.waterTemp;
  doc["float_state"]     = state.floatState;
  doc["soil_moisture"]   = state.soilMoisture;
  doc["pump_state"]      = state.pumpState;
  doc["pump_reason"]     = state.pumpReason;
  doc["timer_on"]        = state.timerRelayOn;
  doc["timer_reason"]    = state.timerReason;
  doc["time"]            = state.timeStr;
  doc["date"]            = state.dateStr;
  auto nodeList          = mesh.getNodeList();
  doc["mesh_node_count"] = (int)nodeList.size();
  JsonArray nodes        = doc.createNestedArray("mesh_nodes");
  for (auto& n : nodeList) { char b[12]; snprintf(b,12,"%u",n); nodes.add(b); }
  serializeJson(doc, Serial); Serial.println();
  for (int i = 0; i < relayLen; i++) Serial.println(relayQueue[i]);
  relayLen = 0;
}

// ---- Mesh callbacks ----------------------------------------
void onMeshMsg(uint32_t from, String& msg) {
  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, msg) != DeserializationError::Ok) return;
  if (!doc.containsKey("unit") || !doc.containsKey("sensor")) return;
  if (relayLen < MAX_RELAY) relayQueue[relayLen++] = msg;
}
void onMeshJoin(uint32_t nodeId) {
  StaticJsonDocument<64> doc; doc["event"]="node_join"; doc["node_id"]=nodeId;
  serializeJson(doc, Serial); Serial.println();
}
void onMeshDrop(uint32_t nodeId) {
  StaticJsonDocument<64> doc; doc["event"]="node_drop"; doc["node_id"]=nodeId;
  serializeJson(doc, Serial); Serial.println();
}

// ---- UART — receive commands from Master -------------------
void readUart() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      uartBuf.trim();
      if (uartBuf.length() > 1) {
        StaticJsonDocument<256> doc;
        if (deserializeJson(doc, uartBuf) == DeserializationError::Ok) {
          const char* cmd = doc["cmd"];

          // ---- Time sync ----
          if (cmd && strcmp(cmd, "time") == 0) {
            const char* t = doc["time"];
            const char* d = doc["date"];
            if (t) {
              strncpy(state.timeStr, t, sizeof(state.timeStr)-1);
              // Parse HH:MM from "HH:MM:SS"
              if (strlen(t) >= 5) {
                state.curHour  = (t[0]-'0')*10 + (t[1]-'0');
                state.curMin   = (t[3]-'0')*10 + (t[4]-'0');
                state.timeValid = true;
              }
            }
            if (d) strncpy(state.dateStr, d, sizeof(state.dateStr)-1);
            // Evaluate timer immediately on new time
            evaluateTimer();
          }

          // ---- Timer schedule ----
          else if (cmd && strcmp(cmd, "timer") == 0) {
            timer.onHour  = doc["on_h"]   | timer.onHour;
            timer.onMin   = doc["on_m"]   | timer.onMin;
            timer.offHour = doc["off_h"]  | timer.offHour;
            timer.offMin  = doc["off_m"]  | timer.offMin;
            timer.enabled = doc["enabled"]| timer.enabled;
            // override string: "schedule"|"manual_on"|"manual_off"
            if (doc.containsKey("override")) {
              const char* ov = doc["override"];
              if      (strcmp(ov, "manual_on")  == 0) timer.override = 1;
              else if (strcmp(ov, "manual_off") == 0) timer.override = 2;
              else                                     timer.override = 0;
            }
            // Re-evaluate immediately with updated schedule
            evaluateTimer();
          }

          // ---- Pin reconfig ----
          else if (cmd && strcmp(cmd, "reconfig") == 0) {
            uint8_t tp  = doc["temp_pin"]  | pins.tempPin;
            uint8_t fp  = doc["float_pin"] | pins.floatPin;
            uint8_t rp  = doc["relay_pin"] | pins.relayPin;
            uint8_t trp = doc["timer_pin"] | pins.timerPin;
            // Check all four pins are unique
            uint8_t all[4] = {tp, fp, rp, trp};
            bool dup = false;
            for (int i = 0; i < 4 && !dup; i++)
              for (int j = i+1; j < 4 && !dup; j++)
                if (all[i] == all[j]) dup = true;
            if (dup) {
              StaticJsonDocument<64> err;
              err["event"]="reconfig_err"; err["reason"]="duplicate_pins";
              serializeJson(err, Serial); Serial.println();
            } else {
              if (doc.containsKey("en_temp"))  devEn.temp  = doc["en_temp"];
              if (doc.containsKey("en_float")) devEn.Float = doc["en_float"];
              if (doc.containsKey("en_soil"))  devEn.soil  = doc["en_soil"];
              if (doc.containsKey("en_relay")) devEn.relay = doc["en_relay"];
              if (doc.containsKey("en_timer")) devEn.timer = doc["en_timer"];
              applyPinConfig(tp, fp, rp, trp);
            }
          }
        }
      }
      uartBuf = "";
    } else if (c != '\r' && uartBuf.length() < 256) {
      uartBuf += c;
    }
  }
}

// ---- Apply new pin config live -----------------------------
void applyPinConfig(uint8_t tempPin, uint8_t floatPin,
                    uint8_t relayPin, uint8_t timerPin) {
  // Safety: turn both relays off before changing pins
  if (state.pumpState) {
    digitalWrite(pins.relayPin, HIGH);
    state.pumpState  = false;
    state.pumpReason = "reconfig";
  }
  if (state.timerRelayOn) {
    digitalWrite(pins.timerPin, HIGH);
    state.timerRelayOn = false;
    state.timerReason  = "reconfig";
  }
  pinMode(pins.relayPin, INPUT);
  pinMode(pins.timerPin, INPUT);
  pinMode(pins.floatPin, INPUT);

  pins.tempPin  = tempPin;
  pins.floatPin = floatPin;
  pins.relayPin = relayPin;
  pins.timerPin = timerPin;

  initTempSensor();
  initFloatPin();
  initRelayPin();
  initTimerPin();

  StaticJsonDocument<96> ok;
  ok["event"]      = "reconfig_ok";
  ok["temp_pin"]   = pins.tempPin;
  ok["float_pin"]  = pins.floatPin;
  ok["relay_pin"]  = pins.relayPin;
  ok["timer_pin"]  = pins.timerPin;
  serializeJson(ok, Serial); Serial.println();
}
