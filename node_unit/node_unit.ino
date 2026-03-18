// ============================================================
//  NODE UNIT — ESP8266 NodeMCU V3 (8266MOD)
//  Remote Sensor Node for SensorMesh
//
//  Joins the painlessMesh network hosted by slave.ino.
//  Reads one sensor, shows live data on a local SSD1306 OLED,
//  and broadcasts JSON packets that the Slave relays to the
//  Master dashboard ("Remote Units" tab).
//
//  Supported sensor modes (set NODE_SENSOR_MODE below):
//    MODE_TEMP       — DS18B20 waterproof temperature probe (1-Wire)
//    MODE_SOIL       — Capacitive soil sensor analog AOUT  (A0)
//    MODE_WATERLEVEL — Capacitive water sensor digital DO  (D5/GPIO14)
//
//  Mesh packet format (matches what slave.ino relays to Master):
//    {
//      "unit":       "<NODE_UNIT_ID>",   // unique string label
//      "sensor":     "temp|soil|water",  // sensor type string
//      "value":      12.34,              // float reading
//      "unit_label": "°C|%|0/1",        // display unit
//      "gpio":       14                  // GPIO used for sensor
//    }
//
//  Libraries (install via Arduino Library Manager):
//    painlessMesh v1.4.7+
//    ArduinoJson  v6.x
//    Adafruit SSD1306
//    Adafruit GFX
//    OneWire            (only needed for MODE_TEMP)
//    DallasTemperature  (only needed for MODE_TEMP)
//
//  Wiring:
//    OLED SCL   -> D1 (GPIO5)   [10k pull-up to 3V3]  ← matches Master
//    OLED SDA   -> D2 (GPIO4)   [10k pull-up to 3V3]  ← matches Master
//    DS18B20 DATA  -> D5 (GPIO14)  [4.7k pull-up to 3V3]
//    Soil AOUT     -> A0           [voltage divider — keep <1V]
//    Water DO      -> D5 (GPIO14)  [INPUT]
//    Shared GND    -> GND
//    Power         -> 3V3 or VIN (5V on VIN pin)
//
//  NodeMCU V3 pin map used in this sketch:
//    D1 = GPIO5  (OLED SCL)
//    D2 = GPIO4  (OLED SDA)
//    D3 = GPIO0* D4 = GPIO2* D5 = GPIO14 (sensor)
//    D6 = GPIO12 D7 = GPIO13 D8 = GPIO15* A0 = ADC
//    (* boot-sensitive — avoid driving LOW at boot)
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <painlessMesh.h>
#include <ArduinoJson.h>

// ---- Sensor modes — must be numeric for #if to work correctly ---
#define MODE_TEMP        1
#define MODE_SOIL        2
#define MODE_WATERLEVEL  3

// ---- OLED (I2C: D1/D2) — matches Master wiring exactly ---------
#define OLED_SCL          5    // GPIO5 = D1
#define OLED_SDA          4    // GPIO4 = D2
#define OLED_RESET        -1
#define OLED_WIDTH        128
#define OLED_HEIGHT       64

// ---- Sensor mode: uncomment exactly ONE -------------------------
#define NODE_SENSOR_MODE  MODE_TEMP
//#define NODE_SENSOR_MODE  MODE_SOIL
//#define NODE_SENSOR_MODE  MODE_WATERLEVEL

// ---- Node identity (must be unique per unit on the mesh) --------
#define NODE_UNIT_ID      "NodeA"   // change per board: "NodeB", "NodeC" …

// ---- Mesh credentials — MUST match slave.ino exactly ------------
#define MESH_PREFIX       "SensorMesh"
#define MESH_PASSWORD     "meshpassword"
#define MESH_PORT         5555

// ---- Broadcast interval -----------------------------------------
#define BROADCAST_MS      3000UL    // send reading every 3 seconds

// ---- Mode-specific includes & pins -------------------------

#if NODE_SENSOR_MODE == MODE_TEMP
  #include <OneWire.h>
  #include <DallasTemperature.h>
  #define SENSOR_GPIO       14            // D5 — 1-Wire data line
  #define SENSOR_LABEL      "temp"
  #define SENSOR_UNIT       "\xC2" "\xB0" "C"  // °C  (UTF-8)

  #define DS18B20_RESOLUTION   9
  #define DS18B20_CONV_MS      100UL
  #define DS18B20_READ_MS      5000UL

  OneWire           oneWire(SENSOR_GPIO);
  DallasTemperature tempBus(&oneWire);
  DeviceAddress     probeAddr;
  bool              probeFound   = false;
  unsigned long     lastTempReq  = 0;
  bool              convPending  = false;
  float             lastTemp     = 0.0f;

  void initSensor() {
    tempBus.begin();
    if (tempBus.getDeviceCount() > 0 && tempBus.getAddress(probeAddr, 0)) {
      probeFound = true;
      tempBus.setResolution(probeAddr, DS18B20_RESOLUTION);
      tempBus.setWaitForConversion(false);
      tempBus.requestTemperaturesByAddress(probeAddr);
      lastTempReq = millis();
      convPending = true;
    }
  }

  float readSensor() {
    unsigned long now = millis();
    if (!probeFound) {
      // Retry probe discovery every 5 seconds
      if (now - lastTempReq >= DS18B20_READ_MS) initSensor();
      return lastTemp;
    }
    if (convPending && (now - lastTempReq >= DS18B20_CONV_MS)) {
      float t = tempBus.getTempC(probeAddr);
      if (t > -100.0f) lastTemp = t;
      convPending = false;
    }
    if (!convPending && (now - lastTempReq >= DS18B20_READ_MS)) {
      tempBus.requestTemperaturesByAddress(probeAddr);
      lastTempReq = now;
      convPending = true;
    }
    return lastTemp;
  }

#elif NODE_SENSOR_MODE == MODE_SOIL
  #define SENSOR_GPIO       17            // A0 — NodeMCU ADC (value 17 = A0)
  #define SENSOR_LABEL      "soil"
  #define SENSOR_UNIT       "%"

  // Calibration: adjust to your sensor in dry/submerged air
  #define SOIL_DRY_ADC      1023
  #define SOIL_WET_ADC      400

  void  initSensor() {}   // A0 is always input — nothing to init

  float readSensor() {
    int raw = analogRead(A0);
    int pct = map(raw, SOIL_DRY_ADC, SOIL_WET_ADC, 0, 100);
    return (float)constrain(pct, 0, 100);
  }

#elif NODE_SENSOR_MODE == MODE_WATERLEVEL
  #define SENSOR_GPIO       14            // D5 — capacitive DO pin
  #define SENSOR_LABEL      "water"
  #define SENSOR_UNIT       "0/1"         // 0 = dry, 1 = wet

  void  initSensor() { pinMode(SENSOR_GPIO, INPUT); }

  float readSensor() { return (float)digitalRead(SENSOR_GPIO); }

#else
  #error "Set NODE_SENSOR_MODE to MODE_TEMP, MODE_SOIL, or MODE_WATERLEVEL"
#endif

// ---- OLED --------------------------------------------------
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET);
bool oledOk = false;

// Startup splash — matches master.ino oledMsg() style exactly
void oledMsg(const String& msg) {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("NODE " NODE_UNIT_ID);
  display.println("--------------");
  display.println(msg);
  display.display();
  delay(1500);
}

// ---- Mesh state visible to OLED ---------------------------------
bool          meshConnected = false;
unsigned long lastBroadcastMs = 0;
float         lastSensorValue = 0.0f;
int           meshNodeCount   = 0;   // updated from any received mesh packet

unsigned long lastOledMs = 0;

// Live OLED — same layout rhythm as master.ino updateOled()
//
//  Line 0  (y=0):  NODE <ID>
//  Line 1  (y=11): <sensor label>: <value> <unit>
//  Line 2  (y=22): GPIO: <n>   Mode: <sensor type>
//  Line 3  (y=33): Mesh: <CONNECTED|SEARCHING>
//  Line 4  (y=44): Nodes: <count>
//  Line 5  (y=55): Tx: <s>s ago
//
void updateOled() {
  if (!oledOk) return;
  if (millis() - lastOledMs < 1000) return;
  lastOledMs = millis();

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  // Line 0 — node identity
  display.setCursor(0, 0);
  display.print("NODE ");
  display.println(NODE_UNIT_ID);

  // Line 1 — live reading
  display.setCursor(0, 11);
  display.print(SENSOR_LABEL);
  display.print(": ");
#if NODE_SENSOR_MODE == MODE_WATERLEVEL
  display.print(lastSensorValue == 1.0f ? "WET" : "DRY");
#else
  display.print(lastSensorValue, 1);
  display.print(" ");
  display.print(SENSOR_UNIT);
#endif

  // Line 2 — GPIO / mode
  display.setCursor(0, 22);
  display.print("GPIO:");
  display.print(SENSOR_GPIO);
  display.print("  Mode:");
  display.println(SENSOR_LABEL);

  // Line 3 — mesh connection state
  display.setCursor(0, 33);
  display.print("Mesh:");
  display.println(meshConnected ? "CONNECTED" : "SEARCHING");

  // Line 4 — peer node count
  display.setCursor(0, 44);
  display.print("Nodes:");
  display.println(meshNodeCount);

  // Line 5 — time since last broadcast
  display.setCursor(0, 55);
  if (lastBroadcastMs == 0) {
    display.println("Tx: waiting...");
  } else {
    display.print("Tx: ");
    display.print((millis() - lastBroadcastMs) / 1000);
    display.println("s ago");
  }

  display.display();
}

// ---- Mesh setup --------------------------------------------
painlessMesh mesh;
Scheduler    scheduler;
Task         taskBroadcast;

void broadcastCallback() {
  float val = readSensor();
  lastSensorValue = val;

  StaticJsonDocument<192> doc;
  doc["unit"]       = NODE_UNIT_ID;
  doc["sensor"]     = SENSOR_LABEL;
  doc["value"]      = val;
  doc["unit_label"] = SENSOR_UNIT;
  doc["gpio"]       = SENSOR_GPIO;

  String payload;
  serializeJson(doc, payload);
  mesh.sendBroadcast(payload);
  lastBroadcastMs = millis();
}

// Incoming mesh messages — count peer nodes visible on the mesh
void onMeshMsg(uint32_t from, String& msg) {
  (void)from; (void)msg;
  meshNodeCount = (int)mesh.getNodeList().size();
}

void onMeshNewConn(uint32_t nodeId) {
  (void)nodeId;
  meshConnected = true;
  meshNodeCount = (int)mesh.getNodeList().size();
}

void onMeshDropConn(uint32_t nodeId) {
  (void)nodeId;
  meshNodeCount = (int)mesh.getNodeList().size();
  meshConnected = (meshNodeCount > 0);
}

// ---- Setup -------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("[NodeUnit] Booting — unit: " NODE_UNIT_ID
                 ", sensor: " SENSOR_LABEL);

  // OLED on D1(SCL)/D2(SDA) — matches Master wiring
  Wire.begin(OLED_SDA, OLED_SCL);
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!oledOk) oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  oledMsg("Starting mesh...");  // safe — mesh not started yet

  initSensor();

  // Init mesh — callbacks and task must be set up AFTER mesh.init()
  // so that the mesh object is fully constructed before anything
  // tries to call into it.
  mesh.setDebugMsgTypes(ERROR | STARTUP);  // only log errors & startup
  mesh.init(MESH_PREFIX, MESH_PASSWORD, &scheduler, MESH_PORT, WIFI_AP_STA);
  mesh.onReceive(&onMeshMsg);
  mesh.onNewConnection(&onMeshNewConn);
  mesh.onDroppedConnection(&onMeshDropConn);

  // Set up broadcast task here — NOT at global scope — so mesh is
  // fully initialised before the task callback can reference it.
  taskBroadcast.set(BROADCAST_MS, TASK_FOREVER, &broadcastCallback);
  scheduler.addTask(taskBroadcast);
  taskBroadcast.enable();

  // Show splash without delay — updateOled() will take over from loop()
  if (oledOk) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("NODE " NODE_UNIT_ID);
    display.println("--------------");
    display.println("Mesh started!");
    display.println("Searching...");
    display.display();
  }

  Serial.println("[NodeUnit] Mesh started — broadcasting every "
                 + String(BROADCAST_MS) + " ms");
}

// ---- Loop --------------------------------------------------
void loop() {
  mesh.update();
  updateOled();
}
