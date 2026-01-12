// ===== Bed 2 ESP32 (mDNS: http://bed2.local) ============================
// Endpoints:
//   GET  /readings
//   POST /config/dripRate      body: {"dpm":123}
//   POST /config/toggleBlockage
// 1000 mL = 100% fluid. Simulated DPM = "current"; Expected DPM = "config".
// Libs: ESPAsyncWebServer, AsyncTCP, Adafruit_GFX, Adafruit_SSD1306,
//       Arduino_JSON, Keypad

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Arduino_JSON.h>

#include <Keypad.h>                 // include AFTER WiFi/Async to avoid CLOSED clash
#ifdef CLOSED
  #undef CLOSED
#endif
#ifdef OPEN
  #undef OPEN
#endif

#include <ESPmDNS.h>

// --- FreeRTOS & sync ---
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

// ---------------- Config / IDs ----------------
#define BED_NO 2
#ifndef APP_CORE
#define APP_CORE 1       // Pin all periodic RT tasks to core 1 (Wi-Fi/Async stays on core 0)
#endif

const char* WIFI_SSID = "TP-LINK_2.4GHz_5A4104";
const char* WIFI_PSK  = "Makerspace_2k24";
AsyncWebServer server(80);

// ---------------- OLED (I2C @ 0x3C) ----------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ---------------- Pins -----------------------
const int ROT_A_PIN = 16;   // encoder CLK / A
const int ROT_B_PIN = 17;   // encoder DT  / B
const int LED_R_PIN = 27;
const int LED_Y_PIN = 26;
const int LED_G_PIN = 25;
const bool COMMON_CATHODE = true;   // HIGH = ON if common-cathode wiring
const int BLOCK_BTN_PIN = 23;

// 4x4 keypad
byte rowPins[4] = { 14, 4, 5, 13 };
byte colPins[4] = { 18, 19, 33, 32 };
char keys[4][4] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, 4, 4);

// ---------------- Level model 0..100% --------
const long ENC_MIN = 0, ENC_MAX = 100;
volatile long encCount = 100;   // start full
bool INVERT_DIR = true;
const int FULL_BAG_ML = 1000;   // 100% ≡ 1000 mL

// ---------------- Thresholds -----------------
const int DEAD_LT = 5, CRIT_LT = 20, WARN_LT = 50;

// ---------------- State tracking -------------
enum LevelState { NORMAL=0, WARNING=1, CRITICAL=2, DEAD=3 };
LevelState currentState = NORMAL;
int currentPct = 100;

// ---------------- Blocking logic ------------
volatile bool btnPressed = false;
bool blocked = false;
uint32_t deadEntryMs = 0;
const uint32_t DEAD_BLINK_WINDOW_MS = 5000;

// ---------------- DPM via keypad ------------
enum EntryMode { ENTRY_IDLE=0, ENTRY_EXPECTED, ENTRY_SIM };
EntryMode entryMode = ENTRY_IDLE;
char    inputBuf[8];
uint8_t inputLen = 0;
int expectedDPM = 60;  // CONFIG (Estimation)
int simulatedDPM = 0;  // CURRENT (Simulation)

// ---------------- Flow math -----------------
const int DROP_FACTOR = 20; // 20 gtt/mL → mL/hr = DPM * 60 / 20 = DPM * 3

// ---------------- ISRs ----------------------
void IRAM_ATTR onAChange() {
  int a = digitalRead(ROT_A_PIN);
  int b = digitalRead(ROT_B_PIN);
  int dir = (a == b) ? +1 : -1;
  if (INVERT_DIR) dir = -dir;
  long v = encCount + dir;
  if (v < ENC_MIN) v = ENC_MIN;
  if (v > ENC_MAX) v = ENC_MAX;
  encCount = v;
}
void IRAM_ATTR onBlockBtn() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last > 200) { btnPressed = true; last = now; }
}

// ---------------- Helpers -------------------
LevelState evalState(int pct) {
  if (pct < DEAD_LT) return DEAD;
  if (pct < CRIT_LT) return CRITICAL;
  if (pct < WARN_LT) return WARNING;
  return NORMAL;
}
const char* stateName(LevelState s){
  switch(s){ case NORMAL:return "NORMAL"; case WARNING:return "WARNING"; case CRITICAL:return "CRITICAL"; case DEAD:return "DEAD"; }
  return "?";
}
inline void ledWrite(int pin, bool on){
  if (COMMON_CATHODE) digitalWrite(pin, on ? HIGH : LOW);
  else                digitalWrite(pin, on ? LOW  : HIGH);
}
inline void setLEDs(bool r,bool y,bool g){
  ledWrite(LED_R_PIN, r); ledWrite(LED_Y_PIN, y); ledWrite(LED_G_PIN, g);
}

// OLED draw (parameters passed in; heavy I2C kept out of high-prio tasks)
void showOLED(int pct, LevelState st, bool isBlocked, bool entryOverlay=false,
              const char* overlayTitle=nullptr, const char* inputText=nullptr) {
  if (display.width() == 0) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0);

  if (entryOverlay) {
    display.println(overlayTitle ? overlayTitle : "Input Mode");
    display.print("Input: ");
    if (inputText && inputText[0]) display.println(inputText);
    else                           display.println("_");
  } else {
    display.printf("Fluid:%3d%%  %s\n", pct, isBlocked ? "[BLK]" : "");
    display.printf("State:%s\n", stateName(st));
    display.printf("E:%d  S:%d\n", expectedDPM, simulatedDPM);
    int barW = map(pct, 0, 100, 0, SCREEN_WIDTH);
    display.drawRect(0, 24, SCREEN_WIDTH, 6, SSD1306_WHITE);
    display.fillRect(0, 24, barW, 6, SSD1306_WHITE);
  }
  display.display();
}

// ------------- FreeRTOS scheduling (RMS) --------------
// Periods (ms) and priorities (higher number = higher priority)
#define T1_PERIOD_MS 10
#define T2_PERIOD_MS 50
#define T3_PERIOD_MS 200
#define T4_PERIOD_MS 1000
#define PRIO_T1 4
#define PRIO_T2 3
#define PRIO_T3 2
#define PRIO_T4 1

SemaphoreHandle_t g_mutex;
#define LOCK()   xSemaphoreTake(g_mutex, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(g_mutex)

// OLED redraw signaling (draw only from OLED task)
volatile bool g_oledDirty = true;
volatile bool g_oledOverlay = false;
inline void requestOLED(bool overlay) { g_oledOverlay = overlay; g_oledDirty = true; }

// ---------------- Keypad entry handlers ---------------
void beginEntry(EntryMode m) {
  LOCK(); entryMode = m; inputLen = 0; inputBuf[0] = '\0'; UNLOCK();
  Serial.println(m == ENTRY_EXPECTED ? "\nEnter EXPECTED DPM (digits, #=OK, *=back):"
                                     : "\nEnter SIMULATED DPM (digits, #=OK, *=back):");
  requestOLED(true);
}
void commitEntry() {
  LOCK();
    int val = inputLen ? atoi(inputBuf) : 0;
    if (entryMode == ENTRY_EXPECTED) { expectedDPM = val; Serial.printf("✅ Expected DPM set to %d\n", expectedDPM); }
    else if (entryMode == ENTRY_SIM) { simulatedDPM = val; Serial.printf("✅ Simulated DPM set to %d\n", simulatedDPM); }
    entryMode = ENTRY_IDLE;
  UNLOCK();
  requestOLED(false);
}
void handleKey(char k) {
  if (!k) return;
  if (entryMode == ENTRY_IDLE) {
    if (k == 'A') beginEntry(ENTRY_EXPECTED);
    else if (k == 'B') beginEntry(ENTRY_SIM);
    return;
  }
  if (k >= '0' && k <= '9') {
    LOCK();
      if (inputLen < sizeof(inputBuf) - 1) { inputBuf[inputLen++] = k; inputBuf[inputLen] = '\0'; }
    UNLOCK();
    requestOLED(true);
  } else if (k == '*') {
    LOCK(); if (inputLen > 0) { inputBuf[--inputLen] = '\0'; } UNLOCK();
    requestOLED(true);
  } else if (k == '#') {
    commitEntry();
  }
}

// ----------- Task prototypes (named functions) --------
void TaskFast10ms(void* arg);
void TaskLED50ms(void* arg);
void TaskOLED200ms(void* arg);
void TaskLog1s(void* arg);

// ---------------- Setup ------------------------------
void setup() {
  Serial.begin(115200);
  delay(100);
  Wire.begin(21, 22);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("SSD1306 allocation failed");
  }

  pinMode(ROT_A_PIN, INPUT_PULLUP);
  pinMode(ROT_B_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ROT_A_PIN), onAChange, CHANGE);

  pinMode(LED_R_PIN, OUTPUT); pinMode(LED_Y_PIN, OUTPUT); pinMode(LED_G_PIN, OUTPUT);
  setLEDs(false,false,true);

  pinMode(BLOCK_BTN_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BLOCK_BTN_PIN), onBlockBtn, FALLING);

  currentState = evalState(currentPct);
  showOLED(currentPct, currentState, blocked, false, nullptr, nullptr);

  Serial.println("Keypad: A=Expected DPM, B=Simulated DPM, #=OK, *=Backspace");
  Serial.printf("Thresholds: DEAD<%d%% | CRIT<%d%% | WARN<%d%% | else NORMAL\n", DEAD_LT, CRIT_LT, WARN_LT);

  // Create mutex BEFORE server/tasks
  g_mutex = xSemaphoreCreateMutex();
  configASSERT(g_mutex != nullptr);

  // Wi-Fi
  WiFi.mode(WIFI_STA);
  uint8_t mac[6]; WiFi.macAddress(mac);
  Serial.printf("[WiFi] STA MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);

  Serial.printf("\n[WiFi] Connecting to %s ...\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PSK);
  while (WiFi.status() != WL_CONNECTED) { delay(300); Serial.print('.'); }
  Serial.printf("\n[WiFi] Connected. ESP IP: %s\n", WiFi.localIP().toString().c_str());

  // mDNS → http://bed2.local
  if (MDNS.begin("bed2")) Serial.println("[mDNS] started: http://bed2.local");
  else                    Serial.println("[mDNS] start failed (IP still works).");

  // CORS
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin","*");
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Headers","Content-Type");
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Methods","GET,POST,OPTIONS");

  // ===== Endpoints =====
  server.on("/readings", HTTP_GET, [](AsyncWebServerRequest* req){
    int pct; bool warnL, critL, deadL, bl; int sDPM, eDPM;
    LOCK();
      pct   = currentPct;
      warnL = (currentState==WARNING);
      critL = (currentState==CRITICAL);
      deadL = (currentState==DEAD);
      bl    = blocked;
      sDPM  = simulatedDPM;
      eDPM  = expectedDPM;
    UNLOCK();

    int fluid_ml = (pct * FULL_BAG_ML) / 100;      // 0..1000 mL
    float flowSim = sDPM * 60.0f / DROP_FACTOR;    // mL/hr
    float flowExp = eDPM  * 60.0f / DROP_FACTOR;   // mL/hr

    JSONVar j;
    j["bed"]           = BED_NO;
    j["fluid_ml"]      = fluid_ml;
    j["flow"]          = flowSim;
    j["flow_expected"] = flowExp;
    j["dpm"]           = sDPM;
    j["expected"]      = eDPM;
    j["blocked"]       = bl;
    j["warn"]          = warnL;
    j["crit"]          = critL;
    j["dead"]          = deadL;
    j["reset"]         = false;

    auto r = req->beginResponse(200,"application/json", JSON.stringify(j));
    r->addHeader("Access-Control-Allow-Origin","*");
    req->send(r);
  });

  server.on("/config/dripRate", HTTP_OPTIONS, [](AsyncWebServerRequest* r){ r->send(204); });
  server.on("/config/dripRate", HTTP_POST, [](AsyncWebServerRequest* req){}, nullptr,
    [](AsyncWebServerRequest* req,uint8_t*data,size_t len,size_t idx,size_t total){
      static String body; if(idx==0) body="";
      for(size_t i=0;i<len;i++) body+=(char)data[i];
      if(idx+len==total){
        JSONVar js = JSON.parse(body);
        if(JSON.typeof(js)!="undefined" && js.hasOwnProperty("dpm")){
          int d = (int) js["dpm"];
          LOCK(); expectedDPM = d; UNLOCK();
          Serial.printf("🌐 Expected DPM set via web → %d\n", d);
          requestOLED(false);
        }
        int e; LOCK(); e = expectedDPM; UNLOCK();
        String resp = String("{\"expected\":")+e+"}";
        auto r=req->beginResponse(200,"application/json",resp);
        r->addHeader("Access-Control-Allow-Origin","*");
        req->send(r);
      }
    }
  );

  server.on("/config/toggleBlockage", HTTP_OPTIONS, [](AsyncWebServerRequest* r){ r->send(204); });
  server.on("/config/toggleBlockage", HTTP_POST,
    [](AsyncWebServerRequest* req){
      bool nowBlocked;
      LOCK();
        if (blocked) {
          if (currentState != DEAD) { blocked = false; Serial.println("🔓 Remote UNBLOCK"); }
          else                      { Serial.println("⛔ Remote UNBLOCK refused (DEAD)"); }
        } else { blocked = true; Serial.println("🔒 Remote BLOCK"); }
        nowBlocked = blocked;
      UNLOCK();
      requestOLED(false);

      JSONVar j; j["blocked"]=nowBlocked;
      auto r=req->beginResponse(200,"application/json", JSON.stringify(j));
      r->addHeader("Access-Control-Allow-Origin","*");
      req->send(r);
    }
  );

  server.onNotFound([](AsyncWebServerRequest* req){
    if (req->method()==HTTP_OPTIONS){ req->send(204); return; }
    req->send(404,"text/plain","Not found");
  });

  server.begin();

  // ===== Create tasks (RMS) =====
  TaskHandle_t hT1 = NULL, hT2 = NULL, hT3 = NULL, hT4 = NULL;
  xTaskCreatePinnedToCore(TaskFast10ms, "Fast10ms", 4096, NULL, PRIO_T1, &hT1, 1);
  xTaskCreatePinnedToCore(TaskLED50ms,  "LED",      3072, NULL, PRIO_T2, &hT2, 1);
  xTaskCreatePinnedToCore(TaskOLED200ms,"OLED",     6144, NULL, PRIO_T3, &hT3, 1);
  xTaskCreatePinnedToCore(TaskLog1s,    "Log",      3072, NULL, PRIO_T4, &hT4, 1);
}

// ---------------- Loop -------------------------------
void loop() {
  // All app work is done in FreeRTOS tasks (RMS)
  vTaskDelay(portMAX_DELAY);
}

// ---------------- Task bodies ------------------------
void TaskFast10ms(void* arg) {
  TickType_t next = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&next, pdMS_TO_TICKS(T1_PERIOD_MS));

    // Keypad poll (kept deterministic)
    handleKey(keypad.getKey());

    // Snapshot encoder + button atomically
    noInterrupts();
    long val = encCount;
    bool btn = btnPressed; btnPressed = false;
    interrupts();

    if (val < ENC_MIN) val = ENC_MIN;
    if (val > ENC_MAX) val = ENC_MAX;

    LOCK();
      currentPct   = (int)val;
      currentState = evalState(currentPct);

      // Button: toggle block; cannot UNBLOCK while DEAD
      if (btn) {
        if (blocked) {
          if (currentState != DEAD) { blocked = false; Serial.println("🔓 Unblocked (button)."); }
          else                      { Serial.println("⛔ Cannot unblock while DEAD."); }
        } else { blocked = true; Serial.println("🧰 Manual BLOCK enabled (button)."); }
        requestOLED(entryMode != ENTRY_IDLE);
      }

      // Auto-block after 5s in DEAD
      if (!blocked && currentState == DEAD) {
        if (deadEntryMs == 0) { deadEntryMs = millis(); Serial.println("DEAD → blink 5s then auto-BLOCK."); }
        else if (millis() - deadEntryMs >= DEAD_BLINK_WINDOW_MS) {
          blocked = true; Serial.println("🚨 Auto-BLOCK engaged.");
          requestOLED(entryMode != ENTRY_IDLE);
        }
      }
      if (currentState != DEAD) deadEntryMs = 0;
    UNLOCK();
  }
}

void TaskLED50ms(void* arg) {
  TickType_t next = xTaskGetTickCount();
  static uint32_t lastBlink = 0;
  static bool blinkOn = false;
  for (;;) {
    vTaskDelayUntil(&next, pdMS_TO_TICKS(T2_PERIOD_MS));

    bool isBlocked; LevelState st;
    LOCK(); isBlocked = blocked; st = currentState; UNLOCK();

    if (isBlocked) {
      setLEDs(true,true,true);
      blinkOn = false;
    } else if (st == DEAD) {
      if (millis() - lastBlink >= 300) {
        lastBlink = millis();
        blinkOn = !blinkOn;
        setLEDs(blinkOn, blinkOn, blinkOn);
      }
    } else {
      switch (st) {
        case NORMAL:   setLEDs(false, false, true ); break;
        case WARNING:  setLEDs(false, true,  false); break;
        case CRITICAL: setLEDs(true,  false, false); break;
        default:       setLEDs(false, false, false); break;
      }
      blinkOn = false;
    }
  }
}

void TaskOLED200ms(void* arg) {
  TickType_t next = xTaskGetTickCount();
  int lastPct = -1; bool lastBlocked=false; LevelState lastSt=NORMAL;
  for (;;) {
    vTaskDelayUntil(&next, pdMS_TO_TICKS(T3_PERIOD_MS));

    bool doDraw = g_oledDirty;
    bool overlay = g_oledOverlay;

    // Snapshot for draw
    int pct, e, s; LevelState st; bool isBlocked;
    EntryMode em; char buf[sizeof(inputBuf)];
    LOCK();
      pct = currentPct; st = currentState; isBlocked = blocked; e = expectedDPM; s = simulatedDPM;
      em  = entryMode;
      strncpy(buf, inputBuf, sizeof(buf)); buf[sizeof(buf)-1] = '\0';
    UNLOCK();

    const char* title = (em==ENTRY_EXPECTED) ? "Set EXPECTED DPM" :
                        (em==ENTRY_SIM)      ? "Set SIMULATED DPM" : "Input";

    if (overlay || doDraw || pct!=lastPct || st!=lastSt || isBlocked!=lastBlocked) {
      showOLED(pct, st, isBlocked, overlay, title, buf);
      g_oledDirty = false;
      lastPct = pct; lastSt = st; lastBlocked = isBlocked;
    }
  }
}

void TaskLog1s(void* arg) {
  TickType_t next = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&next, pdMS_TO_TICKS(T4_PERIOD_MS));
    int pct, e, s; bool bl; LevelState st;
    LOCK(); pct=currentPct; e=expectedDPM; s=simulatedDPM; bl=blocked; st=currentState; UNLOCK();
    Serial.printf("Bed:%d Fluid:%3d%%  State:%s  Blocked:%s  E:%d  S:%d\n",
      BED_NO, pct, stateName(st), bl ? "YES":"NO", e, s);
  }
}
