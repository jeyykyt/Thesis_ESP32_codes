// ===== Bed 5 ESP32  (Wi-Fi only)  mDNS: http://bed5.local =====
// Endpoints:
//   GET  /readings
//   POST /config/dripRate        body: {"dpm":123}
//   POST /config/toggleBlockage
//
// Behavior:
// - Encoder simulates fluid level (0–100% → 0–1000 mL).
// - Keypad A/B for EXPECTED / SIMULATED DPM.
// - Button toggles manual block; auto-block after 5s in DEAD.
// - Wi-Fi + mDNS expose readings + config endpoints.
// - Every 1 second, prints a CSV log line for thesis tabulation:
//   datetime,bed,fluid_pct,fluid_ml,state,blocked,dpm,expected,flow_ml_hr

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Arduino_JSON.h>

#include <Keypad.h>
#ifdef CLOSED
  #undef CLOSED
#endif
#ifdef OPEN
  #undef OPEN
#endif

#include <ESPmDNS.h>
#include "time.h"   // NTP / wall-clock time

// ───── Time / NTP (use PH time, UTC+8) ─────────────────────────
const char* ntpServer          = "pool.ntp.org";
const long  gmtOffset_sec      = 8 * 3600;  // UTC+8
const int   daylightOffset_sec = 0;

// ───── Config / IDs ─────────────────────────────────────────────
#define BED_NO 5
#ifndef APP_CORE
#define APP_CORE 1            // RT periodic tasks on core 1
#endif

const char* WIFI_SSID = "TP-LINK_2.4GHz_5A4104";
const char* WIFI_PSK  = "Makerspace_2k24";
AsyncWebServer server(80);

// ───── OLED ────────────────────────────────────────────────────
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ───── Pins ────────────────────────────────────────────────────
const int ROT_A_PIN = 16;   // encoder CLK / A
const int ROT_B_PIN = 17;   // encoder DT  / B
const int LED_R_PIN = 27;
const int LED_Y_PIN = 26;
const int LED_G_PIN = 25;
const bool COMMON_CATHODE = true;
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

// ───── Model ───────────────────────────────────────────────────
const long ENC_MIN = 0, ENC_MAX = 100;
volatile long encCount = 100;            // start full (100%)
bool INVERT_DIR = true;
const int FULL_BAG_ML = 1000;            // 100% = 1000 mL

const int DEAD_LT = 5, CRIT_LT = 20, WARN_LT = 50;

enum LevelState { NORMAL=0, WARNING=1, CRITICAL=2, DEAD=3 };
LevelState currentState = NORMAL;
int currentPct = 100;

volatile bool btnPressed = false;
bool blocked = false;
uint32_t deadEntryMs = 0;
const uint32_t DEAD_BLINK_WINDOW_MS = 5000;

enum EntryMode { ENTRY_IDLE=0, ENTRY_EXPECTED, ENTRY_SIM };
EntryMode entryMode = ENTRY_IDLE;
char    inputBuf[8];
uint8_t inputLen = 0;
int expectedDPM = 60;   // CONFIG (Estimation)
int simulatedDPM = 0;   // CURRENT (Simulation)

const int DROP_FACTOR = 20; // 20 gtt/mL → mL/hr = DPM * 60 / 20 = DPM * 3

// ───── FreeRTOS ────────────────────────────────────────────────
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

// Periods (ms) and priorities (higher = higher priority)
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

// OLED redraw signaling
volatile bool g_oledDirty = true;
volatile bool g_oledOverlay = false;
inline void requestOLED(bool overlay) { g_oledOverlay = overlay; g_oledDirty = true; }

// ───── Helpers ─────────────────────────────────────────────────
LevelState evalState(int pct) {
  if (pct < DEAD_LT) return DEAD;
  if (pct < CRIT_LT) return CRITICAL;
  if (pct < WARN_LT) return WARNING;
  return NORMAL;
}

const char* stateName(LevelState s){
  switch(s){
    case NORMAL:   return "NORMAL";
    case WARNING:  return "WARNING";
    case CRITICAL: return "CRITICAL";
    case DEAD:     return "DEAD";
  }
  return "?";
}

inline void ledWrite(int pin, bool on){
  if (COMMON_CATHODE) digitalWrite(pin, on ? HIGH : LOW);
  else                digitalWrite(pin, on ? LOW  : HIGH);
}

inline void setLEDs(bool r,bool y,bool g){
  ledWrite(LED_R_PIN, r); ledWrite(LED_Y_PIN, y); ledWrite(LED_G_PIN, g);
}

// Format current time as "YYYY-MM-DD HH:MM:SS"
bool getTimestamp(char* buf, size_t len) {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) {
    // time not ready
    strncpy(buf, "NO_TIME", len);
    buf[len - 1] = '\0';
    return false;
  }
  snprintf(buf, len, "%04d-%02d-%02d %02d:%02d:%02d",
           timeinfo.tm_year + 1900,
           timeinfo.tm_mon + 1,
           timeinfo.tm_mday,
           timeinfo.tm_hour,
           timeinfo.tm_min,
           timeinfo.tm_sec);
  return true;
}

void showOLED(int pct, LevelState st, bool isBlocked, bool entryOverlay=false,
              const char* overlayTitle=nullptr, const char* inputText=nullptr) {
  if (display.width() == 0) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0);

  if (entryOverlay) {
    display.println(overlayTitle ? overlayTitle :
                    (entryMode==ENTRY_EXPECTED ? "Set EXPECTED DPM" : "Set SIMULATED DPM"));
    display.print("Input: ");
    if (inputText && inputText[0]) display.println(inputText);
    else                           display.println("_");
  } else {
    int fluid_ml = (pct * FULL_BAG_ML) / 100;
    display.printf("Fluid:%4d mL %s\n", fluid_ml, isBlocked ? "[BLK]" : "");
    display.printf("State:%s\n", stateName(st));
    display.printf("E:%d  S:%d\n", expectedDPM, simulatedDPM);
    int barW = map(pct, 0, 100, 0, SCREEN_WIDTH);
    display.drawRect(0, 24, SCREEN_WIDTH, 6, SSD1306_WHITE);
    display.fillRect(0, 24, barW, 6, SSD1306_WHITE);
  }
  display.display();
}

// ───── ISRs ────────────────────────────────────────────────────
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

// ───── Entry handlers ─────────────────────────────────────────-
void beginEntry(EntryMode m) {
  LOCK(); entryMode = m; inputLen = 0; inputBuf[0] = '\0'; UNLOCK();
  // Serial helper removed for clean CSV logging
  requestOLED(true);
}

void commitEntry() {
  int val;
  EntryMode was;
  LOCK();
    val = inputLen ? atoi(inputBuf) : 0;
    if (entryMode == ENTRY_EXPECTED) expectedDPM = val;
    else if (entryMode == ENTRY_SIM) simulatedDPM = val;
    was = entryMode;
    entryMode = ENTRY_IDLE;
  UNLOCK();

  requestOLED(false);
  // Optional debug (commented for clean logs):
  // Serial.printf("[ENTRY] %s DPM set to %d\n",
  //              (was == ENTRY_EXPECTED ? "EXPECTED" : "SIMULATED"), val);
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
      if (inputLen < sizeof(inputBuf) - 1) {
        inputBuf[inputLen++] = k;
        inputBuf[inputLen] = '\0';
      }
    UNLOCK();
    requestOLED(true);
  } else if (k == '*') {
    LOCK(); if (inputLen > 0) { inputBuf[--inputLen] = '\0'; } UNLOCK();
    requestOLED(true);
  } else if (k == '#') {
    commitEntry();
  }
}

// ───── Task prototypes ─────────────────────────────────────────
void TaskFast10ms(void* arg);
void TaskLED50ms(void* arg);
void TaskOLED200ms(void* arg);
void TaskLog1s(void* arg);

// ───── Setup ───────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(150);

  // Mutex
  g_mutex = xSemaphoreCreateMutex();
  configASSERT(g_mutex != nullptr);

  // ── Bring up I2C/OLED & IO ──
  Wire.begin(21, 22);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("SSD1306 allocation failed");
  }

  pinMode(ROT_A_PIN, INPUT_PULLUP);
  pinMode(ROT_B_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ROT_A_PIN), onAChange, CHANGE);

  pinMode(LED_R_PIN, OUTPUT);
  pinMode(LED_Y_PIN, OUTPUT);
  pinMode(LED_G_PIN, OUTPUT);
  setLEDs(false,false,true);

  pinMode(BLOCK_BTN_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BLOCK_BTN_PIN), onBlockBtn, FALLING);

  currentState = evalState(currentPct);
  showOLED(currentPct, currentState, blocked, false, nullptr, nullptr);

  // Wi-Fi
  WiFi.mode(WIFI_STA);
  Serial.printf("[WiFi] Connecting to %s ...\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PSK);
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print('.');
  }
  Serial.printf("\n[WiFi] Connected. ESP IP: %s\n",
                WiFi.localIP().toString().c_str());

  // Time sync via NTP (UTC+8)
  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) {
    Serial.println("TIME_ERROR,Failed to obtain time");
  } else {
    Serial.printf("TIME_SYNC,%04d-%02d-%02d %02d:%02d:%02d\n",
                  timeinfo.tm_year + 1900,
                  timeinfo.tm_mon + 1,
                  timeinfo.tm_mday,
                  timeinfo.tm_hour,
                  timeinfo.tm_min,
                  timeinfo.tm_sec);
  }

  // CSV header for thesis logs (after time sync)
  Serial.println("datetime,bed,fluid_pct,fluid_ml,state,blocked,dpm,expected,flow_ml_hr");

  // mDNS → http://bed5.local
  if (MDNS.begin("bed5")) Serial.println("[mDNS] started: http://bed5.local");
  else                    Serial.println("[mDNS] start failed (IP still works).");

  // CORS
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin","*");
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Headers","Content-Type");
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Methods","GET,POST,OPTIONS");

  // ===== HTTP Endpoints =====
  server.on("/readings", HTTP_GET, [](AsyncWebServerRequest* req){
    int pct, eDPM, sDPM; bool bl; LevelState st;
    LOCK();
      pct=currentPct; st=currentState; bl=blocked;
      eDPM=expectedDPM; sDPM=simulatedDPM;
    UNLOCK();
    int fluid_ml = (pct * FULL_BAG_ML) / 100;
    float flowSim = sDPM * 60.0f / DROP_FACTOR;
    float flowExp = eDPM  * 60.0f / DROP_FACTOR;

    JSONVar j;
    j["bed"]           = BED_NO;
    j["fluid_ml"]      = fluid_ml;
    j["flow"]          = flowSim;
    j["flow_expected"] = flowExp;
    j["dpm"]           = sDPM;
    j["expected"]      = eDPM;
    j["blocked"]       = bl;
    j["warn"]          = (st==WARNING);
    j["crit"]          = (st==CRITICAL);
    j["dead"]          = (st==DEAD);
    j["reset"]         = false;

    auto r = req->beginResponse(200,"application/json", JSON.stringify(j));
    r->addHeader("Access-Control-Allow-Origin","*");
    req->send(r);
  });

  // POST /config/dripRate
  server.on("/config/dripRate", HTTP_OPTIONS,
            [](AsyncWebServerRequest* r){ r->send(204); });
  server.on("/config/dripRate", HTTP_POST,
    [](AsyncWebServerRequest* req){}, nullptr,
    [](AsyncWebServerRequest* req,uint8_t*data,size_t len,size_t idx,size_t total){
      static String body; if(idx==0) body="";
      for(size_t i=0;i<len;i++) body+=(char)data[i];
      if(idx+len==total){
        int d = expectedDPM;
        JSONVar js = JSON.parse(body);
        if(JSON.typeof(js)!="undefined" && js.hasOwnProperty("dpm")){
          d = (int) js["dpm"];
          LOCK(); expectedDPM = d; UNLOCK();
          requestOLED(false);
          // Optional debug:
          // Serial.printf("[HTTP] Expected DPM updated via /config/dripRate → %d\n", d);
        }
        String resp = String("{\"expected\":")+d+"}";
        auto r=req->beginResponse(200,"application/json",resp);
        r->addHeader("Access-Control-Allow-Origin","*");
        req->send(r);
      }
    }
  );

  // POST /config/toggleBlockage
  server.on("/config/toggleBlockage", HTTP_OPTIONS,
            [](AsyncWebServerRequest* r){ r->send(204); });
  server.on("/config/toggleBlockage", HTTP_POST,
    [](AsyncWebServerRequest* req){
      bool nowBlocked;
      LOCK();
        if (blocked) {
          if (currentState != DEAD) {
            blocked = false;
            // Serial.println("Remote UNBLOCK");
          } else {
            // Serial.println("Remote UNBLOCK refused (DEAD)");
          }
        } else {
          blocked = true;
          // Serial.println("Remote BLOCK");
        }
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

  // ===== Create RT tasks (RMS) on core 1 =====
  TaskHandle_t hT1=nullptr,hT2=nullptr,hT3=nullptr,hT4=nullptr;
  xTaskCreatePinnedToCore(TaskFast10ms, "Fast10ms", 4096, nullptr, PRIO_T1, &hT1, APP_CORE);
  xTaskCreatePinnedToCore(TaskLED50ms,  "LED",      3072, nullptr, PRIO_T2, &hT2, APP_CORE);
  xTaskCreatePinnedToCore(TaskOLED200ms,"OLED",     6144, nullptr, PRIO_T3, &hT3, APP_CORE);
  xTaskCreatePinnedToCore(TaskLog1s,    "Log",      3072, nullptr, PRIO_T4, &hT4, APP_CORE);
}

// ───── Loop ────────────────────────────────────────────────────
void loop() { vTaskDelay(portMAX_DELAY); }

// ───── Task bodies ─────────────────────────────────────────────
void TaskFast10ms(void* arg) {
  TickType_t next = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&next, pdMS_TO_TICKS(T1_PERIOD_MS));

    handleKey(keypad.getKey());

    // Snapshot encoder + button
    noInterrupts();
    long val = encCount;
    bool btn = btnPressed; btnPressed = false;
    interrupts();

    if (val < ENC_MIN) val = ENC_MIN;
    if (val > ENC_MAX) val = ENC_MAX;

    LevelState newState;
    bool wasBlocked, isBlocked;

    LOCK();
      currentPct = (int)val;
      newState   = evalState(currentPct);
      wasBlocked = blocked;

      if (btn) {
        if (blocked) {
          if (newState != DEAD) {
            blocked = false;
            // Serial.println("Unblocked (button).");
          } else {
            // Serial.println("Cannot unblock while DEAD.");
          }
        } else {
          blocked = true;
          // Serial.println("Manual BLOCK enabled (button).");
        }
        requestOLED(entryMode != ENTRY_IDLE);
      }

      // Auto-block after 5s in DEAD
      if (!blocked && newState == DEAD) {
        if (deadEntryMs == 0) {
          deadEntryMs = millis();
          // Serial.println("DEAD → blink 5s then auto-BLOCK.");
        } else if (millis() - deadEntryMs >= DEAD_BLINK_WINDOW_MS) {
          blocked = true;
          // Serial.println("Auto-BLOCK engaged.");
          requestOLED(entryMode != ENTRY_IDLE);
        }
      }
      if (newState != DEAD) deadEntryMs = 0;

      isBlocked = blocked;
      if (newState != currentState) currentState = newState;
    UNLOCK();
    // No SMS here – server side will handle notifications based on /readings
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

    int pct, e, s; LevelState st; bool isBlocked;
    EntryMode em; char buf[sizeof(inputBuf)];
    LOCK();
      pct = currentPct; st = currentState; isBlocked = blocked;
      e = expectedDPM; s = simulatedDPM;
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

    int   fluid_ml = (pct * FULL_BAG_ML) / 100;
    float flowSim  = s * 60.0f / DROP_FACTOR;   // mL/hr

    char ts[32];
    getTimestamp(ts, sizeof(ts));  // "YYYY-MM-DD HH:MM:SS" or "NO_TIME"

    // CSV line: datetime,bed,fluid_pct,fluid_ml,state,blocked,dpm,expected,flow_ml_hr
    Serial.printf("%s,%d,%d,%d,%s,%s,%d,%d,%.1f\n",
                  ts,
                  BED_NO,
                  pct,
                  fluid_ml,
                  stateName(st),
                  bl ? "YES" : "NO",
                  s,
                  e,
                  flowSim);
  }
}
