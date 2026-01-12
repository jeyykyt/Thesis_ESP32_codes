#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ESP32Servo.h>

#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Arduino_JSON.h>
#include <ESPmDNS.h>
#include <math.h>

// ───────────────────────────────────────────────────────────────────────────────
// Wi-Fi (change these)
const char* WIFI_SSID = "TP-LINK_2.4GHz_5A4104";
const char* WIFI_PSK  = "Makerspace_2k24";

// mDNS name => http://prototype.local
#define MDNS_NAME "prototype"

// If 1, the bend servo stays clamped (latched). If 0, it momentarily pinches then centers.
#define BEND_HOLD_CLAMP 1

AsyncWebServer server(80);

// ───────────────────────────────────────────────────────────────────────────────
// OLED
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ───────────────────────────────────────────────────────────────────────────────
// Pins & thresholds
const int LDR_PIN        = 34;
const int LED_PIN        = 2;
const int COMP_LED_PIN   = 15;
const int RESET_BTN_PIN  = 4;
const int DRIP_SERVO_PIN = 18;
const int BEND_SERVO_PIN = 25;
const int BEND_BTN_PIN   = 26;
const int CAP_WARN_PIN   = 35;
const int CAP_CRIT_PIN   = 32;
const int CAP_DEAD_PIN   = 33;

const int WARN_TH     = 1000;
const int CRIT_TH     = 2000;
const int DEAD_TH     = 3000;
const int DROP_FACTOR = 20;     // drops per mL (e.g., 20 gtt/mL)
const int LDR_TH      = 3500;   // threshold for beam break
const int DEBOUNCE_MS = 50;

// ───────────────────────────────────────────────────────────────────────────────
// EEPROM layout
#define EEPROM_SIZE           512
#define EEPROM_ADDR_TOTAL     0
#define EEPROM_ADDR_DPM       4
#define EEPROM_ADDR_EXPECTED  8
#define EEPROM_ADDR_SERVO_POS 12

// ───────────────────────────────────────────────────────────────────────────────
// Shared vars
volatile unsigned int dropCount      = 0;
volatile unsigned int totalDropCount = 0;
volatile unsigned int dpm            = 0;   // updated every minute
volatile int          expectedDPM    = 0;
unsigned int          prevDropCount  = 0;

volatile bool resetReq     = false;
volatile bool btnToggleReq = false;
volatile bool deadFlag     = false;

volatile bool capWarnOn    = false;
volatile bool capCritOn    = false;
volatile bool deadSensorOn = false;

volatile bool resetNotif   = false;   // for UI

// Remember when DEAD was first detected (for 5s countdown)
volatile unsigned long deadSince = 0; // millis() when dead was triggered

// ───────────────────────────────────────────────────────────────────────────────
// Servos
// Drip servo (keep your wide usable range)
const int DRIP_MIN_US    = 500;
const int DRIP_MAX_US    = 2500;
const int DRIP_CENTER_US = 1500;

// Bend servo = TowerPro SG-5010 (analog)
const int BEND_MIN_US    = 700;
const int BEND_MAX_US    = 2300;
const int BEND_CENTER_US = (BEND_MIN_US + BEND_MAX_US) / 2;  // default/open position

Servo dripServo, bendServo;
int   dripPulse = DRIP_MAX_US;  // persisted value for drip control
bool  bendActive = false;       // logical state for UI

// ───────────────────────────────────────────────────────────────────────────────
// Mutex
SemaphoreHandle_t mtx;

// ───────────────────────────────────────────────────────────────────────────────
// ISRs
void IRAM_ATTR onReset() {
  static unsigned long lastISR = 0;
  unsigned long now = millis();
  if (now - lastISR > 200) {
    resetReq = true;
    lastISR = now;
  }
}
void IRAM_ATTR onBendBtn() { btnToggleReq = true; }

// ───────────────────────────────────────────────────────────────────────────────
// 1) Drop detection
void dropTask(void*) {
  TickType_t wake = xTaskGetTickCount();
  bool prev = false; unsigned long t0 = 0;
  for (;;) {
    bool laser = analogRead(LDR_PIN) > LDR_TH;
    unsigned long now = millis();
    if (laser && !prev) {
      t0 = now; digitalWrite(LED_PIN, HIGH);
    } else if (!laser && prev) {
      if (now - t0 > DEBOUNCE_MS) {
        xSemaphoreTake(mtx, portMAX_DELAY);
          dropCount++; totalDropCount++;
        xSemaphoreGive(mtx);
      }
      digitalWrite(LED_PIN, LOW);
    }
    prev = laser;
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
  }
}

// ───────────────────────────────────────────────────────────────────────────────
// 2) Log DPM every minute (with light Serial print only once per 60s)
void logTask(void*) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(60000));  // 60s

    unsigned int dpmLocal;
    unsigned int totalLocal;
    int          expectedLocal;
    bool         warnLocal, critLocal, deadLocal;

    xSemaphoreTake(mtx, portMAX_DELAY);
      // compute DPM for the last 60s
      dpm       = dropCount;   // drops in last minute
      dropCount = 0;           // reset for next minute

      dpmLocal      = dpm;
      totalLocal    = totalDropCount;
      expectedLocal = expectedDPM;
      warnLocal     = capWarnOn;
      critLocal     = capCritOn;
      deadLocal     = deadSensorOn;

      EEPROM.put(EEPROM_ADDR_DPM, dpm);
      EEPROM.commit();
    xSemaphoreGive(mtx);

    // Derive status (same priority as OLED)
    const char* statusStr = "Normal";
    if (deadLocal)      statusStr = "Dead";
    else if (critLocal) statusStr = "Critical";
    else if (warnLocal) statusStr = "Warning";

    // Simple, fixed format for every minute:
    // DPM: <actual>  E.DPM: <expected>  STATUS: <status>
    Serial.printf("DPM:%u  E.DPM:%d  STATUS:%s\n",
                  dpmLocal, expectedLocal, statusStr);
  }
}


// ───────────────────────────────────────────────────────────────────────────────
// 3) Save total every 5s
void saveTask(void*) {
  TickType_t wake = xTaskGetTickCount();
  unsigned int last = 0;
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(5000));
    xSemaphoreTake(mtx, portMAX_DELAY);
      if (totalDropCount != last) {
        EEPROM.put(EEPROM_ADDR_TOTAL, totalDropCount);
        EEPROM.commit();
        last = totalDropCount;
      }
    xSemaphoreGive(mtx);
  }
}

// ───────────────────────────────────────────────────────────────────────────────
// 4) OLED  (show [BLK] and Status)
void oledTask(void*) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(200));

    // Copy shared values under mutex
    unsigned c, t, p;
    int e;
    bool blkLocal, warnLocal, critLocal, deadLocal;

    xSemaphoreTake(mtx, portMAX_DELAY);
      c         = dropCount;
      t         = totalDropCount;
      p         = dpm;
      e         = expectedDPM;
      blkLocal  = bendActive;
      warnLocal = capWarnOn;
      critLocal = capCritOn;
      deadLocal = deadSensorOn;
    xSemaphoreGive(mtx);

    // Decide status string (Dead > Critical > Warning > Normal)
    const char* statusStr = "Normal";
    if (deadLocal)      statusStr = "Dead";
    else if (critLocal) statusStr = "Critical";
    else if (warnLocal) statusStr = "Warning";

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);

    // Line 1: current + total + [BLK] if blocked
    display.setCursor(0, 0);
    display.printf("Cur:%u Tot:%u", c, t);
    if (blkLocal) {
      display.print(" [BLK]");
    }

    // Line 2: previous + expected
    display.setCursor(0, 10);
    display.printf("Prev:%u E:%d", p, e);

    // Line 3: status
    display.setCursor(0, 20);
    display.print("Status: ");
    display.print(statusStr);

    display.display();
  }
}

// ───────────────────────────────────────────────────────────────────────────────
// 5) Reset button action
void resetTask(void*) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(20));
    if (!resetReq) continue;
    resetReq = false;

    Serial.println("[RESET] Reset button pressed. Clearing counts and restoring defaults.");

    xSemaphoreTake(mtx, portMAX_DELAY);
      dropCount      = 0;
      totalDropCount = 0;
      dpm            = 0;
      expectedDPM    = 0;
      dripPulse      = DRIP_MAX_US;
      EEPROM.put(EEPROM_ADDR_TOTAL,     totalDropCount);
      EEPROM.put(EEPROM_ADDR_DPM,       dpm);
      EEPROM.put(EEPROM_ADDR_EXPECTED,  expectedDPM);
      EEPROM.put(EEPROM_ADDR_SERVO_POS, dripPulse);
      EEPROM.commit();
      resetNotif = true;
    xSemaphoreGive(mtx);

    // animate drip servo back to center
    dripServo.writeMicroseconds(DRIP_MAX_US);
    delay(500);
    for (int p = DRIP_MAX_US; p >= DRIP_CENTER_US; p -= 10) {
      dripServo.writeMicroseconds(p);
      delay(15);
    }
    dripPulse = DRIP_CENTER_US;
    EEPROM.put(EEPROM_ADDR_SERVO_POS, dripPulse);
    EEPROM.commit();

    display.clearDisplay();
    display.setCursor(0, 0);
    display.println("Total count reset!");
    display.display();

    Serial.println("[RESET] Completed. Servo centered and EEPROM updated.");
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// ───────────────────────────────────────────────────────────────────────────────
// 6) Serial config (type a number + Enter to set expected DPM)
void serialTask(void*) {
  String buf;
  for (;;) {
    if (Serial.available()) {
      char c = Serial.read();
      if (c == '\n') {
        int newVal = buf.toInt();
        expectedDPM = newVal;
        EEPROM.put(EEPROM_ADDR_EXPECTED, expectedDPM);
        EEPROM.commit();
        Serial.printf("[CONFIG] Expected DPM set via Serial: %d\n", expectedDPM);
        buf = "";
      } else if (isDigit(c)) {
        buf += c;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ───────────────────────────────────────────────────────────────────────────────
// 7) Comparison LED (rough feedback)
void cmpTask(void*) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(500));
    xSemaphoreTake(mtx, portMAX_DELAY);
      int cur = dpm, tgt = expectedDPM;
    xSemaphoreGive(mtx);
    if (tgt>0){
      if (cur>tgt){
        digitalWrite(COMP_LED_PIN,HIGH);
        delay(200); digitalWrite(COMP_LED_PIN,LOW);
        delay(200);
      } else if(cur<tgt){
        digitalWrite(COMP_LED_PIN,HIGH);
      } else {
        digitalWrite(COMP_LED_PIN,LOW);
      }
    } else {
      digitalWrite(COMP_LED_PIN,LOW);
    }
  }
}

// ───────────────────────────────────────────────────────────────────────────────
// 8) Drip servo control (every 5s adjust toward target)
void ctrlTask(void*) {
  unsigned long last = millis();
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(100));
    if (millis() - last < 5000) continue;
    last = millis();

    int exp5 = expectedDPM>0 ? expectedDPM/12 : 0; // 5s window
    int act5 = totalDropCount - prevDropCount;
    prevDropCount = totalDropCount;

    float pct = exp5>0 ? (act5-exp5)*100.0f/exp5 : 0.0f;
    if (fabsf(pct)>5){
      int adj = (fabsf(pct)>=80)?150:
                (fabsf(pct)>=60)?100:
                (fabsf(pct)>=40)?75:
                (fabsf(pct)>=20)?50:30;
      dripPulse += act5<exp5 ? -adj : adj;
      dripPulse = constrain(dripPulse, DRIP_MIN_US, DRIP_MAX_US);
      dripServo.writeMicroseconds(dripPulse);
      EEPROM.put(EEPROM_ADDR_SERVO_POS,dripPulse);
      EEPROM.commit();
    }
  }
}

// ───────────────────────────────────────────────────────────────────────────────
// 9) Capacitive sensors → warn/crit/dead flags (with deadSince timestamp)
void deadTask(void*) {
  bool warnIssued=false, critIssued=false, deadIssued=false;
  for(;;){
    vTaskDelay(pdMS_TO_TICKS(500));
    int w=analogRead(CAP_WARN_PIN), c=analogRead(CAP_CRIT_PIN), d=analogRead(CAP_DEAD_PIN);
    capWarnOn    = (w<=WARN_TH);
    capCritOn    = (c<=CRIT_TH);
    deadSensorOn = (d<=DEAD_TH);

    if (capWarnOn && !warnIssued) {
      Serial.println("[CAP] ⚠️ WARNING threshold reached (CAP_WARN_ON).");
      warnIssued = true;
    }
    if (!capWarnOn) warnIssued = false;

    if (capCritOn && !critIssued) {
      Serial.println("[CAP] ❗ CRITICAL threshold reached (CAP_CRIT_ON).");
      critIssued = true;
    }
    if (!capCritOn) critIssued = false;

    // DEAD detected for the first time → set flag + remember time
    if (deadSensorOn && !deadIssued){
      Serial.println("[CAP] 🚨 DEAD/ALERT threshold reached. Starting 5s countdown for auto tube block.");
      deadFlag   = true;
      deadIssued = true;
      deadSince  = millis();   // start 5s countdown here
    }

    // DEAD cleared → reset everything
    if (!deadSensorOn) {
      if (deadFlag || deadIssued) {
        Serial.println("[CAP] DEAD condition cleared. Countdown cancelled.");
      }
      deadFlag   = false;
      deadIssued = false;
      deadSince  = 0;          // clear timestamp
    }
  }
}

// ───────────────────────────────────────────────────────────────────────────────
// 10) Bend (tube) servo — SG-5010 with 5s delay after DEAD
void bendTask(void*) {
  const TickType_t md = pdMS_TO_TICKS(500);  // pinch time if momentary
  for(;;){
    vTaskDelay(pdMS_TO_TICKS(10));

    // Auto-close on "dead" sensor, but wait 5 seconds after detection
    if (deadFlag && !bendActive) {
      if (deadSince == 0 || (millis() - deadSince) < 5000) {
        // do nothing (tube stays open)
      } else {
        // 5s have passed since DEAD started → clamp tube
#if BEND_HOLD_CLAMP
        // Tube blocked due to dead sensor → go to clamp and STAY
        bendActive = true;
        bendServo.writeMicroseconds(BEND_MIN_US);   // clamp position (reversed side)
        Serial.println("[BEND] Tube BLOCKED automatically due to DEAD sensor (after 5s).");
#else
        bendServo.writeMicroseconds(BEND_MIN_US);   // pinch (reversed)
        vTaskDelay(md);
        bendServo.writeMicroseconds(BEND_CENTER_US);  // center back
        bendActive = true;                            // logical state for UI
        Serial.println("[BEND] Tube PINCHED automatically (momentary) due to DEAD sensor.");
#endif
      }
    }

    // Manual toggle (button or /config/toggleBlockage), ignore if dead sensor is active
    if (btnToggleReq) {
      btnToggleReq = false;
      if (!deadSensorOn) {
#if BEND_HOLD_CLAMP
        // Toggle ON/OFF:
        //  - ON  → clamp and STAY (now at BEND_MIN_US)
        //  - OFF → go back to default (center) and STAY
        bendActive = !bendActive;
        int target = bendActive ? BEND_MIN_US : BEND_CENTER_US;  // reversed
        bendServo.writeMicroseconds(target);
        if (bendActive) {
          Serial.println("[BEND] Tube BLOCKED manually (button/API).");
        } else {
          Serial.println("[BEND] Tube UNBLOCKED manually (button/API).");
        }
#else
        int tgt = bendActive ? BEND_CENTER_US : BEND_MIN_US;     // reversed
        bendServo.writeMicroseconds(tgt);
        vTaskDelay(md);
        bendServo.writeMicroseconds(BEND_CENTER_US);
        bendActive = !bendActive;
        if (bendActive) {
          Serial.println("[BEND] Tube PINCHED manually (momentary).");
        } else {
          Serial.println("[BEND] Tube released back to center (manual).");
        }
#endif
      } else {
        Serial.println("[BEND] Manual toggle ignored because DEAD sensor is active.");
      }
    }
  }
}

// ───────────────────────────────────────────────────────────────────────────────
void setup(){
  Serial.begin(115200);
  Serial.println("\n[BOOT] Prototype 1 starting...");

  EEPROM.begin(EEPROM_SIZE);

  pinMode(LED_PIN,OUTPUT);
  pinMode(COMP_LED_PIN,OUTPUT);
  pinMode(RESET_BTN_PIN,INPUT_PULLUP);
  pinMode(BEND_BTN_PIN,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RESET_BTN_PIN), onReset,  FALLING);
  attachInterrupt(digitalPinToInterrupt(BEND_BTN_PIN),  onBendBtn, FALLING);

  if(!display.begin(SSD1306_SWITCHCAPVCC,0x3C)) while(1);

  EEPROM.get(EEPROM_ADDR_TOTAL,    totalDropCount);
  EEPROM.get(EEPROM_ADDR_DPM,      dpm);
  EEPROM.get(EEPROM_ADDR_EXPECTED, expectedDPM);
  EEPROM.get(EEPROM_ADDR_SERVO_POS,dripPulse);
  if (dripPulse < DRIP_MIN_US || dripPulse > DRIP_MAX_US) dripPulse = DRIP_CENTER_US;

  // Attach servos with their own ranges
  dripServo.attach(DRIP_SERVO_PIN, DRIP_MIN_US, DRIP_MAX_US);
  dripPulse = constrain(dripPulse, DRIP_MIN_US, DRIP_MAX_US);
  dripServo.writeMicroseconds(dripPulse);

  bendServo.attach(BEND_SERVO_PIN, BEND_MIN_US, BEND_MAX_US);
  bendServo.writeMicroseconds(BEND_CENTER_US);  // default/open position

  mtx = xSemaphoreCreateMutex();

  // Wi-Fi
  WiFi.begin(WIFI_SSID,WIFI_PSK);
  Serial.print("[WIFI] Connecting");
  while(WiFi.status()!=WL_CONNECTED){
    delay(500);
    Serial.print(".");
  }
  Serial.printf("\n[WIFI] Connected. IP: %s\n", WiFi.localIP().toString().c_str());

  // mDNS: http://prototype.local
  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http","tcp",80);
    Serial.printf("[mDNS] Started: http://%s.local\n", MDNS_NAME);
  } else {
    Serial.println("[mDNS] Failed to start.");
  }

  // Global CORS (and simple OPTIONS handler)
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin",  "*");
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Headers", "Content-Type");

  server.onNotFound([](AsyncWebServerRequest* req){
    if (req->method() == HTTP_OPTIONS) req->send(200);
    else req->send(404, "text/plain", "Not found");
  });

  // GET /readings
  server.on("/readings", HTTP_GET, [](AsyncWebServerRequest* req){
    xSemaphoreTake(mtx,portMAX_DELAY);
      uint32_t cd   = dpm;
      float    flow = ((float)cd/DROP_FACTOR)*60.0f;
      bool     blk  = bendActive;
      int      exp  = expectedDPM;
      bool     warn = capWarnOn;
      bool     crit = capCritOn;
      bool     dead = deadSensorOn;
      bool     rst  = resetNotif;
      resetNotif    = false;
    xSemaphoreGive(mtx);

    JSONVar j;
    j["dpm"]      = cd;
    j["flow"]     = flow;
    j["blocked"]  = blk;
    j["expected"] = exp;
    j["warn"]     = warn;
    j["crit"]     = crit;
    j["dead"]     = dead;
    j["reset"]    = rst;

    String s = JSON.stringify(j);
    req->send(200,"application/json",s);
  });

  // POST /config/dripRate  (expects JSON: {"dpm":123})
  server.on("/config/dripRate", HTTP_POST,
    [](AsyncWebServerRequest* req){ /* reply in body cb */ },
    NULL,
    [](AsyncWebServerRequest* req,uint8_t*data,size_t len,size_t idx,size_t total){
      static String body;
      if(idx==0) body="";
      for(size_t i=0;i<len;i++) body+=(char)data[i];
      if(idx+len==total){
        JSONVar js=JSON.parse(body);
        if(JSON.typeof(js)!="undefined" && js.hasOwnProperty("dpm")){
          xSemaphoreTake(mtx,portMAX_DELAY);
            expectedDPM=(int)js["dpm"];
            EEPROM.put(EEPROM_ADDR_EXPECTED,expectedDPM);
            EEPROM.put(EEPROM_ADDR_SERVO_POS,dripPulse);
            EEPROM.commit();
            dripServo.writeMicroseconds(dripPulse);
          xSemaphoreGive(mtx);
          Serial.printf("[HTTP] /config/dripRate set expectedDPM to %d\n", expectedDPM);
        }
        String resp=String("{\"expected\":")+expectedDPM+"}";
        req->send(200,"application/json",resp);
      }
    }
  );

  // POST /config/toggleBlockage  (no body; respond immediately)
  server.on("/config/toggleBlockage", HTTP_POST, [](AsyncWebServerRequest* req){
    btnToggleReq = true;
    JSONVar j; j["blocked"] = bendActive;
    String resp = JSON.stringify(j);
    req->send(200,"application/json",resp);
    Serial.println("[HTTP] /config/toggleBlockage requested.");
  });

  server.begin();
  Serial.println("[HTTP] Server started.");

  // Tasks
  xTaskCreatePinnedToCore(dropTask, "Drop",4096,NULL,5,NULL,1);
  xTaskCreatePinnedToCore(logTask,  "Log",2048,NULL,2,NULL,1);
  xTaskCreatePinnedToCore(saveTask, "Save",2048,NULL,3,NULL,1);
  xTaskCreatePinnedToCore(oledTask, "OLED",2048,NULL,4,NULL,1);
  xTaskCreatePinnedToCore(resetTask,"Reset",2048,NULL,1,NULL,1);
  xTaskCreatePinnedToCore(serialTask,"SerIn",2048,NULL,1,NULL,1);
  xTaskCreatePinnedToCore(cmpTask,  "Cmp",2048,NULL,3,NULL,1);
  xTaskCreatePinnedToCore(ctrlTask, "Ctrl",2048,NULL,4,NULL,1);
  xTaskCreatePinnedToCore(deadTask, "Dead",2048,NULL,2,NULL,1);
  xTaskCreatePinnedToCore(bendTask, "Bend",2048,NULL,5,NULL,1);

  Serial.println("[BOOT] All tasks started. System running.");
}

void loop(){
  // all logic runs in tasks & callbacks
}
