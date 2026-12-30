#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <esp_wifi.h>
#include <soc/gpio_struct.h>
#include <driver/gpio.h>
#include "web_ui_gz.h"

// Hardware UART mapping (supports both ESP32 DevKit and ESP32-C3 SuperMini)
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  #define PSU_SERIAL Serial1
  static int PIN_RX_DEF = 20;
  static int PIN_TX_DEF = 21;
  static const int PIN_NRST = 4;
  static const int PIN_TM_SCL = 5;
  static const int PIN_TM_SDA = 6;
#else
  #define PSU_SERIAL Serial2
  // Verified on BSIDE I8305 J3: Pin2=PSU_RX->GPIO16, Pin3=PSU_TX->GPIO17
  static int PIN_RX_DEF = 17;
  static int PIN_TX_DEF = 16;
  static const int PIN_NRST = 19;
  // Optional TM1650 2-wire virtual keypad mod (R33 replaced with 820R-1k):
  // D21 (GPIO21) -> TM1650 Pin 2 (SCL / R28), D22 (GPIO22) -> R33 MCU-side pad (SDA_MCU)
  static const int PIN_TM_SCL = 21;
  static const int PIN_TM_SDA = 22;
#endif

static bool swapped = false;
static uint32_t currentBaud = 9600;
static uint8_t slaveAddr = 1;

// Non-blocking multi-socket WebServer wrapper:
// Fixes the classic Arduino ESP32 WebServer 5000ms freeze caused by Chrome's empty
// preconnect/speculative TCP sockets (HC_WAIT_READ blocking all other requests!).
class FastWebServer : public WebServer {
public:
  explicit FastWebServer(int port = 80) : WebServer(port) {}
  void handleClient() override {
    if (_currentStatus != HC_NONE) {
      WebServer::handleClient();
      return;
    }
    uint32_t now = millis();
    // 1. Accept all pending TCP connections into our 6-slot non-blocking pool
    for (int a = 0; a < 4; a++) {
      WiFiClient nc = _server.available();
      if (!nc) break;
      nc.setNoDelay(true);
      int slot = -1;
      uint32_t oldestAge = 0;
      int oldestIdx = 0;
      for (int i = 0; i < POOL_SIZE; i++) {
        if (!_pool[i] || !_pool[i].connected()) { slot = i; break; }
        uint32_t age = now - _poolTs[i];
        if (age >= oldestAge) { oldestAge = age; oldestIdx = i; }
      }
      if (slot < 0) { _pool[oldestIdx].stop(); slot = oldestIdx; }
      _pool[slot] = nc;
      _poolTs[slot] = now;
    }
    // 2. Evict dead or >2s idle speculative sockets, and immediately dispatch any socket with data ready!
    for (int i = 0; i < POOL_SIZE; i++) {
      if (!_pool[i]) continue;
      if (!_pool[i].connected()) {
        _pool[i] = WiFiClient();
        continue;
      }
      if (_pool[i].available() > 0) {
        _currentClient = _pool[i];
        _pool[i] = WiFiClient();
        _currentStatus = HC_WAIT_READ;
        _statusChange = now;
        WebServer::handleClient();
        return;
      }
      if (now - _poolTs[i] > 2000) {
        _pool[i].stop();
        _pool[i] = WiFiClient();
      }
    }
  }
private:
  static const int POOL_SIZE = 6;
  WiFiClient _pool[POOL_SIZE];
  uint32_t   _poolTs[POOL_SIZE] = {0};
};

FastWebServer server(80);
Preferences prefs;
WiFiServer modbusTcpServer(502);
WiFiClient modbusTcpClient;
WiFiServer scpiServer(5025);
WiFiClient scpiClient;
static String scpiLine;
static String savedSsid, savedPass;
static uint32_t lastWifiCheckMs = 0;
static bool safe12v = true;
static bool tftSyncEnabled = true;
static bool tmKeyEnabled = false;
static bool wdEnabled = true;
static bool tftOutOfSync = false;

// ============================================================================
// Optional TM1650 2-Wire Virtual Keypad Injector & Passive Physical-Key Sniffer
// Hardware: R33 (100R) replaced with 820R-1k; SCL -> PIN_TM_SCL, SDA_MCU -> PIN_TM_SDA
// ============================================================================
static TaskHandle_t tmTaskHandle = nullptr;
static volatile uint8_t  tmInjPhase = 0; // 0=idle (Hi-Z, sleeping), 1=press, 2=release
static volatile uint8_t  tmPressByte = 0x44;
static volatile uint8_t  tmRelByte   = 0x04;
static volatile uint32_t tmPressDurMs = 25;
static volatile uint32_t tmPressEndMs = 0;
static volatile uint32_t tmRelEndMs   = 0;
static volatile uint32_t tmLastInjEndMs = 0;
static volatile uint8_t  tmLastPhysKey = 0;
static volatile uint32_t tmLastPhysKeyMs = 0;
static uint8_t  tmKeyQueue[8] = {0};
static uint8_t  tmKeyQueueLen = 0;
static uint32_t tmNextKeyAtMs = 0;
static portMUX_TYPE tmMux = portMUX_INITIALIZER_UNLOCKED;

static inline bool isValidTmPhysKey(uint8_t k) {
  switch (k) {
    case 0x44: case 0x45: case 0x46:
    case 0x64: case 0x65: case 0x66:
    case 0x6C: case 0x6D: case 0x6E:
    case 0x74: case 0x75: case 0x76:
      return true;
    default: return false;
  }
}

#if defined(CONFIG_IDF_TARGET_ESP32C3)
  #define TM_GPIO_IN()       (GPIO.in.val)
  #define TM_GPIO_OUT_SET(m) do { GPIO.out_w1ts.val = (m); } while (0)
  #define TM_GPIO_OUT_CLR(m) do { GPIO.out_w1tc.val = (m); } while (0)
  #define TM_GPIO_EN_SET(m)  do { GPIO.enable_w1ts.val = (m); } while (0)
  #define TM_GPIO_EN_CLR(m)  do { GPIO.enable_w1tc.val = (m); } while (0)
  #define TM_TASK_CORE       0
#else
  #define TM_GPIO_IN()       (GPIO.in)
  #define TM_GPIO_OUT_SET(m) do { GPIO.out_w1ts = (m); } while (0)
  #define TM_GPIO_OUT_CLR(m) do { GPIO.out_w1tc = (m); } while (0)
  #define TM_GPIO_EN_SET(m)  do { GPIO.enable_w1ts = (m); } while (0)
  #define TM_GPIO_EN_CLR(m)  do { GPIO.enable_w1tc = (m); } while (0)
  #define TM_TASK_CORE       1
#endif

static inline bool tmReadPin(int p) { return (TM_GPIO_IN() & (1UL << p)) != 0; }
static inline void tmDriveLow(int p)  { TM_GPIO_OUT_CLR(1UL << p); TM_GPIO_EN_SET(1UL << p); }
static inline void tmDriveHigh(int p) { TM_GPIO_OUT_SET(1UL << p); TM_GPIO_EN_SET(1UL << p); }
static inline void tmReleasePin(int p){ TM_GPIO_EN_CLR(1UL << p); }

static bool triggerTmKey(uint8_t code, uint32_t ms = 20) {
  if (!tmKeyEnabled || tmInjPhase != 0) return false;
  ms = constrain(ms, (uint32_t)10, (uint32_t)500);
  tmPressByte  = code | 0x40;
  tmRelByte    = code & ~0x40;
  tmPressDurMs = ms;
  uint32_t now = millis();
  tmPressEndMs = now + ms;
  tmRelEndMs   = now + ms + 110;
  tmInjPhase   = 1;
  if (tmTaskHandle != nullptr) xTaskNotifyGive(tmTaskHandle); // Instant wakeup (<5us), never drops a click!
  return true;
}

static void queueTmSequence(const uint8_t *keys, uint8_t count) {
  if (!tmKeyEnabled || count == 0 || count > 8) return;
  tmKeyQueueLen = 0;
  uint8_t startIdx = 0;
  if (triggerTmKey(keys[0], 20)) {
    startIdx = 1;
    tmNextKeyAtMs = millis() + 340;
  } else {
    tmNextKeyAtMs = millis() + 240;
  }
  for (uint8_t i = startIdx; i < count; i++) {
    tmKeyQueue[tmKeyQueueLen++] = keys[i];
  }
  tftOutOfSync = false;
}

static void scheduleTmTftRefresh() {
  // Two quick U/I (0x44) pulses force AT32F421 to redraw Vset/Iset on TFT and restore cursor,
  // completely silent and reboot-free even with Output ON!
  const uint8_t seq[2] = { 0x44, 0x44 };
  queueTmSequence(seq, 2);
}

static void scheduleTmProtRefresh() {
  // Start with U/I (0x44) so cursor is ALWAYS in known SET state, then OVP/OCP -> OVP/OCP -> U/I:
  // visits both OVP and OCP so AT32F421 redraws BOTH values on TFT with ZERO NRST reboot!
  const uint8_t seq[4] = { 0x44, 0x66, 0x66, 0x44 };
  queueTmSequence(seq, 4);
}

static void scheduleTmProtToggle(bool isOcp) {
  if (isOcp) {
    // U/I (reset to known SET state) -> OVP/OCP -> OVP/OCP (select OCP) -> Up (toggle) -> U/I (exit)
    const uint8_t seq[5] = { 0x44, 0x66, 0x66, 0x74, 0x44 };
    queueTmSequence(seq, 5);
  } else {
    // U/I (reset to known SET state) -> OVP/OCP (select OVP) -> Up (toggle) -> U/I (exit)
    const uint8_t seq[4] = { 0x44, 0x66, 0x74, 0x44 };
    queueTmSequence(seq, 4);
  }
}

static void tm1650Task(void *arg) {
  gpio_config_t sclCfg = {};
  sclCfg.pin_bit_mask = (1ULL << PIN_TM_SCL);
  sclCfg.mode = GPIO_MODE_INPUT;
  sclCfg.pull_up_en = GPIO_PULLUP_ENABLE;
  gpio_config(&sclCfg);

  gpio_config_t sdaCfg = {};
  sdaCfg.pin_bit_mask = (1ULL << PIN_TM_SDA);
  sdaCfg.mode = GPIO_MODE_INPUT_OUTPUT;
  sdaCfg.pull_up_en = GPIO_PULLUP_ENABLE;
  gpio_config(&sdaCfg);
  gpio_set_drive_capability((gpio_num_t)PIN_TM_SDA, GPIO_DRIVE_CAP_2); // 20mA crisp edges
  tmReleasePin(PIN_TM_SDA);

  enum State { IDLE, ADDR_ACK, READ_KEY_BITS, READ_KEY_ACK, WRITE_BITS, WRITE_ACK };
  State st = IDLE;
  uint8_t bitIdx = 0;
  uint8_t curByte = 0;
  uint8_t injByte = 0;
  bool injecting = false;
  bool pScl = false, pMcu = false;
  bool inCrit = false;
  uint32_t idleCount = 0, spins = 0;
  uint32_t pressFramesSent = 0, lastFrameMs = 0;
  int8_t mcuOut = -1;
  const uint32_t mScl = (1UL << PIN_TM_SCL);
  const uint32_t mMcu = (1UL << PIN_TM_SDA);

  auto setMcu = [&](int8_t v) {
    if (mcuOut == v) return;
    mcuOut = v;
    if (v < 0) tmReleasePin(PIN_TM_SDA);
    else if (v == 0) tmDriveLow(PIN_TM_SDA);
    else tmDriveHigh(PIN_TM_SDA);
  };

  // Ultra-lightweight passive 1-frame sniffer (SDA strictly Hi-Z, ~0.3ms max, never drives bus)
  auto sniffOnePhysFrame = [&]() {
    setMcu(-1);
    uint32_t ic = 0;
    bool ps = (TM_GPIO_IN() & mScl) != 0, pm = (TM_GPIO_IN() & mMcu) != 0;
    for (uint32_t w = 0; w < 1400; w++) {
      if (tmInjPhase != 0) return;
      uint32_t v = TM_GPIO_IN();
      bool s = (v & mScl) != 0, m = (v & mMcu) != 0;
      if (s && m) {
        if (ic < 100) ic++;
      } else if (s && !m && pm && ic >= 8) {
        // Potential START -> reject STOP setup
        uint32_t ws = 0;
        bool wasStop = false;
        while ((TM_GPIO_IN() & mScl) && ++ws < 1500) {
          if (TM_GPIO_IN() & mMcu) { wasStop = true; break; }
        }
        if (wasStop) { ic = 0; ps = true; pm = true; continue; }
        // Read 8 address bits
        uint8_t ab = 0; int abit = 0;
        bool ls = false, lm = (TM_GPIO_IN() & mMcu) != 0, sRise = false;
        uint32_t ag = 0;
        while (abit < 8 && ++ag < 2500) {
          uint32_t vv = TM_GPIO_IN();
          bool cs = (vv & mScl) != 0, cm = (vv & mMcu) != 0;
          if (!ls && cs) sRise = true;
          else if (ls && !cs && sRise) {
            sRise = false;
            ab = (ab << 1) | (lm ? 1 : 0);
            abit++;
            if (abit == 8 && ab == 0x27) abit = 7;
          }
          ls = cs; lm = cm;
        }
        if (abit < 8 || __builtin_popcount((unsigned)(ab ^ 0x4F)) > 1) return;
        // Skip 9th clock (ACK) then read 8 key bits from TM1650 (strictly passive Hi-Z)
        uint8_t kb = 0; int kbit = -1; // -1 = ACK clock
        sRise = false; ag = 0;
        while (kbit < 8 && ++ag < 3000) {
          uint32_t vv = TM_GPIO_IN();
          bool cs = (vv & mScl) != 0, cm = (vv & mMcu) != 0;
          if (!ls && cs) sRise = true;
          else if (ls && !cs && sRise) {
            sRise = false;
            if (kbit >= 0) kb = (kb << 1) | (lm ? 1 : 0);
            kbit++;
          }
          ls = cs; lm = cm;
        }
        if (kbit == 8 && (kb & 0x40) && isValidTmPhysKey(kb)) {
          tmLastPhysKey = kb;
          tmLastPhysKeyMs = millis();
        }
        return;
      } else {
        ic = 0;
      }
      ps = s; pm = m;
    }
  };

  for (;;) {
    if (!tmKeyEnabled) {
      setMcu(-1);
      if (inCrit) { portEXIT_CRITICAL(&tmMux); inCrit = false; }
      st = IDLE;
      tmInjPhase = 0;
      vTaskDelay(50);
      continue;
    }

    if (st != IDLE && (++spins > 2000)) { // ~0.5ms safety guard — never lock bus or IWDT
      setMcu(-1);
      st = IDLE;
      idleCount = 0;
      if (inCrit) { portEXIT_CRITICAL(&tmMux); inCrit = false; }
    }

    if (st == IDLE && tmInjPhase != 0) {
      uint32_t now = millis();
      if ((int32_t)(tmRelEndMs - now) <= 0) {
        tmInjPhase = 0;
        pressFramesSent = 0;
        tmLastInjEndMs = now;
      } else if (tmInjPhase == 1 && pressFramesSent >= 5 && (now - lastFrameMs) >= 8) {
        // AT32F421 paused polling to redraw TFT -> click was accepted, release immediately so double-tap is impossible!
        tmInjPhase = 2;
        tmRelEndMs = now + 110;
        pressFramesSent = 0;
      }
    }

    if (st == IDLE && tmInjPhase == 0) {
      setMcu(-1);
      if (inCrit) { portEXIT_CRITICAL(&tmMux); inCrit = false; }
      idleCount = 0;
      // Sleep up to 35ms, waking IMMEDIATELY (<5us) when triggerTmKey() notifies us!
      uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(35));
      if (notified > 0 && tmInjPhase == 1) {
        // Re-anchor press timer from exact wakeup moment so full press is ALWAYS delivered!
        uint32_t now = millis();
        tmPressEndMs = now + tmPressDurMs;
        tmRelEndMs   = now + tmPressDurMs + 110;
        pressFramesSent = 0;
        continue;
      }
      if (tmInjPhase == 0 && (millis() - tmLastInjEndMs) > 260) {
        sniffOnePhysFrame();
      }
      continue;
    }

    uint32_t in = TM_GPIO_IN();
    bool scl  = (in & mScl) != 0;
    bool sMcu = (in & mMcu) != 0;

    // Dedicated ultra-fast ~40ns loop for READ_KEY_BITS when injecting
    if (st == READ_KEY_BITS && injecting) {
      uint32_t guard = 0;
      while (st == READ_KEY_BITS && ++guard < 4000) {
        uint32_t v = TM_GPIO_IN();
        bool cScl = (v & mScl) != 0;
        bool cMcu = (v & mMcu) != 0;
        if (pScl && !cScl) {
          bitIdx++;
          if (bitIdx >= 8) {
            TM_GPIO_EN_CLR(mMcu);
            mcuOut = -1;
            st = READ_KEY_ACK;
          } else {
            if ((injByte >> (7 - bitIdx)) & 1) { TM_GPIO_OUT_SET(mMcu); mcuOut = 1; }
            else                                { TM_GPIO_OUT_CLR(mMcu); mcuOut = 0; }
          }
        }
        pScl = cScl;
        pMcu = cMcu;
      }
      // Critical safety fix: if guard timed out mid-frame, immediately release SDA & exit critical section!
      if (st == READ_KEY_BITS) {
        setMcu(-1);
        st = IDLE;
        idleCount = 0;
        if (inCrit) { portEXIT_CRITICAL(&tmMux); inCrit = false; }
      }
      continue;
    }

    if (st == IDLE) {
      setMcu(-1);
      if (inCrit) { portEXIT_CRITICAL(&tmMux); inCrit = false; }
      if (scl && sMcu) {
        if (idleCount < 1000) idleCount++;
      } else if (scl && !sMcu && pMcu && idleCount >= 12) {
        portENTER_CRITICAL(&tmMux);
        inCrit = true;
        // Reject STOP setup (MCU bouncing 1->0->1 while SCL=1)
        uint32_t w = 0;
        bool wasStop = false;
        while (tmReadPin(PIN_TM_SCL) && ++w < 3000) {
          if (tmReadPin(PIN_TM_SDA)) { wasStop = true; break; }
        }
        if (wasStop) {
          portEXIT_CRITICAL(&tmMux); inCrit = false;
          idleCount = 0;
          pScl = true; pMcu = true;
          continue;
        }
        // Tight 40ns ADDR_BITS reader
        uint8_t ab = 0;
        int abit = 0;
        bool ls = false;
        bool lm = (TM_GPIO_IN() & mMcu) != 0;
        bool sRise = false;
        uint32_t ag = 0;
        while (abit < 8 && ++ag < 4000) {
          uint32_t v = TM_GPIO_IN();
          bool cs = (v & mScl) != 0;
          bool cm = (v & mMcu) != 0;
          if (!ls && cs) {
            sRise = true;
          } else if (ls && !cs && sRise) {
            sRise = false;
            ab = (ab << 1) | (lm ? 1 : 0);
            abit++;
            if (abit == 8 && ab == 0x27) abit = 7; // 1-bit START auto-resync
          }
          ls = cs; lm = cm;
        }
        if (abit < 8) {
          portEXIT_CRITICAL(&tmMux); inCrit = false;
          idleCount = 0;
          pScl = ls; pMcu = lm;
          continue;
        }
        curByte = ab;
        injecting = false;
        // Tight Hamming <= 1 against 0x4F: immune to accidental collision with 0x48 (TM1650 sleep/ctrl cmd!)
        if ((__builtin_popcount((unsigned)(ab ^ 0x4F)) <= 1) && (tmInjPhase != 0)) {
          uint32_t now = millis();
          uint8_t ph = tmInjPhase;
          if (ph == 1) {
            if ((int32_t)(tmPressEndMs - now) > 0) {
              injecting = true; injByte = tmPressByte;
              pressFramesSent++; lastFrameMs = now;
            } else {
              tmInjPhase = 2; injecting = true; injByte = tmRelByte;
              pressFramesSent = 0;
            }
          } else if (ph == 2) {
            if ((int32_t)(tmRelEndMs - now) > 0) {
              injecting = true; injByte = tmRelByte;
            } else {
              tmInjPhase = 0; injecting = false;
              tmLastInjEndMs = now;
            }
          }
        }
        if (injecting) setMcu(0);
        spins = 0; idleCount = 0;
        st = ADDR_ACK; bitIdx = 0;
        pScl = false; pMcu = lm;
        continue;
      } else {
        idleCount = 0;
      }
      pScl = scl; pMcu = sMcu;
      continue;
    }

    if ((st == READ_KEY_ACK || st == WRITE_BITS) && pScl && scl && !pMcu && sMcu) {
      setMcu(-1);
      st = IDLE;
      idleCount = 0;
      if (inCrit) { portEXIT_CRITICAL(&tmMux); inCrit = false; }
      pScl = scl; pMcu = sMcu;
      continue;
    }

    if (pScl && !scl) {
      if (st == ADDR_ACK) {
        bitIdx = 0;
        if (injecting) {
          st = READ_KEY_BITS;
          setMcu((injByte & 0x80) ? 1 : 0);
        } else {
          setMcu(-1);
          st = WRITE_BITS;
        }
      } else if (st == READ_KEY_ACK) {
        setMcu(-1);
        st = IDLE;
        idleCount = 0;
        if (inCrit) { portEXIT_CRITICAL(&tmMux); inCrit = false; }
      } else if (st == WRITE_BITS && ++bitIdx >= 8) {
        st = WRITE_ACK;
      } else if (st == WRITE_ACK) {
        bitIdx = 0;
        st = WRITE_BITS;
      }
    }

    pScl = scl;
    pMcu = sMcu;
  }
}

struct PsuState {
  bool connected = false;
  uint32_t lastOkMs = 0;
  uint16_t model = 305;
  bool outputOn = false;
  uint16_t statusReg = 0; // 0x0002: bit0=CV, bit1=CC, bit2=OVP, bit3=OCP, bit4=OPP, bit5=OTP, bit6=SCP
  float vOut = 0.0f;
  float iOut = 0.0f;
  float pOut = 0.0f;
  float pPeak = 0.0f;
  float vSet = 0.0f;
  float iSet = 0.0f;
  float ovp = 0.0f;
  float ocp = 0.0f;
  float vMax = 32.0f;
  float iMax = 5.1f;
  double energyWh = 0.0;
  double chargeMah = 0.0;
  uint32_t onSeconds = 0;
  uint32_t runSeconds = 0; // Matches physical TFT counter: freezes on OFF, resets to 0 on next ON
  bool prevOutputOn = false;
  uint32_t lastIntegMs = 0;
} psu;

static uint32_t lastPollMs = 0;
static bool limitsRead = false;
static uint32_t pendingResetAtMs = 0;
static bool restoreViAfterReset = false;
static float resetSavedV = 0.0f;
static float resetSavedI = 0.0f;

// Desired-vs-Actual Configuration Watchdog (>2s mismatch cuts output + raises alert,
// automatically skipped/resynced when a physical front-panel key press is detected via TM1650)
struct ConfigWatchdog {
  bool initialized = false;
  float vSet = 0.0f;
  float iSet = 0.0f;
  float ovp = 0.0f;
  float ocp = 0.0f;
  bool outputOn = false;
  uint32_t graceUntilMs = 0;
  uint32_t autoAcceptUntilMs = 0;
  uint32_t mismatchSinceMs = 0;
  uint32_t lastPhysSyncMs = 0;
  bool tripped = false;
  char reason[112] = "";
} wd;

static void wdSyncFromPsu() {
  wd.vSet = psu.vSet;
  wd.iSet = psu.iSet;
  wd.ovp  = psu.ovp;
  wd.ocp  = psu.ocp;
  wd.outputOn = psu.outputOn;
  wd.initialized = true;
  wd.mismatchSinceMs = 0;
}

static void wdSetGrace(uint32_t ms = 1000) {
  uint32_t until = millis() + ms;
  if ((int32_t)(until - wd.graceUntilMs) > 0) wd.graceUntilMs = until;
  wd.mismatchSinceMs = 0;
}

static void wdAllowAutoAccept(uint32_t ms = 2500) {
  uint32_t until = millis() + ms;
  if ((int32_t)(until - wd.autoAcceptUntilMs) > 0) wd.autoAcceptUntilMs = until;
  wd.mismatchSinceMs = 0;
}

// ESP32-native EEPROM-safe Arbitrary Waveform Generator (5 Hz, finite cycles)
struct ArbEngine {
  bool active = false;
  uint8_t mode = 0; // 0=RAMP, 1=TRI, 2=SINE, 3=SQUARE, 4=CRANK
  float vMin = 0.0f;
  float vMax = 12.0f;
  float iLim = 1.0f;
  uint32_t periodMs = 10000;
  uint8_t cycles = 1;
  uint8_t curCycle = 0;
  bool autoOff = false;
  uint32_t startMs = 0;
  uint32_t lastStepMs = 0;
  uint16_t lastSentV = 0xFFFF;
  uint8_t pct = 0;
  float savedVSet = 5.0f;
  float savedISet = 1.0f;
} arb;

uint16_t modbusCRC(const uint8_t *buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (int b = 0; b < 8; b++) {
      if (crc & 1) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

void applyUart() {
  PSU_SERIAL.end();
  delay(20);
  int rxPin = swapped ? PIN_TX_DEF : PIN_RX_DEF;
  int txPin = swapped ? PIN_RX_DEF : PIN_TX_DEF;
  PSU_SERIAL.begin(currentBaud, SERIAL_8N1, rxPin, txPin);
  PSU_SERIAL.setTimeout(180);
  while (PSU_SERIAL.available()) PSU_SERIAL.read();
}

bool modbusReadRegs(uint8_t addr, uint16_t startReg, uint16_t count, uint16_t *outRegs) {
  if (count == 0 || count > 16) return false;
  uint8_t req[8];
  req[0] = addr;
  req[1] = 0x03;
  req[2] = (startReg >> 8) & 0xFF;
  req[3] = startReg & 0xFF;
  req[4] = (count >> 8) & 0xFF;
  req[5] = count & 0xFF;
  uint16_t crc = modbusCRC(req, 6);
  req[6] = crc & 0xFF;
  req[7] = (crc >> 8) & 0xFF;

  while (PSU_SERIAL.available()) PSU_SERIAL.read();
  PSU_SERIAL.write(req, 8);
  PSU_SERIAL.flush();

  uint8_t rx[64];
  size_t rxLen = 0;
  size_t expectedLen = 5 + count * 2;
  uint32_t t0 = millis();
  uint32_t lastByte = t0;
  while (millis() - t0 < 200) {
    while (PSU_SERIAL.available() && rxLen < sizeof(rx)) {
      rx[rxLen++] = PSU_SERIAL.read();
      lastByte = millis();
    }
    if (rxLen >= expectedLen) break;
    if (rxLen > 0 && (millis() - lastByte > 30)) break;
    delay(1);
  }

  if (rxLen < expectedLen) return false;
  uint16_t calcCrc = modbusCRC(rx, rxLen - 2);
  uint16_t gotCrc = rx[rxLen - 2] | (rx[rxLen - 1] << 8);
  if (calcCrc != gotCrc) return false;
  if (rx[0] != addr || rx[1] != 0x03 || rx[2] != count * 2) return false;

  for (uint16_t i = 0; i < count; i++) {
    outRegs[i] = ((uint16_t)rx[3 + i * 2] << 8) | rx[4 + i * 2];
  }
  return true;
}

bool modbusWriteReg(uint8_t addr, uint16_t reg, uint16_t val) {
  uint8_t req[8];
  req[0] = addr;
  req[1] = 0x06;
  req[2] = (reg >> 8) & 0xFF;
  req[3] = reg & 0xFF;
  req[4] = (val >> 8) & 0xFF;
  req[5] = val & 0xFF;
  uint16_t crc = modbusCRC(req, 6);
  req[6] = crc & 0xFF;
  req[7] = (crc >> 8) & 0xFF;

  while (PSU_SERIAL.available()) PSU_SERIAL.read();
  PSU_SERIAL.write(req, 8);
  PSU_SERIAL.flush();

  uint8_t rx[16];
  size_t rxLen = 0;
  uint32_t t0 = millis();
  uint32_t lastByte = t0;
  while (millis() - t0 < 220) {
    while (PSU_SERIAL.available() && rxLen < sizeof(rx)) {
      rx[rxLen++] = PSU_SERIAL.read();
      lastByte = millis();
    }
    if (rxLen >= 8) break;
    if (rxLen > 0 && (millis() - lastByte > 30)) break;
    delay(1);
  }
  if (rxLen < 8) return false;
  uint16_t calcCrc = modbusCRC(rx, 6);
  uint16_t gotCrc = rx[6] | (rx[7] << 8);
  return (calcCrc == gotCrc && rx[0] == addr && rx[1] == 0x06);
}

bool modbusWriteMultiRegs(uint8_t addr, uint16_t startReg, uint16_t count, const uint16_t *vals) {
  if (count == 0 || count > 8) return false;
  uint8_t req[32];
  req[0] = addr;
  req[1] = 0x10; // Write Multiple Registers
  req[2] = (startReg >> 8) & 0xFF;
  req[3] = startReg & 0xFF;
  req[4] = (count >> 8) & 0xFF;
  req[5] = count & 0xFF;
  req[6] = (uint8_t)(count * 2);
  for (uint16_t i = 0; i < count; i++) {
    req[7 + i * 2] = (vals[i] >> 8) & 0xFF;
    req[8 + i * 2] = vals[i] & 0xFF;
  }
  size_t len = 7 + count * 2;
  uint16_t crc = modbusCRC(req, len);
  req[len] = crc & 0xFF;
  req[len + 1] = (crc >> 8) & 0xFF;

  while (PSU_SERIAL.available()) PSU_SERIAL.read();
  PSU_SERIAL.write(req, len + 2);
  PSU_SERIAL.flush();

  uint8_t rx[16];
  size_t rxLen = 0;
  uint32_t t0 = millis();
  uint32_t lastByte = t0;
  while (millis() - t0 < 240) {
    while (PSU_SERIAL.available() && rxLen < sizeof(rx)) {
      rx[rxLen++] = PSU_SERIAL.read();
      lastByte = millis();
    }
    if (rxLen >= 8) break;
    if (rxLen > 0 && (millis() - lastByte > 30)) break;
    delay(1);
  }
  if (rxLen < 8) return false;
  uint16_t calcCrc = modbusCRC(rx, 6);
  uint16_t gotCrc = rx[6] | (rx[7] << 8);
  return (calcCrc == gotCrc && rx[0] == addr && rx[1] == 0x10);
}

void pollPsu() {
  uint16_t buf[6];
  bool anyOk = false;

  if (!limitsRead) {
    if (modbusReadRegs(slaveAddr, 0x0040, 2, buf)) {
      if (buf[0] > 0) psu.vMax = buf[0] / 100.0f;
      if (buf[1] > 0) psu.iMax = buf[1] / 1000.0f;
      limitsRead = true;
    }
    if (modbusReadRegs(slaveAddr, 0x0003, 1, buf)) {
      psu.model = buf[0];
    }
  }

  if (modbusReadRegs(slaveAddr, 0x0001, 2, buf)) {
    psu.outputOn = (buf[0] != 0);
    psu.statusReg = buf[1];
    anyOk = true;
  }
  if (modbusReadRegs(slaveAddr, 0x0010, 4, buf)) {
    psu.vOut = buf[0] / 100.0f;
    psu.iOut = buf[1] / 1000.0f;
    uint32_t pwr = ((uint32_t)buf[2] << 16) | buf[3];
    psu.pOut = pwr / 1000.0f;
    if (psu.pOut > psu.pPeak) psu.pPeak = psu.pOut;
    anyOk = true;
  }
  if (!arb.active) {
    if (modbusReadRegs(slaveAddr, 0x0030, 2, buf)) {
      psu.vSet = buf[0] / 100.0f;
      psu.iSet = buf[1] / 1000.0f;
      anyOk = true;
    }
    if (modbusReadRegs(slaveAddr, 0x0020, 2, buf)) {
      psu.ovp = buf[0] / 100.0f;
      psu.ocp = buf[1] / 1000.0f;
      anyOk = true;
    }
  }

  uint32_t now = millis();
  if (anyOk) {
    psu.connected = true;
    psu.lastOkMs = now;
    if (!wd.initialized) {
      wdSyncFromPsu();
    } else if (wdEnabled && !wd.tripped && !arb.active && pendingResetAtMs == 0) {
      // If a protection tripped on PSU (statusReg != 0), accept output OFF as expected hardware safety
      if (psu.statusReg != 0 && !psu.outputOn) wd.outputOn = false;
      bool vDiff = fabsf(psu.vSet - wd.vSet) > 0.025f;
      bool iDiff = fabsf(psu.iSet - wd.iSet) > 0.006f;
      bool oDiff = fabsf(psu.ovp  - wd.ovp)  > 0.025f;
      bool cDiff = fabsf(psu.ocp  - wd.ocp)  > 0.006f;
      bool sDiff = (psu.outputOn != wd.outputOn) && (psu.statusReg == 0);
      bool anyDiff = (vDiff || iDiff || oDiff || cDiff || sDiff);

      if (!anyDiff) {
        wd.mismatchSinceMs = 0;
      } else if ((int32_t)(wd.autoAcceptUntilMs - now) > 0) {
        wdSyncFromPsu();
      } else if (tmKeyEnabled && tmLastPhysKeyMs != 0 && (now - tmLastPhysKeyMs) <= 6000) {
        // Physical front-panel key press detected via TM1650 -> accept user's manual change!
        wdSyncFromPsu();
        wd.lastPhysSyncMs = now;
      } else if ((int32_t)(wd.graceUntilMs - now) <= 0) {
        if (wd.mismatchSinceMs == 0) {
          wd.mismatchSinceMs = now;
        } else if ((now - wd.mismatchSinceMs) >= 2000) {
          char msg[112] = "";
          if (vDiff) snprintf(msg, sizeof(msg), "Vset: want %.2fV, real %.2fV", wd.vSet, psu.vSet);
          else if (iDiff) snprintf(msg, sizeof(msg), "Iset: want %.3fA, real %.3fA", wd.iSet, psu.iSet);
          else if (oDiff) snprintf(msg, sizeof(msg), "OVP: want %.2fV, real %.2fV", wd.ovp, psu.ovp);
          else if (cDiff) snprintf(msg, sizeof(msg), "OCP: want %.3fA, real %.3fA", wd.ocp, psu.ocp);
          else snprintf(msg, sizeof(msg), "OUT: want %s, real %s", wd.outputOn ? "ON" : "OFF", psu.outputOn ? "ON" : "OFF");
          strncpy(wd.reason, msg, sizeof(wd.reason) - 1);
          wd.reason[sizeof(wd.reason) - 1] = '\0';
          wd.tripped = true;
          wd.mismatchSinceMs = 0;
          // Immediately cut DC output for safety!
          if (!modbusWriteReg(slaveAddr, 0x0001, 0)) {
            delay(40);
            modbusWriteReg(slaveAddr, 0x0001, 0);
          }
          psu.outputOn = false;
          wd.outputOn = false;
        }
      }
    }
    if (psu.outputOn && !psu.prevOutputOn) {
      psu.runSeconds = 0; // Reset per-run TFT timer on OFF -> ON transition
    }
    psu.prevOutputOn = psu.outputOn;
    if (psu.lastIntegMs > 0 && psu.outputOn) {
      double dtSec = (now - psu.lastIntegMs) / 1000.0;
      if (dtSec > 0 && dtSec < 5.0) {
        psu.energyWh += (psu.pOut * dtSec) / 3600.0;
        psu.chargeMah += (psu.iOut * 1000.0 * dtSec) / 3600.0;
        static double secAccum = 0.0;
        secAccum += dtSec;
        if (secAccum >= 1.0) {
          uint32_t s = (uint32_t)secAccum;
          psu.onSeconds += s;
          psu.runSeconds += s;
          secAccum -= s;
        }
      }
    }
    psu.lastIntegMs = now;
  } else if (now - psu.lastOkMs > 2500) {
    psu.connected = false;
  }
}

// Web UI is served gzip-compressed from web_ui_gz.h (generated from src/web_ui.html)

float computeArbVoltage(uint8_t mode, float vMin, float vMax, float u) {
  u = constrain(u, 0.0f, 1.0f);
  switch (mode) {
    case 0: // RAMP
      return vMin + (vMax - vMin) * u;
    case 1: // TRIANGLE
      return (u < 0.5f) ? (vMin + (vMax - vMin) * (u * 2.0f))
                        : (vMax - (vMax - vMin) * ((u - 0.5f) * 2.0f));
    case 2: // SINE
      return vMin + (vMax - vMin) * (0.5f - 0.5f * cosf(u * 2.0f * PI));
    case 3: // SQUARE / PULSE
      return (u < 0.5f) ? vMax : vMin;
    case 4: // CAR CRANKING (ISO-like 12V profile scaled to vMin..vMax)
      if (u < 0.15f) return 12.6f;
      if (u < 0.30f) return 7.2f;
      if (u < 0.65f) return 10.5f + 0.6f * sinf((u - 0.30f) * 35.0f);
      return 14.2f;
    default:
      return vMin;
  }
}

void stopArb(bool turnOff) {
  bool wasActive = arb.active;
  arb.active = false;
  arb.pct = 0;
  if (turnOff) {
    delay(50);
    bool offOk = modbusWriteReg(slaveAddr, 0x0001, 0);
    if (!offOk) {
      delay(60);
      offOk = modbusWriteReg(slaveAddr, 0x0001, 0);
    }
    if (offOk) psu.outputOn = false;
    delay(50);
  }
  if (wasActive) {
    uint16_t vals[2] = {
      (uint16_t)lroundf(constrain(arb.savedVSet, 0.0f, psu.vMax) * 100.0f),
      (uint16_t)lroundf(constrain(arb.savedISet, 0.0f, psu.iMax) * 1000.0f)
    };
    if (!modbusWriteMultiRegs(slaveAddr, 0x0030, 2, vals)) {
      modbusWriteReg(slaveAddr, 0x0030, vals[0]);
      delay(40);
      modbusWriteReg(slaveAddr, 0x0031, vals[1]);
    }
    psu.vSet = vals[0] / 100.0f;
    psu.iSet = vals[1] / 1000.0f;
    wd.vSet = psu.vSet; wd.iSet = psu.iSet; wd.outputOn = psu.outputOn;
    wdSetGrace(1000);
    tftOutOfSync = true;
  }
}

void tickArb() {
  if (!arb.active) return;
  // Auto-abort on any protection trip or if output was turned off externally
  if (psu.statusReg != 0 || !psu.outputOn) {
    stopArb(false);
    return;
  }
  uint32_t now = millis();
  if (now - arb.lastStepMs < 200) return; // 5 Hz update (keeps deferred Flash timer reset)
  arb.lastStepMs = now;

  uint32_t elapsed = now - arb.startMs;
  uint32_t totalMs = (uint32_t)arb.cycles * arb.periodMs;
  if (elapsed >= totalMs) {
    stopArb(arb.autoOff);
    return;
  }

  arb.curCycle = (uint8_t)(elapsed / arb.periodMs) + 1;
  float u = (float)(elapsed % arb.periodMs) / (float)arb.periodMs;
  arb.pct = (uint8_t)((elapsed * 100UL) / totalMs);

  float v = constrain(computeArbVoltage(arb.mode, arb.vMin, arb.vMax, u), 0.0f, psu.vMax);
  uint16_t rawV = (uint16_t)lroundf(v * 100.0f);
  if (rawV != arb.lastSentV) {
    if (modbusWriteReg(slaveAddr, 0x0030, rawV)) {
      arb.lastSentV = rawV;
      psu.vSet = rawV / 100.0f;
    }
  }
}

void handleArbStart() {
  if (!arb.active) {
    arb.savedVSet = psu.vSet;
    arb.savedISet = psu.iSet;
  }
  arb.mode = (uint8_t)constrain(server.arg("mode").toInt(), 0, 4);
  arb.vMin = constrain(server.arg("vmin").toFloat(), 0.0f, psu.vMax);
  arb.vMax = constrain(server.arg("vmax").toFloat(), 0.0f, psu.vMax);
  arb.iLim = constrain(server.arg("ilim").toFloat(), 0.01f, psu.iMax);
  float perSec = constrain(server.arg("per").toFloat(), 1.0f, 300.0f);
  arb.periodMs = (uint32_t)(perSec * 1000.0f);
  arb.cycles = (uint8_t)constrain(server.arg("cyc").toInt(), 1, 20); // Cap at 20 cycles (EEPROM safe)
  arb.autoOff = (server.arg("off") == "1");

  // Set current limit + initial voltage and enable output
  float v0 = constrain(computeArbVoltage(arb.mode, arb.vMin, arb.vMax, 0.0f), 0.0f, psu.vMax);
  uint16_t vals[2] = { (uint16_t)lroundf(v0 * 100.0f), (uint16_t)lroundf(arb.iLim * 1000.0f) };
  if (!modbusWriteMultiRegs(slaveAddr, 0x0030, 2, vals)) {
    modbusWriteReg(slaveAddr, 0x0030, vals[0]);
    delay(40);
    modbusWriteReg(slaveAddr, 0x0031, vals[1]);
  }
  delay(40);
  if (!psu.outputOn) {
    modbusWriteReg(slaveAddr, 0x0001, 1);
    psu.outputOn = true;
    psu.lastIntegMs = millis();
  }
  psu.vSet = vals[0] / 100.0f;
  psu.iSet = vals[1] / 1000.0f;
  wd.vSet = psu.vSet; wd.iSet = psu.iSet; wd.outputOn = psu.outputOn;
  wdSetGrace(1000);
  tftOutOfSync = true;
  arb.lastSentV = vals[0];
  arb.startMs = millis();
  arb.lastStepMs = arb.startMs;
  arb.curCycle = 1;
  arb.pct = 0;
  arb.active = true;
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "ARB_STARTED");
}

void handleArbStop() {
  bool off = (server.arg("off") == "1");
  stopArb(off);
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "ARB_STOPPED");
}

// Dual-mode Modbus Bridge on port 502: auto-detects BOTH Modbus TCP (MBAP) & raw Modbus RTU-over-TCP (TestController)
void handleModbusTcp() {
  WiFiClient nc = modbusTcpServer.available();
  if (nc) {
    if (modbusTcpClient) modbusTcpClient.stop();
    modbusTcpClient = nc;
    modbusTcpClient.setTimeout(120);
  }
  if (!modbusTcpClient || !modbusTcpClient.connected() || modbusTcpClient.available() < 8) return;

  delay(5); // Let full TCP packet arrive
  uint8_t inBuf[80];
  size_t inLen = 0;
  while (modbusTcpClient.available() && inLen < sizeof(inBuf)) {
    inBuf[inLen++] = modbusTcpClient.read();
  }
  if (inLen < 8) return;

  // Check if incoming frame is raw Modbus RTU-over-TCP (valid CRC-16 at end)
  uint16_t inCalcCrc = modbusCRC(inBuf, inLen - 2);
  uint16_t inGotCrc = inBuf[inLen - 2] | (inBuf[inLen - 1] << 8);
  bool isRawRtu = (inCalcCrc == inGotCrc);

  uint8_t rtuReq[80];
  size_t rtuReqLen = 0;
  uint8_t mbapTxId0 = 0, mbapTxId1 = 0, origUnit = slaveAddr;

  if (isRawRtu) {
    memcpy(rtuReq, inBuf, inLen);
    rtuReqLen = inLen;
  } else {
    // Standard Modbus TCP: 6-byte MBAP header + PDU
    if (inLen < 8 || inBuf[2] != 0 || inBuf[3] != 0) return;
    uint16_t pduLen = ((uint16_t)inBuf[4] << 8) | inBuf[5];
    if (pduLen < 2 || (size_t)(6 + pduLen) > inLen || pduLen > 70) return;
    mbapTxId0 = inBuf[0]; mbapTxId1 = inBuf[1];
    memcpy(rtuReq, inBuf + 6, pduLen);
    origUnit = rtuReq[0];
    if (rtuReq[0] == 0 || rtuReq[0] == 0xFF) rtuReq[0] = slaveAddr;
    uint16_t crc = modbusCRC(rtuReq, pduLen);
    rtuReq[pduLen] = crc & 0xFF;
    rtuReq[pduLen + 1] = (crc >> 8) & 0xFF;
    rtuReqLen = pduLen + 2;
  }

  while (PSU_SERIAL.available()) PSU_SERIAL.read();
  PSU_SERIAL.write(rtuReq, rtuReqLen);
  PSU_SERIAL.flush();

  uint8_t rtuRx[96];
  size_t rxLen = 0;
  uint32_t t0 = millis(), lastB = t0;
  while (millis() - t0 < 240) {
    while (PSU_SERIAL.available() && rxLen < sizeof(rtuRx)) {
      rtuRx[rxLen++] = PSU_SERIAL.read();
      lastB = millis();
    }
    if (rxLen > 0 && (millis() - lastB > 35)) break;
    delay(1);
  }
  if (rxLen < 5) return;
  uint16_t calcCrc = modbusCRC(rtuRx, rxLen - 2);
  uint16_t gotCrc = rtuRx[rxLen - 2] | (rtuRx[rxLen - 1] << 8);
  if (calcCrc != gotCrc) return;

  // If external Modbus TCP client wrote a holding register (FC 0x06 or 0x10), sync watchdog
  if (rtuReqLen >= 2 && (rtuReq[1] == 0x06 || rtuReq[1] == 0x10)) {
    wdAllowAutoAccept(1800);
  }

  if (isRawRtu) {
    modbusTcpClient.write(rtuRx, rxLen);
  } else {
    uint16_t respPduLen = (uint16_t)(rxLen - 2);
    uint8_t tcpResp[102];
    tcpResp[0] = mbapTxId0; tcpResp[1] = mbapTxId1;
    tcpResp[2] = 0; tcpResp[3] = 0;
    tcpResp[4] = (respPduLen >> 8) & 0xFF;
    tcpResp[5] = respPduLen & 0xFF;
    memcpy(tcpResp + 6, rtuRx, respPduLen);
    tcpResp[6] = origUnit;
    modbusTcpClient.write(tcpResp, 6 + respPduLen);
  }
}

// Standard IEEE-488.2 SCPI-over-TCP Server on port 5025 (PyVISA / NI-VISA / LabVIEW / nc)
void processScpiCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  if (cmd.startsWith(":")) cmd.remove(0, 1);

  int sp = cmd.indexOf(' ');
  String head = (sp > 0) ? cmd.substring(0, sp) : cmd;
  String arg  = (sp > 0) ? cmd.substring(sp + 1) : "";
  head.toUpperCase();
  arg.trim();
  if (head.startsWith("SOUR:")) head.remove(0, 5);
  else if (head.startsWith("SOURCE:")) head.remove(0, 7);

  char resp[96];
  if (head == "*IDN?") {
    snprintf(resp, sizeof(resp), "BSIDE,I8%u,ESP32-SCPI,1.0\n", psu.model);
    scpiClient.print(resp);
  } else if (head == "*OPC?") {
    scpiClient.print("1\n");
  } else if (head == "*CLS") {
    if (!psu.outputOn && psu.statusReg != 0) {
      psu.statusReg = 0;
      if (tmKeyEnabled) {
        triggerTmKey(0x65, 20);
        wdSetGrace(1500);
      } else {
        resetSavedV = psu.vSet; resetSavedI = psu.iSet; restoreViAfterReset = true;
        pendingResetAtMs = millis() + 200;
      }
    }
  } else if (head == "*RST") {
    if (arb.active) stopArb(true);
    modbusWriteReg(slaveAddr, 0x0001, 0);
    psu.outputOn = false;
    delay(40);
    uint16_t vals[2] = { 0, 100 }; // 0.00 V, 0.100 A
    if (!modbusWriteMultiRegs(slaveAddr, 0x0030, 2, vals)) {
      modbusWriteReg(slaveAddr, 0x0030, 0);
      delay(40);
      modbusWriteReg(slaveAddr, 0x0031, 100);
    }
    psu.vSet = 0.0f; psu.iSet = 0.1f; tftOutOfSync = true;
    wd.vSet = 0.0f; wd.iSet = 0.1f; wd.outputOn = false; wdSetGrace(1000);
  } else if (head == "MEAS:VOLT?" || head == "MEAS:VOLT:DC?" || head == "MEAS:SCAL:VOLT?" || head == "MEAS:SCAL:VOLT:DC?") {
    snprintf(resp, sizeof(resp), "%.2f\n", psu.vOut);
    scpiClient.print(resp);
  } else if (head == "MEAS:CURR?" || head == "MEAS:CURR:DC?" || head == "MEAS:SCAL:CURR?" || head == "MEAS:SCAL:CURR:DC?") {
    snprintf(resp, sizeof(resp), "%.3f\n", psu.iOut);
    scpiClient.print(resp);
  } else if (head == "MEAS:POW?" || head == "MEAS:POW:DC?" || head == "MEAS:SCAL:POW?") {
    snprintf(resp, sizeof(resp), "%.3f\n", psu.pOut);
    scpiClient.print(resp);
  } else if (head == "VOLT?" || head == "VOLTAGE?") {
    snprintf(resp, sizeof(resp), "%.2f\n", psu.vSet);
    scpiClient.print(resp);
  } else if (head == "VOLT" || head == "VOLTAGE") {
    float v = constrain(arg.toFloat(), 0.0f, psu.vMax);
    wd.vSet = v; wdSetGrace(1000);
    if (modbusWriteReg(slaveAddr, 0x0030, (uint16_t)lroundf(v * 100.0f))) {
      psu.vSet = v; tftOutOfSync = true;
      if (tftSyncEnabled && tmKeyEnabled) scheduleTmTftRefresh();
    }
  } else if (head == "CURR?" || head == "CURRENT?") {
    snprintf(resp, sizeof(resp), "%.3f\n", psu.iSet);
    scpiClient.print(resp);
  } else if (head == "CURR" || head == "CURRENT") {
    float i = constrain(arg.toFloat(), 0.0f, psu.iMax);
    wd.iSet = i; wdSetGrace(1000);
    if (modbusWriteReg(slaveAddr, 0x0031, (uint16_t)lroundf(i * 1000.0f))) {
      psu.iSet = i; tftOutOfSync = true;
      if (tftSyncEnabled && tmKeyEnabled) scheduleTmTftRefresh();
    }
  } else if (head == "VOLT:PROT?" || head == "VOLTAGE:PROTECTION?") {
    snprintf(resp, sizeof(resp), "%.2f\n", psu.ovp);
    scpiClient.print(resp);
  } else if (head == "VOLT:PROT" || head == "VOLTAGE:PROTECTION") {
    if (tmKeyEnabled || !psu.outputOn) {
      float ovp = constrain(arg.toFloat(), 0.0f, psu.vMax + 1.0f);
      wd.ovp = ovp; wdSetGrace(1200);
      if (modbusWriteReg(slaveAddr, 0x0020, (uint16_t)lroundf(ovp * 100.0f))) {
        psu.ovp = ovp;
        if (tftSyncEnabled) {
          if (tmKeyEnabled) {
            scheduleTmProtRefresh();
          } else {
            resetSavedV = psu.vSet; resetSavedI = psu.iSet; restoreViAfterReset = true;
            pendingResetAtMs = millis() + 750;
          }
        }
      }
    }
  } else if (head == "CURR:PROT?" || head == "CURRENT:PROTECTION?") {
    snprintf(resp, sizeof(resp), "%.3f\n", psu.ocp);
    scpiClient.print(resp);
  } else if (head == "CURR:PROT" || head == "CURRENT:PROTECTION") {
    if (tmKeyEnabled || !psu.outputOn) {
      float ocp = constrain(arg.toFloat(), 0.0f, psu.iMax + 0.2f);
      wd.ocp = ocp; wdSetGrace(1200);
      if (modbusWriteReg(slaveAddr, 0x0021, (uint16_t)lroundf(ocp * 1000.0f))) {
        psu.ocp = ocp;
        if (tftSyncEnabled) {
          if (tmKeyEnabled) {
            scheduleTmProtRefresh();
          } else {
            resetSavedV = psu.vSet; resetSavedI = psu.iSet; restoreViAfterReset = true;
            pendingResetAtMs = millis() + 750;
          }
        }
      }
    }
  } else if (head == "OUTP?" || head == "OUTPUT?" || head == "OUTP:STAT?") {
    scpiClient.print(psu.outputOn ? "1\n" : "0\n");
  } else if (head == "OUTP" || head == "OUTPUT" || head == "OUTP:STAT") {
    String a = arg; a.toUpperCase();
    uint16_t on = (a == "1" || a == "ON") ? 1 : 0;
    wd.outputOn = (on != 0); wdSetGrace(1000);
    if (modbusWriteReg(slaveAddr, 0x0001, on)) {
      psu.outputOn = (on != 0);
      if (psu.outputOn) pendingResetAtMs = 0;
      psu.lastIntegMs = millis();
    }
  } else if (head == "STAT:QUES?" || head == "STAT:QUES:COND?") {
    snprintf(resp, sizeof(resp), "%u\n", psu.statusReg);
    scpiClient.print(resp);
  } else if (head == "SYST:ERR?" || head == "SYSTEM:ERROR?") {
    if (psu.statusReg == 0) scpiClient.print("0,\"No error\"\n");
    else { snprintf(resp, sizeof(resp), "%u,\"Protection fault 0x%02X\"\n", psu.statusReg, psu.statusReg); scpiClient.print(resp); }
  }
}

void handleScpiTcp() {
  WiFiClient nc = scpiServer.available();
  if (nc) {
    if (scpiClient) scpiClient.stop();
    scpiClient = nc;
    scpiClient.setTimeout(100);
    scpiLine = "";
  }
  if (!scpiClient || !scpiClient.connected()) return;
  while (scpiClient.available()) {
    char c = (char)scpiClient.read();
    if (c == '\r') continue;
    if (c == '\n') {
      // Support semicolon-separated compound SCPI commands (e.g. "VOLT 5.0; CURR 1.0; OUTP ON")
      int start = 0;
      while (start <= (int)scpiLine.length()) {
        int semi = scpiLine.indexOf(';', start);
        String part = (semi < 0) ? scpiLine.substring(start) : scpiLine.substring(start, semi);
        processScpiCommand(part);
        if (semi < 0) break;
        start = semi + 1;
      }
      scpiLine = "";
      break;
    } else if (scpiLine.length() < 160) {
      scpiLine += c;
    }
  }
}

static const char DEFAULT_PRESETS_JSON[] PROGMEM =
  "[{\"v\":3.3,\"i\":0.5,\"n\":\"Logic / MCU\"},"
  "{\"v\":5.0,\"i\":1.0,\"n\":\"USB Std\"},"
  "{\"v\":5.0,\"i\":2.5,\"n\":\"SBC / RPi\"},"
  "{\"v\":9.0,\"i\":1.0,\"n\":\"Pedals / Audio\"},"
  "{\"v\":12.0,\"i\":2.0,\"n\":\"12V Rail\"},"
  "{\"v\":15.0,\"i\":2.0,\"n\":\"Op-Amp\"},"
  "{\"v\":24.0,\"i\":1.5,\"n\":\"Industrial\"},"
  "{\"v\":4.2,\"i\":1.0,\"n\":\"Li-Ion 1S\"},"
  "{\"v\":12.6,\"i\":1.5,\"n\":\"Li-Ion 3S\"}]";

void handleGetPresets() {
  prefs.begin("bside", true);
  String j = prefs.getString("presets", "");
  prefs.end();
  if (j.length() < 10) j = FPSTR(DEFAULT_PRESETS_JSON);
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", j);
}

void handleSavePresets() {
  String body = server.arg("plain");
  if (body.length() < 2 || body.length() > 1400) {
    server.sendHeader("Connection", "close");
    server.send(400, "text/plain", "Invalid presets");
    return;
  }
  prefs.begin("bside", false);
  if (body == "RESET") {
    prefs.remove("presets");
  } else {
    prefs.putString("presets", body);
  }
  prefs.end();
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "OK");
}

void handleState() {
  int rxPin = swapped ? PIN_TX_DEF : PIN_RX_DEF;
  int txPin = swapped ? PIN_RX_DEF : PIN_TX_DEF;
  String ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  uint32_t now = millis();
  uint8_t pk = (tmLastPhysKeyMs != 0 && (now - tmLastPhysKeyMs) < 550) ? tmLastPhysKey : 0;
  char buf[860];
  snprintf(buf, sizeof(buf),
    "{\"ok\":%s,\"model\":%u,\"on\":%s,\"st\":%u,"
    "\"vOut\":%.2f,\"iOut\":%.3f,\"pOut\":%.3f,\"pPeak\":%.3f,"
    "\"vSet\":%.2f,\"iSet\":%.3f,\"ovp\":%.2f,\"ocp\":%.3f,"
    "\"vMax\":%.2f,\"iMax\":%.3f,\"wh\":%.4f,\"mah\":%.2f,\"onSec\":%lu,\"runSec\":%lu,"
    "\"rx\":%d,\"tx\":%d,\"baud\":%lu,\"addr\":%u,\"ip\":\"%s\",\"arb\":%s,\"arbPct\":%u,\"arbCyc\":%u,\"arbTot\":%u,"
    "\"safe12v\":%s,\"tftDirty\":%s,\"tftSync\":%s,\"tmKey\":%s,"
    "\"wdOn\":%s,\"wdTrip\":%s,\"wdMsg\":\"%s\",\"wdPhysSync\":%lu,\"physKey\":%u}",
    psu.connected ? "true" : "false", psu.model,
    psu.outputOn ? "true" : "false", psu.statusReg,
    psu.vOut, psu.iOut, psu.pOut, psu.pPeak,
    psu.vSet, psu.iSet, psu.ovp, psu.ocp,
    psu.vMax, psu.iMax, psu.energyWh, psu.chargeMah, (unsigned long)psu.onSeconds, (unsigned long)psu.runSeconds,
    rxPin, txPin, (unsigned long)currentBaud, slaveAddr, ip.c_str(), arb.active ? "true" : "false", arb.pct, arb.curCycle, arb.cycles,
    safe12v ? "true" : "false", tftOutOfSync ? "true" : "false", tftSyncEnabled ? "true" : "false", tmKeyEnabled ? "true" : "false",
    wdEnabled ? "true" : "false", wd.tripped ? "true" : "false", wd.reason, (unsigned long)wd.lastPhysSyncMs, (unsigned)pk);
  server.sendHeader("Connection", "close");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

void handleOutput() {
  uint16_t on = server.arg("on").toInt() ? 1 : 0;
  wd.outputOn = (on != 0);
  wdSetGrace(1000);
  bool ok = modbusWriteReg(slaveAddr, 0x0001, on);
  if (ok) {
    psu.outputOn = (on != 0);
    if (psu.outputOn) pendingResetAtMs = 0;
    psu.lastIntegMs = millis();
  }
  server.sendHeader("Connection", "close");
  server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "ERR");
}

void handleSetVI() {
  bool ok = true;
  if (server.hasArg("v") && server.hasArg("i")) {
    float v = constrain(server.arg("v").toFloat(), 0.0f, psu.vMax);
    float i = constrain(server.arg("i").toFloat(), 0.0f, psu.iMax);
    wd.vSet = v; wd.iSet = i; wdSetGrace(1000);
    uint16_t vals[2] = { (uint16_t)lroundf(v * 100.0f), (uint16_t)lroundf(i * 1000.0f) };
    if (!modbusWriteMultiRegs(slaveAddr, 0x0030, 2, vals)) {
      ok &= modbusWriteReg(slaveAddr, 0x0030, vals[0]);
      delay(40);
      ok &= modbusWriteReg(slaveAddr, 0x0031, vals[1]);
    }
  } else {
    if (server.hasArg("v")) {
      float v = constrain(server.arg("v").toFloat(), 0.0f, psu.vMax);
      wd.vSet = v; wdSetGrace(1000);
      ok &= modbusWriteReg(slaveAddr, 0x0030, (uint16_t)lroundf(v * 100.0f));
    }
    if (server.hasArg("i")) {
      float i = constrain(server.arg("i").toFloat(), 0.0f, psu.iMax);
      wd.iSet = i; wdSetGrace(1000);
      ok &= modbusWriteReg(slaveAddr, 0x0031, (uint16_t)lroundf(i * 1000.0f));
    }
  }
  if (ok) {
    if (tftSyncEnabled && tmKeyEnabled) scheduleTmTftRefresh();
    else tftOutOfSync = true;
  }
  delay(40);
  pollPsu();
  server.sendHeader("Connection", "close");
  server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "ERR");
}

bool triggerDisplayReset() {
  if (psu.outputOn) return false;
  gpio_reset_pin((gpio_num_t)PIN_NRST);
  pinMode(PIN_NRST, OUTPUT);
  digitalWrite(PIN_NRST, LOW);
  delay(80);
  pinMode(PIN_NRST, INPUT);
  tftOutOfSync = false;
  wdSetGrace(1800);
  return true;
}

void handleSetProt() {
  // With TM1650 reboot-free sync, OVP/OCP can be edited safely even while output is ON!
  // Without TM1650, NRST reboot is needed so keep Output-OFF guard.
  if (!tmKeyEnabled && psu.outputOn) {
    server.sendHeader("Connection", "close");
    server.send(409, "text/plain", "OUTPUT_ON");
    return;
  }
  resetSavedV = psu.vSet;
  resetSavedI = psu.iSet;
  restoreViAfterReset = !tmKeyEnabled;
  // If PSU is currently in a latched protection fault (0x0002 != 0), clear it first
  // because the OEM firmware ignores or fails to commit OVP/OCP writes while faulted.
  if (psu.statusReg != 0 && !psu.outputOn) {
    if (tmKeyEnabled) {
      // Reboot-free clear via TM1650 OUT/PUT key (0x65), no NRST reset!
      triggerTmKey(0x65, 20);
      esp_task_wdt_reset();
      delay(260);
      psu.statusReg = 0;
    } else {
      triggerDisplayReset();
      esp_task_wdt_reset();
      delay(650);
      psu.statusReg = 0;
    }
  }
  bool ok = true;
  float ovp = server.hasArg("ovp") ? constrain(server.arg("ovp").toFloat(), 0.0f, psu.vMax + 1.0f) : psu.ovp;
  float ocp = server.hasArg("ocp") ? constrain(server.arg("ocp").toFloat(), 0.0f, psu.iMax + 0.2f) : psu.ocp;
  wd.ovp = ovp; wd.ocp = ocp; wdSetGrace(1500);
  uint16_t vals[2] = { (uint16_t)lroundf(ovp * 100.0f), (uint16_t)lroundf(ocp * 1000.0f) };
  if (!modbusWriteMultiRegs(slaveAddr, 0x0020, 2, vals)) {
    ok &= modbusWriteReg(slaveAddr, 0x0020, vals[0]);
    delay(45);
    ok &= modbusWriteReg(slaveAddr, 0x0021, vals[1]);
  }
  if (ok && tftSyncEnabled) {
    if (tmKeyEnabled) {
      restoreViAfterReset = false;
      scheduleTmProtRefresh(); // Instant reboot-free OVP/OCP redraw via TM1650!
    } else {
      pendingResetAtMs = millis() + 750; // Safe margin for AT32F421 deferred Flash/EEPROM commit
    }
  }
  server.sendHeader("Connection", "close");
  server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "ERR");
}

void handleSyncTft() {
  if (tmKeyEnabled) {
    // Reboot-free instant TFT refresh via TM1650 U/I double-pulse (works even with Output ON!)
    scheduleTmTftRefresh();
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", "OK");
    return;
  }
  if (psu.outputOn) {
    server.sendHeader("Connection", "close");
    server.send(409, "text/plain", "OUTPUT_ON");
    return;
  }
  // Writing 0x0020..0x0021 (with the current OVP/OCP values) triggers the AT32F421
  // to flush the entire setpoint struct (including Vset/Iset!) to EEPROM before NRST.
  uint16_t vals[2] = {
    (uint16_t)lroundf(constrain(psu.ovp, 0.0f, psu.vMax + 1.0f) * 100.0f),
    (uint16_t)lroundf(constrain(psu.ocp, 0.0f, psu.iMax + 0.2f) * 1000.0f)
  };
  if (!modbusWriteMultiRegs(slaveAddr, 0x0020, 2, vals)) {
    modbusWriteReg(slaveAddr, 0x0020, vals[0]);
    delay(45);
    modbusWriteReg(slaveAddr, 0x0021, vals[1]);
  }
  restoreViAfterReset = false;
  pendingResetAtMs = millis() + 750;
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "OK");
}

void handleClearFault() {
  if (arb.active) stopArb(true);
  if (!modbusWriteReg(slaveAddr, 0x0001, 0)) {
    delay(45);
    modbusWriteReg(slaveAddr, 0x0001, 0);
  }
  psu.outputOn = false;
  psu.statusReg = 0;
  wd.outputOn = false;
  wd.tripped = false;
  wd.reason[0] = '\0';
  if (tmKeyEnabled) {
    // Reboot-free fault clear via TM1650 OUT/PUT key (0x65): clears latched OVP/OCP without NRST!
    triggerTmKey(0x65, 20);
    wdSetGrace(1500);
  } else {
    // Legacy fallback without TM1650: trigger NRST to clear latched 0x0002 fault and restore V/I
    resetSavedV = psu.vSet;
    resetSavedI = psu.iSet;
    restoreViAfterReset = true;
    wdSetGrace(2000);
    pendingResetAtMs = millis() + 200;
  }
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "OK");
}

void handleHardReset() {
  if (psu.outputOn) {
    server.sendHeader("Connection", "close");
    server.send(409, "text/plain", "OUTPUT_ON");
    return;
  }
  if (arb.active) stopArb(true);
  resetSavedV = psu.vSet;
  resetSavedI = psu.iSet;
  restoreViAfterReset = true;
  psu.statusReg = 0;
  wd.tripped = false;
  wd.reason[0] = '\0';
  wdSetGrace(2200);
  pendingResetAtMs = millis() + 150;
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "OK");
}

void handleTmKey() {
  if (!tmKeyEnabled) {
    server.sendHeader("Connection", "close");
    server.send(400, "text/plain", "TM1650_DISABLED");
    return;
  }
  uint8_t code = (uint8_t)strtoul(server.arg("code").c_str(), nullptr, 16);
  uint32_t ms = server.hasArg("ms") ? (uint32_t)server.arg("ms").toInt() : 20;
  if (!triggerTmKey(code, ms)) {
    server.sendHeader("Connection", "close");
    server.send(409, "text/plain", "BUSY");
    return;
  }
  // Virtual front-panel key clicks (e.g. 1/2/3 presets or ON/OFF) are intentional -> sync watchdog
  wdAllowAutoAccept(2600);
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "OK");
}

void handleProtToggle() {
  if (!tmKeyEnabled) {
    server.sendHeader("Connection", "close");
    server.send(400, "text/plain", "TM1650_DISABLED");
    return;
  }
  bool isOcp = (server.arg("which") == "ocp");
  scheduleTmProtToggle(isOcp);
  wdAllowAutoAccept(1800);
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "OK");
}

void handleWdClear() {
  String act = server.arg("action");
  wd.tripped = false;
  wd.reason[0] = '\0';
  wd.mismatchSinceMs = 0;
  if (act == "reapply") {
    uint16_t vi[2] = {
      (uint16_t)lroundf(constrain(wd.vSet, 0.0f, psu.vMax) * 100.0f),
      (uint16_t)lroundf(constrain(wd.iSet, 0.0f, psu.iMax) * 1000.0f)
    };
    modbusWriteMultiRegs(slaveAddr, 0x0030, 2, vi);
    delay(45);
    uint16_t pr[2] = {
      (uint16_t)lroundf(constrain(wd.ovp, 0.0f, psu.vMax + 1.0f) * 100.0f),
      (uint16_t)lroundf(constrain(wd.ocp, 0.0f, psu.iMax + 0.2f) * 1000.0f)
    };
    modbusWriteMultiRegs(slaveAddr, 0x0020, 2, pr);
    wd.outputOn = false;
    wdSetGrace(1500);
    if (tftSyncEnabled && tmKeyEnabled) scheduleTmProtRefresh();
  } else {
    wdSyncFromPsu();
  }
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "OK");
}

void handlePrefs() {
  prefs.begin("bside", false);
  if (server.hasArg("safe12v")) {
    safe12v = (server.arg("safe12v") != "0");
    prefs.putBool("safe12v", safe12v);
  }
  if (server.hasArg("tftsync")) {
    tftSyncEnabled = (server.arg("tftsync") != "0");
    prefs.putBool("tftsync", tftSyncEnabled);
  }
  if (server.hasArg("tmkey")) {
    tmKeyEnabled = (server.arg("tmkey") != "0");
    prefs.putBool("tmkey", tmKeyEnabled);
  }
  if (server.hasArg("wd")) {
    wdEnabled = (server.arg("wd") != "0");
    prefs.putBool("wden", wdEnabled);
    if (wdEnabled) wdSyncFromPsu();
    else { wd.tripped = false; wd.mismatchSinceMs = 0; wd.reason[0] = '\0'; }
  }
  prefs.end();
  char b[128];
  snprintf(b, sizeof(b), "{\"safe12v\":%s,\"tftSync\":%s,\"tmKey\":%s,\"wdOn\":%s}",
           safe12v ? "true" : "false", tftSyncEnabled ? "true" : "false",
           tmKeyEnabled ? "true" : "false", wdEnabled ? "true" : "false");
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", b);
}

void handleResetEnergy() {
  psu.energyWh = 0.0;
  psu.chargeMah = 0.0;
  psu.pPeak = 0.0f;
  psu.onSeconds = 0;
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "OK");
}

void handleSwap() {
  swapped = !swapped;
  applyUart();
  int rxPin = swapped ? PIN_TX_DEF : PIN_RX_DEF;
  int txPin = swapped ? PIN_RX_DEF : PIN_TX_DEF;
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "RX=GPIO" + String(rxPin) + " TX=GPIO" + String(txPin));
}

void handleRaw() {
  uint16_t reg = strtoul(server.arg("reg").c_str(), nullptr, 16);
  uint16_t val = 0;
  if (modbusReadRegs(slaveAddr, reg, 1, &val)) {
    char b[48];
    snprintf(b, sizeof(b), "0x%04X = %u (0x%04X)", reg, val, val);
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", b);
  } else {
    server.send(500, "text/plain", "ERR / Timeout");
  }
}

void handleWifiSave() {
  prefs.begin("bside", false);
  prefs.putString("ssid", server.arg("ssid"));
  prefs.putString("pass", server.arg("pass"));
  prefs.end();
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "Wi-Fi saved, rebooting...");
  delay(1000);
  ESP.restart();
}

static WiFiUDP lanAnnounceUdp;
static void sendLanKeepaliveBroadcast() {
  // Thread-safe L2 broadcast keeps mesh Wi-Fi / switch MAC tables (FDB) fresh after OTA reboots
  if (WiFi.status() == WL_CONNECTED) {
    lanAnnounceUdp.beginPacket(IPAddress(255, 255, 255, 255), 55353);
    lanAnnounceUdp.write((const uint8_t *)"BSIDE", 5);
    lanAnnounceUdp.endPacket();
  }
}

void setupWiFi() {
  prefs.begin("bside", true);
  savedSsid = prefs.getString("ssid", "");
  savedPass = prefs.getString("pass", "");
  prefs.end();

  WiFi.setAutoReconnect(true);
  bool connected = false;
  if (savedSsid.length() > 0) {
    // Pure STA mode avoids AP+STA single-radio time-slicing / TCP stalls on mesh Wi-Fi!
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE); // Must be called AFTER WiFi.mode(WIFI_STA) to actually disable modem sleep!
    WiFi.begin(savedSsid.c_str(), savedPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(200);
    connected = (WiFi.status() == WL_CONNECTED);
    if (connected) {
      WiFi.setSleep(false);
      esp_wifi_set_ps(WIFI_PS_NONE);
      sendLanKeepaliveBroadcast();
    }
  }
  if (!connected) {
    // Fallback AP only when home Wi-Fi is not configured or unreachable
    WiFi.mode(WIFI_AP_STA);
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
    WiFi.softAP("BSIDE-I8305", "12345678");
    if (savedSsid.length() > 0) WiFi.begin(savedSsid.c_str(), savedPass.c_str());
  }
  if (MDNS.begin("bside")) {
    MDNS.addService("http", "tcp", 80);
  }
}

void setup() {
  pinMode(PIN_NRST, INPUT);
  Serial.begin(115200);
  prefs.begin("bside", true);
  safe12v = prefs.getBool("safe12v", true);
  tftSyncEnabled = prefs.getBool("tftsync", true);
  tmKeyEnabled = prefs.getBool("tmkey", false);
  wdEnabled = prefs.getBool("wden", true);
  prefs.end();
  applyUart();
  setupWiFi();

  server.on("/", []() {
    server.sendHeader("Content-Encoding", "gzip");
    server.sendHeader("Connection", "close");
    server.sendHeader("Cache-Control", "no-cache");
    server.send_P(200, "text/html", (const char *)INDEX_HTML_GZ, sizeof(INDEX_HTML_GZ));
  });
  server.on("/favicon.ico", []() {
    server.sendHeader("Connection", "close");
    server.send(204, "text/plain", "");
  });
  server.onNotFound([]() {
    server.sendHeader("Connection", "close");
    server.send(404, "text/plain", "Not Found");
  });
  server.on("/api/state", handleState);
  server.on("/api/output", handleOutput);
  server.on("/api/setvi", handleSetVI);
  server.on("/api/setprot", handleSetProt);
  server.on("/api/prot_toggle", handleProtToggle);
  server.on("/api/wd_clear", handleWdClear);
  server.on("/api/sync_tft", handleSyncTft);
  server.on("/api/key", handleTmKey);
  server.on("/api/clear_fault", handleClearFault);
  server.on("/api/hard_reset", handleHardReset);
  server.on("/api/prefs", handlePrefs);
  server.on("/api/reset_energy", handleResetEnergy);
  server.on("/api/swap", handleSwap);
  server.on("/api/raw", handleRaw);
  server.on("/api/wifi", handleWifiSave);
  server.on("/api/arb_start", handleArbStart);
  server.on("/api/arb_stop", handleArbStop);
  server.on("/api/presets", HTTP_GET, handleGetPresets);
  server.on("/api/presets", HTTP_POST, handleSavePresets);
  modbusTcpServer.begin();
  scpiServer.begin();

  server.on("/update", HTTP_POST,
    []() {
      bool ok = !Update.hasError();
      server.sendHeader("Connection", "close");
      server.send(ok ? 200 : 500, "text/plain",
                  ok ? "OTA OK! Rebooting..." : "OTA Error: " + String(Update.errorString()));
      if (ok) { delay(500); ESP.restart(); }
    },
    []() {
      HTTPUpload &upload = server.upload();
      if (upload.status == UPLOAD_FILE_START) {
        Update.begin(UPDATE_SIZE_UNKNOWN);
      } else if (upload.status == UPLOAD_FILE_WRITE) {
        esp_task_wdt_reset();
        Update.write(upload.buf, upload.currentSize);
      } else if (upload.status == UPLOAD_FILE_END) {
        Update.end(true);
      }
    }
  );
  server.enableDelay(false);
  server.begin();
  // Launch optional TM1650 2-wire virtual keypad task on Core 1 (priority 2 for crisp 40ns edges,
  // sleeps in ulTaskNotifyTake(35ms) when idle -> <1% CPU and instant <5us wakeup on virtual click)
  xTaskCreatePinnedToCore(tm1650Task, "tm1650_key", 4096, NULL, 2, &tmTaskHandle, TM_TASK_CORE);
  esp_task_wdt_init(15, true);
  esp_task_wdt_add(NULL);
}

void loop() {
  esp_task_wdt_reset();
  if (tmKeyQueueLen > 0 && (int32_t)(millis() - tmNextKeyAtMs) >= 0) {
    if (triggerTmKey(tmKeyQueue[0], 20)) {
      for (uint8_t i = 1; i < tmKeyQueueLen; i++) tmKeyQueue[i - 1] = tmKeyQueue[i];
      tmKeyQueueLen--;
      if (tmKeyQueueLen > 0) tmNextKeyAtMs = millis() + 340;
    }
  }
  server.handleClient();
  handleModbusTcp();
  handleScpiTcp();
  tickArb();
  if (savedSsid.length() > 0 && millis() - lastWifiCheckMs >= 15000) {
    lastWifiCheckMs = millis();
    if (WiFi.status() != WL_CONNECTED) {
      WiFi.disconnect(false);
      WiFi.begin(savedSsid.c_str(), savedPass.c_str());
    } else {
      esp_wifi_set_ps(WIFI_PS_NONE);
      sendLanKeepaliveBroadcast();
    }
  }
  if (pendingResetAtMs != 0 && (int32_t)(millis() - pendingResetAtMs) >= 0) {
    pendingResetAtMs = 0;
    if (!psu.outputOn) {
      triggerDisplayReset();
      if (restoreViAfterReset) {
        restoreViAfterReset = false;
        esp_task_wdt_reset();
        delay(650); // Wait for AT32F421 boot
        uint16_t vals[2] = {
          (uint16_t)lroundf(constrain(resetSavedV, 0.0f, psu.vMax) * 100.0f),
          (uint16_t)lroundf(constrain(resetSavedI, 0.0f, psu.iMax) * 1000.0f)
        };
        if (!modbusWriteMultiRegs(slaveAddr, 0x0030, 2, vals)) {
          modbusWriteReg(slaveAddr, 0x0030, vals[0]);
          delay(45);
          modbusWriteReg(slaveAddr, 0x0031, vals[1]);
        }
        psu.vSet = vals[0] / 100.0f;
        psu.iSet = vals[1] / 1000.0f;
        lastPollMs = millis();
      } else {
        lastPollMs = millis() + 600; // Give AT32F421 600ms to boot before next Modbus poll
      }
    }
  }
  if (millis() - lastPollMs >= (arb.active ? 200UL : 550UL)) {
    lastPollMs = millis();
    pollPsu();
  }
}
