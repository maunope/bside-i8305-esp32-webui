#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <Preferences.h>
#include <esp_task_wdt.h>

// Hardware UART mapping (supports both ESP32 DevKit and ESP32-C3 SuperMini)
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  #define PSU_SERIAL Serial1
  static int PIN_RX_DEF = 20;
  static int PIN_TX_DEF = 21;
  static const int PIN_NRST = 4;
#else
  #define PSU_SERIAL Serial2
  // Verified on BSIDE I8305 J3: Pin2=PSU_RX->GPIO16, Pin3=PSU_TX->GPIO17
  static int PIN_RX_DEF = 17;
  static int PIN_TX_DEF = 16;
  static const int PIN_NRST = 19;
#endif

static bool swapped = false;
static uint32_t currentBaud = 9600;
static uint8_t slaveAddr = 1;

WebServer server(80);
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
  uint32_t lastIntegMs = 0;
} psu;

static uint32_t lastPollMs = 0;
static bool limitsRead = false;
static uint32_t pendingResetAtMs = 0;
static bool restoreViAfterReset = false;
static bool tftOutOfSync = false;
static float resetSavedV = 0.0f;
static float resetSavedI = 0.0f;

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
          secAccum -= s;
        }
      }
    }
    psu.lastIntegMs = now;
  } else if (now - psu.lastOkMs > 2500) {
    psu.connected = false;
  }
}

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BSIDE I8305 Lab Supply</title>
<style>
  :root {
    --bg: #070a0f;
    --panel: #101620;
    --panel2: #161f2d;
    --border: #233044;
    --border-hi: #364966;
    --text: #e6edf5;
    --muted: #7f92ad;
    --vcol: #fbbf24;
    --icol: #38bdf8;
    --pcol: #34d399;
    --ecol: #a78bfa;
    --danger: #ef4444;
    --warn: #f59e0b;
    --ok: #22c55e;
    --accent: #3b82f6;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 14px;
    background: radial-gradient(circle at top right, #111b2b 0%, var(--bg) 55%);
    color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    min-height: 100vh;
  }
  .wrap { max-width: 960px; margin: 0 auto; }

  /* Header */
  header {
    display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between;
    gap: 10px; margin-bottom: 12px; padding: 10px 14px;
    background: var(--panel); border: 1px solid var(--border); border-radius: 12px;
  }
  .brand { display: flex; align-items: center; gap: 10px; }
  .brand h1 { margin: 0; font-size: 1.08rem; letter-spacing: 0.06em; font-weight: 800; }
  .dot { width: 10px; height: 10px; border-radius: 50%; background: var(--danger); box-shadow: 0 0 10px var(--danger); }
  .dot.ok { background: var(--ok); box-shadow: 0 0 10px var(--ok); }
  .hdr-right { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }

  .badge {
    padding: 4px 10px; border-radius: 999px; font-size: 0.76rem; font-weight: 700;
    letter-spacing: 0.06em; background: var(--panel2); border: 1px solid var(--border); color: var(--muted);
  }
  .badge.cv { background: rgba(251,191,36,0.16); border-color: var(--vcol); color: var(--vcol); }
  .badge.cc { background: rgba(56,189,248,0.16); border-color: var(--icol); color: var(--icol); }
  .badge.on { background: rgba(34,197,94,0.16); border-color: var(--ok); color: var(--ok); }
  .badge.fault { background: rgba(239,68,68,0.22); border-color: var(--danger); color: #fecaca; }

  .lang-switch {
    display: inline-flex; background: #090d14; border: 1px solid var(--border);
    border-radius: 8px; overflow: hidden;
  }
  .lang-switch button {
    border: none; border-radius: 0; padding: 5px 9px; font-size: 0.75rem;
    background: transparent; color: var(--muted);
  }
  .lang-switch button.active { background: var(--accent); color: #fff; }

  /* Protection Alert Banner */
  .alert-banner {
    display: none; align-items: center; justify-content: space-between; gap: 14px;
    padding: 14px 18px; margin-bottom: 12px; border-radius: 12px;
    background: linear-gradient(90deg, rgba(185,28,28,0.34), rgba(127,29,29,0.28));
    border: 2px solid var(--danger);
    box-shadow: 0 0 24px rgba(239,68,68,0.32);
    animation: pulseBorder 1.4s infinite;
  }
  .alert-banner.show { display: flex; flex-wrap: wrap; }
  @keyframes pulseBorder {
    0%,100% { box-shadow: 0 0 18px rgba(239,68,68,0.28); }
    50% { box-shadow: 0 0 30px rgba(239,68,68,0.62); }
  }
  .alert-left { display: flex; align-items: center; gap: 12px; }
  .alert-icon {
    width: 38px; height: 38px; border-radius: 10px; flex-shrink: 0;
    background: rgba(239,68,68,0.25); border: 1px solid var(--danger);
    display: flex; align-items: center; justify-content: center; color: #fecaca;
  }
  .alert-title { font-size: 1.05rem; font-weight: 800; color: #fecaca; letter-spacing: 0.04em; }
  .alert-desc { font-size: 0.86rem; color: #fca5a5; margin-top: 2px; }

  .warn-banner {
    display: none; align-items: center; gap: 10px;
    padding: 10px 14px; margin-bottom: 12px; border-radius: 10px;
    background: rgba(245,158,11,0.14); border: 1px solid var(--warn); color: #fde68a;
    font-size: 0.86rem; font-weight: 600;
  }
  .warn-banner.show { display: flex; }

  /* Telemetry Meters */
  .meters {
    display: grid; grid-template-columns: repeat(4, 1fr);
    gap: 12px; margin-bottom: 14px;
  }
  @media (max-width: 960px) { .meters { grid-template-columns: repeat(2, 1fr); } }
  @media (max-width: 520px) { .meters { grid-template-columns: 1fr; } }

  .meter {
    background: var(--panel); border: 1px solid var(--border); border-radius: 12px;
    padding: 14px 16px; position: relative; overflow: hidden;
  }
  .meter::before { content: ""; position: absolute; left: 0; top: 0; bottom: 0; width: 4px; }
  .meter.v::before { background: var(--vcol); }
  .meter.i::before { background: var(--icol); }
  .meter.p::before { background: var(--pcol); }
  .meter.e::before { background: var(--ecol); }
  .m-top { display: flex; justify-content: space-between; align-items: center; }
  .m-label { font-size: 0.72rem; color: var(--muted); letter-spacing: 0.09em; font-weight: 700; }
  .m-val {
    font-family: ui-monospace, "SF Mono", Menlo, Consolas, monospace;
    font-variant-numeric: tabular-nums;
    font-size: 2.35rem; font-weight: 800; line-height: 1.15; margin: 4px 0 6px;
  }
  .meter.v .m-val { color: var(--vcol); text-shadow: 0 0 18px rgba(251,191,36,0.18); }
  .meter.i .m-val { color: var(--icol); text-shadow: 0 0 18px rgba(56,189,248,0.18); }
  .meter.p .m-val { color: var(--pcol); text-shadow: 0 0 18px rgba(52,211,153,0.18); }
  .meter.e .m-val { color: var(--ecol); font-size: 1.65rem; padding-top: 6px; }
  .bar-track { height: 5px; background: #090d14; border-radius: 99px; overflow: hidden; margin-bottom: 8px; }
  .bar-fill { height: 100%; width: 0%; transition: width 0.25s; }
  .meter.v .bar-fill { background: var(--vcol); }
  .meter.i .bar-fill { background: var(--icol); }
  .meter.p .bar-fill { background: var(--pcol); }
  .m-sub { font-size: 0.8rem; color: var(--muted); display: flex; justify-content: space-between; align-items: center; gap: 6px; }
  .m-sub strong { color: var(--text); font-family: ui-monospace, Menlo, monospace; }

  /* Main layout */
  .grid2 { display: grid; grid-template-columns: 1fr; gap: 14px; margin-bottom: 14px; }
  @media (max-width: 860px) { .grid2 { grid-template-columns: 1fr; } }

  .card {
    background: var(--panel); border: 1px solid var(--border); border-radius: 12px;
    padding: 14px 16px; margin-bottom: 14px;
  }
  .card h2 {
    margin: 0 0 12px; font-size: 0.82rem; text-transform: uppercase;
    letter-spacing: 0.08em; color: var(--muted);
    display: flex; justify-content: space-between; align-items: center; gap: 8px;
  }

  /* Master Output Button */
  .out-wrap { display: flex; gap: 8px; margin-bottom: 14px; }
  .btn-out {
    flex: 1; padding: 14px; border-radius: 10px; border: 2px solid var(--ok);
    background: rgba(34,197,94,0.14); color: #86efac;
    font-size: 1.05rem; font-weight: 800; letter-spacing: 0.08em; cursor: pointer;
    transition: all 0.15s; display: flex; align-items: center; justify-content: center; gap: 8px;
  }
  .btn-out:hover { background: rgba(34,197,94,0.24); }
  .btn-out.active {
    border-color: var(--danger); background: rgba(239,68,68,0.22); color: #fecaca;
    box-shadow: 0 0 22px rgba(239,68,68,0.28);
  }

  .ctrl-group {
    background: #0c1119; border: 1px solid #1d2838; border-radius: 10px;
    padding: 10px 12px; margin-bottom: 10px;
  }
  .ctrl-head { display: flex; justify-content: space-between; align-items: center; font-size: 0.8rem; margin-bottom: 6px; color: var(--muted); }
  .ctrl-row { display: flex; gap: 5px; align-items: center; flex-wrap: wrap; }

  input[type=number], input[type=text], input[type=password], select {
    background: #070a0f; color: var(--text); border: 1px solid var(--border);
    border-radius: 7px; padding: 7px 9px; font-size: 0.92rem;
    font-family: ui-monospace, Menlo, monospace;
  }
  input[type=number]:focus, input[type=text]:focus { outline: none; border-color: var(--accent); }
  input[type=range] { width: 100%; margin: 7px 0 2px; accent-color: var(--accent); cursor: pointer; }

  button {
    background: var(--panel2); color: var(--text); border: 1px solid var(--border);
    border-radius: 7px; padding: 7px 10px; font-size: 0.82rem; font-weight: 600; cursor: pointer;
    transition: border-color 0.12s, background 0.12s;
  }
  button:hover { border-color: var(--border-hi); background: #1d283a; }
  button.primary { background: #1d4ed8; border-color: #2563eb; color: #fff; }
  button.primary:hover { background: #2563eb; }
  button.danger { background: #991b1b; border-color: #dc2626; color: #fff; }
  button.warn { background: #92400e; border-color: #d97706; color: #fef3c7; }
  button.sm { padding: 4px 8px; font-size: 0.76rem; }
  button.icon-btn { display: inline-flex; align-items: center; gap: 5px; }

  .presets { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
  .preset {
    padding: 9px 6px; text-align: center; background: #0c1119;
    border: 1px solid var(--border); border-radius: 8px; cursor: pointer;
    transition: border-color 0.12s, transform 0.08s;
  }
  .preset:hover { border-color: var(--vcol); transform: translateY(-1px); }
  .preset strong { display: block; color: var(--vcol); font-size: 0.94rem; font-family: ui-monospace, monospace; }
  .preset span { font-size: 0.74rem; color: var(--icol); }
  .preset small { display: block; font-size: 0.68rem; color: var(--muted); margin-top: 2px; }

  /* Main 3-Tab Bar */
  .main-nav {
    display: flex; gap: 6px; margin-bottom: 14px; padding: 5px;
    background: var(--panel); border: 1px solid var(--border); border-radius: 12px;
  }
  .main-nav button {
    flex: 1; padding: 10px 12px; border: 1px solid transparent; border-radius: 8px;
    background: transparent; color: var(--muted); font-size: 0.88rem; font-weight: 700;
    letter-spacing: 0.04em;
  }
  .main-nav button.active {
    background: var(--panel2); border-color: var(--border-hi); color: var(--text);
    box-shadow: 0 2px 10px rgba(0,0,0,0.28);
  }
  .main-pane { display: none; }
  .main-pane.active { display: block; }
  .arb-note {
    font-size: 0.76rem; color: var(--muted); line-height: 1.35;
    background: #090d14; border-left: 3px solid var(--vcol);
    padding: 6px 9px; border-radius: 0 6px 6px 0; margin-bottom: 8px;
  }

  /* Tabs inside right panel */
  .tabs { display: flex; gap: 6px; margin-bottom: 10px; border-bottom: 1px solid var(--border); padding-bottom: 8px; }
  .tab { background: transparent; border: 1px solid transparent; color: var(--muted); padding: 6px 10px; }
  .tab.active { background: var(--panel2); border-color: var(--border-hi); color: var(--text); }
  .tab-pane { display: none; }
  .tab-pane.active { display: block; }

  /* Chart */
  .chart-wrap { position: relative; }
  canvas {
    width: 100%; height: 250px; display: block;
    background: #070a0f; border: 1px solid var(--border); border-radius: 8px;
    cursor: crosshair;
  }
  .chart-tip {
    position: absolute; top: 8px; right: 10px; pointer-events: none;
    background: rgba(16,22,32,0.92); border: 1px solid var(--border-hi);
    border-radius: 6px; padding: 4px 8px; font-size: 0.76rem;
    font-family: ui-monospace, Menlo, monospace; display: none;
  }
  .legend { display: flex; gap: 10px; font-size: 0.78rem; margin-top: 8px; color: var(--muted); flex-wrap: wrap; align-items: center; }
  .trace-btn { display: inline-flex; align-items: center; gap: 6px; padding: 4px 8px; font-size: 0.76rem; }
  .trace-btn.off { opacity: 0.4; }
  .sw { display: inline-block; width: 10px; height: 10px; border-radius: 2px; }

  /* Event log */
  .evlog {
    background: #070a0f; border: 1px solid var(--border); border-radius: 8px;
    padding: 8px 10px; height: 110px; overflow-y: auto;
    font-family: ui-monospace, Menlo, monospace; font-size: 0.76rem; line-height: 1.45;
  }
  .ev-err { color: #fca5a5; }
  .ev-ok { color: #86efac; }
  .ev-info { color: #93c5fd; }

  details summary { cursor: pointer; color: var(--muted); font-weight: 700; font-size: 0.85rem; letter-spacing: 0.04em; }
  progress { width: 100%; height: 12px; margin-top: 6px; }
  .toast {
    position: fixed; bottom: 16px; right: 16px; background: #162032;
    border: 1px solid var(--accent); color: var(--text);
    padding: 10px 14px; border-radius: 8px; font-size: 0.86rem; font-weight: 600;
    opacity: 0; pointer-events: none; transition: opacity 0.2s; z-index: 99;
  }
  .toast.show { opacity: 1; }
  .spin {
    display: inline-block; width: 12px; height: 12px; margin-right: 6px; vertical-align: -2px;
    border: 2px solid rgba(255,255,255,0.3); border-top-color: #fff; border-radius: 50%;
    animation: sp 0.7s linear infinite;
  }
  @keyframes sp { to { transform: rotate(360deg); } }
  button:disabled { opacity: 0.38; cursor: not-allowed; }
  button.dirty {
    background: #d97706 !important; border-color: #fbbf24 !important; color: #fff !important;
    box-shadow: 0 0 16px rgba(251,191,36,0.65);
    animation: pulseDirty 1.1s infinite;
  }
  @keyframes pulseDirty {
    0%,100% { box-shadow: 0 0 8px rgba(251,191,36,0.45); }
    50% { box-shadow: 0 0 22px rgba(251,191,36,0.95); }
  }
  .dirty-tag {
    display: none; font-size: 0.72rem; font-weight: 800; letter-spacing: 0.05em;
    padding: 2px 7px; border-radius: 999px;
    background: rgba(245,158,11,0.2); border: 1px solid var(--warn); color: #fde68a;
  }
  .dirty-tag.show { display: inline-block; }
  .preset.editing { border-color: var(--accent); background: rgba(59,130,246,0.12); }
  .big-overlay {
    display: none; position: fixed; inset: 0; z-index: 200;
    background: #040609; padding: 20px; flex-direction: column; justify-content: space-between;
  }
  .big-overlay.show { display: flex; }
  .big-top { display: flex; justify-content: space-between; align-items: center; gap: 10px; flex-wrap: wrap; }
  .big-grid {
    display: grid; grid-template-columns: repeat(auto-fit, minmax(260px, 1fr));
    gap: 18px; my: auto; flex: 1; align-content: center; margin: 16px 0;
  }
  .big-box {
    background: #0b1018; border: 1px solid #1e2a3c; border-radius: 16px;
    padding: 20px 24px; border-left: 6px solid var(--vcol);
  }
  .big-box.i { border-left-color: var(--icol); }
  .big-box.p { border-left-color: var(--pcol); }
  .big-lbl { font-size: 0.9rem; letter-spacing: 0.12em; color: var(--muted); font-weight: 700; }
  .big-num {
    font-family: ui-monospace, "SF Mono", Menlo, monospace; font-variant-numeric: tabular-nums;
    font-size: clamp(3rem, 9vw, 6.2rem); font-weight: 800; line-height: 1.08; margin: 6px 0;
  }
  .big-box.v .big-num { color: var(--vcol); }
  .big-box.i .big-num { color: var(--icol); }
  .big-box.p .big-num { color: var(--pcol); }
  .big-sub { font-size: 1rem; color: var(--muted); font-family: ui-monospace, monospace; }
  .chk { display: inline-flex; align-items: center; gap: 5px; font-size: 0.78rem; color: var(--muted); cursor: pointer; }

  /* Rotary Encoder Knobs */
  .knob-deck { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-bottom: 10px; }
  @media (max-width: 540px) { .knob-deck { grid-template-columns: 1fr; } }
  .knob-box {
    background: linear-gradient(180deg, #0e141f 0%, #090d14 100%);
    border: 1px solid #1e2a3c; border-radius: 12px; padding: 10px 10px 12px;
    display: flex; flex-direction: column; align-items: center;
  }
  .knob-hdr { width: 100%; display: flex; justify-content: space-between; align-items: center; margin-bottom: 4px; }
  .knob-title { font-size: 0.74rem; font-weight: 700; letter-spacing: 0.08em; color: var(--muted); }
  .cf-sw {
    display: inline-flex; background: #06090e; border: 1px solid var(--border);
    border-radius: 6px; overflow: hidden;
  }
  .cf-sw button {
    border: none; border-radius: 0; padding: 3px 7px; font-size: 0.68rem;
    font-weight: 700; letter-spacing: 0.04em; background: transparent; color: var(--muted);
  }
  .cf-sw button.active { background: #1e293b; color: var(--text); }
  .knob-box.v .cf-sw button.active { background: rgba(251,191,36,0.22); color: var(--vcol); }
  .knob-box.i .cf-sw button.active { background: rgba(56,189,248,0.22); color: var(--icol); }
  .knob-box.ovp .cf-sw button.active { background: rgba(249,115,22,0.24); color: #fb923c; }
  .knob-box.ocp .cf-sw button.active { background: rgba(244,114,182,0.24); color: #f472b6; }
  .knob-box.ovp .knob-readout { color: #fb923c; }
  .knob-box.ocp .knob-readout { color: #f472b6; }
  .knob-box.locked { opacity: 0.55; pointer-events: none; }

  .knob-svg-wrap {
    position: relative; width: 152px; height: 152px;
    touch-action: none; user-select: none; -webkit-user-select: none;
    cursor: grab; margin: 2px 0 4px;
  }
  .knob-svg-wrap:active { cursor: grabbing; }
  .knob-svg { width: 100%; height: 100%; display: block; overflow: visible; }
  .knob-readout {
    position: absolute; left: 0; right: 0; bottom: 4px; text-align: center;
    font-family: ui-monospace, "SF Mono", Menlo, monospace; font-variant-numeric: tabular-nums;
    font-size: 1.05rem; font-weight: 800; pointer-events: none;
  }
  .knob-box.v .knob-readout { color: var(--vcol); }
  .knob-box.i .knob-readout { color: var(--icol); }
  .knob-live-sub {
    height: 15px; line-height: 15px; font-size: 0.72rem; font-weight: 700;
    font-family: ui-monospace, Menlo, monospace; color: #e2e8f0;
    letter-spacing: 0.03em; margin-bottom: 3px;
  }
  .knob-foot { display: flex; gap: 4px; align-items: center; justify-content: center; width: 100%; margin-top: 2px; }
  .knob-foot input[type=number] { width: 78px; text-align: center; padding: 5px 6px; font-size: 0.88rem; }
  .knob-foot button { padding: 5px 8px; font-size: 0.8rem; }
  .knob-bar { display: flex; justify-content: space-between; align-items: center; margin-bottom: 10px; gap: 8px; flex-wrap: wrap; }
</style>
</head>
<body>
<div class="wrap">
  <header>
    <div class="brand">
      <div class="dot" id="connDot"></div>
      <h1>BSIDE I8305</h1>
      <span class="badge" id="modelBadge">32V / 5.1A</span>
    </div>
    <div class="hdr-right">
      <span class="badge" id="outBadge">OFF</span>
      <span class="badge" id="modeBadge">IDLE</span>
      <span class="badge" id="ipBadge">--</span>
      <button class="sm icon-btn" onclick="toggleBigDisplay()" data-tip="tipBig"><svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><polyline points="15 3 21 3 21 9"/><polyline points="9 21 3 21 3 15"/><line x1="21" y1="3" x2="14" y2="10"/><line x1="3" y1="21" x2="10" y2="14"/></svg><span>BIG</span></button>
      <button class="sm icon-btn" id="soundBtn" onclick="toggleSound()" data-tip="tipSound">
        <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><polygon points="11 5 6 9 2 9 2 15 6 15 11 19 11 5"/><path d="M15.54 8.46a5 5 0 0 1 0 7.07"/></svg>
        <span id="soundLbl">ON</span>
      </button>
      <div class="lang-switch">
        <button id="langEn" class="active" onclick="setLang('en')">EN</button>
        <button id="langIt" onclick="setLang('it')">IT</button>
      </div>
    </div>
  </header>

  <!-- High-visibility OVP / OCP / OPP / OTP / SCP Alert Banner -->
  <div class="alert-banner" id="alertBanner">
    <div class="alert-left">
      <div class="alert-icon">
        <svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4">
          <path d="M10.29 3.86L1.82 18a2 2 0 0 0 1.71 3h16.94a2 2 0 0 0 1.71-3L13.71 3.86a2 2 0 0 0-3.42 0z"/>
          <line x1="12" y1="9" x2="12" y2="13"/><line x1="12" y1="17" x2="12.01" y2="17"/>
        </svg>
      </div>
      <div>
        <div class="alert-title" id="alertTitle">PROTEZIONE ATTIVA</div>
        <div class="alert-desc" id="alertDesc">--</div>
      </div>
    </div>
    <div class="ctrl-row">
      <button class="danger" id="clearFaultBtn" onclick="clearFault()" data-i18n="btnResetFault">Spegni / Reset Allarme</button>
    </div>
  </div>

  <!-- Soft Pre-warning if Vset >= OVP or Iset >= OCP -->
  <div class="warn-banner" id="warnBanner">
    <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><circle cx="12" cy="12" r="10"/><line x1="12" y1="8" x2="12" y2="12"/><line x1="12" y1="16" x2="12.01" y2="16"/></svg>
    <span id="warnText"></span>
  </div>

  <!-- 4-Card Telemetry Strip -->
  <div class="meters">
    <div class="meter v">
      <div class="m-top"><span class="m-label" data-i18n="lblVoltage">TENSIONE USCITA</span><span class="m-label" id="vPct">0%</span></div>
      <div class="m-val" id="vOut">0.00 V</div>
      <div class="bar-track"><div class="bar-fill" id="vBar"></div></div>
      <div class="m-sub"><span>SET: <strong id="vSetLbl">0.00 V</strong></span><span>OVP: <strong id="ovpLbl">0.00 V</strong></span></div>
    </div>
    <div class="meter i">
      <div class="m-top"><span class="m-label" data-i18n="lblCurrent">CORRENTE USCITA</span><span class="m-label" id="iPct">0%</span></div>
      <div class="m-val" id="iOut">0.000 A</div>
      <div class="bar-track"><div class="bar-fill" id="iBar"></div></div>
      <div class="m-sub"><span>LIM: <strong id="iSetLbl">0.000 A</strong></span><span>OCP: <strong id="ocpLbl">0.000 A</strong></span></div>
    </div>
    <div class="meter p">
      <div class="m-top"><span class="m-label" data-i18n="lblPower">POTENZA &amp; CARICO</span><span class="m-label" id="resLbl">R: --</span></div>
      <div class="m-val" id="pOut">0.000 W</div>
      <div class="bar-track"><div class="bar-fill" id="pBar"></div></div>
      <div class="m-sub"><span>PEAK: <strong id="pPeakLbl">0.000 W</strong></span><button class="sm" onclick="resetEnergy()" data-i18n="btnReset">Reset</button></div>
    </div>
    <div class="meter e">
      <div class="m-top"><span class="m-label" data-i18n="lblEnergy">ENERGIA &amp; SESSIONE</span><span class="m-label" id="onTimeLbl">00:00:00</span></div>
      <div class="m-val" id="whVal">0.000 Wh</div>
      <div class="m-sub"><span id="mahVal"><strong>0.0 mAh</strong></span><span id="statusHexLbl">STAT 0x00</span></div>
    </div>
  </div>

  <!-- Main 3-Tab Navigation -->
  <nav class="main-nav">
    <button class="active" id="navControl" onclick="openMainTab('mControl', this)" data-i18n="navControl">Controllo</button>
    <button id="navChart" onclick="openMainTab('mChart', this)" data-i18n="navChart">Grafico &amp; ARB</button>
    <button id="navConfig" onclick="openMainTab('mConfig', this)" data-i18n="navConfig">Configurazione</button>
  </nav>

  <!-- TAB 1: CONTROL & NORMAL USE (1 function per row) -->
  <div class="main-pane active" id="mControl">
    <!-- Row 1: Output & Voltage/Current Knobs -->
    <div class="card">
      <h2>
        <span data-i18n="hdrControl">Controllo Uscita</span>
        <label class="chk" data-tip="tipSafe"><input type="checkbox" id="safeChk" checked onchange="setSafe12v(this.checked)"> <span data-i18n="lblSafe">Conferma &gt;12V</span></label>
      </h2>

      <div class="out-wrap">
        <button class="btn-out" id="outBtn" onclick="toggleOutput()">ATTIVA USCITA (OFF)</button>
      </div>

      <div class="knob-bar">
        <label class="chk" data-tip="tipAutoApply"><input type="checkbox" id="autoApply" checked onchange="updateDirtyUI()"> <span data-i18n="lblAutoApply">Live mentre giri</span></label>
        <span class="ctrl-row">
          <span class="dirty-tag" id="viDirtyTag" data-i18n="lblUnapplied">NON APPLICATO</span>
          <button class="sm" id="cancelViBtn" style="display:none" onclick="cancelVI()" data-i18n="btnCancel" data-tip="tipCancelVi">Annulla</button>
          <button class="primary sm" id="applyViBtn" onclick="applyVI()" data-i18n="btnSetAll" data-tip="tipApplyVi">Applica V / I</button>
          <span class="dirty-tag" id="tftDirtyTag" data-i18n="lblTftDesync" data-tip="tipTftDesync">TFT NON ALLINEATO</span>
          <button class="sm" id="syncTftBtn" onclick="syncTft()" data-i18n="btnSyncTft" data-tip="tipSyncTft">Sync TFT</button>
        </span>
      </div>

      <div class="knob-deck" style="margin-bottom:0">
        <div class="knob-box v">
          <div class="knob-hdr">
            <span class="knob-title" data-i18n="lblVShort">TENSIONE</span>
            <div class="cf-sw">
              <button id="vCoarse" class="active" onclick="setKnobMode('v','coarse')" data-i18n="lblCoarse">RAPIDO</button>
              <button id="vFine" onclick="setKnobMode('v','fine')" data-i18n="lblFine">FINE</button>
            </div>
          </div>
          <div class="knob-svg-wrap" id="knobVWrap" ondblclick="toggleKnobMode('v')" data-tip="tipKnob">
            <svg class="knob-svg" id="knobVSvg" viewBox="0 0 160 160"></svg>
            <div class="knob-readout" id="vKnobLbl">5.00 V</div>
          </div>
          <div class="knob-live-sub" id="vKnobLive"></div>
          <div class="knob-foot">
            <button onclick="stepKnob('v', -1)">-</button>
            <input type="number" id="vIn" step="0.01" min="0" max="32" value="5.00" onkeydown="if(event.key==='Enter')applyVI()" oninput="onInputTyped('v')">
            <button onclick="stepKnob('v', 1)">+</button>
          </div>
        </div>

        <div class="knob-box i">
          <div class="knob-hdr">
            <span class="knob-title" data-i18n="lblIShort">CORRENTE</span>
            <div class="cf-sw">
              <button id="iCoarse" class="active" onclick="setKnobMode('i','coarse')" data-i18n="lblCoarse">RAPIDO</button>
              <button id="iFine" onclick="setKnobMode('i','fine')" data-i18n="lblFine">FINE</button>
            </div>
          </div>
          <div class="knob-svg-wrap" id="knobIWrap" ondblclick="toggleKnobMode('i')" data-tip="tipKnob">
            <svg class="knob-svg" id="knobISvg" viewBox="0 0 160 160"></svg>
            <div class="knob-readout" id="iKnobLbl">1.000 A</div>
          </div>
          <div class="knob-live-sub" id="iKnobLive"></div>
          <div class="knob-foot">
            <button onclick="stepKnob('i', -1)">-</button>
            <input type="number" id="iIn" step="0.001" min="0" max="5.1" value="1.000" onkeydown="if(event.key==='Enter')applyVI()" oninput="onInputTyped('i')">
            <button onclick="stepKnob('i', 1)">+</button>
          </div>
        </div>
      </div>
    </div>

    <!-- Row 2: OVP / OCP Protections with matching Coarse/Fine Knobs -->
    <div class="card" id="protGroup">
      <h2>
        <span data-i18n="lblProtections">Protezioni OVP / OCP</span>
        <span class="ctrl-row">
          <span id="protLockHint" style="display:none;color:var(--warn);font-size:0.78rem" data-i18n="protLocked">Spegni uscita per modificare</span>
          <span class="dirty-tag" id="protDirtyTag" data-i18n="lblUnapplied">NON APPLICATO</span>
          <button class="sm" id="autoProtBtn" onclick="autoProt()" data-i18n="btnAutoProt" data-tip="tipAutoProt">Auto +10%</button>
          <button class="sm" id="cancelProtBtn" style="display:none" onclick="cancelProt()" data-i18n="btnCancel" data-tip="tipCancelProt">Annulla</button>
          <button class="primary sm" id="applyProtBtn" onclick="applyProt()" data-i18n="btnApply" data-tip="tipApplyProt">Applica</button>
        </span>
      </h2>

      <div class="arb-note" style="border-left-color:#fb923c" data-i18n="protOnNote">Nota: verifica sul pannello fisico che OVP e OCP siano su ON (l'attivazione ON/OFF è solo dal tasto fisico).</div>
      <div class="knob-deck" style="margin-bottom:0">
        <div class="knob-box ovp" id="knobOvpBox">
          <div class="knob-hdr">
            <span class="knob-title">OVP (OVER-VOLTAGE)</span>
            <div class="cf-sw">
              <button id="ovpCoarse" class="active" onclick="setKnobMode('ovp','coarse')" data-i18n="lblCoarse">RAPIDO</button>
              <button id="ovpFine" onclick="setKnobMode('ovp','fine')" data-i18n="lblFine">FINE</button>
            </div>
          </div>
          <div class="knob-svg-wrap" id="knobOvpWrap" ondblclick="toggleKnobMode('ovp')" data-tip="tipKnob">
            <svg class="knob-svg" id="knobOvpSvg" viewBox="0 0 160 160"></svg>
            <div class="knob-readout" id="ovpKnobLbl">6.00 V</div>
          </div>
          <div class="knob-live-sub" id="ovpKnobLive"></div>
          <div class="knob-foot">
            <button onclick="stepKnob('ovp', -1)">-</button>
            <input type="number" id="ovpIn" step="0.01" min="0" max="33" value="6.00" onkeydown="if(event.key==='Enter')applyProt()" oninput="onInputTyped('ovp')">
            <button onclick="stepKnob('ovp', 1)">+</button>
          </div>
        </div>

        <div class="knob-box ocp" id="knobOcpBox">
          <div class="knob-hdr">
            <span class="knob-title">OCP (OVER-CURRENT)</span>
            <div class="cf-sw">
              <button id="ocpCoarse" class="active" onclick="setKnobMode('ocp','coarse')" data-i18n="lblCoarse">RAPIDO</button>
              <button id="ocpFine" onclick="setKnobMode('ocp','fine')" data-i18n="lblFine">FINE</button>
            </div>
          </div>
          <div class="knob-svg-wrap" id="knobOcpWrap" ondblclick="toggleKnobMode('ocp')" data-tip="tipKnob">
            <svg class="knob-svg" id="knobOcpSvg" viewBox="0 0 160 160"></svg>
            <div class="knob-readout" id="ocpKnobLbl">1.500 A</div>
          </div>
          <div class="knob-live-sub" id="ocpKnobLive"></div>
          <div class="knob-foot">
            <button onclick="stepKnob('ocp', -1)">-</button>
            <input type="number" id="ocpIn" step="0.001" min="0" max="5.2" value="1.500" onkeydown="if(event.key==='Enter')applyProt()" oninput="onInputTyped('ocp')">
            <button onclick="stepKnob('ocp', 1)">+</button>
          </div>
        </div>
      </div>
    </div>

    <!-- Row 3: Quick Presets (Editable & saved in ESP32 Flash) -->
    <div class="card">
      <h2>
        <span data-i18n="tabPresets">Preset Rapidi</span>
        <span class="ctrl-row">
          <button class="sm" id="editPresBtn" onclick="toggleEditPresets()" data-i18n="btnEdit" data-tip="tipEditPres">Modifica</button>
          <button class="sm" id="resetPresBtn" style="display:none" onclick="resetPresets()" data-i18n="btnResetDef">Default</button>
        </span>
      </h2>
      <div class="presets" id="presetsGrid"></div>
    </div>

    <!-- Row 4: Auto-Cutoff -->
    <div class="card">
      <h2 data-i18n="lblCutoff">Auto-Spegnimento (Carica / Timer)</h2>
      <div class="ctrl-row" style="gap:16px">
        <div class="ctrl-row">
          <label class="chk" data-tip="tipCutI"><input type="checkbox" id="cutIChk"> <span data-i18n="lblCutI">Spegni se I &lt;</span></label>
          <input type="number" id="cutIVal" value="50" min="5" max="5000" style="width:74px">
          <span style="font-size:0.8rem;color:var(--muted)">mA</span>
        </div>
        <div class="ctrl-row">
          <label class="chk" data-tip="tipCutT"><input type="checkbox" id="cutTChk"> <span data-i18n="lblCutT">Spegni dopo</span></label>
          <input type="number" id="cutTVal" value="30" min="1" max="1440" style="width:74px">
          <span style="font-size:0.8rem;color:var(--muted)" data-i18n="lblMin">min</span>
        </div>
      </div>
    </div>
  </div>

  <!-- TAB 2: CHART DISPLAY & ARB GENERATOR -->
  <div class="main-pane" id="mChart">
    <div class="card">
      <h2>
        <span data-i18n="hdrChart">Grafico Live</span>
        <span class="ctrl-row">
          <select id="winSel" onchange="drawChart()" style="padding:4px 8px;font-size:0.78rem" data-tip="tipWin">
            <option value="60">30s</option>
            <option value="240" selected>2 min</option>
            <option value="600">5 min</option>
            <option value="1800">15 min</option>
          </select>
          <button class="sm" id="pauseBtn" onclick="togglePause()" data-i18n="btnPause">Pausa</button>
          <button class="sm" onclick="clearChart()" data-i18n="btnClear">Pulisci</button>
          <button class="sm" id="recBtn" onclick="toggleRec()" data-i18n="btnRecStart" data-tip="tipRec">Avvia CSV</button>
          <button class="sm" onclick="downloadCsv()"><span data-i18n="btnDownload">Scarica CSV</span> (<span id="recCount">0</span>)</button>
        </span>
      </h2>
      <div class="chart-wrap">
        <canvas id="chart"></canvas>
        <div class="chart-tip" id="chartTip"></div>
      </div>
      <div class="legend">
        <button class="trace-btn" id="trV" onclick="toggleTrace('v')"><i class="sw" style="background:var(--vcol)"></i><span data-i18n="trV">Tensione (V)</span></button>
        <button class="trace-btn" id="trI" onclick="toggleTrace('i')"><i class="sw" style="background:var(--icol)"></i><span data-i18n="trI">Corrente (A)</span></button>
        <button class="trace-btn" id="trP" onclick="toggleTrace('p')"><i class="sw" style="background:var(--pcol)"></i><span data-i18n="trP">Potenza (W)</span></button>
        <span id="scaleInfo" style="margin-left:auto;font-family:monospace;font-size:0.76rem"></span>
      </div>
    </div>

    <div class="grid2">
      <div class="card" style="margin-bottom:0">
        <h2>
          <span data-i18n="lblArb">Onde Arbitrarie ARB (max 20 cicli)</span>
          <span id="arbStatus" style="color:var(--vcol);font-family:monospace">IDLE</span>
        </h2>
        <div class="arb-note" data-i18n="arbNote">Nota: profilo DC a gradini (~5 step/s via Modbus) — approssima la forma d'onda per test di carico e rampe, non è un generatore di funzioni.</div>
        <div class="ctrl-row" style="margin-bottom:8px">
          <select id="arbMode" onchange="drawArbPreview()" style="flex:1">
            <option value="0" data-i18n="wRamp">Rampa Lineare</option>
            <option value="1" data-i18n="wTri">Triangolare</option>
            <option value="2" data-i18n="wSine">Sinusoide</option>
            <option value="3" data-i18n="wSquare">Onda Quadra / Pulse</option>
            <option value="4" data-i18n="wCrank">Car Cranking (12V ISO)</option>
          </select>
          <button class="sm" onclick="loadArbPreset(0,12,1,8,1,0)">Sweep</button>
          <button class="sm" onclick="loadArbPreset(2.7,5.0,1,4,3,3)">Brownout</button>
          <button class="sm" onclick="loadArbPreset(7.2,14.2,2,6,1,4)">Crank</button>
        </div>
        <svg id="arbSvg" viewBox="0 0 360 72" style="width:100%;height:72px;background:#070a0f;border:1px solid var(--border);border-radius:8px;margin-bottom:8px;display:block"></svg>
        <div class="ctrl-row" style="margin-bottom:8px">
          <label style="font-size:0.78rem;color:var(--muted)">Vmin</label>
          <input type="number" id="arbVmin" value="0.0" step="0.1" min="0" max="32" style="width:68px" oninput="drawArbPreview()">
          <label style="font-size:0.78rem;color:var(--muted)">Vmax</label>
          <input type="number" id="arbVmax" value="12.0" step="0.1" min="0" max="32" style="width:68px" oninput="drawArbPreview()">
          <label style="font-size:0.78rem;color:var(--muted)">I(A)</label>
          <input type="number" id="arbIlim" value="1.0" step="0.1" min="0.05" max="5.1" style="width:64px">
        </div>
        <div class="ctrl-row" style="margin-bottom:8px">
          <label style="font-size:0.78rem;color:var(--muted)" data-i18n="lblPeriod">Periodo(s)</label>
          <input type="number" id="arbPer" value="10" min="1" max="300" style="width:62px" oninput="drawArbPreview()">
          <label style="font-size:0.78rem;color:var(--muted)" data-i18n="lblCycles">Cicli</label>
          <input type="number" id="arbCyc" value="3" min="1" max="20" style="width:56px" oninput="drawArbPreview()">
          <label class="chk"><input type="checkbox" id="arbOff" checked> <span data-i18n="lblAutoOff">Off a fine</span></label>
        </div>
        <div class="bar-track" style="margin-bottom:8px"><div class="bar-fill" id="arbBar" style="background:var(--vcol)"></div></div>
        <div class="ctrl-row">
          <button class="primary" id="arbStartBtn" onclick="startArb()" data-i18n="btnStartArb" data-tip="tipArbStart">Avvia Onda</button>
          <button class="danger" onclick="stopArb(false)" data-i18n="btnStopSeq">Ferma</button>
        </div>
      </div>

      <div class="card" style="margin-bottom:0">
        <h2>
          <span data-i18n="lblEventLog">Registro Eventi</span>
          <button class="sm" onclick="clearRec()" data-i18n="btnClear">Pulisci</button>
        </h2>
        <div class="evlog" id="evLog" style="height:230px"></div>
      </div>
    </div>
  </div>

  <!-- TAB 3: SETTINGS, WI-FI, OTA & MODBUS -->
  <div class="main-pane" id="mConfig">
    <div class="card">
      <h2 data-i18n="lblSafetyPrefs">Sicurezza &amp; Preferenze (salvate in Flash ESP32)</h2>
      <div class="ctrl-row" style="gap:16px;flex-direction:column;align-items:flex-start">
        <label class="chk" style="font-size:0.86rem;color:var(--text)" data-tip="tipSafe">
          <input type="checkbox" id="safeChkCfg" checked onchange="setSafe12v(this.checked)">
          <span data-i18n="lblSafeCfg">Chiedi conferma prima di attivare l'uscita oltre 12V</span>
        </label>
        <label class="chk" style="font-size:0.86rem;color:var(--text)" data-tip="tipTftSyncCfg">
          <input type="checkbox" id="tftSyncChk" checked onchange="setTftSync(this.checked)">
          <span data-i18n="lblTftSyncCfg">Abilita avviso TFT non allineato e Sync NRST (BSIDE I8 TFT; disattiva su modelli a 7 segmenti LED)</span>
        </label>
      </div>
    </div>
    <div class="grid2">
      <div class="card" style="margin-bottom:0">
        <h2 data-i18n="lblOta">Aggiornamento Firmware OTA (.bin)</h2>
        <div class="ctrl-row" style="margin-bottom:8px">
          <input type="file" id="otaFile" accept=".bin">
          <button class="warn" onclick="uploadOta()" data-i18n="btnOta">Carica OTA</button>
        </div>
        <progress id="otaProg" value="0" max="100" style="display:none"></progress>
        <div id="otaMsg" style="font-size:0.82rem;color:var(--muted);margin-bottom:16px"></div>

        <h2 data-i18n="lblWifi">Wi-Fi Casa (fallback AP BSIDE-I8305)</h2>
        <div class="ctrl-row">
          <input type="text" id="ssid" placeholder="SSID" style="width:150px">
          <input type="password" id="pass" placeholder="Password" style="width:150px">
          <button class="primary" onclick="saveWifi()" data-i18n="btnSaveReboot">Salva e Riavvia</button>
        </div>
      </div>

      <div class="card" style="margin-bottom:0">
        <h2><span>UART / Modbus</span><span id="uartLbl" style="font-family:monospace"></span></h2>
        <div class="ctrl-row" style="margin-bottom:14px">
          <button onclick="swapUart()" data-i18n="btnSwap" data-tip="tipSwap">Scambia TX/RX</button>
          <span class="badge on" data-tip="tipModbus">Modbus TCP :502</span>
          <span class="badge on" data-tip="tipScpi">SCPI :5025</span>
        </div>
        <h2 data-i18n="lblRawReg">Lettura Registro Modbus (Hex)</h2>
        <div class="ctrl-row">
          <input type="text" id="rawReg" value="0002" style="width:84px" data-tip="tipRawReg">
          <button onclick="readRawReg()" data-i18n="btnRead">Leggi</button>
          <span id="rawOut" style="font-family:monospace;font-size:0.84rem;color:var(--vcol)"></span>
        </div>
      </div>
    </div>
  </div>
</div>

<div class="big-overlay" id="bigOverlay">
  <div class="big-top">
    <div class="brand">
      <h1 style="font-size:1.3rem">BSIDE I8305</h1>
      <span class="badge" id="bigModeBadge">IDLE</span>
      <span class="badge fault" id="bigFaultBadge" style="display:none">PROT</span>
    </div>
    <button class="sm" onclick="toggleBigDisplay()">ESC / Close</button>
  </div>
  <div class="big-grid">
    <div class="big-box v"><div class="big-lbl" data-i18n="lblVoltage">TENSIONE USCITA</div><div class="big-num" id="bigV">0.00 V</div><div class="big-sub" id="bigVSub">SET 0.00 V | OVP 0.00 V</div></div>
    <div class="big-box i"><div class="big-lbl" data-i18n="lblCurrent">CORRENTE USCITA</div><div class="big-num" id="bigI">0.000 A</div><div class="big-sub" id="bigISub">LIM 0.000 A | OCP 0.000 A</div></div>
    <div class="big-box p"><div class="big-lbl" data-i18n="lblPower">POTENZA &amp; CARICO</div><div class="big-num" id="bigP">0.000 W</div><div class="big-sub" id="bigPSub">0.000 Wh | 0.0 mAh | R: --</div></div>
  </div>
  <button class="btn-out" id="bigOutBtn" style="margin-bottom:0;font-size:1.25rem;padding:18px" onclick="toggleOutput()">ATTIVA USCITA (OFF)</button>
</div>

<div class="toast" id="toast"></div>

<script>
const I18N = {
  it: {
    lblVoltage: "TENSIONE USCITA", lblCurrent: "CORRENTE USCITA", lblPower: "POTENZA & CARICO",
    lblEnergy: "ENERGIA & SESSIONE", hdrControl: "Controllo Uscita", lblSafe: "Conferma >12V",
    lblVShort: "TENSIONE", lblIShort: "CORRENTE", lblCoarse: "RAPIDO", lblFine: "FINE", lblAutoApply: "Live mentre giri", btnSetAll: "Applica V / I", btnSyncTft: "Sync TFT", lblTftDesync: "TFT NON ALLINEATO", lblUnapplied: "NON APPLICATO", confirmUnappliedProt: "Hai modificato OVP/OCP senza applicare ({O}V / {C}A). Vuoi applicare ora prima di accendere l'uscita? (OK = Applica ora e resta OFF, Annulla = Accendi comunque coi vecchi valori)", confirmUnappliedVI: "Hai modificato V/I senza applicare ({V}V / {I}A). Vuoi applicare ora prima di accendere l'uscita?",
    lblProtections: "Protezioni OVP / OCP", btnSet: "Imposta", btnApply: "Applica", btnCancel: "Annulla", btnReset: "Reset",
    btnAutoProt: "Auto +10%", protLocked: "Spegni uscita per modificare", protOnNote: "Nota: verifica sul pannello fisico che OVP e OCP siano su ON (l'attivazione ON/OFF è solo dal tasto fisico).", btnResetFault: "Spegni / Reset Allarme",
    navControl: "Controllo", navChart: "Grafico & ARB", navConfig: "Configurazione", tabPresets: "Preset Rapidi", tabAuto: "Onde / ARB", arbNote: "Nota: profilo DC a gradini (~5 step/s via Modbus) — approssima la forma d'onda per test di carico e rampe, non è un generatore di funzioni.", tabLog: "Logger & Eventi", lblArb: "Onde Arbitrarie ARB (max 20 cicli)", wRamp: "Rampa Lineare", wTri: "Triangolare", wSine: "Sinusoide", wSquare: "Onda Quadra / Pulse", wCrank: "Car Cranking (12V ISO)", lblPeriod: "Periodo(s)", lblCycles: "Cicli", lblAutoOff: "Off a fine", btnStartArb: "Avvia Onda", warnArbOvp: "Attenzione: il picco dell'onda ({V} V) supera o eguaglia la soglia OVP attuale ({O} V) e farà scattare la protezione OVP! Avviare comunque?", warnArbOcp: "Attenzione: il limite corrente dell'onda ({I} A) supera o eguaglia la soglia OCP attuale ({O} A)! Avviare comunque?",
    lblCutoff: "Auto-Spegnimento (Carica / Timer)", lblCutI: "Spegni se I <", lblCutT: "Spegni dopo",
    lblMin: "min", lblSeq: "Sequencer (V, I, sec per riga)", btnStartSeq: "Avvia Sequenza", btnStopSeq: "Ferma",
    btnRecStart: "Avvia CSV", btnRecStop: "Ferma CSV", btnDownload: "Scarica CSV", btnClear: "Pulisci", btnEdit: "Modifica", btnDone: "Fine", btnResetDef: "Default",
    lblEventLog: "Registro Eventi", hdrChart: "Grafico Live", btnPause: "Pausa", btnResume: "Riprendi",
    trV: "Tensione (V)", trI: "Corrente (A)", trP: "Potenza (W)",
    hdrSys: "Sistema, Wi-Fi, OTA & Modbus Debug", lblSafetyPrefs: "Sicurezza & Preferenze (salvate in Flash ESP32)", lblSafeCfg: "Chiedi conferma prima di attivare l'uscita oltre 12V", lblTftSyncCfg: "Abilita avviso TFT non allineato e Sync NRST (BSIDE I8 TFT; disattiva su modelli LED)", tSafeSaved: "Preferenza salvata in Flash", lblOta: "Aggiornamento Firmware OTA (.bin)",
    btnOta: "Carica OTA", lblWifi: "Wi-Fi Casa (fallback AP BSIDE-I8305)", btnSaveReboot: "Salva e Riavvia",
    btnSwap: "Scambia TX/RX", lblRawReg: "Lettura Registro Modbus (Hex)", btnRead: "Leggi",
    outOnBtn: "SPEGNI USCITA (ON)", outOffBtn: "ATTIVA USCITA (OFF)", outFaultBtn: "SPEGNI / RESET ALLARME ({F})",
    confirmHighV: "Attenzione: stai attivando l'uscita a {V} V (>12V). Confermi?", confirmPreset: "Applicare subito il preset {V} V / {I} A?",
    warnOvp: "Attenzione: Tensione target ({V}V) >= soglia OVP ({O}V). L'uscita potrebbe andare in protezione OVP!",
    warnOcp: "Attenzione: Limite corrente ({I}A) >= soglia OCP ({O}A). L'uscita potrebbe andare in protezione OCP!",
    protTitle: "PROTEZIONE INTERVENUTA: ",
    protDesc: "L'alimentatore ha rilevato una condizione di protezione (reg 0x0002 = {H}). Verifica il carico e le soglie OVP/OCP prima di riattivare.",
    tOutOn: "Uscita ATTIVATA", tOutOff: "Uscita SPENTA", tSetOk: "Impostato {V}V / {I}A",
    tProtOk: "OVP {V}V / OCP {I}A salvati e TFT aggiornato!", protSaving: "Salvataggio...", protSyncing: "Sync TFT...", tResetE: "Contatori azzerati",
    tCutI: "Auto-cutoff: corrente sotto soglia, uscita spenta!", tCutT: "Auto-cutoff: timer scaduto, uscita spenta!",
    tipBig: "Display gigante a tutto schermo (ESC per chiudere)",
    tipSound: "Attiva/disattiva segnale acustico su protezione o auto-spegnimento",
    tipSafe: "Chiede conferma prima di attivare l'uscita oltre 12 V (salvato in Flash ESP32)",
    tipAutoApply: "Attivo = invia subito V/I mentre giri; Spento = prepara il target con doppio indice LIVE/TARGET fino a Applica",
    tipApplyVi: "Invia i nuovi setpoint V e I all'alimentatore",
    tipCancelVi: "Scarta le modifiche e riporta i knob ai valori attuali della PSU",
    tipTftDesync: "I nuovi valori sono già attivi sulla PSU, ma il firmware OEM non ridisegna la casella SET sul TFT finché non premi Sync TFT (a uscita OFF) o U/I sul pannello",
    tipTftSyncCfg: "Sui modelli BSIDE I8 TFT mostra il badge TFT NON ALLINEATO e usa il filo NRST per forzare il refresh; disattivalo su modelli a 7 segmenti LED (es. HM305P, eTM-305P) che si aggiornano da soli",
    tipSyncTft: "Forza il ridisegno del display TFT fisico tramite impulso NRST (solo a uscita OFF)",
    tipKnob: "Trascina il centro per girare, clicca/trascina la corona per saltare al valore, rotella per step, doppio click per RAPIDO/FINE",
    tipAutoProt: "Imposta OVP e OCP a +10% sopra i valori V/I attuali e applica (solo a uscita OFF)",
    tipApplyProt: "Salva OVP/OCP sulla PSU e sincronizza il TFT via NRST (solo a uscita OFF)",
    tipCancelProt: "Annulla le modifiche a OVP/OCP e ripristina i valori attuali della PSU",
    tipEditPres: "Modifica etichetta, tensione e corrente dei 9 preset (salvati in Flash ESP32)",
    tipCutI: "Spegne automaticamente l'uscita se la corrente scende sotto soglia (es. fine carica batteria)",
    tipCutT: "Spegne automaticamente l'uscita allo scadere dei minuti impostati",
    tipWin: "Finestra temporale visibile sul grafico",
    tipRec: "Registra i campioni V/I/P/Wh in memoria per esportarli in CSV",
    tipArbStart: "Avvia profilo DC a gradini (~5 step/s via Modbus, max 20 cicli; stop automatico su OVP/OCP)",
    tipSwap: "Inverte i pin UART TX/RX dell'ESP32 se i collegamenti su J3 sono invertiti",
    tipModbus: "Bridge Modbus TCP e RTU-over-TCP attivo sulla porta 502 (Home Assistant, TestController)",
    tipScpi: "Server SCPI-over-TCP standard IEEE-488.2 sulla porta 5025 (PyVISA, NI-VISA, LabVIEW, nc)",
    tipRawReg: "Indirizzo esadecimale del registro Modbus da leggere (es. 0002 stato, 0010 Vout, 0030 Vset)"
  },
  en: {
    lblVoltage: "OUTPUT VOLTAGE", lblCurrent: "OUTPUT CURRENT", lblPower: "POWER & LOAD",
    lblEnergy: "ENERGY & SESSION", hdrControl: "Output Control", lblSafe: "Confirm >12V",
    lblVShort: "VOLTAGE", lblIShort: "CURRENT", lblCoarse: "COARSE", lblFine: "FINE", lblAutoApply: "Live while turning", btnSetAll: "Apply V / I", btnSyncTft: "Sync TFT", lblTftDesync: "TFT OUT OF SYNC", lblUnapplied: "UNAPPLIED", confirmUnappliedProt: "You edited OVP/OCP without applying ({O}V / {C}A). Apply now before enabling output? (OK = Apply now and stay OFF, Cancel = Turn ON with old limits)", confirmUnappliedVI: "You edited V/I without applying ({V}V / {I}A). Apply now before enabling output?",
    lblProtections: "OVP / OCP Protections", btnSet: "Set", btnApply: "Apply", btnCancel: "Cancel", btnReset: "Reset",
    btnAutoProt: "Auto +10%", protLocked: "Turn output OFF to edit", protOnNote: "Note: verify on the front panel that OVP and OCP are turned ON (enable/disable is only via the physical button).", btnResetFault: "Turn Off / Clear Alarm",
    navControl: "Control", navChart: "Chart & ARB", navConfig: "Settings", tabPresets: "Quick Presets", tabAuto: "Wave / ARB", arbNote: "Note: stepped DC profile (~5 steps/s over Modbus) — approximates the waveform shape for load/ramp testing, not a function generator.", tabLog: "Logger & Events", lblArb: "Arbitrary Waveforms ARB (max 20 cycles)", wRamp: "Linear Ramp", wTri: "Triangle", wSine: "Sine Wave", wSquare: "Square / Pulse", wCrank: "Car Cranking (12V ISO)", lblPeriod: "Period(s)", lblCycles: "Cycles", lblAutoOff: "Off at end", btnStartArb: "Start Wave", warnArbOvp: "Warning: waveform peak ({V} V) meets or exceeds current OVP threshold ({O} V) and will trip OVP! Start anyway?", warnArbOcp: "Warning: waveform current limit ({I} A) meets or exceeds current OCP threshold ({O} A)! Start anyway?",
    lblCutoff: "Auto-Cutoff (Charge / Timer)", lblCutI: "Turn OFF if I <", lblCutT: "Turn OFF after",
    lblMin: "min", lblSeq: "Sequencer (V, I, sec per line)", btnStartSeq: "Start Sequence", btnStopSeq: "Stop",
    btnRecStart: "Start CSV", btnRecStop: "Stop CSV", btnDownload: "Download CSV", btnClear: "Clear", btnEdit: "Edit", btnDone: "Done", btnResetDef: "Defaults",
    lblEventLog: "Event Log", hdrChart: "Live Chart Display", btnPause: "Pause", btnResume: "Resume",
    trV: "Voltage (V)", trI: "Current (A)", trP: "Power (W)",
    hdrSys: "System, Wi-Fi, OTA & Modbus Debug", lblSafetyPrefs: "Safety & Preferences (saved in ESP32 Flash)", lblSafeCfg: "Ask confirmation before enabling output above 12V", lblTftSyncCfg: "Enable TFT out-of-sync indicator & NRST sync (BSIDE I8 TFT; disable on 7-segment LED models)", tSafeSaved: "Preference saved in Flash", lblOta: "OTA Firmware Update (.bin)",
    btnOta: "Upload OTA", lblWifi: "Home Wi-Fi (AP BSIDE-I8305 fallback)", btnSaveReboot: "Save & Reboot",
    btnSwap: "Swap TX/RX", lblRawReg: "Raw Modbus Register Read (Hex)", btnRead: "Read",
    outOnBtn: "TURN OUTPUT OFF (ON)", outOffBtn: "TURN OUTPUT ON (OFF)", outFaultBtn: "TURN OFF / CLEAR FAULT ({F})",
    confirmHighV: "Warning: enabling output at {V} V (>12V). Continue?", confirmPreset: "Apply preset {V} V / {I} A now?",
    warnOvp: "Warning: Target voltage ({V}V) >= OVP limit ({O}V). OVP may trip!",
    warnOcp: "Warning: Current limit ({I}A) >= OCP limit ({O}A). OCP may trip!",
    protTitle: "PROTECTION TRIPPED: ",
    protDesc: "Power supply triggered a protection fault (reg 0x0002 = {H}). Check load and OVP/OCP limits before re-enabling.",
    tOutOn: "Output ENABLED", tOutOff: "Output DISABLED", tSetOk: "Set {V}V / {I}A",
    tProtOk: "OVP {V}V / OCP {I}A saved & TFT synced!", protSaving: "Saving...", protSyncing: "Syncing TFT...", tResetE: "Counters reset",
    tCutI: "Auto-cutoff: current below threshold, output OFF!", tCutT: "Auto-cutoff: timer elapsed, output OFF!",
    tipBig: "Full-screen big readout display (press ESC to close)",
    tipSound: "Toggle browser audio beep on protection trip or auto-cutoff",
    tipSafe: "Ask confirmation before enabling output above 12 V (saved in ESP32 Flash)",
    tipAutoApply: "Checked = send V/I live while turning; Unchecked = stage target with dual LIVE/TARGET index until Apply",
    tipApplyVi: "Send staged Voltage and Current setpoints to the power supply",
    tipCancelVi: "Discard unapplied edits and revert knobs to current PSU values",
    tipTftDesync: "New values are already active on the PSU, but OEM firmware does not redraw the TFT SET box until you click Sync TFT (output OFF) or press U/I on the panel",
    tipTftSyncCfg: "On BSIDE I8 TFT models, shows TFT OUT OF SYNC badge and uses the NRST wire to force display redraw; disable on 7-segment LED models (e.g. HM305P, eTM-305P) that refresh natively",
    tipSyncTft: "Force physical TFT display redraw via NRST pulse (output OFF only)",
    tipKnob: "Drag center to dial, click/scrub outer ring to jump, scroll wheel to step, double-click for COARSE/FINE",
    tipAutoProt: "Set OVP and OCP to +10% above current V/I and apply (output OFF only)",
    tipApplyProt: "Save OVP/OCP to the PSU and sync the TFT via NRST (output OFF only)",
    tipCancelProt: "Discard OVP/OCP edits and restore current PSU limits",
    tipEditPres: "Customize label, voltage and current of the 9 presets (saved in ESP32 Flash)",
    tipCutI: "Automatically turn output OFF when current drops below threshold (e.g. battery charge end)",
    tipCutT: "Automatically turn output OFF after the configured minutes",
    tipWin: "Visible time window on the chart",
    tipRec: "Record V/I/P/Wh samples in memory for CSV download",
    tipArbStart: "Start stepped DC profile (~5 steps/s over Modbus, max 20 cycles; auto-abort on OVP/OCP)",
    tipSwap: "Swap ESP32 UART TX/RX pins if J3 wires are crossed",
    tipModbus: "Dual-mode Modbus TCP & RTU-over-TCP bridge on port 502 (Home Assistant, TestController)",
    tipScpi: "Standard IEEE-488.2 SCPI-over-TCP server on port 5025 (PyVISA, NI-VISA, LabVIEW, nc)",
    tipRawReg: "Hexadecimal Modbus register address to read (e.g. 0002 status, 0010 Vout, 0030 Vset)"
  }
};

let lang = localStorage.getItem('bside_lang') || 'en';
let soundOn = localStorage.getItem('bside_snd') !== '0';
let vMax = 32.0, iMax = 5.1;
let psuLive = { vSet: 0, iSet: 0, ovp: 0, ocp: 0 };
let outState = false, inputsInit = false, chartPaused = false;
let lastFaultMask = 0;
let hist = [], recording = false, csvRows = [];
let showTrace = { v: true, i: true, p: true };
let seqTimer = null, seqRunning = false;
let cutTriggered = false, outOnStartMs = 0;

function tr(k) { return (I18N[lang] && I18N[lang][k]) || k; }

function setLang(l) {
  lang = l;
  localStorage.setItem('bside_lang', l);
  document.getElementById('langIt').className = l === 'it' ? 'active' : '';
  document.getElementById('langEn').className = l === 'en' ? 'active' : '';
  document.querySelectorAll('[data-i18n]').forEach(el => {
    const k = el.getAttribute('data-i18n');
    if (I18N[l][k]) el.textContent = I18N[l][k];
  });
  document.querySelectorAll('[data-tip]').forEach(el => {
    const k = el.getAttribute('data-tip');
    if (I18N[l][k]) el.title = I18N[l][k];
  });
  document.getElementById('pauseBtn').textContent = chartPaused ? tr('btnResume') : tr('btnPause');
  document.getElementById('recBtn').textContent = recording ? tr('btnRecStop') : tr('btnRecStart');
  checkWarn();
}

function toggleSound() {
  soundOn = !soundOn;
  localStorage.setItem('bside_snd', soundOn ? '1' : '0');
  document.getElementById('soundLbl').textContent = soundOn ? 'ON' : 'OFF';
}

let sharedAc = null;
function unlockAudio() {
  if (!sharedAc) {
    try { sharedAc = new (window.AudioContext || window.webkitAudioContext)(); } catch (e) {}
  }
  if (sharedAc && sharedAc.state === 'suspended') sharedAc.resume();
}
window.addEventListener('pointerdown', unlockAudio, { passive: true });
function playBeep(freq, dur) {
  if (!soundOn) return;
  try {
    unlockAudio();
    if (!sharedAc) return;
    const o = sharedAc.createOscillator(), g = sharedAc.createGain();
    o.type = 'square'; o.frequency.value = freq;
    g.gain.value = 0.08;
    o.connect(g); g.connect(sharedAc.destination);
    o.start();
    setTimeout(() => { try { o.stop(); } catch(e){} }, dur);
  } catch (e) {}
}

function logEv(msg, cls = 'ev-info') {
  const el = document.getElementById('evLog');
  const ts = new Date().toLocaleTimeString();
  const d = document.createElement('div');
  d.className = cls;
  d.textContent = `[${ts}] ${msg}`;
  el.prepend(d);
  while (el.children.length > 60) el.removeChild(el.lastChild);
}

function toast(msg) {
  const t = document.getElementById('toast');
  t.textContent = msg;
  t.classList.add('show');
  clearTimeout(t._tm);
  t._tm = setTimeout(() => t.classList.remove('show'), 2400);
}

function openMainTab(id, btn) {
  document.querySelectorAll('.main-nav button').forEach(b => b.classList.remove('active'));
  document.querySelectorAll('.main-pane').forEach(p => p.classList.remove('active'));
  btn.classList.add('active');
  document.getElementById(id).classList.add('active');
  if (id === 'mChart') { setTimeout(() => { drawChart(); drawArbPreview(); }, 20); }
}

function fmtTime(sec) {
  const h = String(Math.floor(sec / 3600)).padStart(2, '0');
  const m = String(Math.floor((sec % 3600) / 60)).padStart(2, '0');
  const s = String(sec % 60).padStart(2, '0');
  return `${h}:${m}:${s}`;
}

function isViDirty() {
  if (!inputsInit) return false;
  const v = parseFloat(document.getElementById('vIn').value || 0);
  const i = parseFloat(document.getElementById('iIn').value || 0);
  return Math.abs(v - psuLive.vSet) > 0.005 || Math.abs(i - psuLive.iSet) > 0.0005;
}

function isProtDirty() {
  if (!inputsInit) return false;
  const o = parseFloat(document.getElementById('ovpIn').value || 0);
  const c = parseFloat(document.getElementById('ocpIn').value || 0);
  return Math.abs(o - psuLive.ovp) > 0.005 || Math.abs(c - psuLive.ocp) > 0.0005;
}

function updateDirtyUI() {
  const liveOn = document.getElementById('autoApply').checked;
  const viBtn = document.getElementById('applyViBtn');
  const viTag = document.getElementById('viDirtyTag');
  const viDirty = !liveOn && isViDirty();
  viBtn.disabled = liveOn;
  viBtn.classList.toggle('dirty', viDirty);
  viTag.classList.toggle('show', viDirty);
  document.getElementById('cancelViBtn').style.display = viDirty ? 'inline-block' : 'none';

  const pBtn = document.getElementById('applyProtBtn');
  const pTag = document.getElementById('protDirtyTag');
  const pDirty = !outState && !protBusy && isProtDirty();
  pBtn.classList.toggle('dirty', pDirty);
  pTag.classList.toggle('show', pDirty);
  document.getElementById('cancelProtBtn').style.display = pDirty ? 'inline-block' : 'none';
}

function checkWarn() {
  const v = parseFloat(document.getElementById('vIn').value || 0);
  const i = parseFloat(document.getElementById('iIn').value || 0);
  const ovp = parseFloat(document.getElementById('ovpIn').value || 0);
  const ocp = parseFloat(document.getElementById('ocpIn').value || 0);
  const wb = document.getElementById('warnBanner');
  const wt = document.getElementById('warnText');
  if (ovp > 0 && v >= ovp) {
    wt.textContent = tr('warnOvp').replace('{V}', v.toFixed(2)).replace('{O}', ovp.toFixed(2));
    wb.classList.add('show');
  } else if (ocp > 0 && i >= ocp) {
    wt.textContent = tr('warnOcp').replace('{I}', i.toFixed(3)).replace('{O}', ocp.toFixed(3));
    wb.classList.add('show');
  } else {
    wb.classList.remove('show');
  }
  updateDirtyUI();
}

const knobs = {
  v:   { mode: 'coarse', coarseStep: 0.5, fineStep: 0.01,  dec: 2, unit: 'V', color: '#fbbf24', angle: 0, dragging: false, live: true,  svgId: 'knobVSvg',   wrapId: 'knobVWrap' },
  i:   { mode: 'coarse', coarseStep: 0.1, fineStep: 0.005, dec: 3, unit: 'A', color: '#38bdf8', angle: 0, dragging: false, live: true,  svgId: 'knobISvg',   wrapId: 'knobIWrap' },
  ovp: { mode: 'coarse', coarseStep: 0.5, fineStep: 0.01,  dec: 2, unit: 'V', color: '#fb923c', angle: 0, dragging: false, live: false, svgId: 'knobOvpSvg', wrapId: 'knobOvpWrap' },
  ocp: { mode: 'coarse', coarseStep: 0.1, fineStep: 0.005, dec: 3, unit: 'A', color: '#f472b6', angle: 0, dragging: false, live: false, svgId: 'knobOcpSvg', wrapId: 'knobOcpWrap' }
};
let liveApplyTm = null;

function scheduleLiveApply() {
  if (!document.getElementById('autoApply').checked) return;
  clearTimeout(liveApplyTm);
  liveApplyTm = setTimeout(() => applyVI(), 180);
}

function setKnobMode(k, mode) {
  knobs[k].mode = mode;
  document.getElementById(k + 'Coarse').className = mode === 'coarse' ? 'active' : '';
  document.getElementById(k + 'Fine').className = mode === 'fine' ? 'active' : '';
}
function toggleKnobMode(k) {
  setKnobMode(k, knobs[k].mode === 'coarse' ? 'fine' : 'coarse');
}

function polar(cx, cy, r, deg) {
  const rad = (deg - 90) * Math.PI / 180;
  return [cx + r * Math.cos(rad), cy + r * Math.sin(rad)];
}
function arcPath(cx, cy, r, a1, a2) {
  const [x1, y1] = polar(cx, cy, r, a1);
  const [x2, y2] = polar(cx, cy, r, a2);
  const large = (a2 - a1) > 180 ? 1 : 0;
  return `M ${x1.toFixed(2)} ${y1.toFixed(2)} A ${r} ${r} 0 ${large} 1 ${x2.toFixed(2)} ${y2.toFixed(2)}`;
}

function knobMaxVal(k) {
  return (k === 'v') ? vMax : (k === 'ovp' ? vMax + 1.0 : (k === 'ocp' ? iMax + 0.1 : iMax));
}

function knobLiveVal(k) {
  if (k === 'v') return psuLive.vSet;
  if (k === 'i') return psuLive.iSet;
  if (k === 'ovp') return psuLive.ovp;
  return psuLive.ocp;
}

function renderKnob(k) {
  const cfg = knobs[k];
  const val = parseFloat(document.getElementById(k + 'In').value || 0);
  const liveVal = knobLiveVal(k);
  const maxVal = knobMaxVal(k);
  const pct = Math.max(0, Math.min(1, val / Math.max(0.01, maxVal)));
  const livePct = Math.max(0, Math.min(1, liveVal / Math.max(0.01, maxVal)));
  const startA = -135, endA = 135;
  const curA = startA + pct * (endA - startA);
  const liveA = startA + livePct * (endA - startA);
  const eps = cfg.dec >= 3 ? 0.0005 : 0.005;
  const isDiff = inputsInit && Math.abs(val - liveVal) > eps;
  const svg = document.getElementById(cfg.svgId);
  const cx = 80, cy = 76;

  let ticks = '';
  for (let t = 0; t <= 24; t++) {
    const a = startA + (t / 24) * (endA - startA);
    const major = (t % 4 === 0);
    const [x1, y1] = polar(cx, cy, major ? 61 : 63, a);
    const [x2, y2] = polar(cx, cy, 68, a);
    const lit = (a <= (isDiff ? liveA : curA) + 0.5);
    ticks += `<line x1="${x1.toFixed(1)}" y1="${y1.toFixed(1)}" x2="${x2.toFixed(1)}" y2="${y2.toFixed(1)}" stroke="${lit ? cfg.color : '#283548'}" stroke-width="${major ? 2.2 : 1.2}" stroke-linecap="round"/>`;
  }

  // Dial rotation uses continuous angle in fine mode or pct angle in coarse mode
  const capA = (cfg.mode === 'fine') ? cfg.angle : curA;
  const [ix, iy] = polar(cx, cy, 34, capA);
  const [ix0, iy0] = polar(cx, cy, 18, capA);

  // Solid arc = actual live value on PSU; dashed white arc + markers = pending target vs live
  const basePct = isDiff ? livePct : pct;
  const baseA = isDiff ? liveA : curA;
  const valArc = basePct > 0.004 ? `<path d="${arcPath(cx, cy, 54, startA, baseA)}" fill="none" stroke="${cfg.color}" stroke-width="5.5" stroke-linecap="round"/>` : '';

  let diffSvg = '';
  if (isDiff) {
    const aLo = Math.min(liveA, curA), aHi = Math.max(liveA, curA);
    if (aHi - aLo > 1.2) {
      diffSvg += `<path d="${arcPath(cx, cy, 54, aLo, aHi)}" fill="none" stroke="#ffffff" stroke-opacity="0.82" stroke-width="3.6" stroke-dasharray="4 3" stroke-linecap="round"/>`;
    }
    // White outer notch = LIVE value currently in PSU
    const [lx1, ly1] = polar(cx, cy, 48, liveA);
    const [lx2, ly2] = polar(cx, cy, 61, liveA);
    diffSvg += `<line x1="${lx1.toFixed(1)}" y1="${ly1.toFixed(1)}" x2="${lx2.toFixed(1)}" y2="${ly2.toFixed(1)}" stroke="#070a0f" stroke-width="5" stroke-linecap="round"/>`;
    diffSvg += `<line x1="${lx1.toFixed(1)}" y1="${ly1.toFixed(1)}" x2="${lx2.toFixed(1)}" y2="${ly2.toFixed(1)}" stroke="#ffffff" stroke-width="2.6" stroke-linecap="round"/>`;
    // Colored glowing dot on ring = TARGET value being dialed
    const [tx, ty] = polar(cx, cy, 54, curA);
    diffSvg += `<circle cx="${tx.toFixed(1)}" cy="${ty.toFixed(1)}" r="4.6" fill="${cfg.color}" stroke="#ffffff" stroke-width="1.6"/>`;
  }

  svg.innerHTML = `
    <defs>
      <radialGradient id="cap_${k}" cx="35%" cy="30%" r="70%">
        <stop offset="0%" stop-color="#2c3a4f"/>
        <stop offset="55%" stop-color="#17202e"/>
        <stop offset="100%" stop-color="#0b1018"/>
      </radialGradient>
    </defs>
    ${ticks}
    <path d="${arcPath(cx, cy, 54, startA, endA)}" fill="none" stroke="#182231" stroke-width="5.5" stroke-linecap="round"/>
    ${valArc}
    ${diffSvg}
    <circle cx="${cx}" cy="${cy}" r="43" fill="url(#cap_${k})" stroke="#33455e" stroke-width="1.6"/>
    <circle cx="${cx}" cy="${cy}" r="39" fill="none" stroke="rgba(255,255,255,0.06)" stroke-width="1"/>
    <line x1="${ix0.toFixed(1)}" y1="${iy0.toFixed(1)}" x2="${ix.toFixed(1)}" y2="${iy.toFixed(1)}" stroke="${cfg.color}" stroke-width="3.2" stroke-linecap="round"/>
    <circle cx="${ix.toFixed(1)}" cy="${iy.toFixed(1)}" r="2.6" fill="#fff"/>
  `;
  document.getElementById(k + 'KnobLbl').textContent = val.toFixed(cfg.dec) + ' ' + cfg.unit;
  const subEl = document.getElementById(k + 'KnobLive');
  if (subEl) subEl.textContent = isDiff ? `LIVE: ${liveVal.toFixed(cfg.dec)} ${cfg.unit}` : '';
}

function setKnobValue(k, newVal, triggerLive) {
  const cfg = knobs[k];
  const maxVal = knobMaxVal(k);
  const clamped = Math.max(0, Math.min(maxVal, newVal));
  const el = document.getElementById(k + 'In');
  el.value = clamped.toFixed(cfg.dec);
  renderKnob(k);
  checkWarn();
  if (triggerLive && cfg.live) scheduleLiveApply();
}

function stepKnob(k, dir) {
  const cfg = knobs[k];
  const step = cfg.mode === 'coarse' ? cfg.coarseStep : cfg.fineStep;
  const cur = parseFloat(document.getElementById(k + 'In').value || 0);
  cfg.angle += dir * 18;
  setKnobValue(k, cur + dir * step, true);
}

function onInputTyped(k) {
  renderKnob(k);
  checkWarn();
}

function bindKnob(k) {
  const wrap = document.getElementById(knobs[k].wrapId);
  let lastAng = null, accumDeg = 0, ringMode = false;

  function ptrInfo(e) {
    const r = wrap.getBoundingClientRect();
    const cx = r.left + r.width / 2;
    const cy = r.top + r.height * 0.475;
    const dx = e.clientX - cx;
    const dy = e.clientY - cy;
    const ang = Math.atan2(dy, dx) * 180 / Math.PI;
    // Angle from 12 o'clock in [-180, +180]
    let topDeg = ang + 90;
    if (topDeg > 180) topDeg -= 360;
    const distSvg = Math.hypot(dx, dy) * (160 / Math.max(1, r.width));
    return { ang, topDeg, distSvg };
  }

  function applyRingAngle(topDeg) {
    // Ignore dead zone directly under the numeric readout (152..180 and -180..-152)
    if (Math.abs(topDeg) > 152) return false;
    const pct = Math.max(0, Math.min(1, (topDeg + 135) / 270));
    const cfg = knobs[k];
    const maxVal = knobMaxVal(k);
    const step = cfg.mode === 'coarse' ? cfg.coarseStep : cfg.fineStep;
    const snapped = Math.round((pct * maxVal) / step) * step;
    cfg.angle = -135 + pct * 270;
    setKnobValue(k, snapped, true);
    return true;
  }

  wrap.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    wrap.setPointerCapture(e.pointerId);
    const info = ptrInfo(e);
    knobs[k].dragging = true;
    lastAng = info.ang;
    accumDeg = 0;
    // Outer ring (r >= 46 in 160x160 viewBox) jumps/scrubs directly to clicked arc value
    if (info.distSvg >= 46 && Math.abs(info.topDeg) <= 152) {
      ringMode = true;
      applyRingAngle(info.topDeg);
    } else {
      ringMode = false;
    }
  });

  wrap.addEventListener('pointermove', (e) => {
    if (!knobs[k].dragging) return;
    e.preventDefault();
    const info = ptrInfo(e);
    if (ringMode) {
      applyRingAngle(info.topDeg);
      return;
    }
    let d = info.ang - lastAng;
    if (d > 180) d -= 360;
    if (d < -180) d += 360;
    lastAng = info.ang;
    accumDeg += d;
    knobs[k].angle += d;

    const degPerStep = knobs[k].mode === 'coarse' ? 8 : 10;
    const steps = Math.trunc(accumDeg / degPerStep);
    if (steps !== 0) {
      accumDeg -= steps * degPerStep;
      const step = knobs[k].mode === 'coarse' ? knobs[k].coarseStep : knobs[k].fineStep;
      const cur = parseFloat(document.getElementById(k + 'In').value || 0);
      setKnobValue(k, cur + steps * step, true);
    } else {
      renderKnob(k);
    }
  });

  function endDrag() {
    if (!knobs[k].dragging) return;
    knobs[k].dragging = false;
    ringMode = false;
    if (knobs[k].live && document.getElementById('autoApply').checked) {
      clearTimeout(liveApplyTm);
      applyVI();
    }
  }
  wrap.addEventListener('pointerup', endDrag);
  wrap.addEventListener('pointercancel', endDrag);

  wrap.addEventListener('wheel', (e) => {
    e.preventDefault();
    stepKnob(k, e.deltaY < 0 ? 1 : -1);
  }, { passive: false });
}

async function setSafe12v(en) {
  document.getElementById('safeChk').checked = en;
  document.getElementById('safeChkCfg').checked = en;
  const r = await fetch(`/api/prefs?safe12v=${en ? 1 : 0}`);
  if (r.ok) toast(tr('tSafeSaved'));
}

async function setTftSync(en) {
  document.getElementById('tftSyncChk').checked = en;
  const r = await fetch(`/api/prefs?tftsync=${en ? 1 : 0}`);
  if (r.ok) { toast(tr('tSafeSaved')); poll(); }
}

async function setOutput(on) {
  const r = await fetch(`/api/output?on=${on ? 1 : 0}`);
  if (r.ok) {
    toast(on ? tr('tOutOn') : tr('tOutOff'));
    logEv(on ? 'OUTPUT ON' : 'OUTPUT OFF', on ? 'ev-ok' : 'ev-info');
    if (on) { outOnStartMs = Date.now(); cutTriggered = false; }
  }
  poll();
}

async function toggleOutput() {
  if (lastFaultMask !== 0) {
    await clearFault();
    return;
  }
  const next = !outState;
  if (next) {
    if (isProtDirty()) {
      const o = parseFloat(document.getElementById('ovpIn').value || 0).toFixed(2);
      const c = parseFloat(document.getElementById('ocpIn').value || 0).toFixed(3);
      if (confirm(tr('confirmUnappliedProt').replace('{O}', o).replace('{C}', c))) {
        await applyProt();
        return; // Apply triggers 500ms TFT sync, keep output OFF safely until ready
      }
    }
    if (!document.getElementById('autoApply').checked && isViDirty()) {
      const v = parseFloat(document.getElementById('vIn').value || 0).toFixed(2);
      const i = parseFloat(document.getElementById('iIn').value || 0).toFixed(3);
      if (confirm(tr('confirmUnappliedVI').replace('{V}', v).replace('{I}', i))) {
        await applyVI();
      }
    }
    const vNow = parseFloat(document.getElementById('vIn').value || 0);
    if (document.getElementById('safeChk').checked && vNow > 12.0) {
      if (!confirm(tr('confirmHighV').replace('{V}', vNow.toFixed(2)))) return;
    }
  }
  await setOutput(next);
}

async function clearFault() {
  const btn = document.getElementById('clearFaultBtn');
  if (btn && btn.disabled) return;
  if (btn) {
    btn.style.minWidth = btn.offsetWidth + 'px';
    btn.disabled = true;
    btn.innerHTML = '<span class="spin" style="margin:0"></span>';
  }
  await fetch('/api/clear_fault');
  lastFaultMask = 0;
  logEv('FAULT RESET (NRST)', 'ev-ok');
  setTimeout(() => {
    if (btn) {
      btn.disabled = false;
      btn.textContent = tr('btnResetFault');
    }
    poll();
  }, 1150);
}

function cancelVI() {
  document.getElementById('vIn').value = psuLive.vSet.toFixed(2);
  document.getElementById('iIn').value = psuLive.iSet.toFixed(3);
  renderKnob('v');
  renderKnob('i');
  checkWarn();
}

let syncBusy = false;
async function syncTft() {
  if (outState || syncBusy) return;
  const btn = document.getElementById('syncTftBtn');
  syncBusy = true;
  btn.style.minWidth = btn.offsetWidth + 'px';
  btn.disabled = true;
  btn.innerHTML = '<span class="spin" style="margin:0"></span>';
  const r = await fetch('/api/sync_tft');
  if (!r.ok) {
    syncBusy = false;
    btn.disabled = outState;
    btn.textContent = tr('btnSyncTft');
    toast(tr('protLocked'));
    return;
  }
  logEv('TFT SYNC (NRST)', 'ev-info');
  setTimeout(() => {
    syncBusy = false;
    btn.disabled = outState;
    btn.textContent = tr('btnSyncTft');
    poll();
  }, 1450);
}

async function applyVI() {
  const v = parseFloat(document.getElementById('vIn').value);
  const i = parseFloat(document.getElementById('iIn').value);
  const r = await fetch(`/api/setvi?v=${v.toFixed(2)}&i=${i.toFixed(3)}`);
  if (r.ok) {
    toast(tr('tSetOk').replace('{V}', v.toFixed(2)).replace('{I}', i.toFixed(3)));
    logEv(`SET ${v.toFixed(2)}V / ${i.toFixed(3)}A`);
  }
  poll();
}

let presets = [];
let editingPresets = false;

async function loadPresets() {
  try {
    const r = await fetch('/api/presets');
    if (r.ok) presets = await r.json();
  } catch (e) {}
  if (!Array.isArray(presets) || !presets.length) {
    presets = [
      {v:3.3,i:0.5,n:'Logic / MCU'},{v:5.0,i:1.0,n:'USB Std'},{v:5.0,i:2.5,n:'SBC / RPi'},
      {v:9.0,i:1.0,n:'Pedals / Audio'},{v:12.0,i:2.0,n:'12V Rail'},{v:15.0,i:2.0,n:'Op-Amp'},
      {v:24.0,i:1.5,n:'Industrial'},{v:4.2,i:1.0,n:'Li-Ion 1S'},{v:12.6,i:1.5,n:'Li-Ion 3S'}
    ];
  }
  renderPresets();
}

function renderPresets() {
  const g = document.getElementById('presetsGrid');
  g.innerHTML = presets.map((p, idx) =>
    `<div class="preset${editingPresets ? ' editing' : ''}" onclick="onPresetClick(${idx})">` +
    `<strong>${Number(p.v).toFixed(2)} V</strong><span>${Number(p.i).toFixed(3)} A</span><small>${p.n || ''}</small></div>`
  ).join('');
}

function toggleEditPresets() {
  editingPresets = !editingPresets;
  document.getElementById('editPresBtn').textContent = editingPresets ? tr('btnDone') : tr('btnEdit');
  document.getElementById('resetPresBtn').style.display = editingPresets ? 'inline-block' : 'none';
  renderPresets();
}

async function resetPresets() {
  if (!confirm('Reset all 9 presets to defaults?')) return;
  await fetch('/api/presets', { method: 'POST', body: 'RESET' });
  await loadPresets();
  toast('Presets reset');
}

async function onPresetClick(idx) {
  const p = presets[idx];
  if (!editingPresets) {
    await applyPreset(Number(p.v), Number(p.i));
    return;
  }
  const nv = prompt('Voltage (V):', Number(p.v).toFixed(2));
  if (nv === null) return;
  const ni = prompt('Current (A):', Number(p.i).toFixed(3));
  if (ni === null) return;
  const nn = prompt('Label:', p.n || '');
  if (nn === null) return;
  const pv = Math.max(0, Math.min(vMax, parseFloat(nv) || 0));
  const pi = Math.max(0.01, Math.min(iMax, parseFloat(ni) || 0.1));
  presets[idx] = { v: Number(pv.toFixed(2)), i: Number(pi.toFixed(3)), n: nn.slice(0, 18) };
  renderPresets();
  await fetch('/api/presets', { method: 'POST', body: JSON.stringify(presets) });
  toast('Preset saved in Flash');
}

async function applyPreset(v, i) {
  document.getElementById('vIn').value = v.toFixed(2);
  document.getElementById('iIn').value = i.toFixed(3);
  renderKnob('v'); renderKnob('i');
  checkWarn();
  if (document.getElementById('autoApply').checked) {
    await applyVI();
  }
}

function toggleBigDisplay() {
  document.getElementById('bigOverlay').classList.toggle('show');
}
window.addEventListener('keydown', (e) => {
  if (e.key === 'Escape') document.getElementById('bigOverlay').classList.remove('show');
});

function autoProt() {
  const v = parseFloat(document.getElementById('vIn').value || 0);
  const i = parseFloat(document.getElementById('iIn').value || 0);
  document.getElementById('ovpIn').value = Math.min(vMax + 0.5, Math.max(1.0, v * 1.1 + 0.2)).toFixed(2);
  document.getElementById('ocpIn').value = Math.min(iMax + 0.1, Math.max(0.1, i * 1.1 + 0.05)).toFixed(3);
  renderKnob('ovp'); renderKnob('ocp');
  checkWarn();
  applyProt();
}

let protBusy = false;
function cancelProt() {
  document.getElementById('ovpIn').value = psuLive.ovp.toFixed(2);
  document.getElementById('ocpIn').value = psuLive.ocp.toFixed(3);
  renderKnob('ovp');
  renderKnob('ocp');
  checkWarn();
}

async function applyProt() {
  if (outState || protBusy) return;
  const ovp = parseFloat(document.getElementById('ovpIn').value);
  const ocp = parseFloat(document.getElementById('ocpIn').value);
  const btn = document.getElementById('applyProtBtn');
  const abtn = document.getElementById('autoProtBtn');
  const w = btn.offsetWidth;
  protBusy = true;
  btn.style.minWidth = w + 'px';
  btn.disabled = true; abtn.disabled = true;
  btn.innerHTML = '<span class="spin" style="margin:0"></span>';

  const r = await fetch(`/api/setprot?ovp=${ovp.toFixed(2)}&ocp=${ocp.toFixed(3)}`);
  if (!r.ok) {
    protBusy = false;
    btn.disabled = outState; abtn.disabled = outState;
    btn.textContent = tr('btnApply');
    toast(tr('protLocked'));
    return;
  }

  setTimeout(() => {
    protBusy = false;
    btn.disabled = outState; abtn.disabled = outState;
    btn.textContent = tr('btnApply');
    document.getElementById('ovpIn')._lastPsu = null;
    document.getElementById('ocpIn')._lastPsu = null;
    logEv(`OVP ${ovp.toFixed(2)}V / OCP ${ocp.toFixed(3)}A`);
    poll();
  }, 1450);
}

async function resetEnergy() {
  await fetch('/api/reset_energy');
  toast(tr('tResetE'));
  poll();
}

async function swapUart() {
  const r = await fetch('/api/swap');
  toast(await r.text());
}

async function readRawReg() {
  const reg = document.getElementById('rawReg').value.trim();
  const r = await fetch(`/api/raw?reg=${encodeURIComponent(reg)}`);
  document.getElementById('rawOut').textContent = await r.text();
}

// ARB Waveform Generator (ESP32-native)
function arbValAt(mode, vmin, vmax, u) {
  if (mode === 0) return vmin + (vmax - vmin) * u;
  if (mode === 1) return u < 0.5 ? vmin + (vmax - vmin) * (u * 2) : vmax - (vmax - vmin) * ((u - 0.5) * 2);
  if (mode === 2) return vmin + (vmax - vmin) * (0.5 - 0.5 * Math.cos(u * 2 * Math.PI));
  if (mode === 3) return u < 0.5 ? vmax : vmin;
  if (u < 0.15) return 12.6;
  if (u < 0.30) return 7.2;
  if (u < 0.65) return 10.5 + 0.6 * Math.sin((u - 0.30) * 35);
  return 14.2;
}

function drawArbPreview() {
  const mode = parseInt(document.getElementById('arbMode').value, 10);
  const vmin = parseFloat(document.getElementById('arbVmin').value || 0);
  const vmax = parseFloat(document.getElementById('arbVmax').value || 12);
  const per = Math.max(1, parseFloat(document.getElementById('arbPer').value || 10));
  const cyc = Math.max(1, Math.min(20, parseInt(document.getElementById('arbCyc').value || 1, 10)));
  const lo = mode === 4 ? 6 : Math.min(vmin, vmax);
  const hi = mode === 4 ? 15 : Math.max(vmin, vmax, lo + 0.1);
  const W = 360, H = 72, padX = 8, padY = 8;

  // Draw subtle vertical cycle dividers
  let grid = '';
  for (let c = 1; c < cyc; c++) {
    const gx = padX + (c / cyc) * (W - padX * 2);
    grid += `<line x1="${gx.toFixed(1)}" y1="4" x2="${gx.toFixed(1)}" y2="${H-4}" stroke="#1c2738" stroke-width="1" stroke-dasharray="3,3"/>`;
  }

  // Stepped polyline matching ~5 Hz (0.2s) Modbus stepping
  const totalSteps = Math.max(12, Math.min(220, Math.round(per * 5 * cyc)));
  let pts = [];
  let prevY = null;
  for (let i = 0; i <= totalSteps; i++) {
    const frac = i / totalSteps;
    const u = (frac * cyc) % 1.0;
    const v = arbValAt(mode, vmin, vmax, (i === totalSteps) ? 1.0 : u);
    const x = padX + frac * (W - padX * 2);
    const y = (H - padY) - ((v - lo) / (hi - lo)) * (H - padY * 2);
    if (prevY !== null) pts.push(`${x.toFixed(1)},${prevY.toFixed(1)}`);
    pts.push(`${x.toFixed(1)},${y.toFixed(1)}`);
    prevY = y;
  }
  document.getElementById('arbSvg').innerHTML =
    `${grid}<polyline fill="none" stroke="#fbbf24" stroke-width="2" points="${pts.join(' ')}"/>`;
}

function loadArbPreset(vmin, vmax, ilim, per, cyc, mode) {
  document.getElementById('arbVmin').value = vmin;
  document.getElementById('arbVmax').value = vmax;
  document.getElementById('arbIlim').value = ilim;
  document.getElementById('arbPer').value = per;
  document.getElementById('arbCyc').value = cyc;
  document.getElementById('arbMode').value = mode;
  drawArbPreview();
}

async function startArb() {
  const mode = document.getElementById('arbMode').value;
  const vmin = document.getElementById('arbVmin').value;
  const vmax = document.getElementById('arbVmax').value;
  const ilim = document.getElementById('arbIlim').value;
  const per = document.getElementById('arbPer').value;
  const cyc = document.getElementById('arbCyc').value;
  const off = document.getElementById('arbOff').checked ? 1 : 0;
  const peakV = (parseInt(mode, 10) === 4) ? 14.2 : Math.max(parseFloat(vmin), parseFloat(vmax));
  const ilimF = parseFloat(ilim);
  if (psuLive.ovp > 0 && peakV >= psuLive.ovp) {
    if (!confirm(tr('warnArbOvp').replace('{V}', peakV.toFixed(2)).replace('{O}', psuLive.ovp.toFixed(2)))) return;
  }
  if (psuLive.ocp > 0 && ilimF >= psuLive.ocp) {
    if (!confirm(tr('warnArbOcp').replace('{I}', ilimF.toFixed(3)).replace('{O}', psuLive.ocp.toFixed(3)))) return;
  }
  if (document.getElementById('safeChk').checked && peakV > 12.0) {
    if (!confirm(tr('confirmHighV').replace('{V}', peakV.toFixed(1)))) return;
  }
  const r = await fetch(`/api/arb_start?mode=${mode}&vmin=${vmin}&vmax=${vmax}&ilim=${ilim}&per=${per}&cyc=${cyc}&off=${off}`);
  if (r.ok) {
    toast('ARB started');
    logEv(`ARB START mode=${mode} ${vmin}..${vmax}V ${per}s x${cyc}`, 'ev-ok');
  }
}

async function stopArb(off) {
  await fetch(`/api/arb_stop?off=${off ? 1 : 0}`);
  toast('ARB stopped');
  logEv('ARB STOP');
}

// CSV Logger
function toggleRec() {
  recording = !recording;
  const b = document.getElementById('recBtn');
  b.textContent = recording ? tr('btnRecStop') : tr('btnRecStart');
  b.className = recording ? 'warn' : '';
}
function clearRec() { csvRows = []; document.getElementById('recCount').textContent = '0'; }
function downloadCsv() {
  if (!csvRows.length) { toast('No data'); return; }
  const header = 'timestamp,v_out,i_out,p_out,v_set,i_set,out_on,status_hex,wh,mah\n';
  const blob = new Blob([header + csvRows.join('\n')], { type: 'text/csv' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = `bside_i8305_${Date.now()}.csv`;
  a.click();
}

// Oscilloscope Chart
function togglePause() {
  chartPaused = !chartPaused;
  document.getElementById('pauseBtn').textContent = chartPaused ? tr('btnResume') : tr('btnPause');
}
function clearChart() { hist = []; drawChart(); }
function toggleTrace(k) {
  showTrace[k] = !showTrace[k];
  document.getElementById('tr' + k.toUpperCase()).classList.toggle('off', !showTrace[k]);
  drawChart();
}

let hoverIdx = -1;
const canvas = document.getElementById('chart');
canvas.addEventListener('mousemove', (e) => {
  const rect = canvas.getBoundingClientRect();
  const x = (e.clientX - rect.left) / rect.width;
  const maxPts = parseInt(document.getElementById('winSel').value, 10);
  const data = hist.slice(-maxPts);
  if (data.length < 2) return;
  hoverIdx = Math.max(0, Math.min(data.length - 1, Math.round(x * (data.length - 1))));
  const d = data[hoverIdx];
  const tip = document.getElementById('chartTip');
  tip.style.display = 'block';
  tip.textContent = `V:${d.v.toFixed(2)}V` + (d.vs !== null && d.vs !== undefined ? ` (Set:${d.vs.toFixed(2)}V)` : '') + `  I:${d.i.toFixed(3)}A  P:${d.p.toFixed(2)}W`;
  drawChart();
});
canvas.addEventListener('mouseleave', () => {
  hoverIdx = -1;
  document.getElementById('chartTip').style.display = 'none';
  drawChart();
});

function drawChart() {
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  const W = Math.max(300, Math.round(rect.width * dpr));
  const H = Math.round(250 * dpr);
  if (canvas.width !== W || canvas.height !== H) { canvas.width = W; canvas.height = H; }
  const ctx = canvas.getContext('2d');
  ctx.clearRect(0, 0, W, H);

  const maxPts = parseInt(document.getElementById('winSel').value, 10);
  const data = hist.slice(-maxPts);

  const pad = 14 * dpr;
  const maxV = data.length >= 2 ? Math.max(5, ...data.map(d => Math.max(d.v, d.vs || 0))) * 1.12 : 15;
  const maxI = data.length >= 2 ? Math.max(0.5, ...data.map(d => d.i)) * 1.15 : 2;
  const maxP = data.length >= 2 ? Math.max(5, ...data.map(d => d.p)) * 1.15 : 20;

  // Gridlines + Y-axis scale labels (V on left, A on right)
  ctx.strokeStyle = '#182231';
  ctx.lineWidth = dpr;
  ctx.font = `${Math.round(10.5 * dpr)}px ui-monospace, Menlo, monospace`;
  for (let g = 0; g <= 4; g++) {
    const frac = g / 4; // 0 = bottom (0V), 1 = top (max)
    const y = (H - pad) - frac * (H - pad * 2);
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
    if (showTrace.v) {
      ctx.fillStyle = 'rgba(251,191,36,0.78)';
      ctx.textAlign = 'left';
      ctx.fillText((maxV * frac).toFixed(1) + 'V', 6 * dpr, y - 3 * dpr);
    }
    if (showTrace.i) {
      ctx.fillStyle = 'rgba(56,189,248,0.78)';
      ctx.textAlign = 'right';
      ctx.fillText((maxI * frac).toFixed(2) + 'A', W - 6 * dpr, y - 3 * dpr);
    }
  }
  ctx.textAlign = 'left';
  for (let g = 1; g < 6; g++) {
    const x = (W / 6) * g;
    ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke();
  }
  if (data.length < 2) return;
  document.getElementById('scaleInfo').textContent = `Max: ${maxV.toFixed(1)}V | ${maxI.toFixed(2)}A | ${maxP.toFixed(1)}W`;
  function plot(key, maxVal, color) {
    if (!showTrace[key]) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = 2 * dpr;
    ctx.beginPath();
    data.forEach((d, idx) => {
      const x = (idx / (data.length - 1)) * W;
      const y = H - pad - (d[key] / maxVal) * (H - pad * 2);
      if (idx === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }

  plot('p', maxP, '#34d399');
  plot('i', maxI, '#38bdf8');
  // Dashed ARB target line ONLY for samples where an ARB waveform was running
  if (showTrace.v && data.some(d => d.vs !== null && d.vs !== undefined)) {
    ctx.save();
    ctx.strokeStyle = 'rgba(251,191,36,0.48)';
    ctx.lineWidth = 1.4 * dpr;
    ctx.setLineDash([4 * dpr, 4 * dpr]);
    ctx.beginPath();
    let penDown = false;
    data.forEach((d, idx) => {
      if (d.vs === null || d.vs === undefined) { penDown = false; return; }
      const x = (idx / (data.length - 1)) * W;
      const y = H - pad - (d.vs / maxV) * (H - pad * 2);
      if (!penDown) { ctx.moveTo(x, y); penDown = true; } else { ctx.lineTo(x, y); }
    });
    ctx.stroke();
    ctx.restore();
  }
  plot('v', maxV, '#fbbf24');

  if (hoverIdx >= 0 && hoverIdx < data.length) {
    const x = (hoverIdx / (data.length - 1)) * W;
    ctx.strokeStyle = 'rgba(255,255,255,0.35)';
    ctx.lineWidth = dpr;
    ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke();
  }
}

function decodeFaults(st) {
  // Verified on BSIDE I8305 0x0002: 0=OK, 0x01=OVP, 0x02=OCP, 0x04=OPP, 0x08=OTP, 0x10=SCP
  const list = [];
  if (st & 0x01) list.push('OVP (Over-Voltage)');
  if (st & 0x02) list.push('OCP (Over-Current)');
  if (st & 0x04) list.push('OPP (Over-Power)');
  if (st & 0x08) list.push('OTP (Over-Temp)');
  if (st & 0x10) list.push('SCP (Short-Circuit)');
  if ((st & ~0x1F) !== 0) list.push(`FAULT 0x${st.toString(16).toUpperCase()}`);
  return list;
}

async function poll() {
  try {
    const r = await fetch('/api/state');
    const s = await r.json();

    document.getElementById('connDot').className = 'dot' + (s.ok ? ' ok' : '');
    document.getElementById('ipBadge').textContent = s.ip;
    document.getElementById('uartLbl').textContent = `RX:GPIO${s.rx} TX:GPIO${s.tx} @ ${s.baud} (Addr ${s.addr})`;
    document.getElementById('statusHexLbl').textContent = `STAT 0x${s.st.toString(16).toUpperCase().padStart(2,'0')}`;

    vMax = s.vMax; iMax = s.iMax;
    document.getElementById('modelBadge').textContent = `I8${s.model} (${vMax.toFixed(0)}V / ${iMax.toFixed(1)}A)`;

    document.getElementById('vOut').textContent = s.vOut.toFixed(2) + ' V';
    document.getElementById('iOut').textContent = s.iOut.toFixed(3) + ' A';
    document.getElementById('pOut').textContent = s.pOut.toFixed(3) + ' W';
    document.getElementById('pPeakLbl').textContent = s.pPeak.toFixed(2) + ' W';
    psuLive = { vSet: s.vSet, iSet: s.iSet, ovp: s.ovp, ocp: s.ocp };
    document.getElementById('vSetLbl').textContent = s.vSet.toFixed(2) + ' V';
    document.getElementById('iSetLbl').textContent = s.iSet.toFixed(3) + ' A';
    document.getElementById('ovpLbl').textContent = s.ovp.toFixed(2) + ' V';
    document.getElementById('ocpLbl').textContent = s.ocp.toFixed(3) + ' A';
    document.getElementById('whVal').textContent = s.wh.toFixed(3) + ' Wh';
    document.getElementById('mahVal').innerHTML = `<strong>${s.mah.toFixed(1)} mAh</strong>`;
    document.getElementById('onTimeLbl').textContent = fmtTime(s.onSec);

    // Bars & Load resistance
    const vp = Math.min(100, (s.vOut / Math.max(0.1, vMax)) * 100);
    const ip = Math.min(100, (s.iOut / Math.max(0.01, s.iSet || iMax)) * 100);
    const pp = Math.min(100, (s.pOut / Math.max(1, vMax * iMax)) * 100);
    document.getElementById('vBar').style.width = vp.toFixed(1) + '%';
    document.getElementById('iBar').style.width = ip.toFixed(1) + '%';
    document.getElementById('pBar').style.width = pp.toFixed(1) + '%';
    document.getElementById('vPct').textContent = vp.toFixed(0) + '%';
    document.getElementById('iPct').textContent = ip.toFixed(0) + '%';
    document.getElementById('resLbl').textContent = (s.on && s.iOut > 0.005) ? `R: ${(s.vOut / s.iOut).toFixed(1)} \u03A9` : 'R: --';

    outState = s.on;
    const faults = decodeFaults(s.st);
    const faultMask = s.st;
    const outBtn = document.getElementById('outBtn');
    const isFault = faults.length > 0;
    outBtn.className = 'btn-out' + ((outState || isFault) ? ' active' : '');
    outBtn.textContent = isFault
      ? tr('outFaultBtn').replace('{F}', faults[0].split(' ')[0])
      : (outState ? tr('outOnBtn') : tr('outOffBtn'));
    // Mirror into Big Display overlay
    document.getElementById('bigV').textContent = s.vOut.toFixed(2) + ' V';
    document.getElementById('bigI').textContent = s.iOut.toFixed(3) + ' A';
    document.getElementById('bigP').textContent = s.pOut.toFixed(3) + ' W';
    document.getElementById('bigVSub').textContent = `SET ${s.vSet.toFixed(2)} V | OVP ${s.ovp.toFixed(2)} V`;
    document.getElementById('bigISub').textContent = `LIM ${s.iSet.toFixed(3)} A | OCP ${s.ocp.toFixed(3)} A`;
    const rTxt = (s.on && s.iOut > 0.005) ? `${(s.vOut / s.iOut).toFixed(1)} \u03A9` : '--';
    document.getElementById('bigPSub').textContent = `${s.wh.toFixed(3)} Wh | ${s.mah.toFixed(1)} mAh | R: ${rTxt}`;
    const bOut = document.getElementById('bigOutBtn');
    bOut.className = 'btn-out' + ((outState || isFault) ? ' active' : '');
    bOut.textContent = outBtn.textContent;

    const outBadge = document.getElementById('outBadge');
    outBadge.textContent = outState ? 'OUT ON' : (isFault ? 'TRIPPED' : 'OUT OFF');
    outBadge.className = 'badge' + (outState ? ' on' : (isFault ? ' fault' : ''));

    // Disable OVP/OCP edits & Sync TFT while output is ON (so auto TFT refresh is always safe & transparent)
    ['ovpIn', 'ocpIn', 'applyProtBtn', 'autoProtBtn'].forEach(id => {
      document.getElementById(id).disabled = outState || protBusy;
    });
    const stBtn = document.getElementById('syncTftBtn');
    const stTag = document.getElementById('tftDirtyTag');
    const tftSyncOn = (typeof s.tftSync === 'boolean') ? s.tftSync : true;
    const tftDirty = tftSyncOn && !!s.tftDirty;
    if (stBtn) {
      stBtn.style.display = tftSyncOn ? '' : 'none';
      stBtn.disabled = outState || syncBusy;
      stBtn.title = outState ? tr('protLocked') : tr('tipSyncTft');
      stBtn.classList.toggle('dirty', tftDirty && !outState && !syncBusy);
    }
    if (stTag) {
      stTag.style.display = tftSyncOn ? '' : 'none';
      stTag.classList.toggle('show', tftDirty);
    }
    document.getElementById('protLockHint').style.display = outState ? 'inline' : 'none';
    document.getElementById('knobOvpBox').classList.toggle('locked', outState || protBusy);
    document.getElementById('knobOcpBox').classList.toggle('locked', outState || protBusy);

    // Fault Banner & CV/CC Mode
    const ab = document.getElementById('alertBanner');
    const modeBadge = document.getElementById('modeBadge');

    if (faults.length > 0) {
      ab.classList.add('show');
      document.getElementById('alertTitle').textContent = tr('protTitle') + faults.join(' + ');
      document.getElementById('alertDesc').textContent = tr('protDesc').replace('{H}', '0x' + s.st.toString(16).toUpperCase().padStart(2,'0'));
      modeBadge.textContent = faults[0].split(' ')[0];
      modeBadge.className = 'badge fault';
      if (faultMask !== lastFaultMask) {
        playBeep(920, 180);
        setTimeout(() => playBeep(680, 240), 220);
        logEv('PROTECTION: ' + faults.join(', '), 'ev-err');
      }
    } else {
      ab.classList.remove('show');
      if (!outState) {
        modeBadge.textContent = 'IDLE'; modeBadge.className = 'badge';
      } else if (s.iSet > 0.01 && s.iOut >= s.iSet - 0.015) {
        modeBadge.textContent = 'CC'; modeBadge.className = 'badge cc';
      } else {
        modeBadge.textContent = 'CV'; modeBadge.className = 'badge cv';
      }
    }
    document.getElementById('bigModeBadge').textContent = modeBadge.textContent;
    document.getElementById('bigModeBadge').className = modeBadge.className;
    const bf = document.getElementById('bigFaultBadge');
    if (faults.length > 0) { bf.style.display = 'inline-block'; bf.textContent = faults.join(' + '); }
    else { bf.style.display = 'none'; }
    lastFaultMask = faultMask;

    // Auto-Cutoff checks
    if (outState && !cutTriggered) {
      if (document.getElementById('cutIChk').checked && (Date.now() - outOnStartMs > 3000)) {
        const minA = parseFloat(document.getElementById('cutIVal').value || 0) / 1000.0;
        if (s.iOut < minA) {
          cutTriggered = true;
          playBeep(660, 200);
          toast(tr('tCutI'));
          logEv(tr('tCutI'), 'ev-ok');
          setOutput(false);
        }
      }
      if (document.getElementById('cutTChk').checked && outOnStartMs > 0) {
        const maxMs = parseFloat(document.getElementById('cutTVal').value || 1) * 60000;
        if (Date.now() - outOnStartMs >= maxMs) {
          cutTriggered = true;
          playBeep(660, 200);
          toast(tr('tCutT'));
          logEv(tr('tCutT'), 'ev-ok');
          setOutput(false);
        }
      }
    }

    if (s.ok) {
      const ae = document.activeElement;
      const syncNum = (id, val, dec, k) => {
        const el = document.getElementById(id);
        const busy = (ae === el) || (k && knobs[k].dragging);
        if (!inputsInit || !busy) {
          if (el._lastPsu !== val) {
            el.value = val.toFixed(dec);
            el._lastPsu = val;
            if (k) renderKnob(k);
          }
        }
      };
      syncNum('vIn', s.vSet, 2, 'v');
      syncNum('iIn', s.iSet, 3, 'i');
      syncNum('ovpIn', s.ovp, 2, 'ovp');
      syncNum('ocpIn', s.ocp, 3, 'ocp');
      ['v','i','ovp','ocp'].forEach(k => { if (!knobs[k].dragging) renderKnob(k); });
      if (typeof s.safe12v === 'boolean') {
        document.getElementById('safeChk').checked = s.safe12v;
        document.getElementById('safeChkCfg').checked = s.safe12v;
      }
      if (typeof s.tftSync === 'boolean') {
        document.getElementById('tftSyncChk').checked = s.tftSync;
      }
      inputsInit = true;
      checkWarn();
    }

    if (s.arb) {
      document.getElementById('arbStatus').textContent = `RUN ${s.arbCyc}/${s.arbTot} (${s.arbPct}%)`;
      document.getElementById('arbBar').style.width = s.arbPct + '%';
    } else {
      document.getElementById('arbStatus').textContent = 'IDLE';
      document.getElementById('arbBar').style.width = '0%';
    }
    if (!chartPaused && s.ok) {
      hist.push({ v: s.vOut, vs: (s.arb || s.on) ? s.vSet : null, i: s.iOut, p: s.pOut });
      if (hist.length > 2000) hist.shift();
      drawChart();
    }
    if (recording && s.ok) {
      csvRows.push(`${new Date().toISOString()},${s.vOut.toFixed(2)},${s.iOut.toFixed(3)},${s.pOut.toFixed(3)},${s.vSet.toFixed(2)},${s.iSet.toFixed(3)},${s.on?1:0},0x${s.st.toString(16)},${s.wh.toFixed(4)},${s.mah.toFixed(2)}`);
      document.getElementById('recCount').textContent = csvRows.length;
    }
  } catch (e) {
    document.getElementById('connDot').className = 'dot';
  }
}

function uploadOta() {
  const file = document.getElementById('otaFile').files[0];
  if (!file) { toast('Select .bin'); return; }
  const prog = document.getElementById('otaProg');
  const msg = document.getElementById('otaMsg');
  prog.style.display = 'block'; prog.value = 0;
  msg.textContent = 'OTA...';
  const xhr = new XMLHttpRequest();
  xhr.open('POST', '/update', true);
  xhr.upload.onprogress = (e) => {
    if (e.lengthComputable) {
      const pct = Math.round((e.loaded / e.total) * 100);
      prog.value = pct; msg.textContent = `Upload: ${pct}%`;
    }
  };
  xhr.onload = () => { msg.textContent = xhr.responseText || 'OTA OK'; };
  xhr.onerror = () => { msg.textContent = 'OTA Error'; };
  const fd = new FormData();
  fd.append('update', file, file.name);
  xhr.send(fd);
}

async function saveWifi() {
  const s = encodeURIComponent(document.getElementById('ssid').value);
  const p = encodeURIComponent(document.getElementById('pass').value);
  const r = await fetch(`/api/wifi?ssid=${s}&pass=${p}`);
  toast(await r.text());
}

document.getElementById('soundLbl').textContent = soundOn ? 'ON' : 'OFF';
['v','i','ovp','ocp'].forEach(k => { bindKnob(k); renderKnob(k); }); drawArbPreview();
loadPresets();
setLang(lang);
async function pollLoop() {
  await poll();
  const isArb = document.getElementById('arbStatus') && document.getElementById('arbStatus').textContent.startsWith('RUN');
  setTimeout(pollLoop, isArb ? 220 : 500);
}
pollLoop();
</script>
</body>
</html>
)rawliteral";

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
  tftOutOfSync = true;
  arb.lastSentV = vals[0];
  arb.startMs = millis();
  arb.lastStepMs = arb.startMs;
  arb.curCycle = 1;
  arb.pct = 0;
  arb.active = true;
  server.send(200, "text/plain", "ARB_STARTED");
}

void handleArbStop() {
  bool off = (server.arg("off") == "1");
  stopArb(off);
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
      resetSavedV = psu.vSet; resetSavedI = psu.iSet; restoreViAfterReset = true;
      psu.statusReg = 0;
      pendingResetAtMs = millis() + 200;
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
    if (modbusWriteReg(slaveAddr, 0x0030, (uint16_t)lroundf(v * 100.0f))) {
      psu.vSet = v; tftOutOfSync = true;
    }
  } else if (head == "CURR?" || head == "CURRENT?") {
    snprintf(resp, sizeof(resp), "%.3f\n", psu.iSet);
    scpiClient.print(resp);
  } else if (head == "CURR" || head == "CURRENT") {
    float i = constrain(arg.toFloat(), 0.0f, psu.iMax);
    if (modbusWriteReg(slaveAddr, 0x0031, (uint16_t)lroundf(i * 1000.0f))) {
      psu.iSet = i; tftOutOfSync = true;
    }
  } else if (head == "VOLT:PROT?" || head == "VOLTAGE:PROTECTION?") {
    snprintf(resp, sizeof(resp), "%.2f\n", psu.ovp);
    scpiClient.print(resp);
  } else if (head == "VOLT:PROT" || head == "VOLTAGE:PROTECTION") {
    if (!psu.outputOn) {
      float ovp = constrain(arg.toFloat(), 0.0f, psu.vMax + 1.0f);
      if (modbusWriteReg(slaveAddr, 0x0020, (uint16_t)lroundf(ovp * 100.0f))) {
        psu.ovp = ovp;
        if (tftSyncEnabled) {
          resetSavedV = psu.vSet; resetSavedI = psu.iSet; restoreViAfterReset = true;
          pendingResetAtMs = millis() + 750;
        }
      }
    }
  } else if (head == "CURR:PROT?" || head == "CURRENT:PROTECTION?") {
    snprintf(resp, sizeof(resp), "%.3f\n", psu.ocp);
    scpiClient.print(resp);
  } else if (head == "CURR:PROT" || head == "CURRENT:PROTECTION") {
    if (!psu.outputOn) {
      float ocp = constrain(arg.toFloat(), 0.0f, psu.iMax + 0.2f);
      if (modbusWriteReg(slaveAddr, 0x0021, (uint16_t)lroundf(ocp * 1000.0f))) {
        psu.ocp = ocp;
        if (tftSyncEnabled) {
          resetSavedV = psu.vSet; resetSavedI = psu.iSet; restoreViAfterReset = true;
          pendingResetAtMs = millis() + 750;
        }
      }
    }
  } else if (head == "OUTP?" || head == "OUTPUT?" || head == "OUTP:STAT?") {
    scpiClient.print(psu.outputOn ? "1\n" : "0\n");
  } else if (head == "OUTP" || head == "OUTPUT" || head == "OUTP:STAT") {
    String a = arg; a.toUpperCase();
    uint16_t on = (a == "1" || a == "ON") ? 1 : 0;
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
  server.send(200, "application/json", j);
}

void handleSavePresets() {
  String body = server.arg("plain");
  if (body.length() < 2 || body.length() > 1400) {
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
  server.send(200, "text/plain", "OK");
}

void handleState() {
  int rxPin = swapped ? PIN_TX_DEF : PIN_RX_DEF;
  int txPin = swapped ? PIN_RX_DEF : PIN_TX_DEF;
  String ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  char buf[608];
  snprintf(buf, sizeof(buf),
    "{\"ok\":%s,\"model\":%u,\"on\":%s,\"st\":%u,"
    "\"vOut\":%.2f,\"iOut\":%.3f,\"pOut\":%.3f,\"pPeak\":%.3f,"
    "\"vSet\":%.2f,\"iSet\":%.3f,\"ovp\":%.2f,\"ocp\":%.3f,"
    "\"vMax\":%.2f,\"iMax\":%.3f,\"wh\":%.4f,\"mah\":%.2f,\"onSec\":%lu,"
    "\"rx\":%d,\"tx\":%d,\"baud\":%lu,\"addr\":%u,\"ip\":\"%s\",\"arb\":%s,\"arbPct\":%u,\"arbCyc\":%u,\"arbTot\":%u,\"safe12v\":%s,\"tftDirty\":%s,\"tftSync\":%s}",
    psu.connected ? "true" : "false", psu.model,
    psu.outputOn ? "true" : "false", psu.statusReg,
    psu.vOut, psu.iOut, psu.pOut, psu.pPeak,
    psu.vSet, psu.iSet, psu.ovp, psu.ocp,
    psu.vMax, psu.iMax, psu.energyWh, psu.chargeMah, (unsigned long)psu.onSeconds,
    rxPin, txPin, (unsigned long)currentBaud, slaveAddr, ip.c_str(), arb.active ? "true" : "false", arb.pct, arb.curCycle, arb.cycles, safe12v ? "true" : "false", tftOutOfSync ? "true" : "false", tftSyncEnabled ? "true" : "false");
  server.send(200, "application/json", buf);
}

void handleOutput() {
  uint16_t on = server.arg("on").toInt() ? 1 : 0;
  bool ok = modbusWriteReg(slaveAddr, 0x0001, on);
  if (ok) {
    psu.outputOn = (on != 0);
    if (psu.outputOn) pendingResetAtMs = 0;
    psu.lastIntegMs = millis();
  }
  server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "ERR");
}

void handleSetVI() {
  bool ok = true;
  if (server.hasArg("v") && server.hasArg("i")) {
    float v = constrain(server.arg("v").toFloat(), 0.0f, psu.vMax);
    float i = constrain(server.arg("i").toFloat(), 0.0f, psu.iMax);
    uint16_t vals[2] = { (uint16_t)lroundf(v * 100.0f), (uint16_t)lroundf(i * 1000.0f) };
    if (!modbusWriteMultiRegs(slaveAddr, 0x0030, 2, vals)) {
      ok &= modbusWriteReg(slaveAddr, 0x0030, vals[0]);
      delay(40);
      ok &= modbusWriteReg(slaveAddr, 0x0031, vals[1]);
    }
  } else {
    if (server.hasArg("v")) {
      float v = constrain(server.arg("v").toFloat(), 0.0f, psu.vMax);
      ok &= modbusWriteReg(slaveAddr, 0x0030, (uint16_t)lroundf(v * 100.0f));
    }
    if (server.hasArg("i")) {
      float i = constrain(server.arg("i").toFloat(), 0.0f, psu.iMax);
      ok &= modbusWriteReg(slaveAddr, 0x0031, (uint16_t)lroundf(i * 1000.0f));
    }
  }
  if (ok) tftOutOfSync = true;
  delay(40);
  pollPsu();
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
  return true;
}

void handleSetProt() {
  if (psu.outputOn) {
    server.send(409, "text/plain", "OUTPUT_ON");
    return;
  }
  resetSavedV = psu.vSet;
  resetSavedI = psu.iSet;
  restoreViAfterReset = true;
  // If PSU is currently in a latched protection fault (0x0002 != 0), clear it via NRST first
  // because the OEM firmware ignores or fails to commit OVP/OCP writes while faulted.
  if (psu.statusReg != 0) {
    triggerDisplayReset();
    esp_task_wdt_reset();
    delay(650);
    psu.statusReg = 0;
  }
  bool ok = true;
  float ovp = server.hasArg("ovp") ? constrain(server.arg("ovp").toFloat(), 0.0f, psu.vMax + 1.0f) : psu.ovp;
  float ocp = server.hasArg("ocp") ? constrain(server.arg("ocp").toFloat(), 0.0f, psu.iMax + 0.2f) : psu.ocp;
  uint16_t vals[2] = { (uint16_t)lroundf(ovp * 100.0f), (uint16_t)lroundf(ocp * 1000.0f) };
  if (!modbusWriteMultiRegs(slaveAddr, 0x0020, 2, vals)) {
    ok &= modbusWriteReg(slaveAddr, 0x0020, vals[0]);
    delay(45);
    ok &= modbusWriteReg(slaveAddr, 0x0021, vals[1]);
  }
  if (ok && tftSyncEnabled) {
    pendingResetAtMs = millis() + 750; // Safe margin for AT32F421 deferred Flash/EEPROM commit
  }
  server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "ERR");
}

void handleSyncTft() {
  if (psu.outputOn) {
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
  server.send(200, "text/plain", "OK");
}

void handleClearFault() {
  if (arb.active) stopArb(true);
  resetSavedV = psu.vSet;
  resetSavedI = psu.iSet;
  restoreViAfterReset = true;
  if (!modbusWriteReg(slaveAddr, 0x0001, 0)) {
    delay(45);
    modbusWriteReg(slaveAddr, 0x0001, 0);
  }
  psu.outputOn = false;
  psu.statusReg = 0;
  // Trigger NRST to clear latched 0x0002 fault, then loop() restores saved V/I setpoints
  pendingResetAtMs = millis() + 200;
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
  prefs.end();
  char b[64];
  snprintf(b, sizeof(b), "{\"safe12v\":%s,\"tftSync\":%s}", safe12v ? "true" : "false", tftSyncEnabled ? "true" : "false");
  server.send(200, "application/json", b);
}

void handleResetEnergy() {
  psu.energyWh = 0.0;
  psu.chargeMah = 0.0;
  psu.pPeak = 0.0f;
  psu.onSeconds = 0;
  server.send(200, "text/plain", "OK");
}

void handleSwap() {
  swapped = !swapped;
  applyUart();
  int rxPin = swapped ? PIN_TX_DEF : PIN_RX_DEF;
  int txPin = swapped ? PIN_RX_DEF : PIN_TX_DEF;
  server.send(200, "text/plain", "RX=GPIO" + String(rxPin) + " TX=GPIO" + String(txPin));
}

void handleRaw() {
  uint16_t reg = strtoul(server.arg("reg").c_str(), nullptr, 16);
  uint16_t val = 0;
  if (modbusReadRegs(slaveAddr, reg, 1, &val)) {
    char b[48];
    snprintf(b, sizeof(b), "0x%04X = %u (0x%04X)", reg, val, val);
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
  server.send(200, "text/plain", "Wi-Fi saved, rebooting...");
  delay(1000);
  ESP.restart();
}

void setupWiFi() {
  prefs.begin("bside", true);
  savedSsid = prefs.getString("ssid", "");
  savedPass = prefs.getString("pass", "");
  prefs.end();

  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false); // Prevent router idle disconnects / latency spikes
  WiFi.setAutoReconnect(true);
  WiFi.softAP("BSIDE-I8305", "12345678");
  if (savedSsid.length() > 0) {
    WiFi.begin(savedSsid.c_str(), savedPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) delay(250);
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
  prefs.end();
  applyUart();
  setupWiFi();

  server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/api/state", handleState);
  server.on("/api/output", handleOutput);
  server.on("/api/setvi", handleSetVI);
  server.on("/api/setprot", handleSetProt);
  server.on("/api/sync_tft", handleSyncTft);
  server.on("/api/clear_fault", handleClearFault);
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
  server.begin();
  esp_task_wdt_init(15, true);
  esp_task_wdt_add(NULL);
}

void loop() {
  esp_task_wdt_reset();
  server.handleClient();
  handleModbusTcp();
  handleScpiTcp();
  tickArb();
  if (savedSsid.length() > 0 && millis() - lastWifiCheckMs >= 15000) {
    lastWifiCheckMs = millis();
    if (WiFi.status() != WL_CONNECTED) {
      WiFi.disconnect(false);
      WiFi.begin(savedSsid.c_str(), savedPass.c_str());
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
  if (millis() - lastPollMs >= (arb.active ? 200UL : 400UL)) {
    lastPollMs = millis();
    pollPsu();
  }
}
