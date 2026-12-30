# BSIDE I8305 Wi-Fi Web UI, Virtual Front Panel & SCPI / Modbus Mod (ESP32 / ESP32-C3)

Turn a budget **BSIDE I8305** (and compatible eTOMMENS / BSIDE I8-series `TFT-Show-V1.12` / `EST-V1.18` bench power supplies sold **without** a rear USB port) into a **galvanically isolated Wi-Fi SCPI (`:5025`), Modbus TCP (`:502`), and Web UI (`:80`) programmable lab supply** with a live **Virtual Front Panel**, **reboot-free TFT sync**, **desired-vs-actual Config Watchdog**, and Web OTA updates.

> [!CAUTION]
> **HIGH-VOLTAGE & HARDWARE MODIFICATION DISCLAIMER — DO THIS ENTIRELY AT YOUR OWN RISK**
>
> Opening a mains-powered bench power supply exposes **lethal 110V/230V AC mains voltages** and primary-side bulk capacitors that can remain charged even after unplugging.
>
> This project is provided **"AS IS"**, without warranty of any kind (see [LICENSE](LICENSE)). The authors assume **zero responsibility or liability** for electric shock, personal injury, fire, voided warranties, bricked microcontrollers, or damaged power supplies / connected loads. **If you break it, you keep both pieces.**

---

## Video Walkthrough (YouTube)

[![BSIDE I8305 ESP32 Wi-Fi Mod — Video Walkthrough](docs/images/youtube_thumbnail.jpg)](https://youtu.be/onOd5oXoJfc)

Watch the full 4.5-minute hardware & firmware walkthrough on YouTube: **[https://youtu.be/onOd5oXoJfc](https://youtu.be/onOd5oXoJfc)**

---

## Live Web UI Preview

### Control Tab (Unified Live / Deferred Mode & Dual-Index Knobs)
![BSIDE I8305 ESP32 Web UI - Control](docs/images/webui_screenshot.png)

### Virtual Front Panel Tab (Live TFT Mirror & TM1650 Keypad)
![BSIDE I8305 ESP32 Web UI - Virtual Front Panel](docs/images/webui_front_panel.png)

### Live Chart & Arbitrary Waveform Generator (ARB)
![BSIDE I8305 ESP32 Web UI - Chart & ARB](docs/images/webui_chart_arb.png)

<p align="center">
  <img src="docs/images/bside_i8305_front.jpg" alt="BSIDE I8 Series Physical Front Panel" width="320">
</p>

---

## Features

- **100% Galvanically Isolated Control:** Wi-Fi removes the ground-loop risk of non-isolated USB-serial cables to your PC.
- **Zero External Dependencies & Ultra-Fast GZIP Web UI (`~32 KB`):** The Web UI (`src/web_ui.html`) is auto-compressed at build time (`scripts/gzip_ui.py` -> `src/web_ui_gz.h`, ~4x smaller) and served by a custom **6-socket non-blocking `FastWebServer`** wrapper around `WebServer` that eliminates the classic Arduino ESP32 `5000 ms` freeze caused by Chrome's empty speculative/preconnect TCP sockets. Runs in pure **`WIFI_STA`** mode when connected to your home Wi-Fi (activating the `BSIDE-I8305` SoftAP only as fallback) so single-radio AP/STA time-slicing never stalls page refreshes.
- **Bilingual Interface (`EN | IT`, English Default) & Hover Tooltips:** Instant `EN | IT` toggle saved in `localStorage`, plus bilingual tooltips on every button, knob, badge, and setting.
- **Machined Rotary Knobs (`COARSE / FINE`, Clickable Ring & Unified Live / Deferred Toggle):** Single-function-per-row 4-tab layout (`Control`, `Chart & ARB`, `Front Panel`, `Settings`) with one unified **`Live (apply immediately)` / `Deferred (click Apply)`** toggle governing all 4 setpoints (`V`, `I`, `OVP`, `OCP`). In Deferred mode, each knob displays a **dual index** (solid colored arc + white notch for `LIVE`, dashed delta arc + glowing target dot for the pending target) with a single global **`Apply`** / **`Cancel`** action.
- **TM1650 2-Wire Virtual Front Panel & Instant TFT Sync (`D21`/`D22` + `R33 = 820 Ω – 1 kΩ`):**
  - **Reboot-Free TFT Sync (Even with Output ON):** Writing `V`/`I` or `OVP`/`OCP` triggers silent virtual key pulses (`U/I` / `OVP/OCP`) so the physical BSIDE TFT redraws immediately without rebooting the MCU.
  - **Instant Fault Clear:** Clearing a latched `OVP`/`OCP` protection fault sends `0x0001 = 0` + virtual `OUT/PUT` (`0x65`) with zero MCU reset.
  - **100% Hardware-Native Physical Buttons:** Because `GPIO22` stays Hi-Z whenever no virtual key is being injected, all 12 physical front-panel buttons work natively even when the ESP32 is powered off, rebooting, or updating via OTA.
  - **Dedicated `Toggle ON/OFF` for OVP & OCP:** Uses deterministic `U/I -> OVP/OCP [x2] -> Up -> U/I` sequences (starting with `U/I` so the cursor always resets to the known `SET` screen first).
- **Virtual Front Panel Tab (Honest Telemetry Mirror):**
  - Faithful live replica of the BSIDE I8305 front panel: top-left `OFF` / `CV` / `CC` / Fault indicator, `DC` badge with per-run timer (`runSec`: freezes on `OFF`, resets to `00000s` on next `ON`), tabular sans-serif readout without slashed zeroes, `SET` / `OVP` / `OCP` red blocks, all 11 clickable front-panel keys (`1/2/3`, `MENU`, blue 4-way D-Pad, `U/I`, `OVP/OCP`, red `OUT/PUT`), decorative knurled knob, `5V/2A` USB-A graphic, power rocker, and glowing banana terminals.
  - **No Fake States:** Because the OEM Modbus protocol does **not** expose whether OVP/OCP protection is enabled (`ON`) or disabled (`OFF`), the Virtual Front Panel intentionally displays **`---`** (with an explanatory tooltip) or **`TRIP`** if a fault occurs, rather than displaying a guessed state that could contradict the physical display — use the front-panel `OVP/OCP` + arrow buttons directly if you want to inspect or toggle them.
- **ESP32-Side Desired-vs-Actual Config Watchdog (`> 2 s`):**
  - Runs directly on the ESP32 (protects the load even if the browser is closed). Continuously compares the PSU's live Modbus readings (`Vset`, `Iset`, `OVP` threshold, `OCP` threshold, and `Output` state) against the last commanded configuration.
  - If any value remains mismatched for **`> 2 s`**, the ESP32 immediately cuts DC output (`0x0001 = 0`), raises a high-visibility banner + audio alarm, and offers **`Accept PSU values`** or **`Re-apply config`**.
  - **Passive Physical-Key Sniffer (No False Alarms):** While idle, the TM1650 task passively samples one `0x4F` frame every `35 ms` (strictly Hi-Z, `< 1%` CPU). If a physical button press is detected on the front panel (`1/2/3`, `U/I`, `OVP/OCP`, `ON/OFF`, `MENU`, arrows), the watchdog automatically accepts the manual change and highlights the pressed key on the Virtual Front Panel.
  - *Honest hardware note:* The rotary encoder A/B lines connect directly to the `AT32F421` (not through the `TM1650`), so rotating the physical knob without pressing a front-panel button first cannot be distinguished from an unexpected drift; pressing `U/I` or an arrow key first immediately arms the 6-second manual-edit window.
- **High-Visibility Protection Alert Banner & Physical-Parity Output Button:** Detects `OVP`, `OCP`, `OPP`, `OTP`, and `SCP` trips directly from Modbus register `0x0002`, with pulsing red banner, optional browser audio alarm, and event log.
- **Real-Time Telemetry, Chart Display & ARB Waveform Generator:** Voltage, Current, Power, Peak Power, Live Load Resistance (`R = V/I`), `Wh` / `mAh` session integration, HiDPI Canvas multi-trace chart with hover crosshair, plus a best-effort stepped DC ARB generator (`~5 steps/s` over Modbus, capped at 20 cycles, auto-abort on fault).
- **Editable Presets (ESP32 Flash NVS) & Full-Screen "Big Display" Mode (`BIG` / `ESC`).**
- **Built-In SCPI-over-TCP Server (Port `5025`)** & **Dual-Mode Modbus TCP / RTU-over-TCP Bridge (Port `502`)** for PyVISA, LabVIEW, Home Assistant, and TestController.
- **Lab Tools:** Auto-Cutoff (minimum current cutoff for battery charging or session timer), Event Log, CSV Data Logger, Web OTA (`/update`), and Wi-Fi Manager.

---

## Compatible & Potentially Compatible Models

> [!NOTE]
> **Tested hardware:** Physically wired and verified on a **BSIDE I8305** (`EST-V1.18` power board + `TFT-Show-V1.12` display board) using a classic **ESP32 DevKit (`ESP32-D0WD-V3` / `esp32dev`)**. An `esp32c3` build target (ESP32-C3 SuperMini) is also included in `platformio.ini` as a compact alternative (untested). Other PSU models below share the same OEM platform and Modbus register map, so they are very likely compatible, but **untested** — always verify pinouts and voltages with a multimeter first!

### Same OEM Platform (eTOMMENS / Dongguan TongMen Modbus RTU)
- **BSIDE I8 Series:** `I8305` *(tested)*, `I83010` (30V/10A), `I84020` (40V/20A — note: some revisions use 10 mA current steps), `I8605` (60V/5A)
- **eTOMMENS (OEM):** `eTM-305P`, `eTM-3010P`, `eTM-605P`, `eTM-1003P`, `eTM-1520P`
- **Hanmatek:** `HM305P`, `HM310P`, `HM605P`
- **RockSeed:** `RS305P`, `RS310P`, `RS605P`
- **Rebrands:** Some programmable variants sold under **Nice-Power**, **Wanptek**, **Jesverty**, or **Kungber** using the same `EST-V1.xx` hardware.

---

## Hardware & Wiring Guide

All connections are on the **low-voltage isolated secondary side** — specifically on the back of the front display PCB (**`TFT-Show-V1.12`**). **Stay completely away from the primary 230V AC section on the `EST-V1.18` main power board.**

### Wiring Schematic Overview

![BSIDE I8305 Complete ESP32 / ESP32-C3 Wiring Schematic](docs/images/wiring_schematic.png)

### 1. `J3` UART & `E2` +5V Power (`TFT-Show-V1.12`)

![TFT-Show-V1.12 J3 UART and E2 5V Wiring](docs/images/pcb_j3_uart_and_e2_5v.jpg)

> [!NOTE]
> **Why `E2` (+5V) instead of `J3` Pin 1 (3.3V)?**
> `J3` Pin 1 is fed by a small 3.3V LDO meant only for a low-current USB-TTL chip (~20 mA) and will brown-out when the ESP32 enables Wi-Fi (~300–400 mA peaks). Tapping `+5V` from capacitor **`E2` (`470uF 10V`)** feeds the ESP32's own `5V/VIN` regulator cleanly while leaving the front-panel `5V/2A` USB charging port 100% isolated.

### 2. TM1650 2-Wire Virtual Keypad & Reboot-Free TFT Sync (`U6`, `R28`, `R33`)

The front panel keypad is scanned by a **`TM1650`** (`U6`) over a 2-wire I2C-like bus (`SCL` via `R28`, `SDA` via `R33`) connected to the `AT32F421K8T7`.

![TFT-Show-V1.12 U6 TM1650, R28 and R33 Wiring Diagram](docs/images/pcb_u6_tm1650_r28_r33.jpg)

**Wiring & Electrical Design (`R33 = 820 Ω – 1 kΩ`):**
1. Replace the stock **`R33` (`100 Ω`)** SMD resistor on `SDA` with an **`820 Ω – 1 kΩ`** (1/8 W) resistor (leaving `R28` untouched).
2. Connect just **2 signal wires** to the ESP32 (which already shares `GND` with the PSU via `J3` Pin 4):
   - **`GPIO21` (`D21`) / `C3: GPIO5`** -> `SCL` (`U6` Pin 2 / `R28`)
   - **`GPIO22` (`D22`) / `C3: GPIO6`** -> `SDA_MCU` (**the `AT32F421` side of `R33`** — verify with a multimeter in continuity mode that this pad does **NOT** beep with `U6` Pin 3!)
3. **How it works electrically (Why `R33 = 820 Ω – 1 kΩ` is the "Golden Window"):**
   The key relationship is **`~30 Ω (ESP32 GPIO) << 820 Ω (R33) << ~4.7 kΩ (on-board pull-up)`** — with `GPIO22` wired strictly on the **`AT32F421` side** of `R33`:
   - **At rest (`GPIO22` = Hi-Z `INPUT`):** `AT32F421 <-> TM1650` communicate natively in hardware across `R33`. When the `TM1650` pulls `SDA` low against a typical `4.7 kΩ – 10 kΩ` on-board pull-up, `V_OL` at `AT32F421` is `<= 0.49 V` (well below `V_IL = 0.99 V`). All 12 physical front-panel buttons work natively even when the ESP32 is **powered off, rebooting, or flashing OTA**.
   - **During a `20 ms` virtual key press (`GPIO22` = Push-Pull `OUTPUT`):** `tm1650Task` wakes in `< 5 us` via `xTaskNotifyGive`, stays Hi-Z during `START + 0x4F + ACK` (so the `TM1650` receives a valid command), and drives `GPIO22` **only during the 8 keycode response clock cycles** (synchronized to `SCL` at `240 MHz`), releasing back to Hi-Z **before `STOP`**. Because the `TM1650` is in transmit mode during those 8 clocks, it never interprets the override as a bus command — its `0 V` pull-down simply hits the `820 Ω` resistor while the ESP32 actively sources `3.3 V` into the `AT32F421` node (`V_OH = 3.18 V`). As soon as the `AT32F421` pauses polling (`>= 8 ms`) to redraw the TFT, the ESP32 switches to the `RELEASE` byte so double-taps are impossible.
   - **Why stock `100 Ω` (`01A`) is too low and `10 kΩ` is too high:** With stock `100 Ω`, forcing `HIGH` against a `TM1650` pulling `LOW` drives `~20 mA` **sinking into the `TM1650` `SDA` pin** (well above normal I2C logic sink current) while dropping `V_OH` close to the `2.31 V` `AT32F421` `V_IH` threshold. Conversely, a `10 kΩ` resistor would stop the `TM1650` from pulling `SDA` below `V_IL` during physical key presses. At **`820 Ω – 1 kΩ`**, the `TM1650` sink current is safely limited to **`~3.9 mA`** (`13 mW << 125 mW` 1/8 W rating) while maintaining clean `0.49 V` / `3.18 V` logic margins.

| Active Driver | Target Level | Electrical Action | Voltage Seen by `AT32F421` | Current in `R33` |
| :--- | :--- | :--- | :--- | :--- |
| **`TM1650`** *(ESP32 Hi-Z)* | `LOW` (`0`) | Sinks to `GND` across `R33 (820 Ω)` vs on-board pull-up | `<= 0.49 V` (clean `0`) | `< 0.7 mA` |
| **`TM1650`** *(ESP32 Hi-Z)* | `HIGH` (`1`) | High-Z -> pulled up by on-board pull-up | `3.30 V` (clean `1`) | `0 mA` |
| **`ESP32`** *(Push-Pull, `20 ms`)* | `LOW` (`0`) | Sinks directly to `GND` (`~30 Ω`) | `~0.02 V` (clean `0`) | `0 mA` |
| **`ESP32`** *(Push-Pull, `20 ms`)* | `HIGH` (`1`) | Actively sources `+3.3 V` (`~30 Ω`) against `R33` -> `TM1650` sink | **`~3.18 V` (clean `1`)** | **`~3.9 mA` (`13 mW`)** |

![TM1650 2-Wire Bus Timing & Electrical Override Diagram](docs/images/tm1650_override_timing.png)

**Verified BSIDE I8305 `TM1650` Keycode Map** (`Press = code | 0x40`, `Release = code & ~0x40`):

| Key | Hex Code | Key | Hex Code |
| :--- | :--- | :--- | :--- |
| **`U/I`** | `0x44` | **`1`** | `0x6C` |
| **`MENU`** | `0x64` | **`2`** | `0x6D` |
| **`OVP/OCP`** | `0x66` | **`3`** | `0x45` |
| **`OUT/PUT` (`ON/OFF`)** | `0x65` | **`Left` (`<`)** | `0x6E` |
| **`Up`** | `0x74` | **`Down`** | `0x75` |
| **`Right` (`>`)** | `0x76` | *(Rotary Click — unused)* | `0x46` |

> [!NOTE]
> **Enable in Settings:** After wiring `D21`/`D22` and `R33 = 820 Ω – 1 kΩ`, open **Settings** and check **"Enable TM1650 Virtual Keypad & Reboot-Free TFT Sync"** (saved in NVS Flash).

### 3. Optional Hardware Reset Wire (`U2` Pin 4 `NRST`)

The front panel MCU is an **Artery `AT32F421K8T7`** (LQFP-32). Its hardware reset pin is **Pin 4 (`NRST`)** — the 4th pin counting from the `U2` silkscreen / Pin-1 dot along the edge facing crystal `Y1`. With the `TM1650` mod enabled, `NRST` serves as an emergency **`Hard Reset MCU (NRST)`** button inside **Settings**; on installations without the `TM1650` mod, it provides TFT sync and fault clearing when Output is OFF.

![AT32F421K8T7 Pin 4 NRST Wiring](docs/images/pcb_u2_nrst_pin4.jpg)

> [!WARNING]
> **DO NOT solder to `C6` or `C8`!**
> `C6` is Pin 1 (`VDD`) 3.3V decoupling and `C8` is Pin 5 (`VDDA`) 3.3V decoupling. Always verify with an Ohm meter (power unplugged) that your solder point does **NOT** read `0 Ohm` to `J3` Pin 1 (`3.3V`).

### 4. Complete Pinout Table

| BSIDE I8305 (`TFT-Show-V1.12`) | Function | ESP32 DevKit (`esp32dev`) | ESP32-C3 SuperMini (`esp32c3`) |
| :--- | :--- | :--- | :--- |
| **`E2` (`+` pad, `470uF 10V`)** | `+5V` Power Input | `5V` / `VIN` | `5V` |
| **`J3` Pin 4** (rightmost, farthest from `D`) | `GND` | `GND` | `GND` |
| **`J3` Pin 2** (center-left) | PSU `RX` (3.3V TTL) | `GPIO16` (`TX2`) | `GPIO21` (`TX`) |
| **`J3` Pin 3** (center-right) | PSU `TX` (3.3V TTL) | `GPIO17` (`RX2`) | `GPIO20` (`RX`) |
| **`J3` Pin 1** (leftmost, closest to `D`) | `3.3V` (low current) | **Not connected** | **Not connected** |
| **`U6` Pin 2 / `R28`** *(keep stock `100 Ω`)* | `TM1650 SCL` | `GPIO21` (`D21`) | `GPIO5` |
| **`R33` MCU-side pad** *(replace `R33` with `820 Ω – 1 kΩ`)* | `TM1650 SDA_MCU` | `GPIO22` (`D22`) | `GPIO6` |
| **`U2` Pin 4** *(optional emergency reset)* | `NRST` (open-drain) | `GPIO19` (`D19`) | `GPIO4` |

---

## Architecture Overview

```mermaid
flowchart LR
    subgraph Client["User Devices (Wi-Fi — Galvanically Isolated)"]
        Browser["Browser Web UI & Virtual Front Panel\n(http://bside.local — GZIP 32KB)"]
        Scpi["PyVISA / LabVIEW / nc\n(SCPI TCP :5025)"]
        Ext["Home Assistant / TestController\n(Modbus TCP :502)"]
    end

    subgraph ESP["ESP32 / ESP32-C3 (Powered by E2 +5V)"]
        Web["FastWebServer (6-socket pool) + OTA\nSCPI :5025 + NVS + ARB + Config Watchdog"]
        TM["TM1650 Task (Core 1)\n20ms Key Injector + Passive Key Sniffer"]
        Bridge["Modbus TCP -> RTU Bridge\n+ 15s Hardware Watchdog"]
    end

    subgraph PSU["BSIDE I8305 (Isolated Secondary Side)"]
        MCU["AT32F421K8T7 MCU\n(TFT-Show-V1.12, SWD FAP=1 locked)\nHolding Registers 0x0001..0x0041"]
        KEY["U6 TM1650 Keypad IC\n(12 Physical Front Buttons)"]
        PWR["Power Stage\n(EST-V1.18)"]
    end

    Browser <-->|"HTTP / JSON (GZIP)"| Web
    Scpi <-->|"SCPI TCP :5025"| Web
    Ext <-->|"Modbus TCP :502"| Bridge
    Web <-->|"Modbus RTU (J3 UART 9600 8N1)"| MCU
    Bridge <-->|"Modbus RTU (J3 UART 9600 8N1)"| MCU
    TM <-->|"D21 SCL / D22 SDA_MCU\n(820R-1k on R33)"| MCU
    KEY <-->|"Native HW across R33"| MCU
    Web -.->|"Emergency NRST (U2 Pin 4)"| MCU
    MCU <-->|"DAC/PWM + ADC"| PWR
```

---

## Verified BSIDE I8305 Modbus RTU Register Map

Serial settings (configurable in the PSU front menu): **`9600 bps`**, **`8N1`**, **Slave Address `1`**.
Supported Modbus Function Codes: `0x03` (Read Holding Registers), `0x06` (Write Single Register), `0x10` (Write Multiple Registers).

| Register | Access | Scale | Description |
| :--- | :--- | :--- | :--- |
| `0x0001` | R/W | `0` / `1` | Output state (`0` = OFF, `1` = ON) |
| `0x0002` | R | Bitmask | Protection status: `0x00` = OK, `0x01` = OVP, `0x02` = OCP, `0x04` = OPP, `0x08` = OTP, `0x10` = SCP |
| `0x0003` | R | Raw | Model ID (`305` = I8305) |
| `0x0004` | R | ASCII | Series ID (`0x4D50` = `"MP"`) |
| `0x0005` | R | Packed | Decimal places (`0x0233` = V:2, I:3, P:3) |
| `0x0010` | R | `/ 100` | Measured Output Voltage (V) |
| `0x0011` | R | `/ 1000` | Measured Output Current (A) |
| `0x0012..0x0013` | R | `/ 1000` | Measured Output Power (32-bit MSW/LSW, W) |
| `0x0020` | R/W | `/ 100` | OVP Threshold (V) |
| `0x0021` | R/W | `/ 1000` | OCP Threshold (A) |
| `0x0022..0x0023` | R/W | `/ 1000` | OPP Over-Power Threshold (32-bit MSW/LSW, W; Modbus-only — omitted from UI) |
| `0x0030` | R/W | `/ 100` | Target Voltage Setpoint (V) |
| `0x0031` | R/W | `/ 1000` | Current Limit Setpoint (A) |
| `0x0040` | R | `/ 100` | Hardware Max Voltage (`32.00 V`) |
| `0x0041` | R | `/ 1000` | Hardware Max Current (`5.100 A`) |
| `0x9999` | R | Raw | Modbus Slave Address |

### Known OEM Firmware Boundaries & SWD Finding

- **`AT32F421K8T7` SWD Read-Protection (`FAP = 1`):** Probing the `AT32F421K8T7` SWD pins (`PA13`/`PA14`) confirmed that the factory firmware ships with Flash Access Protection (`FAP = 1`) enabled, preventing non-destructive firmware dumps or binary patching. That is why external Modbus RTU + `TM1650` 2-wire injection is the cleanest non-destructive way to achieve full remote control.
- **Why OVP / OCP Enable State Shows `---` on the Virtual Front Panel:** Registers `0x0020`/`0x0021` expose the OVP/OCP numeric thresholds, and `0x0002` reports active trips, but **no Modbus register exposes the boolean ON/OFF enable state of OVP or OCP**. With the `TM1650` mod you can remotely toggle OVP and OCP ON/OFF (`U/I -> OVP/OCP [x2] -> Up -> U/I`), while the Virtual Front Panel honestly renders `---` (or `TRIP` on fault) with a tooltip rather than guessing a state that could diverge from the physical screen.
- **Open Front-Panel Menu Corner Case:** Because Modbus does not report whether the physical `MENU` screen is currently open, automated `TM1650` key sequences (`U/I`, `OVP/OCP` refresh/toggle) assume the PSU is on its normal operating screen. Always close `MENU` on the physical/virtual keypad when finished.
- **Physical Rotary Encoder vs. Config Watchdog:** The `TM1650` passive sniffer detects every press of the 12 physical buttons (`1/2/3`, `U/I`, `OVP/OCP`, `ON/OFF`, `MENU`, arrows) and immediately resyncs the Config Watchdog for 6 seconds. Pure rotary encoder turns without pressing any button first go directly to `AT32F421` GPIOs and are invisible on the `TM1650` bus.

---

## Build, Flash & OTA Updates

### Option 1: Precompiled Binaries (Recommended — No Build Tools Needed)

Download the precompiled `.bin` files built directly from source on the **[Releases](https://github.com/maunope/bside-i8305-esp32-webui/releases/latest)** page:

| Target Board | First-Time USB Flash (`0x0`) | Web OTA Update (`/update`) |
| :--- | :--- | :--- |
| **ESP32 DevKit** (`esp32dev`) | `bside-i8305-esp32dev-factory.bin` | `bside-i8305-esp32dev-ota.bin` |
| **ESP32-C3 SuperMini** (`esp32c3`) | `bside-i8305-esp32c3-factory.bin` | `bside-i8305-esp32c3-ota.bin` |

**First-Time USB Flash (ESP32 disconnected from PSU!):**
- **From Browser (Chrome / Edge, zero install):** Open [Espressif esptool-js](https://espressif.github.io/esptool-js/), click **Connect**, set Flash Address to **`0x0`**, choose the `*-factory.bin` matching your board, and click **Program**.
- **From Terminal (`esptool`):**
  ```bash
  # Classic ESP32 DevKit
  esptool.py --chip esp32 write_flash 0x0 bside-i8305-esp32dev-factory.bin

  # ESP32-C3 SuperMini
  esptool.py --chip esp32c3 write_flash 0x0 bside-i8305-esp32c3-factory.bin
  ```

### Option 2: Build from Source (PlatformIO)

Built with **PlatformIO** (Arduino framework, zero external library dependencies). `scripts/gzip_ui.py` automatically compresses `src/web_ui.html` into `src/web_ui_gz.h` before every build, and `scripts/merge_bin.py` generates a merged `firmware-factory.bin` alongside the OTA `firmware.bin`.

```bash
# Classic ESP32 DevKit (ESP32 disconnected from PSU!)
pio run -e esp32dev -t upload

# ESP32-C3 SuperMini (ESP32 disconnected from PSU!)
pio run -e esp32c3 -t upload
```

### Initial Wi-Fi Setup
1. Power on the BSIDE I8305 with the ESP32 wired inside.
2. Connect to the fallback Wi-Fi Access Point **`BSIDE-I8305`** (password **`12345678`**).
3. Open **`http://192.168.4.1`**, go to **Settings**, enter your 2.4 GHz Wi-Fi credentials, and click **Save & Reboot**.
4. Once connected to your home Wi-Fi, the ESP32 runs in pure `WIFI_STA` mode (disabling the fallback SoftAP) and is accessible at **`http://bside.local`** (or its DHCP IP).

### Future Firmware Updates via OTA (No USB Needed)
- **From Browser:** Open **Settings -> OTA Firmware Update (.bin)** and upload `bside-i8305-<env>-ota.bin` (from [Releases](https://github.com/maunope/bside-i8305-esp32-webui/releases/latest)) or `.pio/build/<env>/firmware.bin`.
- **From Terminal:**
  ```bash
  pio run -e esp32dev
  curl -F "firmware=@.pio/build/esp32dev/firmware.bin" http://bside.local/update
  ```

---

## HTTP REST API (Automation / Scripting)

| Endpoint | Description |
| :--- | :--- |
| `GET /api/state` | Live JSON telemetry (`vOut`, `iOut`, `pOut`, `vSet`, `iSet`, `ovp`, `ocp`, `on`, `st`, `wh`, `mah`, `onSec`, `runSec`, `arb`, `tmKey`, `wdOn`, `wdTrip`, `wdMsg`, `physKey`) |
| `GET /api/output?on=1` | Enable (`1`) or disable (`0`) DC output |
| `GET /api/setvi?v=12.00&i=1.500` | Set target voltage (V) and current limit (A); auto-refreshes TFT via `TM1650` when enabled |
| `GET /api/setprot?ovp=13.50&ocp=2.000` | Set OVP/OCP thresholds (reboot-free via `TM1650` even with output ON; uses `NRST` with output OFF if `TM1650` is disabled) |
| `GET /api/key?code=XX&ms=20` | Inject a virtual `TM1650` front-panel button press (hex code from table above; returns `409 BUSY` if another press is active) |
| `GET /api/prot_toggle?which=ovp\|ocp` | Toggle OVP or OCP ON/OFF via `TM1650` (`U/I -> OVP/OCP [x2] -> Up -> U/I`) |
| `GET /api/clear_fault` | Clear latched `OVP`/`OCP` fault (reboot-free via `0x0001=0` + `TM1650 0x65` when enabled; `NRST` fallback otherwise) |
| `GET /api/wd_clear?action=accept\|reapply` | Clear Config Watchdog trip by accepting current PSU values or re-applying desired config |
| `GET /api/hard_reset` | Emergency hardware `NRST` reboot of `AT32F421` (requires output OFF) |
| `GET /api/sync_tft` | Manual TFT sync (instant `TM1650` refresh when enabled, or `NRST` with output OFF) |
| `GET /api/reset_energy` | Reset session `Wh`, `mAh`, peak power, and ON timer |
| `GET /api/presets` / `POST /api/presets` | Read or save the 9 customizable presets in ESP32 NVS flash |
| `GET /api/prefs?safe12v=0\|1&tftsync=0\|1&tmkey=0\|1&wd=0\|1` | Persist `>12V` guard, `TFT Sync`, `TM1650` mod, and Config Watchdog in ESP32 NVS flash |
| `POST /update` | Multipart `.bin` firmware upload (Web OTA) |

---

## SCPI-over-TCP Interface (Port `5025` — PyVISA / LabVIEW / `nc`)

Standard **IEEE-488.2 SCPI** on TCP port **`5025`** (supports semicolon-separated compound commands like `VOLT 5.0; CURR 1.0; OUTP ON`, automatically updates the Config Watchdog and triggers reboot-free `TM1650` TFT redraws when enabled):

```python
import pyvisa
rm = pyvisa.ResourceManager("@py")
psu = rm.open_resource("TCPIP0::bside.local::5025::SOCKET", read_termination="\n", write_termination="\n")
print(psu.query("*IDN?"))          # BSIDE,I8305,ESP32-SCPI,1.0
psu.write("VOLT 5.0; CURR 1.0")
psu.write("OUTP ON")
print(psu.query("MEAS:VOLT?"), psu.query("MEAS:CURR?"), psu.query("MEAS:POW?"))
psu.write("OUTP OFF")
```

Supported SCPI commands: `*IDN?`, `*OPC?`, `*CLS`, `*RST`, `VOLT <v>` / `VOLT?`, `CURR <i>` / `CURR?`, `VOLT:PROT <v>` / `VOLT:PROT?`, `CURR:PROT <i>` / `CURR:PROT?`, `OUTP ON|OFF|1|0` / `OUTP?`, `MEAS:VOLT?`, `MEAS:CURR?`, `MEAS:POW?`, `STAT:QUES?`, `SYST:ERR?`.

---

## Home Assistant / TestController (Dual-Mode Modbus Bridge on Port `502`)

Port **`502`** bridges directly to the PSU's internal Modbus RTU UART in parallel with the Web UI and **automatically detects both**:
- **Standard Modbus TCP** (6-byte MBAP header — Home Assistant, `mbpoll`, `pymodbus`);
- **Raw Modbus RTU-over-TCP** (used by **TestController**'s `BSide I8.txt` driver when adding `#port 502`).

---

## References & Hardware / Firmware Context

- **OEM Hardware Family:** **Dongguan TongMen / eTOMMENS** (`eTM-xxxxP`) programmable bench supply platform (`EST-V1.18` power board + `TFT-Show-V1.12` display board + **Artery `AT32F421K8T7`** MCU + **`TM1650`** front-panel keypad controller).
- **TestController & Flash2b's Device Definitions (`BSide I8.txt`):** [lygte-info.dk — TestController](https://lygte-info.dk/project/TestControllerIntro%20UK.html) and [EEVblog TestController Thread](https://www.eevblog.com/forum/testgear/program-that-can-log-from-many-multimeters/).
- **sigrok / libsigrok Protocol Wiki:** [Hanmatek HM305P / eTOMMENS Modbus RTU Protocol](https://sigrok.org/wiki/Hanmatek_HM305P).
- **ESP32 Toolchain & Core:** [PlatformIO](https://platformio.org/) + [espressif/arduino-esp32](https://github.com/espressif/arduino-esp32) (zero external libraries required).

---

## License

Released under the **MIT License** — see [LICENSE](LICENSE) for full terms and disclaimer.
