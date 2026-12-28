# BSIDE I8305 Wi-Fi Web UI & SCPI / Modbus Mod (ESP32 / ESP32-C3)

Turn a budget **BSIDE I8305** (and compatible eTOMMENS / BSIDE I8-series `TFT-Show-V1.12` / `EST-V1.18` bench power supplies sold **without** a rear USB port) into a **galvanically isolated Wi-Fi SCPI (`:5025`), Modbus TCP (`:502`), and Web UI (`:80`) programmable lab supply** with Web OTA updates.

> [!CAUTION]
> **HIGH-VOLTAGE & HARDWARE MODIFICATION DISCLAIMER — DO THIS ENTIRELY AT YOUR OWN RISK**
>
> Opening a mains-powered bench power supply exposes **lethal 110V/230V AC mains voltages** and primary-side bulk capacitors that can remain charged even after unplugging.
>
> This project is provided **"AS IS"**, without warranty of any kind (see [LICENSE](LICENSE)). The authors assume **zero responsibility or liability** for electric shock, personal injury, fire, voided warranties, bricked microcontrollers, or damaged power supplies / connected loads. **If you break it, you keep both pieces.**

---

## Live Web UI Preview

![BSIDE I8305 ESP32 Web UI - Control](docs/images/webui_screenshot.png)

![BSIDE I8305 ESP32 Web UI - Chart & ARB](docs/images/webui_chart_arb.png)

<p align="center">
  <img src="docs/images/bside_i8305_front.jpg" alt="BSIDE I8 Series Front Panel" width="320">
</p>

---

## Features

- **100% Galvanically Isolated Control:** Wi-Fi removes the ground-loop risk of non-isolated USB-serial cables to your PC.
- **Zero External Dependencies:** Single-file self-contained Web UI served directly from ESP32 flash (works completely offline at `http://bside.local` via mDNS or IP).
- **Bilingual Interface (`EN | IT`, English Default) & Hover Tooltips:** Defaults to **English (`EN`)** with an instant `EN | IT` header toggle saved in browser `localStorage`, plus bilingual tooltips on every button, knob, badge, and setting.
- **Machined Rotary Knobs (`COARSE / FINE`, Clickable Ring & Dual Live/Target Index):** Touch, mouse drag, scroll-wheel, and **direct click/scrub on the outer ring** for all 4 setpoints (Voltage, Current, OVP, OCP) in a clean single-function-per-row 3-tab layout (`Control`, `Chart & ARB`, `Settings`). When staging an edit before applying (with `Live` unchecked or while editing OVP/OCP), each knob displays a **dual index**: solid colored arc + white notch for the value currently active on the PSU (`LIVE`), and dashed delta arc + glowing target dot for the pending value.
- **Safety-First Apply UX & Persistent `>12V` Preference:** `Apply V / I` disables automatically in Live mode; any unapplied edit (including clicking a preset with `Live` OFF) stages the target on the dual-index knobs with a pulsing `UNAPPLIED` badge + glowing `Apply` + `Cancel` revert buttons, and enabling Output prompts *"Apply now?"* so you never turn on with stale limits. The `>12V` confirmation prompt can be toggled in **Settings** and is persisted in ESP32 NVS flash (`/api/prefs`).
- **High-Visibility Protection Alert Banner & Physical-Parity Output Button:** Detects `OVP`, `OCP`, `OPP`, `OTP`, and `SCP` trips directly from Modbus register `0x0002`, with pulsing red banner, optional browser audio alarm, and event log. Just like the physical front panel, the main `OUTPUT` button stays red/tripped while a fault is active — clicking it (or **Turn Off / Clear Alarm**) clears the latched fault remotely.
- **Automatic TFT Display Sync, `TFT OUT OF SYNC` Indicator & Remote Fault Reset (`NRST` Hardware Fix):** Works around two OEM `TFT-Show-V1.12` firmware limitations: (1) writing `V`/`I` (`0x0030`–`0x0031`) or `OCP` (`0x0021`) over Modbus updates the active regulation immediately without redrawing the TFT `SET` boxes (and `0x0030`–`0x0031` writes stay in RAM only — which conveniently protects EEPROM endurance during Live knob turning and ARB!), and (2) latched protection trips (`OVP`/`OCP`/`OPP`/`OTP`/`SCP` in `0x0002`) cannot be cleared over Modbus alone. Whenever `V`/`I` is changed remotely, the Web UI shows a **`TFT OUT OF SYNC`** badge and highlights **`Sync TFT`** (available with Output OFF): clicking it re-writes `0x0020`–`0x0021` (which flushes the entire setpoint struct including `V`/`I` to EEPROM), waits `750 ms`, and triggers an `80 ms` open-drain `NRST` pulse on `AT32F421` Pin 4 so the TFT redraws all updated values cleanly. Applying OVP/OCP or clearing a latched fault triggers the same `NRST` sync automatically.
- **Real-Time Telemetry & Chart Display:** Voltage, Current, Power, Peak Power, Live Load Resistance (`R = V/I`), `Wh` / `mAh` session integration, HiDPI Canvas multi-trace chart with hover crosshair.
- **ESP32-Native Arbitrary Waveform Generator (`ARB` — Best-Effort Bonus Feature):** Linear Ramp, Triangle, Sine, Square/Pulse, and 12V Car Cranking profiles with multi-cycle stepped SVG preview, 1-click presets (`Sweep`, `Brownout`, `Crank`), automatic abort on OVP/OCP trip, pre-ARB setpoint restore, and a finite cycle cap (max 20 cycles) to protect internal Flash endurance.
  - *Realistic hardware note:* The BSIDE I8305 is a single-quadrant switching bench PSU with large output bulk capacitors (`C19`/`C20`) and a `9600 bps` Modbus interface (~5 steps/s). It is **not** a function generator — especially with no load attached, falling voltage edges lag significantly due to capacitor bleeder discharge. Treat `ARB` as a convenient tool for slow ramps, power-up sweeps, and rough brownout tests rather than precision waveform synthesis.
- **Editable Presets (ESP32 Flash NVS):** 9 quick-recall presets customizable directly from the Web UI (label, voltage, current) and persisted in ESP32 NVS flash across all devices.
- **Full-Screen "Big Display" Mode:** High-contrast OLED readout mode (`BIG` button / `ESC` to close) for using a spare phone or tablet as a giant benchtop display.
- **Built-In SCPI-over-TCP Server (Port `5025`):** Standard IEEE-488.2 SCPI interface (`*IDN?`, `VOLT`, `CURR`, `VOLT:PROT`, `CURR:PROT`, `OUTP`, `MEAS:VOLT?`, `MEAS:CURR?`, `MEAS:POW?`, `*CLS`, `*RST`, compound `;` commands) — works out of the box with **PyVISA**, **NI-VISA**, **LabVIEW**, **MATLAB**, or plain `nc bside.local 5025`.
- **Built-In Modbus TCP Bridge (Port `502`):** Transparent Modbus TCP <-> RTU gateway running in parallel with the Web UI — connect **TestController**, **Home Assistant**, or Python (`pymodbus`) directly to `bside.local:502` (Slave ID `1`).
- **Lab Tools:** Auto-Cutoff (minimum current cutoff for Li-Ion charging or session timer), Event Log, and CSV Data Logger.
- **Web OTA Updates (`/update`) & Wi-Fi Manager:** Flash future firmware updates over Wi-Fi without ever reopening the enclosure; automatic fallback to Access Point `BSIDE-I8305` (password `12345678`, `http://192.168.4.1`).

---

## Compatible & Potentially Compatible Models

> [!NOTE]
> **Tested hardware:** Physically wired and verified on a **BSIDE I8305** (`EST-V1.18` power board + `TFT-Show-V1.12` display board) using a classic **ESP32 DevKit (`ESP32-D0WD-V3` / `esp32dev`)**. An `esp32c3` build target (ESP32-C3 SuperMini) is also included in `platformio.ini` as a compact alternative (untested). Other PSU models below share the same OEM platform and Modbus register map, so they are very likely compatible, but **untested** — always verify pinouts and voltages with a multimeter first!

### Same OEM Platform (eTOMMENS / Dongguan TongMen Modbus RTU)
- **BSIDE I8 Series:** `I8305` *(tested)*, `I83010` (30V/10A), `I84020` (40V/20A — note: some revisions use 10 mA current steps), `I8605` (60V/5A)
- **eTOMMENS (OEM):** `eTM-305P`, `eTM-3010P`, `eTM-605P`, `eTM-1003P`, `eTM-1520P`
- **Hanmatek:** `HM305P`, `HM310P`, `HM605P`
- **RockSeed:** `RS305P`, `RS310P`, `RS605P`
- **Rebrands:** Some programmable variants sold under **Nice-Power**, **Wanptek**, **Jesverty**, or **Kungber** that use the same `EST-V1.xx` hardware.

### How to Check If Your Power Supply Can Be Modded
1. **Menu check (no disassembly):** Open the PSU settings menu and check for **`Address`** (or `Addr`) and **`Baud`** options. If they exist, the stock firmware almost certainly has the Modbus RTU stack active even without a physical USB port.
2. **PCB check (unplugged, capacitors discharged):** Open the enclosure and look for a 4-pin unpopulated/unused UART header (`J3` on `TFT-Show-V1.xx` front boards, or `COM` on `EST-V1.xx` mainboards).
3. **Multimeter check before connecting ESP32:**
   - Find `GND` in continuity mode (power unplugged).
   - Measure idle DC voltages on the other 3 pins (power ON, output OFF): UART `TX`/`RX` should idle at **`3.3V`** (if `5V`, use a logic level shifter or resistive divider on ESP32 `RX`).
   - Do **not** power the ESP32 from the low-current `3.3V` pin on `J3`; locate a dedicated **`+5V`** rail on the isolated secondary side (e.g., `E2` `470uF 10V`).
   - *(Optional `NRST` auto-sync)*: only needed on `TFT-Show` boards that suffer from the OCP redraw bug; verify the MCU part number and confirm with an Ohm meter (power OFF) that your target pin is **not** `0 Ohm` to `3.3V`.

---

## Hardware & Wiring Guide

All connections are on the **low-voltage isolated secondary side** — specifically on the back of the front display PCB (**`TFT-Show-V1.12`**). **Stay completely away from the primary 230V AC section on the `EST-V1.18` main power board.**

### 1. Front Display PCB (`TFT-Show-V1.12`): `J3` UART & `E2` 5V Power

![TFT-Show-V1.12 J3 UART and E2 5V Wiring](docs/images/pcb_j3_uart_and_e2_5v.jpg)

> [!NOTE]
> **Why `E2` (+5V) instead of `J3` Pin 1 (3.3V)?**
> `J3` Pin 1 is fed by a small 3.3V LDO meant only for a low-current USB-TTL chip (~20 mA) and will brown-out when the ESP32 enables Wi-Fi (~300–400 mA peaks). Tapping `+5V` from capacitor **`E2` (`470uF 10V`)** feeds the ESP32's own `5V/VIN` regulator cleanly while leaving the front-panel `5V/2A` USB charging port 100% isolated.

### 2. Optional TFT Auto-Refresh Wire (`U2` Pin 4 `NRST`)

The front panel MCU is an **Artery `AT32F421K8T7`** (LQFP-32). Its hardware reset pin is **Pin 4 (`NRST`)** — the 4th pin counting from the `U2` silkscreen / Pin-1 dot along the edge facing crystal `Y1` (its trace runs straight into the small round via just above `C8`).

![AT32F421K8T7 Pin 4 NRST Wiring](docs/images/pcb_u2_nrst_pin4.jpg)

> [!WARNING]
> **DO NOT solder to `C6` or `C8`!**
> `C6` is the Pin 1 (`VDD`) 3.3V decoupling capacitor and `C8` is the Pin 5 (`VDDA`) 3.3V decoupling capacitor. Always verify with a multimeter in Ohms (power unplugged) that your solder point does **NOT** read `0 Ohm` to `J3` Pin 1 (`3.3V`).

### 3. Complete Pinout Table

| BSIDE I8305 (`TFT-Show-V1.12`) | Function | ESP32 DevKit (`esp32dev`) | ESP32-C3 SuperMini (`esp32c3`) |
| :--- | :--- | :--- | :--- |
| **`E2` (`+` pad, `470uF 10V`)** | `+5V` Power Input | `5V` / `VIN` | `5V` |
| **`J3` Pin 4** (rightmost, farthest from `D`) | `GND` | `GND` | `GND` |
| **`J3` Pin 2** (center-left) | PSU `RX` (3.3V TTL) | `GPIO16` (`TX2`) | `GPIO21` (`TX`) |
| **`J3` Pin 3** (center-right) | PSU `TX` (3.3V TTL) | `GPIO17` (`RX2`) | `GPIO20` (`RX`) |
| **`J3` Pin 1** (leftmost, closest to `D`) | `3.3V` (low current) | **Not connected** | **Not connected** |
| **`U2` Pin 4** (4th leg from `U2` label) | `NRST` (auto TFT sync) | `GPIO19` | `GPIO4` |

---

## How It Works (Architecture & Modbus Registers Explained)

```mermaid
flowchart LR
    subgraph Client["User Devices (Wi-Fi — Galvanically Isolated)"]
        Browser["Browser Web UI\n(http://bside.local)"]
        Scpi["PyVISA / LabVIEW / nc\n(SCPI TCP :5025)"]
        Ext["Home Assistant / TestController\n(Modbus TCP :502)"]
    end

    subgraph ESP["ESP32 / ESP32-C3 (Powered by E2 +5V)"]
        Web["HTTP Server + Web OTA\nSCPI :5025 + NVS + ARB"]
        Bridge["Modbus TCP -> RTU Bridge\n+ 15s Hardware Watchdog"]
    end

    subgraph PSU["BSIDE I8305 (Isolated Secondary Side)"]
        MCU["AT32F421K8T7 MCU\n(TFT-Show-V1.12)\nHolding Registers 0x0001..0x0041"]
        PWR["Power Stage\n(EST-V1.18)"]
    end

    Browser <-->|"HTTP / JSON"| Web
    Scpi <-->|"SCPI TCP :5025"| Web
    Ext <-->|"Modbus TCP :502"| Bridge
    Web <-->|"Modbus RTU (J3 UART 9600 8N1)"| MCU
    Bridge <-->|"Modbus RTU (J3 UART 9600 8N1)"| MCU
    Web -.->|"80ms NRST pulse (U2 Pin 4)\nafter OVP/OCP write (OUT OFF)"| MCU
    MCU <-->|"DAC/PWM + ADC"| PWR
```

### What Are "Modbus Registers"?

Even on BSIDE I8305 units sold **without** a rear USB port, the stock firmware on the front-panel microcontroller (`AT32F421K8T7`) still runs an active **Modbus RTU** slave on internal header `J3`.

You can think of Modbus **Holding Registers** as a tiny **shared table of 16-bit integer cells** inside the power supply's MCU, each identified by a hexadecimal address:
- **Reading a register (Function Code `0x03`)** asks the PSU for a live measurement or setting (e.g., `0x0010` = real voltage measured by the internal ADC at the output terminals).
- **Writing a register (Function Code `0x06` single / `0x10` multiple)** changes a setpoint or state (e.g., `0x0030` = target voltage, `0x0001` = Output ON/OFF).
- **Fixed-point scaling:** Modbus registers are 16-bit unsigned integers (`0..65535`), so decimal values are scaled by `100` (voltage: `12.34 V` = `1234`) or `1000` (current/power: `1.500 A` = `1500`).

**Concrete Example — Setting Target Voltage to `5.00 V` (`500` = `0x01F4`):**

```text
ESP32 -> PSU (J3 Pin 2):  01  06  00 30  01 F4  89 DD
                          │   │   │      │      └── CRC-16 checksum (Modbus)
                          │   │   │      └───────── Value: 0x01F4 = 500 (5.00 V)
                          │   │   └──────────────── Register: 0x0030 (Target Voltage)
                          │   └──────────────────── Function Code: 0x06 (Write Single Register)
                          └──────────────────────── Slave Address: 1
```

The PSU verifies the CRC-16 checksum, updates its internal DAC/regulator to `5.00 V`, schedules a deferred Flash/EEPROM commit (~500 ms), and echoes the frame back as confirmation.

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
| `0x0022..0x0023` | R/W | `/ 1000` | OPP Over-Power Threshold (32-bit MSW/LSW, W; Modbus-only — intentionally omitted from the Web UI because it cannot be viewed or cleared from the physical front panel) |
| `0x0030` | R/W | `/ 100` | Target Voltage Setpoint (V) |
| `0x0031` | R/W | `/ 1000` | Current Limit Setpoint (A) |
| `0x0040` | R | `/ 100` | Hardware Max Voltage (`32.00 V`) |
| `0x0041` | R | `/ 1000` | Hardware Max Current (`5.100 A`) |
| `0x9999` | R | Raw | Modbus Slave Address |

### Known Limitations (OEM Firmware Boundary)

This mod does **not** replace the power supply's stock closed-source microcontroller firmware — the ESP32 acts as an external **Modbus RTU master** talking to the stock firmware over `J3`. Because of that boundary, we can **only** read and write the registers the OEM firmware explicitly exposes over serial.

These limitations are independently documented in **Flash2b**'s official [TestController](https://lygte-info.dk/project/TestControllerIntro%20UK.html) device definitions (`Devices/BSide I8.txt` vs. `Devices/eTommens eTM-P.txt` and `Devices/eTommens eTM-MP.txt` — see the [EEVblog TestController thread](https://www.eevblog.com/forum/testgear/program-that-can-log-from-many-multimeters/)):

- **Common to the whole eTOMMENS / BSIDE / Hanmatek / RockSeed Modbus family:**
  - **Hardware Memory Buttons (`1`, `2`, `3`):** Stored internally in the PSU and not readable/writable via Modbus. The 9 editable presets in this Web UI are stored independently in the ESP32's NVS flash.
  - **OVP / OCP Enable/Disable Toggles & Keypad Lock:** While OVP (`0x0020`) and OCP (`0x0021`) numeric thresholds can be read/written over Modbus (and trips are reported via `0x0002`), turning OVP/OCP protection ON/OFF and toggling front-panel Lock are only controllable via the physical front-panel buttons. **Important:** remote Modbus / SCPI / Web UI commands **bypass the front-panel keypad Lock** (no Local Lockout).
  - **OPP (`0x0022`–`0x0023`):** Supported over Modbus only, not visible or resettable from the front panel (intentionally omitted from the Web UI to avoid hidden states).
- **Specific to BSIDE I8 color-TFT models (`TFT-Show-V1.12`, firmware `20180611`) — NOT present on 7-segment LED models (`eTM-xxxxP`, `HM305P`, `RS305P`):**
  - **TFT `SET` Boxes Do Not Auto-Redraw on Remote Writes:** Writing `V`/`I` (`0x0030`–`0x0031`) or `OVP`/`OCP` (`0x0020`–`0x0021`) updates the active regulation immediately, but the OEM TFT firmware does not redraw the small `SET` boxes until you press a physical key or reboot the MCU.
  - **Latched Protection Trips Cannot Be Cleared via Modbus:** Once `OVP`/`OCP`/`OPP`/`OTP`/`SCP` trips (`0x0002 != 0`), the flag stays latched even after lowering voltage or writing `0x0001 = 0`.
  - **Optional Workaround Included (Default `ON`):** Both TFT-specific quirks are solved by our optional `U2` Pin 4 (`NRST`) wire + **`TFT OUT OF SYNC`** badge + **`Sync TFT`** button. If you install this mod on a **7-segment LED model** (`HM305P`, `eTM-305P`, `RS305P`) whose display refreshes natively, simply uncheck **"Enable TFT out-of-sync indicator & NRST sync"** in **Settings** (persisted in ESP32 NVS flash).

---

## Build, Flash & OTA Updates

Built with **PlatformIO** (Arduino framework, zero external library dependencies).

### First-Time USB Flash (ESP32 disconnected from PSU!)

```bash
# Classic ESP32 DevKit
pio run -e esp32dev -t upload

# ESP32-C3 SuperMini
pio run -e esp32c3 -t upload
```

### Initial Wi-Fi Setup
1. Power on the BSIDE I8305 with the ESP32 wired inside.
2. Connect to the Wi-Fi Access Point **`BSIDE-I8305`** (password **`12345678`**).
3. Open **`http://192.168.4.1`**, expand **System, Wi-Fi, OTA & Modbus Debug**, enter your 2.4 GHz Wi-Fi credentials, and click **Save & Reboot**.
4. Access the Web UI at **`http://bside.local`** (or its DHCP IP).

### Future Firmware Updates via OTA (No USB Needed)
- **From Browser:** Open **System -> OTA Firmware Update (.bin)** and upload `.pio/build/<env>/firmware.bin`.
- **From Terminal:**
  ```bash
  pio run -e esp32dev
  curl -F "update=@.pio/build/esp32dev/firmware.bin" http://bside.local/update
  ```

---

## HTTP REST API (Automation / Scripting)

The ESP32 exposes a simple local HTTP API so you can automate your bench supply from Python, shell scripts, or Home Assistant:

| Endpoint | Description |
| :--- | :--- |
| `GET /api/state` | Live JSON telemetry (`vOut`, `iOut`, `pOut`, `vSet`, `iSet`, `ovp`, `ocp`, `on`, `st`, `wh`, `mah`, `arb`) |
| `GET /api/output?on=1` | Enable (`1`) or disable (`0`) DC output |
| `GET /api/setvi?v=12.00&i=1.500` | Set target voltage (V) and current limit (A) |
| `GET /api/setprot?ovp=13.50&ocp=2.000` | Set OVP/OCP (requires output OFF; triggers automatic 750 ms deferred `NRST` TFT sync) |
| `GET /api/sync_tft` | Trigger a 750 ms deferred `NRST` pulse (requires output OFF) so the TFT redraws updated `V`/`I`/`OVP`/`OCP` boxes |
| `GET /api/clear_fault` | Force output OFF and trigger a 500 ms deferred `NRST` pulse to clear latched `OVP`/`OCP` faults remotely |
| `GET /api/reset_energy` | Reset session `Wh`, `mAh`, peak power, and ON timer |
| `GET /api/presets` / `POST /api/presets` | Read or save the 9 customizable presets in ESP32 NVS flash |
| `GET /api/prefs?safe12v=0\|1&tftsync=0\|1` | Toggle `>12V` confirmation prompt and `TFT Sync / NRST` workaround (persisted in ESP32 NVS flash) |
| `POST /update` | Multipart `.bin` firmware upload (Web OTA) |

---

## SCPI-over-TCP Interface (Port `5025` — PyVISA / LabVIEW / `nc`)

The ESP32 translates standard **IEEE-488.2 SCPI** commands on TCP port **`5025`** directly into internal Modbus RTU transactions (supporting semicolon-separated compound commands like `VOLT 5.0; CURR 1.0; OUTP ON`):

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

Or straight from any shell (no drivers or Python required):

```bash
# Query identification & live measurements
printf '*IDN?\nOUTP?\nMEAS:VOLT?\nMEAS:CURR?\nMEAS:POW?\n' | nc -w 2 bside.local 5025

# Compound write + readback (semicolon-separated SCPI)
printf 'VOLT 5.00; CURR 1.000; VOLT?; CURR?\n' | nc -w 2 bside.local 5025

# Enable / disable output
printf 'OUTP ON\n' | nc -w 2 bside.local 5025
printf 'OUTP OFF\n' | nc -w 2 bside.local 5025
```

Supported SCPI commands: `*IDN?`, `*OPC?`, `*CLS`, `*RST`, `VOLT <v>` / `VOLT?`, `CURR <i>` / `CURR?`, `VOLT:PROT <v>` / `VOLT:PROT?`, `CURR:PROT <i>` / `CURR:PROT?`, `OUTP ON|OFF|1|0` / `OUTP?`, `MEAS:VOLT?`, `MEAS:CURR?`, `MEAS:POW?`, `STAT:QUES?`, `SYST:ERR?`.

---

## Home Assistant / TestController (Dual-Mode Modbus Bridge on Port `502`)

The ESP32 bridges port **`502`** directly to the PSU's internal Modbus RTU UART in parallel with the Web UI and **automatically detects both**:
- **Standard Modbus TCP** (6-byte MBAP header — Home Assistant, `mbpoll`, `pymodbus`);
- **Raw Modbus RTU-over-TCP** (used by **TestController**'s `BSide I8.txt` driver when adding `#port 502` to a `BSide I8305 TCP` entry in `Devices/BSide I8.txt`).

```yaml
# Home Assistant configuration.yaml example
modbus:
  - name: bside_i8305
    type: tcp
    host: bside.local   # or static DHCP IP
    port: 502
    sensors:
      - name: "BSIDE Voltage"
        slave: 1
        address: 0x0010
        scale: 0.01
        precision: 2
        unit_of_measurement: "V"
      - name: "BSIDE Current"
        slave: 1
        address: 0x0011
        scale: 0.001
        precision: 3
        unit_of_measurement: "A"
    switches:
      - name: "BSIDE Output"
        slave: 1
        address: 0x0001
        write_type: holding
        command_on: 1
        command_off: 0
```

---

## References & Hardware / Firmware Context

### Underlying OEM Platform & Firmware
- **OEM Hardware Family:** The **BSIDE I8 series** (`I8305`, `I83010`, `I84020`) is built on the **Dongguan TongMen / eTOMMENS** (`eTM-xxxxP`) programmable bench supply platform, sharing its Modbus RTU protocol with rebranded units such as the **Hanmatek HM305P / HM310P** and **RockSeed RS305P**.
  - **Main Power Board:** `EST-V1.18` (isolated primary 230V AC / secondary DC stage + dedicated isolated `5V/2A` front USB charging supply).
  - **Front Display / Control Board:** `TFT-Show-V1.12` (color TFT adaptation of the classic 7-segment eTOMMENS firmware).
- **Front-Panel MCU:** **Artery `AT32F421K8T7`** (LQFP-32, ARM Cortex-M4, 120 MHz, 64 KB Flash) — [Artery AT32F421 Product Page & Datasheet](https://www.arterychip.com/en/product/AT32F421.jsp).

### External Resources & Community Documentation
- **TestController & Flash2b's Device Definitions (`BSide I8.txt`, `eTommens eTM-P.txt`, `eTommens eTM-MP.txt`):** [lygte-info.dk — TestController](https://lygte-info.dk/project/TestControllerIntro%20UK.html) and [EEVblog TestController Community Thread](https://www.eevblog.com/forum/testgear/program-that-can-log-from-many-multimeters/) — primary source documenting the Modbus register map and the TFT-specific display/fault limitations of BSIDE I8 (`20180611`) compared to 7-segment eTOMMENS models.
- **sigrok / libsigrok Protocol Wiki:** [Hanmatek HM305P / eTOMMENS Modbus RTU Protocol](https://sigrok.org/wiki/Hanmatek_HM305P) — core Modbus RTU register map (`0x0001`–`0x0031`).
- **ESP32 Toolchain & Core:** [PlatformIO](https://platformio.org/) + [espressif/arduino-esp32](https://github.com/espressif/arduino-esp32) (zero external libraries required).

---

## License

Released under the **MIT License** — see [LICENSE](LICENSE) for full terms and disclaimer.
