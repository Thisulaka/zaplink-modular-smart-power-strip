# ZapLink: Modular Smart Power Strip

ZapLink is a modular power strip with per-socket energy monitoring and remote control, developed by Team Tekio for the EN1190 Engineering Design Project at the Department of Electronic and Telecommunication Engineering, University of Moratuwa.

![ZapLink base unit with modular sockets attached and one module detached](docs/images/05-final-product/zaplink-strip-and-module.jpg)

## Overview

Conventional power strips provide a fixed number of outlets and no visibility into the energy drawn by connected appliances. **ZapLink** addresses both limitations:

- **Modularity:** a base unit accepts any number of socket modules, connected through C13 power connectors and pogo-pin data connectors. Modules can be added or removed to match the required number of outlets.
- **Per-socket monitoring and control:** each socket has a dedicated energy-metering IC, relay and touch switch. The base unit collects current and power readings from every socket, presents them on an OLED display and synchronises them with a web dashboard that supports remote switching and timers.

A user survey conducted during the project found that **72%** of respondents regularly experience a shortage of power sockets, and **75.8%** of those indicated that an ideal strip would offer between 4 and 6 sockets.

## Features

| Feature | Description |
|---|---|
| Modular sockets | Plug-in slave modules extend the strip. The master detects how many are connected at every boot. |
| Per-socket telemetry | An HLW8032 metering IC in each socket measures voltage, current and power. |
| Remote control | Firebase-backed web dashboard for switching individual sockets and viewing live and historical power data. |
| Socket timers | Per-socket timers set from the dashboard are enforced by the ESP32 against NTP time, independent of the browser. |
| Touch switches | Capacitive touch control on every socket. Physical state changes are synchronised to the dashboard. |
| Status indication | Per-socket RGB LED: green indicates ON, red indicates overload (above a 0.6 A threshold). |
| OLED display | 1.3" SH1106 display on the base unit showing socket number, state, current and power. |
| Wi-Fi provisioning | Captive portal (`ZapLink-Setup` access point) via WiFiManager, with an offline fallback mode. |
| Protection | MOV surge clamping, NTC inrush limiting, fuse, EMI filtering and an isolated Hi-Link AC-DC supply. |

## System Architecture

<p align="center">
  <img src="docs/images/system-block-diagram.png" width="850" alt="ZapLink system block diagram">
</p>

The system has three layers:

1. **Physical hardware.** The **base unit** contains an ESP32-WROOM-32 (I²C master, Wi-Fi, OLED, buzzer) **and** its own socket controlled by an ATtiny814. Each **modular unit** contains an ATtiny814 I²C slave, an HLW8032 metering IC, a relay, a touch sensor and an RGB LED.
2. **Cloud & data.** Firebase Realtime Database stores socket state, telemetry and timers.
3. **User interface.** The web dashboard reads and writes the same database, providing bi-directional control.

### Module address assignment (daisy-chain enumeration)

Every modular unit runs identical firmware, so the master gives each one a unique I²C address at boot:

```
ESP32 START_PIN ──HIGH──▶ Module 1 ──HIGH──▶ Module 2 ──HIGH──▶ Module 3 ...
```

1. The ESP32 drives `START_PIN` (GPIO5) HIGH to wake the first module.
2. The awakened module joins the bus at address `0x00` and waits.
3. The master writes the next free address (`0x11`, `0x12`, …) to `0x00`.
4. The module re-joins the bus at its new address and raises its `outputPin`, which wakes the next module.
5. The master repeats until no module answers, then runs a bus scan to build the final device list.

The socket inside the base unit is not on the chain. It uses a fixed address of `0x10`.

### I²C data packet (slave to master, 11 bytes)

| Byte | Field | Notes |
|---|---|---|
| `0` | Status | `0xAA` = valid, `0xEE` = no data yet |
| `1–4` | Voltage | `float`, IEEE 754, little-endian |
| `5–8` | Current | `float`; reported as `0.00` when the relay is OFF |
| `9` | Relay state | `0x01` = ON, `0x00` = OFF |
| `10` | Checksum | XOR of bytes 0–9 |

**Commands (master → slave):** a single byte, `0x01` = relay ON and `0x00` = relay OFF.

## Hardware

### Main components

| Base unit (master + socket) | Modular unit (socket) |
|---|---|
| ESP32-WROOM-32D | ATtiny814-SSNR |
| ATtiny814-SSNR | HLW8032 energy-metering IC |
| HLW8032 + 4 mΩ shunt resistors | 4 mΩ shunt resistors |
| Hi-Link HLK-10M05 (230 V AC → 5 V DC) | AMS1117-3.3 LDO |
| AMS1117-3.3 LDO | Songle 5 V relay + 2N2222 driver |
| Songle 5 V relay + 2N2222 driver | Capacitive touch sensor |
| 1.3" SH1106 OLED, buzzer | WS2812B RGB LED |
| MOV, NTC, fuse, common-mode choke | C13 inlet/outlet + pogo-pin connectors |

### Pin map

<details>
<summary><b>ESP32 master</b></summary>

| Function | GPIO |
|---|---|
| I²C SDA | 21 |
| I²C SCL | 22 |
| Daisy-chain start | 5 |
| Buzzer | 19 |
| OLED (SH1106) | I²C `0x3C` |

</details>

<details>
<summary><b>ATtiny814 slave</b></summary>

| Function | Pin |
|---|---|
| I²C SDA / SCL | PA1 / PA2 (`Wire.swap(1)`) |
| HLW8032 UART RX | PB3 (4800 baud, even parity) |
| Relay | PA4 |
| Touch sensor | PA5 |
| Chain input / output | PA6 / PB1 |
| WS2812B LED | PA7 |

</details>

### PCB design

The schematics and PCB layouts were designed in **Altium Designer**. Open `hardware/pcb/altium/Zaplink.PrjPcb` to view the final design.

| Path | Contents |
|---|---|
| [`hardware/pcb/altium/`](hardware/pcb/altium/) | Final Altium project: `Master.SchDoc` / `Master.PcbDoc` (base unit) and `Slave.SchDoc` / `Slave.PcbDoc` (modular unit), with project libraries |
| [`hardware/pcb/altium/archive/`](hardware/pcb/altium/archive/) | Earlier schematic sheets no longer used in the project |
| [`hardware/pcb/prototype-v0-base-board/`](hardware/pcb/prototype-v0-base-board/) | First base-board prototype (April 2026), including a PDF schematic |
| [`hardware/pcb/3d-models/`](hardware/pcb/3d-models/) | STEP models of the assembled master and slave PCBs |

<p align="center">
  <img src="docs/images/02-pcb-design/master-pcb-3d-components.jpg" width="48%" alt="Master PCB 3D view with components">
  <img src="docs/images/04-assembly/fabricated-pcbs-bare.jpg" width="30%" alt="Fabricated master and slave PCBs">
</p>

<p align="center">
  <img src="docs/images/04-assembly/master-pcb-assembled-top.jpg" width="32%" alt="Assembled master PCB">
  <img src="docs/images/04-assembly/slave-pcb-assembled-top.jpg" width="32%" alt="Assembled slave PCB">
  <img src="docs/images/04-assembly/chained-pcbs-bench-test.jpg" width="32%" alt="Three chained PCBs on the bench">
</p>

### Enclosure

The enclosures were designed in **SolidWorks** and 3D-printed in PLA+. Modules connect mechanically and electrically through a C13 power connector and a pogo-pin data connector.

| Path | Contents |
|---|---|
| [`hardware/enclosure/stl/`](hardware/enclosure/stl/) | Print-ready parts: base-unit top/bottom, module top/bottom, end cap, LED light cover |
| [`hardware/enclosure/step/`](hardware/enclosure/step/) | Neutral STEP exports of the enclosure parts |
| [`hardware/enclosure/dxf/`](hardware/enclosure/dxf/) | PCB outlines and top-panel drawings |
| [`hardware/enclosure/solidworks/`](hardware/enclosure/solidworks/) | Full SolidWorks assembly (`Assembly.SLDASM`) with all parts and component models |

> File names in `solidworks/` and `altium/` are kept as originally saved, because the assembly and the Altium project reference their files by name.

<p align="center">
  <img src="docs/images/01-concept/concept-sketch-modules.jpg" width="32%" alt="Concept sketch">
  <img src="docs/images/03-enclosure/enclosure-cad-with-pcbs.jpg" width="32%" alt="CAD enclosure with PCBs">
  <img src="docs/images/05-final-product/c13-and-pogo-connectors.jpg" width="32%" alt="C13 and pogo-pin connectors">
</p>

## Final Product

<p align="center">
  <img src="docs/images/05-final-product/zaplink-in-operation.jpg" width="32%" alt="ZapLink in operation">
  <img src="docs/images/05-final-product/zaplink-oled-display.jpg" width="32%" alt="OLED display with a load connected">
  <img src="docs/images/05-final-product/transparent-edition-module.jpg" width="32%" alt="Transparent limited-edition module">
</p>

<p align="center">
  <img src="docs/images/05-final-product/web-dashboard.jpg" width="70%" alt="ZapLink web dashboard">
</p>

**Early PCB testing video:** [`docs/media/early-pcb-testing-demo.mp4`](docs/media/early-pcb-testing-demo.mp4). This recording is from an early stage of PCB bring-up and testing; it does not show the final enclosed product.

### Power consumption (self-draw)

| Unit | Relay OFF | Relay ON |
|---|---|---|
| Base unit | 0.64 W | 1.12 W |
| Each modular unit | 0.04 W | 0.52 W |

## Firmware

```
firmware/
├── master-esp32/          ESP32 master (PlatformIO)
│   ├── platformio.ini
│   ├── include/secrets.example.h
│   └── src/main.cpp
├── slave_module/          ATtiny814 firmware for modular units (daisy-chain addressing)
└── slave_base_unit/       ATtiny814 firmware for the socket inside the base unit (fixed 0x10)
```

### ESP32 master (PlatformIO)

1. Copy `firmware/master-esp32/include/secrets.example.h` to `secrets.h` and add your Firebase host, database secret and a device ID.
2. Open `firmware/master-esp32` in VS Code with PlatformIO, then run **Upload**:
   ```bash
   cd firmware/master-esp32
   pio run -t upload && pio device monitor
   ```
3. On first boot, connect to the **`ZapLink-Setup`** Wi-Fi network and enter your Wi-Fi details.

Libraries (installed automatically): Adafruit GFX, Adafruit SH110X, WiFiManager, Firebase ESP32 Client.

### ATtiny814 slaves (Arduino IDE)

1. Install [**megaTinyCore**](https://github.com/SpenceKonde/megaTinyCore) and select **ATtiny814**.
2. Install the libraries [**Hlw8032**](https://github.com/ahmedarif193/Hlw8032) (as a .ZIP) and **FastLED**.
3. Flash with a UPDI programmer:
   - `slave_module.ino` → every modular unit
   - `slave_base_unit.ino` → the socket inside the base unit

### Firebase data layout

```
/devices/<DEVICE_ID>/
├── sockets/
│   └── socket_11/  { name, state: "ON"|"OFF", current, power, energy,
│                     timer_minutes, timer_ends_at, timer_request }
└── environment/    { d_current, d_power, temperature }
```

## Web Dashboard

The dashboard in [`dashboard/`](dashboard/) is a static website built with HTML, Tailwind CSS and Firebase. Users sign in, link their power strips by Device ID, switch individual sockets, set socket timers and view live and monthly energy data. See the [dashboard README](dashboard/README.md) for setup.

1. Copy `dashboard/firebase-config.example.js` to `dashboard/firebase-config.js` and add your Firebase web app config.
2. Serve the folder over HTTP, e.g. `cd dashboard && python3 -m http.server 8000`, then open `http://localhost:8000`.

## Repository Structure

```
.
├── README.md
├── dashboard/                   Firebase web dashboard (HTML, Tailwind CSS, JavaScript)
├── firmware/
│   ├── master-esp32/            ESP32 master (PlatformIO)
│   ├── slave_module/            ATtiny814 firmware for modular units
│   └── slave_base_unit/         ATtiny814 firmware for the base-unit socket
├── hardware/
│   ├── pcb/
│   │   ├── altium/              Final Altium project (master + slave boards)
│   │   ├── prototype-v0-base-board/
│   │   └── 3d-models/           STEP models of the PCBs
│   └── enclosure/
│       ├── stl/                 3D-print files
│       ├── step/                STEP exports
│       ├── dxf/                 PCB outlines and panel drawings
│       └── solidworks/          SolidWorks assembly and parts
└── docs/
    ├── ZapLink-Project-Report.pdf
    ├── images/                  concept, PCB, enclosure, assembly, final product
    └── media/                   early PCB testing video
```

## Design Challenges

- **Slaves not responding on I²C:** traced to a wrong pin assignment on the slave PCB. Fixed in firmware by remapping the I²C pins (`Wire.swap(1)`).
- **Relay not switching:** the optocoupler in the relay driver couldn't supply enough current. It was replaced with a 2N2222 transistor driver.

## Future Improvements

- [ ] Extension cable carrying both AC and data, so modules can sit far apart
- [ ] Overload alerts through the dashboard and buzzer, not only the red LED
- [ ] USB-A / USB-C charger module
- [ ] Android and iOS companion app
- [ ] Real temperature sensing (DS18B20) in place of the placeholder value

## Cost Summary

| Item | Cost (LKR) |
|---|---|
| Base unit | 11,038 |
| Modular unit | 5,360 |
| **Full product (base + 3 modules)** | **27,117** |

The full bill of quantities is in the [project report](docs/ZapLink-Project-Report.pdf). Unit costs are expected to fall substantially with bulk component purchasing and injection-moulded enclosures.

## Team

| Member | Contribution |
|---|---|
| **Gunaweera T.H.** | Hardware architecture, PCB layout, soldering & assembly, system testing, enclosure design |
| **Hettiarachchi N.L.L.** | ESP32 & ATtiny814 firmware, communication protocols, schematics, documentation |
| **Hettige D.H.T.D.** | Schematic capture & PCB routing, assembly, web dashboard |
| **Wickramarachchi D.M.** | ESP32 & ATtiny814 firmware, project management & budgeting, report |

<p align="center">
  <img src="docs/images/05-final-product/team-tekio.jpg" width="60%" alt="Team Tekio with ZapLink">
</p>

---

<div align="center">

**Safety notice:** This device operates on 230 V AC mains. Assembly and testing should only be carried out with appropriate isolation, fusing and supervision.

<sub>Department of Electronic and Telecommunication Engineering · University of Moratuwa · 2026</sub>

</div>
