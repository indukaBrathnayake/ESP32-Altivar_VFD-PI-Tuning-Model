# ESP32 VFD Tank Level PI Control — Ziegler-Nichols Tuning Lab

An interactive laboratory rig for the **Department of Electrical and Electronic Engineering, University of Peradeniya**. An ESP32 controls a **Schneider ATV312HU22N4** (2.2 kW) variable frequency drive over **Modbus RTU (RS485)** to run a pump that fills a water tank. Students can operate the pump manually, tune a PI controller by hand, or run an automatic **Ziegler-Nichols step-response test** that identifies the plant and calculates the PI gains for them.

![EEE Logo](logo_preview.png)

## Features

- **Manual mode** — preset the pump frequency (20–50 Hz) with a knob, start/stop with pushbuttons, change frequency live while running (with a protective 4 Hz/s slew ramp)
- **Manual PI tuning menu** — the same knob becomes a Kp / Ki dial (zero-arm pickup prevents value jumps); gains are saved to flash
- **Auto mode** — every start runs a fresh Ziegler-Nichols open-loop step test: drain below 3 %, apply a 35 Hz step, measure dead time **L** (time to 15 %) and reaction rate **R** (slope 15 %→50 %), then compute `Kp = 0.9·35/(R·L)` and `Ki = Kp/(3.3·L)` and switch to closed-loop PI at an 80 % setpoint. Final gains blink on screen for the student to record.
- **Proper DRIVECOM / CiA402 state machine** — the ESP32 reads the drive's real status word (ETA, reg 8603) and walks nSt → rdY → RUN correctly; ramp-stops via control word 0x0007; automatic fault reset
- **Non-blocking Modbus scheduler** — one frame per time slot with enforced bus silence, so the UI never freezes even if the RS485 link drops
- **EMI-hardened I/O** — 60 ms debouncing on all inputs, pulse-capture debouncer for the NC stop button, 3-stage level-sensor filter (burst average + median-of-5 + slow EMA)
- **Hardware-SPI SSD1306 OLED** with partial-update rendering and a periodic register refresh that self-heals noise-corrupted display registers (scroll / start-line faults)
- **Safety** — hardware overflow interrupt (float switch at 120 %), software backup interlock, mode-switch lockout while running, pump-protection frequency ramp
- Splash screen with the Dept. of EEE dot-matrix logo and a friendly welcome

## Hardware

| Item | Notes |
|---|---|
| ESP32 DevKit (WROOM-32) | 5 V 1 A supply on VIN |
| Schneider ATV312HU22N4 | 2.2 kW / 3 HP VFD |
| RS485 transceiver module (MAX485-type) | DE/RE tied together to GPIO 4 |
| 0.96" SSD1306 OLED, 7-pin SPI | hardware VSPI |
| Water level sensor (potentiometer/float on ADC) | GPIO 34 |
| 10 k potentiometer (frequency / Kp / Ki knob) | GPIO 35 |
| Pushbuttons: SET (NO), START (NO), STOP (**NC**) | to GND |
| Toggle switches: READY, AUTO/MAN | to GND |
| Float switch at 120 % tank level (overflow) | GPIO 33, interrupt |

## Wiring

### RS485 ↔ ATV312

| ESP32 | RS485 module | ATV312 |
|---|---|---|
| GPIO 17 (TX2) | DI | — |
| GPIO 16 (RX2) | RO | — |
| GPIO 4 | DE + RE | — |
| — | A | Modbus A (RJ45 pin 4) |
| — | B | Modbus B (RJ45 pin 5) |

### SPI OLED (hardware VSPI)

| OLED pin | Signal | ESP32 |
|---|---|---|
| D0 | SCLK | GPIO 18 |
| D1 | MOSI | GPIO 23 |
| RES | Reset | GPIO 21 |
| DC | Data/Cmd | GPIO 22 |
| CS | Chip select | GPIO 5 |
| VCC | 3.3 V | 3V3 |
| GND | Ground | GND |

### Controls & sensors

| Function | ESP32 | Type |
|---|---|---|
| Water level sensor | GPIO 34 | analog |
| Frequency / Kp / Ki knob | GPIO 35 | analog |
| SET button | GPIO 32 | NO to GND |
| START button | GPIO 25 | NO to GND |
| STOP button | GPIO 26 | **NC** to GND |
| READY switch | GPIO 27 | to GND |
| AUTO/MAN switch | GPIO 14 | LOW = Auto |
| Overflow float switch | GPIO 33 | RISING = overflow |

## ATV312 configuration (one-time, on the drive keypad)

```
CtL -> LAC  = L3     (access level 3 - required first)
CtL -> CHCF = SIM    (combined command + reference channel)
CtL -> Fr1  = Mdb    (Modbus is the reference/command channel)
COM -> Add  = 1      (Modbus slave address)
COM -> tbr  = 19.2   (19200 baud)
COM -> tFO  = 8E1    (8 data bits, even parity, 1 stop)
```

**Power-cycle the drive after changing these** or they will not take effect.

## How to use

### Manual mode (AUTO/MAN switch → MAN)

1. Turn READY switch ON — display shows `VFD:rdY`
2. Turn the knob to the wanted frequency — shown as `PRESET: xx.x Hz`
3. Press **START** — pump ramps up at 4 Hz/s to the preset
4. The knob stays live while running (still slew-limited)
5. Press **STOP** — ramp stop
6. **Tuning:** with the pump **stopped**, hold **SET** for 2 s. Turn the knob to zero to arm it, then dial in Kp (0–10). Press SET once → same for Ki (0–2). Press SET again → saved to flash.
   - If SET is held while the pump is running, the screen shows *"Turn OFF the pump before SET!"*

### Auto mode (AUTO/MAN switch → AUTO)

1. READY ON, press **START**
2. The rig drains below 3 %, applies a 35 Hz step, and measures the response
3. When done, the display blinks `RECORD Kp=... Ki=...` — write these down
4. PI control then holds the tank at 80 %

### Serial diagnostics

Open the Serial Monitor at **115200 baud**. Every Modbus command sent and every drive state received is logged with timestamps, e.g.:

```
[12543] CMD -> 0x000F (ENABLE->RUN)
[12574] ETA <- 0x0027 (RUN)
```

If `CMD -> 0x000F` is sent but ETA stays `nSt`, re-check the ATV312 configuration above.

## Repository structure

```
Motor_ZN_Lab/
├── Motor_ZN_Lab.ino   # main sketch
└── eee_logo.h         # Dept. of EEE splash bitmap (auto-generated)
```

## Libraries required (Arduino IDE Library Manager)

- `ModbusMaster`
- `Adafruit GFX Library`
- `Adafruit SSD1306`

Board: **ESP32 Dev Module** (esp32 core by Espressif).

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Drive stays `nSt` after START | `LAC/CHCF/Fr1` not set or drive not power-cycled |
| Drive shows `RUN` but motor silent | `Fr1` not `Mdb` — reference coming from AI1 |
| `SLF` fault on drive | Modbus watchdog — check wiring; the 500 ms heartbeat should prevent this |
| Display scrolled/rotated | self-heals within 3 s (register refresh); if frequent, shorten OLED wires |
| Level reading jittery | add 100 nF at GPIO 34, route sensor wire away from motor cable |

## License

MIT — see [LICENSE](LICENSE).

---

*Department of Electrical and Electronic Engineering, University of Peradeniya — "Deep Vision, Bright Future"*
