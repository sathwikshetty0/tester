# Sensor Tester — Arduino Mega 2560 + ESP32 Web Dashboard + Arduino Nano MCU Tester

A bench tester for the sensors and modules students use in college labs.
An **Arduino Mega 2560** runs all the tests and drives an OLED menu, status LEDs and a buzzer.
An **ESP32** creates a Wi-Fi hotspot with a web dashboard, so tests can be started and watched from a phone.
The Mega can also **program an Arduino Nano over ISP by itself** (no PC needed) and test it.

---

## 1. Features

| Feature | What it does |
|---|---|
| 11 built-in sensors | MQ-2, IR, PIR, Rain, Soil, Sound, DHT11, HC-SR04, Servo, BMP280, HC-05 — PASS/FAIL each, or "Test All" |
| 13 add-on modules | Plug any common module into the X1–X10 header; the OLED/dashboard shows the exact wiring before testing |
| RTC test | Reads DS3231/DS1307, sets the time if it was lost, PASS if seconds tick |
| Nano MCU test | Test 1: Mega flashes a 5 s ON / 5 s OFF LED blink into the Nano, user confirms YES/NO. Test 2: Mega flashes a UART echo program and checks 16 bytes over RX/TX. Nano bootloader is backed up and restored |
| Web dashboard | Wi-Fi `Sensor-Tester` / `12345678` → `http://192.168.4.1` — live readings, results, add-on wiring, YES/NO prompt |
| Status LEDs + buzzer | Green = PASS, Red = FAIL, Busy LED blinks while testing; buzzer beeps for keys, events and results |
| Bluetooth (HC-05) | Same commands as the dashboard from any BT serial terminal (`?` for help) |

---

## 2. Folder layout

```
Sensor_Tester/
├── Arduino_Mega/
│   └── Arduino_Mega.ino           # ← upload to the ARDUINO MEGA 2560
├── ESP32/
│   └── ESP32.ino                  # ← upload to the ESP32 (web dashboard)
├── PlatformIO/                    # same two codes as a PlatformIO project
│   ├── platformio.ini             #   environments: megaatmega2560 + esp32dev
│   └── src/
│       ├── mega/main.cpp          #   = Arduino_Mega.ino
│       └── esp32/main.cpp         #   = ESP32.ino
├── tools/
│   ├── nano_asm.py                # AVR assembler + simulator that made the Nano programs
│   └── NanoTest_reference.ino     # readable C version of the Nano UART echo program
└── README.md
```

**Two boards, two codes:** `Arduino_Mega.ino` goes on the Mega, `ESP32.ino` goes on the ESP32.
The Arduino Nano needs **no code** — the Mega programs it over ISP during the Nano test.

---

## 3. Uploading the code

### Option A — Arduino IDE

**Arduino Mega 2560**
1. Library Manager → install **Adafruit SSD1306**, **Adafruit GFX**, **Adafruit BMP280**, **DHT sensor library** (Adafruit), **Adafruit Unified Sensor**.
   (Servo, SoftwareSerial, EEPROM, Wire are built in.)
2. Open `Arduino_Mega/Arduino_Mega.ino`.
3. Tools → Board → **Arduino Mega or Mega 2560**, Port → the Mega's COM port.
4. Click **Upload**.

**ESP32**
1. Boards Manager → install **esp32 by Espressif Systems**.
2. Open `ESP32/ESP32.ino` (no extra libraries needed: WiFi and WebServer come with the ESP32 core).
3. Tools → Board → **ESP32 Dev Module**, Port → the ESP32's COM port.
4. Click **Upload**. If it stops at `Connecting......`, **hold the BOOT button** until `Writing at ...` appears.

### Option B — PlatformIO (VS Code / Antigravity IDE)

1. Install the **PlatformIO IDE** extension (or PlatformIO Core).
2. Open the `PlatformIO` folder in a terminal.
3. Find the COM ports: `pio device list --serial`
   (Mega shows as *Arduino Mega 2560*, ESP32 as *CP210x* or *CH340*).
4. Upload the **Mega**:
   ```
   pio run -e megaatmega2560 -t upload --upload-port COM7
   ```
5. Upload the **ESP32** (hold BOOT if it hangs at `Connecting...`):
   ```
   pio run -e esp32dev -t upload --upload-port COM8
   ```
Libraries are downloaded automatically from `platformio.ini`.

### Upload troubleshooting

| Problem | Fix |
|---|---|
| Mega: `stk500v2_ReceiveMessage(): timeout` | Remove anything on **D0/D1**, unplug the tester wiring, try another cable/port, or press RESET when "Uploading" appears |
| `Cannot configure port ... PermissionError` | Close any Serial Monitor using that port, unplug/replug USB, retry |
| ESP32: `Failed to connect ... No serial data received` | Hold **BOOT** during "Connecting…" |
| ESP32 upload fails while wired to the Mega | Disconnect the Mega↔ESP32 wires (GPIO16/17) during upload |

---

## 4. Pin connections

All module **GND → Mega GND**. 5 V modules → Mega 5 V. 3.3 V modules → Mega 3.3 V.

### 4.1 Mega core (display, buttons, status, links)

| Item | Pin(s) on Mega | Notes |
|---|---|---|
| OLED SSD1306 128×64 (0x3C) | SDA **D20**, SCL **D21** | VCC 5 V |
| BMP280 (0x76/0x77) | SDA **D20**, SCL **D21** | VCC 3.3 V (or 5 V module) |
| Button UP | **D30** | other leg → GND (internal pull-up) |
| Button DOWN | **D32** | → GND |
| Button SELECT | **D34** | → GND |
| Button EXIT | **D36** | → GND |
| Button TEST ALL | **D38** | → GND |
| LED PASS (green) | **D2** | via 220 Ω to GND |
| LED FAIL (red) | **D3** | via 220 Ω to GND |
| LED BUSY | **D4** | via 220 Ω to GND |
| Buzzer | **D26** | active or passive buzzer |
| HC-05 TX | **D19** (RX1) | direct |
| HC-05 RX | **D18** (TX1) | through 1 kΩ / 2 kΩ divider |
| ESP32 GPIO16 (RX2) | **D16** (TX2) | through 1 kΩ / 2 kΩ divider (5 V → 3.3 V) |
| ESP32 GPIO17 (TX2) | **D17** (RX2) | direct |
| ESP32 GND | GND | **must** be common |

### 4.2 Built-in (default) sensors

| Sensor | Signal → Mega pin | Power |
|---|---|---|
| MQ-2 gas | AO → **A0**, DO → **D50** | 5 V |
| IR obstacle | OUT → **D48** | 5 V |
| PIR motion | OUT → **D52** | 5 V |
| Rain sensor | AO → **A2**, DO → **D53** | 5 V |
| Soil moisture | AO → **A3** | 5 V |
| Sound sensor | DO → **D51** | 5 V |
| DHT11 | DATA → **D46** | 5 V |
| HC-SR04 ultrasonic | TRIG → **D40**, ECHO → **D42** | 5 V |
| Servo | Signal → **D44** | 5 V (separate 5 V 2 A supply recommended) |
| BMP280 | I2C (D20/D21) | 3.3 V |
| HC-05 Bluetooth | see 4.1 | 5 V |

### 4.3 Add-on header X1–X10

| Header pin | Mega pin | Function |
|---|---|---|
| X1 | **A8** | analog in |
| X2 | **A9** | analog in / UART RX (software) |
| X3 | **D8** | digital / data |
| X4 | **D9** | digital / clock / output |
| X5 | **D10** | SPI SCK |
| X6 | **D5** | SPI MOSI |
| X7 | **D6** | SPI MISO |
| X8 | **D7** | SPI CS |
| X9 | **D20** | I2C SDA (shared with OLED/BMP280) |
| X10 | **D21** | I2C SCL (shared with OLED/BMP280) |
| + | 5 V, 3.3 V, GND | power pins next to the header |

### 4.4 Add-on modules — what goes where

| # | Add-on | Wiring |
|---|---|---|
| 0 | Analog module (LDR, MQx, flame, pot, soil, water, ACS712) | AO → X1 (A8), DO → X3 (D8) optional |
| 1 | Digital module (IR, touch, tilt, hall, vibration, reed, KY-0xx) | DO → X3 (D8) |
| 2 | Joystick | VRx → X1 (A8), VRy → X2 (A9), SW → X3 (D8) |
| 3 | DHT22 / AM2302 | DATA → X3 (D8) |
| 4 | DS18B20 | DQ → X3 (D8) + 4.7 kΩ DQ→VCC |
| 5 | HX711 load cell | DT → X3 (D8), SCK → X4 (D9) |
| 6 | Rotary encoder | CLK → X3 (D8), DT → X4 (D9) |
| 7 | Relay / Buzzer / LED | IN → X4 (D9) (LED: D9 → 220 Ω → LED → GND) |
| 8 | MPU6050 | SDA → X9 (D20), SCL → X10 (D21) |
| 9 | RC522 RFID (**3.3 V only**) | SCK → X5 (D10), MOSI → X6 (D5), MISO → X7 (D6), SDA → X8 (D7), RST → X4 (D9) |
| 10 | UART module (GPS, RDM6300, PMS5003, 9600 baud) | module TX → X2 (A9), module RX → X4 (D9) |
| 11 | I2C scanner (LCD, ADS1115, BH1750 …) | SDA → X9 (D20), SCL → X10 (D21) |
| 12 | RTC DS3231 / DS1307 | SDA → X9 (D20), SCL → X10 (D21), CR2032 fitted |

MPU6050 and RTC both use I2C address 0x68 — test them one at a time.

### 4.5 Nano MCU test header (Y)

| Header pin | Mega pin | Arduino Nano pin |
|---|---|---|
| Y1 RESET | **D22** | RST |
| Y2 MOSI | **D24** | D11 |
| Y3 MISO | **D27** | D12 |
| Y4 SCK | **D28** | D13 |
| Y5 TX3 | **D14** | D0 (RX) |
| Y6 RX3 | **D15** | D1 (TX) |
| Y7 5V | 5 V | 5V |
| Y8 GND | GND | GND |

The Nano does not need USB; it is powered from the Mega.

---

## 5. Using the tester

### OLED + buttons
- **UP/DOWN** move, **SELECT** runs, **EXIT** goes back, **TEST ALL** runs the 11 built-in sensors.
- Menu ends with **ADD-ON SENSORS >**, **NANO MCU TEST >** and **NANO LED BLINK >**.
- For add-ons and the Nano, SELECT first shows the wiring, SELECT again starts the test.

### Web dashboard
1. Join Wi-Fi **Sensor-Tester**, password **12345678**.
2. Open **http://192.168.4.1**.
3. Tap **TEST ALL**, a sensor's **Test**, choose an add-on and **TEST ADD-ON**, or **TEST NANO**.

### Nano test flow
1. Mega reads the Nano's signature/fuses, backs up its bootloader.
2. **Test 1:** flashes a program that blinks **D13 5 s ON / 5 s OFF**. The dashboard shows a yellow **YES / NO** box (or OLED: SEL = YES, EXIT = NO; BT: `Y`/`N`).
3. **Test 2:** flashes a UART echo program; Mega sends 16 bytes on Serial3 at 9600 baud, each must return bit-inverted.
4. Bootloader is restored after each flash, so the Nano stays USB-programmable (its old sketch and EEPROM are erased).

| Result message | Meaning |
|---|---|
| `LED OK + UART 16/16` | Nano fully working |
| `LED FAIL, UART 16/16` | You answered NO — LED/D13 or clock problem |
| `UART n/16 55 got 2A` | Byte 0x55 sent, wrong reply — loose/noisy RX/TX wire |
| `TX/RX SWAPPED: D0-14 D1-15` | Swap the D0/D1 wires |
| `UART no reply: 14/15?` | Nano D1 → Mega D15 missing |
| `No ISP reply: wiring?` | Check RST/D11/D12/D13 wiring or dead crystal |
| `Bad sig …` | Not an ATmega328/328P (e.g. LGT8F328P clone) — nothing erased |

### Status LEDs and buzzer

| Event | D2 green | D3 red | D4 busy | D26 buzzer |
|---|---|---|---|---|
| Power on | chase | chase | chase | beep |
| Key press / command | – | – | – | click |
| Test running | off | off | blinks | – |
| Sensor triggered / data / card | – | – | – | chirp |
| PASS | ON | off | off | rising two-tone |
| FAIL | off | ON | off | 3 low beeps |
| Stopped | off | off | off | 2 short beeps |
| YES/NO question | – | – | blinks | 2 beeps |

### Bluetooth / serial commands (HC-05 or ESP32 link)

| Command | Action |
|---|---|
| `A` | test all built-in sensors |
| `T,n` | test built-in sensor n (0–10) |
| `C,n` | test add-on n (0–12) |
| `M` | Nano test (LED + UART) |
| `B` | Nano Test 1 only (LED) |
| `Y` / `N` | answer the YES/NO question |
| `X` | abort / back to menu |
| `?` | help |

---

## 6. Power notes
- Mega from USB or a 7–12 V barrel jack.
- Servo, MQ-2 heater (~150 mA) and relays together: use a separate 5 V 2 A supply and join its GND to Mega GND.
- RC522 must be on **3.3 V**.

---

## 7. How the Nano programs were made
`tools/nano_asm.py` is a small AVR assembler + instruction simulator. It generated the two programs stored in `Arduino_Mega.ino`
(`NANO_APP[]` UART echo, `NANO_BLINK[]` 5 s blink) and verified them in simulation:
```
python3 tools/nano_asm.py          # UART echo, 9600 baud
python3 tools/nano_asm.py blink    # 5 s ON / 5 s OFF blink
```
#   t e s t e r  
 