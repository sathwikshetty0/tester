#include <Arduino.h>
/* ===== ARDUINO MEGA 2560 – SENSOR TESTER + ADD-ON + NANO MCU TESTER  (v2) =====
 Serial1 HC-05: RX1=19<-HC TX, TX1=18->HC RX (divider)
 Serial2 ESP32: RX2=17<-ESP TX2(17), TX2=16->ESP RX2(16) (divider)
 I2C: SDA20 SCL21 (OLED 0x3C, BMP280, add-on I2C, MPU6050, RTC)
 Add-on: X1=A8 X2=A9 X3=D8 X4=D9 X5=D10 SCK X6=D5 MOSI X7=D6 MISO X8=D7 CS
         (D2, D3, D4 are left free: they have LEDs wired on them)
         X9=D20 SDA  X10=D21 SCL (I2C, shared with OLED/BMP280)
 MCU header (Y) for Arduino Nano test:
   Y1 D22 -> Nano RST     Y2 D24 -> Nano D11 (MOSI)
   Y3 D27 <- Nano D12     Y4 D28 -> Nano D13 (SCK)
   Y5 TX3 D14 -> Nano D0 (RX)   Y6 RX3 D15 <- Nano D1 (TX)
   Y7 5V -> Nano 5V       Y8 GND -> Nano GND
 The Mega itself is the ISP programmer: no PC needed. It backs up the Nano's
 bootloader, flashes a small UART-echo program, restores the bootloader, then
 tests UART between Mega (Serial3) and the Nano. */
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_BMP280.h>
#include <DHT.h>
#include <Servo.h>
#include <SoftwareSerial.h>
#include <EEPROM.h>

#define PIN_MQ2_A A0
#define PIN_MQ2_D 50
#define PIN_IR 48
#define PIN_PIR 52
#define PIN_RAIN_A A2
#define PIN_RAIN_D 53
#define PIN_SOIL A3
#define PIN_SOUND 51
#define PIN_SERVO 44
#define PIN_TRIG 40
#define PIN_ECHO 42
#define PIN_DHT 46
#define X1 A8
#define X2 A9
#define X3 8
#define X4 9
#define X5 10
#define X6 5
#define X7 6
#define X8 7
#define X9 20    // I2C SDA (label only, driven by Wire)
#define X10 21   // I2C SCL (label only, driven by Wire)

// ---- Status LEDs + buzzer (swap the numbers if your colours are wired differently) ----
#define LED_PASS 2       // green: last test PASSED
#define LED_FAIL 3       // red:   last test FAILED
#define LED_BUSY 4       // yellow/blue: blinks while a test is running
#define PIN_BUZZ 26      // buzzer (active or passive, both work)

// ---- MCU (Nano) test header ----
#define ISP_RST 22
#define ISP_MOSI 24
#define ISP_MISO 27      // D26 has the buzzer
#define ISP_SCK 28
#define NANO_SERIAL Serial3      // TX3=14 -> Nano D0, RX3=15 <- Nano D1
#define NANO_BAUD 9600
#define BK_MAX 2048              // max bootloader size we can back up (Nano = 512 B or 2 KB)

enum { B_UP, B_DOWN, B_SELECT, B_EXIT, B_ALL };
const uint8_t BTN_PINS[5] = {30, 32, 34, 36, 38};
#define ESP_SERIAL Serial2
#define BT_SERIAL Serial1
#define DL 32

enum { T_MQ2, T_IR, T_PIR, T_RAIN, T_SOIL, T_SOUND, T_DHT, T_SONAR, T_SERVO, T_BMP, T_BT, NUM_TESTS };
const char* const NAMES[NUM_TESTS] = {"MQ-2 Gas","IR Obstacle","PIR Motion","Rain","Soil Moist",
  "Sound","DHT11","HC-SR04","Servo","BMP280","HC-05 BT"};
#define M_ADDON NUM_TESTS          // menu row: add-on list
#define M_MCU   (NUM_TESTS + 1)    // menu row: Nano test
#define M_BLINK (NUM_TESTS + 2)    // menu row: just load LED blink into the Nano
#define MENU_N  (NUM_TESTS + 3)

// ---------- Add-on table (name <=16 chars, wiring lines <=21 chars, '|' = new line) ----------
// Removed vs v1: DHT11 add-on + Ultrasonic (same as built-in), LDR (now in Analog), generic SPI (now RC522)
enum { A_ANALOG, A_DIGITAL, A_JOY, A_DHT22, A_DS18, A_HX711, A_ENC, A_OUT, A_MPU, A_RC522, A_UART, A_I2C, A_RTC, NUM_ADD };
const char n0[] PROGMEM="Analog module";   const char w0[] PROGMEM="LDR/MQx/flame/pot|soil/water/ACS712|VCC->5V  GND->GND|AO -> A8  (X1)|DO -> D8  (X3) opt";
const char n1[] PROGMEM="Digital module";  const char w1[] PROGMEM="IR/touch/tilt/hall|vibration/reed/KY-0xx|VCC->5V  GND->GND|DO -> D8  (X3)";
const char n2[] PROGMEM="Joystick";        const char w2[] PROGMEM="VCC->5V  GND->GND|VRx-> A8  (X1)|VRy-> A9  (X2)|SW -> D8  (X3)";
const char n3[] PROGMEM="DHT22/AM2302";    const char w3[] PROGMEM="VCC->5V  GND->GND|DATA-> D8 (X3)";
const char n4[] PROGMEM="DS18B20";         const char w4[] PROGMEM="VCC->5V  GND->GND|DQ -> D8  (X3)|4.7k DQ to VCC";
const char n5[] PROGMEM="HX711 loadcell";  const char w5[] PROGMEM="VCC->5V  GND->GND|DT -> D8  (X3)|SCK-> D9  (X4)|E+ E- A+ A- = cell";
const char n6[] PROGMEM="Rotary encoder";  const char w6[] PROGMEM="+ ->5V    GND->GND|CLK-> D8  (X3)|DT -> D9  (X4)|Turn both ways";
const char n7[] PROGMEM="Relay/Buzz/LED";  const char w7[] PROGMEM="VCC->5V  GND->GND|IN -> D9  (X4)|LED: D9-220R-LED-GND|Watch / listen it";
const char n8[] PROGMEM="MPU6050";         const char w8[] PROGMEM="VCC->5V  GND->GND|SDA-> X9  (D20)|SCL-> X10 (D21)|AD0 open = 0x68|Tilt board in test";
const char n9[] PROGMEM="RC522 RFID";      const char w9[] PROGMEM="VCC->3V3 ONLY!|GND->GND|SCK -> D10 (X5)|MOSI-> D5  (X6)|MISO-> D6  (X7)|SDA -> D7  (X8)|RST -> D9  (X4)|Tap card in test";
const char n10[] PROGMEM="UART module";    const char w10[] PROGMEM="GPS/RDM6300/PMS5003|9600 baud|VCC->5V  GND->GND|TX -> A9  (X2)|RX -> D9  (X4)";
const char n11[] PROGMEM="I2C scanner";    const char w11[] PROGMEM="LCD/ADS1115/BH1750..|VCC->5V/3V3 GND->GND|SDA-> X9  (D20)|SCL-> X10 (D21)|3C/76/77 = onboard";
const char n12[] PROGMEM="RTC DS3231/1307";const char w12[] PROGMEM="VCC->5V  GND->GND|SDA-> X9  (D20)|SCL-> X10 (D21)|CR2032 cell fitted|Sets time if lost";
const char* const ADD_NAME[NUM_ADD] PROGMEM = {n0,n1,n2,n3,n4,n5,n6,n7,n8,n9,n10,n11,n12};
const char* const ADD_WIRE[NUM_ADD] PROGMEM = {w0,w1,w2,w3,w4,w5,w6,w7,w8,w9,w10,w11,w12};
const char wMcu[] PROGMEM = "Nano RST -> D22|Nano D11 -> D24|Nano D12 -> D27|Nano D13 -> D28|Nano D0 -> TX3 D14|Nano D1 -> RX3 D15|5V->5V  GND->GND|Sketch+EEPROM erased|Bootloader is kept";

// ---------- Nano test program (ATmega328P machine code, 98 bytes) ----------
// UART 9600 8N1: replies to every byte with its complement (~b), blinks D13.
// Same behaviour as NanoTest_reference.ino. Generated + simulated by nano_asm.py.
const uint8_t NANO_APP[] PROGMEM = {
  0x00,0xE0,0x04,0xBF,0x18,0xE1,0x10,0x93,0x60,0x00,0x00,0x93,
  0x60,0x00,0x00,0xE2,0x04,0xB9,0x00,0xE0,0x00,0x93,0xC5,0x00,
  0x07,0xE6,0x00,0x93,0xC4,0x00,0x00,0xE0,0x00,0x93,0xC0,0x00,
  0x06,0xE0,0x00,0x93,0xC2,0x00,0x08,0xE1,0x00,0x93,0xC1,0x00,
  0x88,0x27,0x99,0x27,0xAA,0x27,0x10,0x91,0xC0,0x00,0x17,0xFF,
  0x0A,0xC0,0x20,0x91,0xC6,0x00,0x20,0x95,0x10,0x91,0xC0,0x00,
  0x15,0xFF,0xFC,0xCF,0x20,0x93,0xC6,0x00,0x1D,0x9A,0x01,0x96,
  0x81,0xF7,0xA3,0x95,0xA8,0x30,0x69,0xF7,0xAA,0x27,0x1D,0x9A,
  0xEA,0xCF,
};
#define NANO_APP_LEN sizeof(NANO_APP)
// Nano TEST 1 program: D13 LED 5 s ON / 5 s OFF (42 bytes, simulated: 5.08 s each).
// The user confirms on the dashboard / OLED that the LED really does this.
const uint8_t NANO_BLINK[] PROGMEM = {
  0x00,0xE0,0x04,0xBF,0x18,0xE1,0x10,0x93,0x60,0x00,0x00,0x93,
  0x60,0x00,0x00,0xE2,0x04,0xB9,0x1D,0x9A,0xBA,0xE0,0xAF,0xE1,
  0x88,0x27,0x99,0x27,0x01,0x96,0xF1,0xF7,0xAA,0x95,0xD1,0xF7,
  0xBA,0x95,0xB9,0xF7,0xF4,0xCF,
};
#define NANO_BLINK_LEN sizeof(NANO_BLINK)

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
Adafruit_BMP280 bmp;
DHT dht(PIN_DHT, DHT11);
DHT dhtX22(X3, DHT22);
Servo servo;
bool bmpOk = false;

int8_t results[NUM_TESTS], addRes[NUM_ADD], mcuRes = -1;
enum { ST_MENU, ST_TEST, ST_RESULT, ST_SUMMARY, ST_ADDMENU, ST_WIRING, ST_MCUWIRE };
uint8_t state = ST_MENU, menuPos = 0, menuTop = 0, sumTop = 0, addPos = 0, addTop = 0, wireTop = 0, curIdx = 0;
bool allMode = false, lastAdd = false, btBusy = false, mcuBlinkOnly = false;
unsigned long lastLive = 0, lastDraw = 0, lastBtProg = 0;
long btBaud = 9600;
char curTitle[20];
uint8_t bkBuf[BK_MAX];

// ================= BUTTONS =================
bool btnState[5]; unsigned long btnTime[5];
int8_t getButton() {
  for (uint8_t i = 0; i < 5; i++) {
    bool p = (digitalRead(BTN_PINS[i]) == LOW);
    if (p != btnState[i] && millis() - btnTime[i] > 50) {
      btnState[i] = p; btnTime[i] = millis();
      if (p) return i;
    }
  }
  return -1;
}

// ================= LINE READERS (ESP + BT, BT works without newline) =================
struct LineBuf { char b[32]; uint8_t n; unsigned long t; };
LineBuf espL, btL;
bool readLine(Stream& s, LineBuf& L) {
  while (s.available()) {
    char c = s.read();
    if (c == '\n' || c == '\r') { if (L.n) { L.b[L.n] = 0; L.n = 0; return true; } }
    else if (L.n < 31) { L.b[L.n++] = toupper(c); L.t = millis(); }
  }
  if (L.n && millis() - L.t > 150) { L.b[L.n] = 0; L.n = 0; return true; }
  return false;
}

uint8_t pollDuringTest() {          // 0 none, 1 abort, 2 skip
  int8_t b = getButton();
  if (b == B_EXIT) return 1;
  if (b == B_SELECT) return 2;
  if (readLine(ESP_SERIAL, espL) && espL.b[0] == 'X') return 1;
  if (!btBusy && readLine(BT_SERIAL, btL) && btL.b[0] == 'X') return 1;
  return 0;
}
bool waitMs(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) { uint8_t p = pollDuringTest(); if (p == 1) return true; if (p == 2) return false; }
  return false;
}

// ================= OLED =================
const char* markTxt(int8_t r) { return r == 1 ? "PASS" : r == 0 ? "FAIL" : r == -1 ? " --" : ""; }
void fixTop(uint8_t pos, uint8_t& top) { if (pos < top) top = pos; if (pos >= top + 4) top = pos - 3; }
void addName(uint8_t i, char* b) { strcpy_P(b, (PGM_P)pgm_read_ptr(&ADD_NAME[i])); }
PGM_P addWire(uint8_t i) { return (PGM_P)pgm_read_ptr(&ADD_WIRE[i]); }

void drawList(bool add) {
  uint8_t n = add ? NUM_ADD : MENU_N, pos = add ? addPos : menuPos, top = add ? addTop : menuTop;
  char b[20];
  oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0); oled.print(add ? F("ADD-ON SENSOR") : F("SENSOR TESTER"));
  oled.setCursor(98, 0); oled.print(pos + 1); oled.print('/'); oled.print(n);
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
  for (uint8_t r = 0; r < 4; r++) {
    uint8_t i = top + r; if (i >= n) break;
    uint8_t y = 12 + r * 10;
    int8_t m;
    if (add) { addName(i, b); m = addRes[i]; }
    else if (i < NUM_TESTS) { strcpy(b, NAMES[i]); m = results[i]; }
    else if (i == M_ADDON) { strcpy(b, "ADD-ON SENSORS >"); m = -2; }
    else if (i == M_MCU) { strcpy(b, "NANO MCU TEST >"); m = mcuRes; }
    else { strcpy(b, "NANO LED BLINK >"); m = -2; }
    if (i == pos) { oled.fillRect(0, y - 1, 128, 10, SSD1306_WHITE); oled.setTextColor(SSD1306_BLACK); }
    else oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(2, y); oled.print(b);
    oled.setCursor(104, y); oled.print(markTxt(m));
  }
  oled.setTextColor(SSD1306_WHITE); oled.setCursor(0, 56);
  oled.print(add ? F("SEL=wiring EXIT=back") : F("SEL=test  BTN5=ALL"));
  oled.display();
}
void drawMenu() { drawList(false); }

uint8_t pLines(PGM_P p) {
  uint8_t n = 1; char c;
  while ((c = pgm_read_byte(p++))) if (c == '|') n++;
  return n;
}
void pLine(PGM_P p, uint8_t ln, char* out) {
  uint8_t cur = 0, k = 0; char c;
  while ((c = pgm_read_byte(p++))) {
    if (c == '|') { if (cur == ln) break; cur++; continue; }
    if (cur == ln && k < 21) out[k++] = c;
  }
  out[k] = 0;
}
void drawWiring(bool mcu) {
  char b[22]; PGM_P w = mcu ? wMcu : addWire(addPos); uint8_t n = pLines(w);
  oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);
  if (mcu) oled.print(mcuBlinkOnly ? F("NANO LED BLINK") : F("NANO MCU TEST")); else { addName(addPos, b); oled.print(b); }
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
  for (uint8_t r = 0; r < 4 && wireTop + r < n; r++) { pLine(w, wireTop + r, b); oled.setCursor(0, 12 + r * 10); oled.print(b); }
  oled.setCursor(0, 56); oled.print(!mcu ? F("SEL=Connected EXIT") : mcuBlinkOnly ? F("SEL=Load blink EXIT") : F("SEL=Flash+test EXIT"));
  oled.display();
}

// ================= STATUS LEDs + BUZZER =================
// Square wave on the buzzer pin: makes a passive buzzer sing and an active one beep.
// Bit-banged on purpose (tone() would clash with the Timer2 used by the encoder test).
void beep(uint16_t ms, uint16_t hz = 2500) {
  uint16_t half = 500000UL / hz;
  unsigned long n = (unsigned long)ms * 1000UL / (2UL * half);
  for (unsigned long i = 0; i < n; i++) {
    digitalWrite(PIN_BUZZ, HIGH); delayMicroseconds(half);
    digitalWrite(PIN_BUZZ, LOW);  delayMicroseconds(half);
  }
}
void click() { beep(15, 4000); }                         // key press / command received
void setLeds(bool pass, bool fail, bool busy) {
  digitalWrite(LED_PASS, pass); digitalWrite(LED_FAIL, fail); digitalWrite(LED_BUSY, busy);
}
void signalResult(uint8_t r) {                           // 1 pass, 0 fail, 2 stopped
  if (r == 1) { setLeds(1, 0, 0); beep(90, 2000); delay(60); beep(150, 3000); }          // rising "OK"
  else if (r == 0) { setLeds(0, 1, 0); for (uint8_t i = 0; i < 3; i++) { beep(120, 800); delay(80); } }  // 3 low beeps
  else { setLeds(0, 0, 0); beep(60, 1500); delay(80); beep(60, 1500); }                // 2 short = stopped
}
void signalEvent() { beep(50, 3500); }                   // sensor triggered / data / card seen
void statusSelfTest() {                                  // power-up: chase LEDs + beep
  const uint8_t l[3] = {LED_PASS, LED_FAIL, LED_BUSY};
  for (uint8_t i = 0; i < 3; i++) { digitalWrite(l[i], HIGH); delay(150); digitalWrite(l[i], LOW); }
  beep(80, 2500);
}

void progress(const char* prompt, const String& val, long msLeft) {
  if (millis() - lastDraw < 250) return;
  lastDraw = millis();
  digitalWrite(LED_PASS, LOW); digitalWrite(LED_FAIL, LOW);
  digitalWrite(LED_BUSY, !digitalRead(LED_BUSY));       // busy LED blinks while testing
  oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0); oled.print(curTitle);
  if (allMode) { oled.setCursor(98, 0); oled.print(curIdx + 1); oled.print('/'); oled.print(NUM_TESTS); }
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
  oled.setCursor(0, 12); oled.print(prompt);
  oled.setTextSize(2); oled.setCursor(0, 34); oled.print(val);
  oled.setTextSize(1); oled.setCursor(0, 56);
  if (msLeft >= 0) { oled.print(msLeft / 1000 + 1); oled.print(F("s ")); }
  oled.print(F("SEL=skip EXIT=end"));
  oled.display();
  ESP_SERIAL.print(F("S,")); ESP_SERIAL.print(curTitle); ESP_SERIAL.print(F(": "));
  ESP_SERIAL.print(prompt); ESP_SERIAL.print(F(" | ")); ESP_SERIAL.println(val);
  if (!btBusy && millis() - lastBtProg > 1000) {
    lastBtProg = millis();
    BT_SERIAL.print(curTitle); BT_SERIAL.print(F(": ")); BT_SERIAL.print(prompt);
    BT_SERIAL.print(F(" | ")); BT_SERIAL.println(val);
  }
}
void step(const char* prompt, const String& val) { lastDraw = 0; progress(prompt, val, -1); }

void drawResult(uint8_t r, const char* det) {
  oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0); oled.print(curTitle);
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
  oled.setTextSize(3); oled.setCursor(28, 13);
  oled.print(r == 1 ? "PASS" : (r == 0 ? "FAIL" : "STOP"));
  oled.setTextSize(1); oled.setCursor(0, 40); oled.print(det);
  oled.setCursor(0, 56); oled.print(allMode ? F("Next...") : F("Press any button"));
  oled.display();
  signalResult(r);
}

void drawSummary() {
  uint8_t pass = 0;
  for (uint8_t i = 0; i < NUM_TESTS; i++) if (results[i] == 1) pass++;
  oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0); oled.print(F("RESULT ")); oled.print(pass); oled.print('/'); oled.print(NUM_TESTS); oled.print(F(" PASS"));
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
  for (uint8_t r = 0; r < 4; r++) {
    uint8_t i = sumTop + r; if (i >= NUM_TESTS) break;
    oled.setCursor(2, 12 + r * 10); oled.print(NAMES[i]);
    oled.setCursor(104, 12 + r * 10); oled.print(markTxt(results[i]));
  }
  oled.setCursor(0, 56); oled.print(F("UP/DN scroll  EXIT"));
  oled.display();
}

// ================= HELPERS =================
bool analogFloating(uint8_t pin) {
  pinMode(pin, INPUT); delay(3); analogRead(pin);
  long a = 0; for (uint8_t i = 0; i < 8; i++) a += analogRead(pin); a /= 8;
  pinMode(pin, INPUT_PULLUP); delay(3); analogRead(pin);
  long b = 0; for (uint8_t i = 0; i < 8; i++) b += analogRead(pin); b /= 8;
  pinMode(pin, INPUT); delay(3);
  return (b > 1000 && (b - a) > 150);
}
float readDistanceCm(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW); delayMicroseconds(3);
  digitalWrite(trig, HIGH); delayMicroseconds(10); digitalWrite(trig, LOW);
  unsigned long us = pulseIn(echo, HIGH, 30000UL);
  return us ? us * 0.0343 / 2.0 : -1;
}
bool initBMP() {
  const uint8_t addr[2] = {0x76, 0x77}, ids[2] = {0x58, 0x60};
  for (uint8_t a = 0; a < 2; a++) for (uint8_t c = 0; c < 2; c++) if (bmp.begin(addr[a], ids[c])) return true;
  return false;
}
void resetAddPins() {
  const uint8_t p[8] = {X1, X2, X3, X4, X5, X6, X7, X8};
  for (uint8_t i = 0; i < 8; i++) pinMode(p[i], INPUT);
}
bool i2cRd(uint8_t a, uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(a); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(a, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
bool i2cWr(uint8_t a, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(a); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
bool isMpuId(uint8_t w) { return w == 0x68 || w == 0x70 || w == 0x71 || w == 0x72 || w == 0x73 || w == 0x98; }

// ================= GENERIC TESTS (1 pass, 0 fail, 2 abort) =================
uint8_t testAnalog(uint8_t pin, int8_t dpin, const char* prompt, unsigned long win, char* det) {
  if (analogFloating(pin)) { snprintf(det, DL, "A%d not connected", pin - A0); return 0; }
  if (dpin >= 0) pinMode(dpin, INPUT);
  int v = 0, mn = 1023, mx = 0; unsigned long t0 = millis();
  while (millis() - t0 < win) {
    v = analogRead(pin); if (v < mn) mn = v; if (v > mx) mx = v;
    String s = String(v); if (dpin >= 0) s += digitalRead(dpin) ? " D:H" : " D:L";
    progress(prompt, s, (long)win - (long)(millis() - t0));
    uint8_t p = pollDuringTest(); if (p == 1) return 2; if (p == 2) break;
  }
  if (mx < 3) { snprintf(det, DL, "Reads 0: check VCC"); return 0; }
  snprintf(det, DL, "V=%d range %d-%d", v, mn, mx); return 1;
}
uint8_t testDigital(uint8_t pin, const char* prompt, unsigned long tout, char* det) {
  pinMode(pin, INPUT);
  uint8_t last = digitalRead(pin); unsigned long t0 = millis();
  while (millis() - t0 < tout) {
    uint8_t v = digitalRead(pin);
    if (v != last) {
      snprintf(det, DL, "Triggered %s->%s", last ? "HIGH" : "LOW", v ? "HIGH" : "LOW");
      lastDraw = 0; progress("TRIGGER DETECTED!", v ? "HIGH" : "LOW", -1); signalEvent(); delay(450); return 1;
    }
    progress(prompt, v ? "HIGH" : "LOW", (long)tout - (long)(millis() - t0));
    uint8_t p = pollDuringTest(); if (p == 1) return 2; if (p == 2) break;
  }
  snprintf(det, DL, "No change, stuck %s", last ? "HIGH" : "LOW"); return 0;
}
uint8_t testSonar(uint8_t trig, uint8_t echo, unsigned long win, char* det) {
  pinMode(trig, OUTPUT); pinMode(echo, INPUT);
  uint8_t ok = 0, tot = 0; float last = -1; unsigned long t0 = millis();
  while (millis() - t0 < win) {
    float d = readDistanceCm(trig, echo); tot++;
    if (d >= 2 && d <= 400) { ok++; last = d; }
    progress("Point at object 5-200cm", d < 0 ? String("NO ECHO") : String(d, 1) + "cm", (long)win - (long)(millis() - t0));
    uint8_t p = pollDuringTest(); if (p == 1) return 2; if (p == 2) break;
    delay(60);
  }
  if (ok >= 3) { snprintf(det, DL, "%dcm, %d/%d echoes", (int)last, ok, tot); return 1; }
  snprintf(det, DL, "No echo %d/%d wiring?", ok, tot); return 0;
}
uint8_t testDHT(DHT& d, char* det) {
  for (uint8_t k = 0; k < 3; k++) {
    float h = d.readHumidity(), t = d.readTemperature();
    if (!isnan(h) && !isnan(t) && h > 0 && h <= 100 && t > -40 && t < 80) {
      lastDraw = 0; progress("Reading DHT...", String(t, 1) + "C " + String((int)h) + "%", -1);
      snprintf(det, DL, "T=%dC H=%d%%", (int)t, (int)h); return 1;
    }
    lastDraw = 0; progress("Reading DHT...", "retry " + String(k + 1), -1);
    if (waitMs(2100)) return 2;
  }
  snprintf(det, DL, "No data: check DATA pin"); return 0;
}
uint8_t testBMP(char* det) {
  if (!bmpOk) bmpOk = initBMP();
  if (!bmpOk) { snprintf(det, DL, "Not found 0x76/0x77"); return 0; }
  float t = bmp.readTemperature(), p = bmp.readPressure() / 100.0;
  lastDraw = 0; progress("Reading BMP280...", String((int)p) + "hPa", -1);
  if (waitMs(800)) return 2;
  if (p > 300 && p < 1100 && t > -40 && t < 85) { snprintf(det, DL, "T=%dC P=%dhPa", (int)t, (int)p); return 1; }
  snprintf(det, DL, "Bad data P=%d", (int)p); return 0;
}
uint8_t testServo(char* det) {
  servo.attach(PIN_SERVO);
  const uint8_t ang[5] = {90, 0, 90, 180, 90};
  for (uint8_t i = 0; i < 5; i++) {
    servo.write(ang[i]); lastDraw = 0; progress("Watch servo move", String(ang[i]) + " deg", -1);
    if (waitMs(700)) { servo.detach(); return 2; }
  }
  servo.detach(); snprintf(det, DL, "Swept 0-180 (visual)"); return 1;
}

// HC-05: tries 9600 and 38400, saves working baud
uint8_t btEnd(uint8_t r) { BT_SERIAL.end(); BT_SERIAL.begin(btBaud); btBusy = false; return r; }
uint8_t testBT(unsigned long tout, char* det) {
  btBusy = true;
  const long bauds[2] = {9600, 38400};
  uint8_t bi = (btBaud == 38400);
  BT_SERIAL.end(); BT_SERIAL.begin(bauds[bi]);
  unsigned long t0 = millis(), lastSend = 0, lastSw = millis();
  while (BT_SERIAL.available()) BT_SERIAL.read();
  while (millis() - t0 < tout) {
    if (millis() - lastSw > 5000) { lastSw = millis(); bi ^= 1; BT_SERIAL.end(); BT_SERIAL.begin(bauds[bi]); }
    if (millis() - lastSend > 1000) {
      lastSend = millis();
      BT_SERIAL.print(F("HC-05 TEST @")); BT_SERIAL.print(bauds[bi]); BT_SERIAL.println(F(" - send any key"));
    }
    while (BT_SERIAL.available()) {
      char c = BT_SERIAL.read();
      if (c >= 32 && c <= 126) {                     // clean char = correct baud
        delay(50); while (BT_SERIAL.available()) BT_SERIAL.read();
        btBaud = bauds[bi]; EEPROM.put(0, btBaud);
        BT_SERIAL.println(F("HC-05 OK - data received"));
        snprintf(det, DL, "Got '%c' @%ld", c, btBaud);
        lastDraw = 0; progress("DATA RECEIVED!", String(c), -1); signalEvent(); delay(450);
        btBusy = false; return 1;                    // keep working baud
      }
    }
    progress("Connect app, send any key", String(bauds[bi]), (long)tout - (long)(millis() - t0));
    uint8_t p = pollDuringTest(); if (p == 1) return btEnd(2); if (p == 2) break;
  }
  snprintf(det, DL, "No data 9600/38400"); return btEnd(0);
}

// ================= ADD-ON SPECIFIC TESTS =================
uint8_t testJoy(char* det) {
  int mnx = 1023, mxx = 0, mny = 1023, mxy = 0; bool sw = false;
  pinMode(X3, INPUT_PULLUP);
  unsigned long t0 = millis(), w = 15000;
  while (millis() - t0 < w) {
    int x = analogRead(X1), y = analogRead(X2);
    mnx = min(mnx, x); mxx = max(mxx, x); mny = min(mny, y); mxy = max(mxy, y);
    if (!digitalRead(X3)) sw = true;
    progress("Move stick all ways + press", String(x) + "," + String(y) + (sw ? " SW" : ""), (long)w - (long)(millis() - t0));
    if (mxx - mnx > 600 && mxy - mny > 600 && sw) break;
    uint8_t p = pollDuringTest(); if (p == 1) return 2; if (p == 2) break;
  }
  snprintf(det, DL, "X%d Y%d SW:%s", mxx - mnx, mxy - mny, sw ? "OK" : "NO");
  return (mxx - mnx > 600 && mxy - mny > 600) ? 1 : 0;
}

bool owReset(uint8_t p) {
  digitalWrite(p, LOW); pinMode(p, OUTPUT); delayMicroseconds(480);
  noInterrupts(); pinMode(p, INPUT); delayMicroseconds(70); bool pr = !digitalRead(p); interrupts();
  delayMicroseconds(410); return pr;
}
void owWrite(uint8_t p, uint8_t v) {
  for (uint8_t i = 0; i < 8; i++) {
    noInterrupts(); digitalWrite(p, LOW); pinMode(p, OUTPUT);
    if (v & 1) { delayMicroseconds(6); pinMode(p, INPUT); interrupts(); delayMicroseconds(64); }
    else { delayMicroseconds(60); pinMode(p, INPUT); interrupts(); delayMicroseconds(10); }
    v >>= 1;
  }
}
uint8_t owRead(uint8_t p) {
  uint8_t v = 0;
  for (uint8_t i = 0; i < 8; i++) {
    noInterrupts(); digitalWrite(p, LOW); pinMode(p, OUTPUT); delayMicroseconds(3);
    pinMode(p, INPUT); delayMicroseconds(10); if (digitalRead(p)) v |= (1 << i); interrupts();
    delayMicroseconds(53);
  }
  return v;
}
uint8_t testDS(char* det) {
  lastDraw = 0; progress("Reading DS18B20...", "...", -1);
  if (!owReset(X3)) { snprintf(det, DL, "No presence: 4.7k?"); return 0; }
  owWrite(X3, 0x33); uint8_t fam = owRead(X3);
  owReset(X3); owWrite(X3, 0xCC); owWrite(X3, 0x44);
  if (waitMs(800)) return 2;
  owReset(X3); owWrite(X3, 0xCC); owWrite(X3, 0xBE);
  uint8_t lo = owRead(X3), hi = owRead(X3);
  float t = (int16_t)((hi << 8) | lo) / 16.0;
  lastDraw = 0; progress("DS18B20", String(t, 1) + "C", -1); delay(800);
  if ((fam == 0x28 || fam == 0x10 || fam == 0x22) && t > -55 && t < 125) {
    snprintf(det, DL, "Fam 0x%02X T=%dC", fam, (int)t); return 1;
  }
  snprintf(det, DL, "Bad data fam 0x%02X", fam); return 0;
}

uint8_t testHX(char* det) {
  pinMode(X3, INPUT); pinMode(X4, OUTPUT); digitalWrite(X4, LOW);
  long mn = 0x7FFFFFFF, mx = -0x7FFFFFFF, v = 0; uint8_t n = 0;
  unsigned long t0 = millis(), w = 6000;
  while (millis() - t0 < w) {
    unsigned long tr = millis(); bool ready = false;
    while (millis() - tr < 500) if (!digitalRead(X3)) { ready = true; break; }
    if (ready) {
      v = 0;
      noInterrupts();
      for (uint8_t i = 0; i < 24; i++) { digitalWrite(X4, HIGH); delayMicroseconds(1); v = (v << 1) | digitalRead(X3); digitalWrite(X4, LOW); delayMicroseconds(1); }
      digitalWrite(X4, HIGH); delayMicroseconds(1); digitalWrite(X4, LOW);
      interrupts();
      if (v & 0x800000) v |= 0xFF000000;
      n++; if (v < mn) mn = v; if (v > mx) mx = v;
    }
    progress("Press on load cell", ready ? String(v) : String("NOT READY"), (long)w - (long)(millis() - t0));
    uint8_t p = pollDuringTest(); if (p == 1) return 2; if (p == 2) break;
  }
  if (n < 3) { snprintf(det, DL, "HX711 not ready"); return 0; }
  if (mn == mx && (mn == -1 || mn == 0x7FFFFF)) { snprintf(det, DL, "Stuck: check cell"); return 0; }
  snprintf(det, DL, "Raw %ld, span %ld", v, mx - mn); return 1;
}

// Rotary encoder: Timer2 samples CLK/DT every 1 ms, so OLED refresh never misses a click.
// (X3 moved off D2, and the Mega has no free external-interrupt pin left: 18/19 = HC-05, 20/21 = I2C)
volatile int encCw = 0, encCcw = 0;
volatile uint8_t encLast = 1;
ISR(TIMER2_COMPA_vect) {
  uint8_t c = digitalRead(X3);
  if (encLast && !c) { if (digitalRead(X4)) encCw++; else encCcw++; }   // CLK falling edge
  encLast = c;
}
void encTimer(bool on) {
  noInterrupts();
  if (on) {                                   // CTC, /64, OCR2A=249 -> 1 kHz
    TCCR2A = _BV(WGM21); TCCR2B = _BV(CS22); OCR2A = 249; TCNT2 = 0;
    TIFR2 = _BV(OCF2A); TIMSK2 = _BV(OCIE2A);
  } else {                                    // back to Arduino default (phase-correct PWM, /64)
    TIMSK2 = 0; TCCR2A = _BV(WGM20); TCCR2B = _BV(CS22);
  }
  interrupts();
}
uint8_t testEnc(char* det) {
  pinMode(X3, INPUT_PULLUP); pinMode(X4, INPUT_PULLUP);
  encCw = encCcw = 0; encLast = digitalRead(X3);
  encTimer(true);
  unsigned long t0 = millis(), w = 12000; int cw = 0, ccw = 0; uint8_t res = 0xFF;
  while (millis() - t0 < w) {
    noInterrupts(); cw = encCw; ccw = encCcw; interrupts();
    progress("Turn knob both ways", "R" + String(cw) + " L" + String(ccw), (long)w - (long)(millis() - t0));
    if (cw >= 3 && ccw >= 3) break;
    uint8_t p = pollDuringTest(); if (p == 1) { res = 2; break; } if (p == 2) break;
  }
  encTimer(false);
  if (res == 2) return 2;
  snprintf(det, DL, "CW %d  CCW %d", cw, ccw);
  return (cw + ccw >= 4) ? 1 : 0;
}

// Relay / buzzer / LED: output toggle (visual / audible check)
uint8_t testOut(char* det) {
  pinMode(X4, OUTPUT);
  for (uint8_t i = 0; i < 6; i++) {
    digitalWrite(X4, (i & 1) ? LOW : HIGH);
    step("Watch / listen output", (i & 1) ? "OFF" : "ON");
    if (waitMs(600)) { digitalWrite(X4, LOW); return 2; }
  }
  digitalWrite(X4, LOW); pinMode(X4, INPUT);
  snprintf(det, DL, "Toggled 3x (visual)"); return 1;
}

// MPU6050 / MPU6500 / MPU9250 on I2C
uint8_t testMPU(char* det) {
  uint8_t a = 0, id = 0;
  for (uint8_t k = 0; k < 2 && !a; k++) if (i2cRd(0x68 + k, 0x75, &id, 1) && isMpuId(id)) a = 0x68 + k;
  if (!a) { snprintf(det, DL, "No MPU at 0x68/0x69"); return 0; }
  i2cWr(a, 0x6B, 0x00); i2cWr(a, 0x1C, 0x00); delay(100);   // wake, +-2g
  int16_t mn[3] = {32767, 32767, 32767}, mx[3] = {-32768, -32768, -32768};
  bool gOk = false; int gx100 = 0; long range = 0;
  unsigned long t0 = millis(), w = 10000;
  while (millis() - t0 < w) {
    uint8_t b[6];
    if (!i2cRd(a, 0x3B, b, 6)) { snprintf(det, DL, "MPU read error"); return 0; }
    int16_t v[3];
    for (uint8_t i = 0; i < 3; i++) {
      v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
      if (v[i] < mn[i]) mn[i] = v[i];
      if (v[i] > mx[i]) mx[i] = v[i];
      if ((long)mx[i] - mn[i] > range) range = (long)mx[i] - mn[i];
    }
    float g = sqrt((float)v[0] * v[0] + (float)v[1] * v[1] + (float)v[2] * v[2]) / 16384.0;
    gx100 = (int)(g * 100);
    if (g > 0.7 && g < 1.3) gOk = true;
    progress("Tilt board (0.1g)", String(v[0] / 1638) + " " + String(v[1] / 1638) + " " + String(v[2] / 1638), (long)w - (long)(millis() - t0));
    if (gOk && range > 8000) break;
    uint8_t p = pollDuringTest(); if (p == 1) return 2; if (p == 2) break;
    delay(50);
  }
  if (!gOk) { snprintf(det, DL, "ID %02X bad |g|=%d.%02d", id, gx100 / 100, gx100 % 100); return 0; }
  snprintf(det, DL, "ID 0x%02X %s", id, range > 8000 ? "tilt OK" : "1g OK, still"); return 1;
}

// RC522 RFID (bit-banged SPI on X5..X8, RST on X4)
uint8_t spiX(uint8_t v) {
  uint8_t r = 0;
  for (uint8_t i = 0; i < 8; i++) {
    digitalWrite(X6, (v & 0x80) ? HIGH : LOW); v <<= 1;
    digitalWrite(X5, HIGH); r = (r << 1) | digitalRead(X7); digitalWrite(X5, LOW);
  }
  return r;
}
void rcW(uint8_t reg, uint8_t v) { digitalWrite(X8, LOW); spiX((reg << 1) & 0x7E); spiX(v); digitalWrite(X8, HIGH); }
uint8_t rcR(uint8_t reg) { digitalWrite(X8, LOW); spiX(((reg << 1) & 0x7E) | 0x80); uint8_t v = spiX(0); digitalWrite(X8, HIGH); return v; }
bool rcWakeCard() {                       // send WUPA, expect 2-byte ATQA
  rcW(0x01, 0x00); rcW(0x04, 0x7F); rcW(0x0A, 0x80);
  rcW(0x09, 0x52); rcW(0x0D, 0x07); rcW(0x01, 0x0C); rcW(0x0D, 0x87);
  unsigned long t = millis(); uint8_t irq = 0;
  while (millis() - t < 40) { irq = rcR(0x04); if (irq & 0x31) break; }
  rcW(0x0D, 0x00);
  if (!(irq & 0x30)) return false;
  if (rcR(0x06) & 0x13) return false;
  return rcR(0x0A) == 2;
}
uint8_t testRC522(char* det) {
  pinMode(X5, OUTPUT); digitalWrite(X5, LOW); pinMode(X6, OUTPUT); pinMode(X7, INPUT);
  pinMode(X8, OUTPUT); digitalWrite(X8, HIGH);
  pinMode(X4, OUTPUT); digitalWrite(X4, LOW); delay(10); digitalWrite(X4, HIGH); delay(50);
  rcW(0x01, 0x0F); delay(50);                                  // soft reset
  uint8_t ver = rcR(0x37);
  if (!(ver == 0x88 || ver == 0x90 || ver == 0x91 || ver == 0x92 || ver == 0x12 || ver == 0xB2)) {
    snprintf(det, DL, "No SPI reply ver 0x%02X", ver); return 0;
  }
  rcW(0x2A, 0x80); rcW(0x2B, 0xA9); rcW(0x2C, 0x03); rcW(0x2D, 0xE8);
  rcW(0x15, 0x40); rcW(0x11, 0x3D); rcW(0x14, rcR(0x14) | 0x03);  // antenna on
  unsigned long t0 = millis(), w = 10000;
  while (millis() - t0 < w) {
    if (rcWakeCard()) { step("CARD DETECTED!", "OK"); signalEvent(); delay(450); snprintf(det, DL, "Ver 0x%02X card OK", ver); return 1; }
    progress("Tap a card / tag", "Ver " + String(ver, HEX), (long)w - (long)(millis() - t0));
    uint8_t p = pollDuringTest(); if (p == 1) return 2; if (p == 2) break;
    delay(30);
  }
  snprintf(det, DL, "SPI OK 0x%02X, no card", ver); return 0;
}

// UART module (GPS / RDM6300 / PMS5003) at 9600 on X2 (RX) / X4 (TX)
uint8_t testUART(char* det) {
  SoftwareSerial ss(X2, X4); ss.begin(9600);
  uint16_t tot = 0; char prev = 0; bool nmea = false, pms = false;
  unsigned long t0 = millis(), w = 8000;
  while (millis() - t0 < w) {
    while (ss.available()) {
      char c = ss.read(); tot++;
      if (prev == '$' && c == 'G') nmea = true;
      if (prev == 0x42 && c == 0x4D) pms = true;
      prev = c;
    }
    progress("Waiting UART @9600", String(tot) + " bytes", (long)w - (long)(millis() - t0));
    if (tot > 200) break;
    uint8_t p = pollDuringTest(); if (p == 1) { ss.end(); return 2; } if (p == 2) break;
  }
  ss.end();
  if (tot < 5) { snprintf(det, DL, "No data: TX->A9 9600?"); return 0; }
  snprintf(det, DL, "%u bytes %s", tot, nmea ? "NMEA GPS" : pms ? "PMS frame" : "received"); return 1;
}

// I2C scanner
const char* i2cGuess(uint8_t a) {
  switch (a) {
    case 0x27: case 0x3F: return "LCD";
    case 0x68: return "MPU/RTC"; case 0x69: return "MPU";
    case 0x50: case 0x57: return "EEPROM";
    case 0x48: return "ADS1115"; case 0x23: return "BH1750";
    case 0x29: return "VL53L0X"; case 0x5A: return "MLX90614";
    case 0x1E: return "HMC5883"; case 0x0D: return "QMC5883";
    case 0x53: return "ADXL345"; case 0x40: return "INA219";
    case 0x20: return "PCF8574"; case 0x3D: return "OLED";
    default: return "";
  }
}
uint8_t testI2C(char* det) {
  uint8_t found[8], nf = 0;
  unsigned long t0 = millis(), w = 4000;
  while (millis() - t0 < w) {
    for (uint8_t a = 1; a < 127; a++) {
      if (a == 0x3C || a == 0x76 || a == 0x77) continue;     // onboard OLED + BMP280
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) {
        bool dup = false; for (uint8_t i = 0; i < nf; i++) if (found[i] == a) dup = true;
        if (!dup && nf < 8) found[nf++] = a;
      }
    }
    char b[12];
    if (nf) snprintf(b, sizeof(b), "0x%02X %s", found[0], i2cGuess(found[0])); else strcpy(b, "none");
    progress("Scanning I2C bus", String(b), (long)w - (long)(millis() - t0));
    uint8_t p = pollDuringTest(); if (p == 1) return 2; if (p == 2) break;
  }
  if (!nf) { snprintf(det, DL, "No device: check X9/X10"); return 0; }
  if (nf == 1) snprintf(det, DL, "0x%02X %s", found[0], i2cGuess(found[0]));
  else snprintf(det, DL, "%d dev: 0x%02X 0x%02X%s", nf, found[0], found[1], nf > 2 ? ".." : "");
  return 1;
}

// RTC DS3231 / DS1307 at 0x68
uint8_t bcd(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
uint8_t toBcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }
void rtcSetCompileTime() {
  const char* mon = "JanFebMarAprMayJunJulAugSepOctNovDec"; char m[4];
  memcpy(m, __DATE__, 3); m[3] = 0;
  const char* f = strstr(mon, m); uint8_t mo = f ? (f - mon) / 3 + 1 : 1;
  uint8_t d = atoi(__DATE__ + 4), y = atoi(__DATE__ + 9);
  uint8_t h = atoi(__TIME__), mi = atoi(__TIME__ + 3), s = atoi(__TIME__ + 6);
  Wire.beginTransmission(0x68); Wire.write((uint8_t)0);
  Wire.write(toBcd(s)); Wire.write(toBcd(mi)); Wire.write(toBcd(h)); Wire.write((uint8_t)1);
  Wire.write(toBcd(d)); Wire.write(toBcd(mo)); Wire.write(toBcd(y));
  Wire.endTransmission();
}
uint8_t rtcHour(uint8_t r) { return (r & 0x40) ? (bcd(r & 0x1F) % 12 + ((r & 0x20) ? 12 : 0)) : bcd(r & 0x3F); }
uint8_t testRTC(char* det) {
  uint8_t r[7], id = 0;
  if (i2cRd(0x68, 0x75, &id, 1) && isMpuId(id)) { snprintf(det, DL, "0x68 is MPU, not RTC"); return 0; }
  if (!i2cRd(0x68, 0, r, 7)) { snprintf(det, DL, "No RTC at 0x68"); return 0; }
  bool lost = (r[0] & 0x80) || bcd(r[0] & 0x7F) > 59 || bcd(r[1] & 0x7F) > 59 ||
              bcd(r[4] & 0x3F) == 0 || bcd(r[4] & 0x3F) > 31 ||
              bcd(r[5] & 0x1F) == 0 || bcd(r[5] & 0x1F) > 12 || bcd(r[6]) < 24;
  if (lost) { rtcSetCompileTime(); delay(20); }
  if (!i2cRd(0x68, 0, r, 7)) { snprintf(det, DL, "RTC read error"); return 0; }
  uint8_t s0 = bcd(r[0] & 0x7F), s1 = s0;
  unsigned long t0 = millis(), w = 3000;
  while (millis() - t0 < w) {
    if (!i2cRd(0x68, 0, r, 7)) { snprintf(det, DL, "RTC read error"); return 0; }
    s1 = bcd(r[0] & 0x7F);
    char b[10]; snprintf(b, sizeof(b), "%02d:%02d:%02d", rtcHour(r[2]), bcd(r[1] & 0x7F), s1);
    progress(lost ? "Time lost -> set now" : "Reading RTC time", String(b), (long)w - (long)(millis() - t0));
    uint8_t p = pollDuringTest(); if (p == 1) return 2; if (p == 2) break;
  }
  if ((s1 + 60 - s0) % 60 < 2) { snprintf(det, DL, "Not ticking: crystal?"); return 0; }
  snprintf(det, DL, "%02d:%02d:%02d %02d/%02d/%02d%s", rtcHour(r[2]), bcd(r[1] & 0x7F), s1,
           bcd(r[4] & 0x3F), bcd(r[5] & 0x1F), bcd(r[6]), lost ? " set" : "");
  return 1;
}

// ================= NANO MCU TEST: ISP PROGRAMMER (bit-banged) =================
uint8_t ispX(uint8_t v) {
  uint8_t r = 0;
  for (uint8_t i = 0; i < 8; i++) {
    digitalWrite(ISP_MOSI, (v & 0x80) ? HIGH : LOW); v <<= 1;
    delayMicroseconds(4);
    digitalWrite(ISP_SCK, HIGH); delayMicroseconds(4);
    r = (r << 1) | (digitalRead(ISP_MISO) ? 1 : 0);
    digitalWrite(ISP_SCK, LOW);
  }
  return r;
}
uint8_t ispCmd(uint8_t a, uint8_t b, uint8_t c, uint8_t d) { ispX(a); ispX(b); ispX(c); return ispX(d); }
void ispEnd() {
  pinMode(ISP_MOSI, INPUT); pinMode(ISP_SCK, INPUT); pinMode(ISP_MISO, INPUT);
  pinMode(ISP_RST, INPUT);                       // release: Nano's own 10k pull-up -> runs
}
bool ispBegin() {
  pinMode(ISP_MISO, INPUT);
  pinMode(ISP_SCK, OUTPUT); digitalWrite(ISP_SCK, LOW);
  pinMode(ISP_MOSI, OUTPUT); digitalWrite(ISP_MOSI, LOW);
  pinMode(ISP_RST, OUTPUT); digitalWrite(ISP_RST, LOW);
  delay(30);
  for (uint8_t t = 0; t < 6; t++) {
    ispX(0xAC); ispX(0x53); uint8_t echo = ispX(0x00); ispX(0x00);
    if (echo == 0x53) return true;
    digitalWrite(ISP_RST, HIGH); delayMicroseconds(100); digitalWrite(ISP_RST, LOW); delay(30);
  }
  return false;
}
bool ispWait() {                                  // poll RDY/BSY
  unsigned long t = millis();
  while (millis() - t < 60) if (!(ispCmd(0xF0, 0, 0, 0) & 1)) return true;
  return false;
}
uint8_t flashRd(uint16_t a) { uint16_t w = a >> 1; return ispCmd((a & 1) ? 0x28 : 0x20, w >> 8, w & 0xFF, 0); }
void pageWr(uint16_t byteAddr, const uint8_t* pg) {   // 328P page = 64 words = 128 bytes
  bool blank = true; for (uint8_t i = 0; i < 128; i++) if (pg[i] != 0xFF) { blank = false; break; }
  if (blank) return;
  for (uint8_t i = 0; i < 64; i++) { ispCmd(0x40, 0, i, pg[2 * i]); ispCmd(0x48, 0, i, pg[2 * i + 1]); }
  uint16_t w = byteAddr >> 1;
  ispCmd(0x4C, w >> 8, w & 0xFF, 0);
  delay(5); ispWait();
}
struct NanoRes { uint8_t best; bool rx; uint8_t last; uint8_t badTx; int badRx; };
int nanoWait(Stream* s, unsigned long ms) {
  unsigned long t = millis();
  while (millis() - t < ms) if (s->available()) return s->read();
  return -1;
}
// Echo test: send 0x5A until the Nano answers 0xA5, then 16 pattern bytes; each must come back inverted.
// Input is flushed before every byte so one glitch can't shift all later bytes; pattern is tried 3x.
// swapped=false: hardware Serial3 (TX3=14 -> Nano D0, RX3=15 <- Nano D1)
// swapped=true : SoftwareSerial with pins reversed, to detect wires connected the wrong way round
NanoRes nanoUart(bool swapped, unsigned long w) {
  const uint8_t pat[16] = {0x00, 0xFF, 0x55, 0xAA, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 'N', 'A', 'N', 'O'};
  NanoRes res = {0, false, 0, 0, -2};
  SoftwareSerial soft(14, 15);                    // RX=14, TX=15 (both are PCINT pins on the Mega)
  Stream* s;
  if (swapped) { soft.begin(NANO_BAUD); s = &soft; } else { NANO_SERIAL.begin(NANO_BAUD); s = &NANO_SERIAL; }
  unsigned long t0 = millis(); uint8_t tries = 0;
  while (millis() - t0 < w && res.best < 16 && tries < 3) {
    while (s->available()) { res.last = s->read(); res.rx = true; }
    s->write((uint8_t)0x5A);
    int r = nanoWait(s, 80);
    if (r >= 0) { res.rx = true; res.last = r; }
    if (r == 0xA5) {
      tries++;
      uint8_t ok = 0; uint8_t bTx = 0; int bRx = -2;
      for (uint8_t i = 0; i < 16; i++) {
        delay(3); while (s->available()) s->read();   // drop any stray byte
        s->write(pat[i]);
        int g = nanoWait(s, 50);
        if (g == (uint8_t)(~pat[i])) ok++;
        else if (bRx == -2) { bTx = pat[i]; bRx = g; }
      }
      if (ok > res.best || res.badRx == -2) { res.best = ok; res.badTx = bTx; res.badRx = bRx; }
    }
    if (!swapped) progress("UART test, LED blinks", String(res.best) + "/16" + (res.rx ? "" : " no rx"), (long)w - (long)(millis() - t0));
    delay(100);
  }
  if (swapped) soft.end(); else NANO_SERIAL.end();
  pinMode(14, INPUT); pinMode(15, INPUT);
  return res;
}
// Program a small app into the Nano over ISP, keeping its bootloader.
// Returns 1 OK, 0 fail (det filled), 2 stopped by user (only possible before erase).
uint8_t nanoFlash(const uint8_t* app, uint16_t appLen, const char* what, bool confirm, char* det) {
  char b[48];
  // ---- 1. enter programming mode, identify chip ----
  step("Entering ISP mode", "...");
  if (!ispBegin()) { ispEnd(); snprintf(det, DL, "No ISP reply: wiring?"); return 0; }
  uint8_t s1 = ispCmd(0x30, 0, 0, 0), s2 = ispCmd(0x30, 0, 1, 0), s3 = ispCmd(0x30, 0, 2, 0);
  uint8_t lf = ispCmd(0x50, 0, 0, 0), hf = ispCmd(0x58, 0x08, 0, 0), ef = ispCmd(0x50, 0x08, 0, 0), lk = ispCmd(0x58, 0, 0, 0);
  const char* chip = NULL;
  if (s1 == 0x1E && s2 == 0x95) chip = (s3 == 0x0F) ? "ATmega328P" : (s3 == 0x14) ? "ATmega328" : (s3 == 0x16) ? "ATmega328PB" : NULL;
  if (confirm) {
    snprintf(b, sizeof(b), "V,%s %02X%02X%02X L:%02X H:%02X E:%02X LK:%02X", chip ? chip : "Unknown", s1, s2, s3, lf, hf, ef, lk);
    ESP_SERIAL.println(b); Serial.println(b);
  }
  if (!chip) { ispEnd(); snprintf(det, DL, "Bad sig %02X %02X %02X", s1, s2, s3); return 0; }
  if ((lk & 0x03) != 0x03) { ispEnd(); snprintf(det, DL, "Chip locked LK:%02X", lk); return 0; }
  step(chip, "SIG OK");

  // ---- 2. back up the bootloader (so USB upload still works afterwards) ----
  static const uint16_t bootWords[4] = {2048, 1024, 512, 256};
  uint16_t bootStart = 0x8000 - bootWords[(hf >> 1) & 3] * 2, first = 0x8000;
  for (uint16_t a = bootStart; a < 0x8000; a++) {
    if ((a & 0x7F) == 0) progress("Reading bootloader", String(a, HEX), -1);
    if (flashRd(a) != 0xFF) { first = a; break; }
  }
  uint16_t bkStart = first & 0xFF80, bkLen = 0x8000 - bkStart;
  if (bkLen > BK_MAX) { ispEnd(); snprintf(det, DL, "Boot %uB too big, kept", bkLen); return 0; }
  for (uint16_t i = 0; i < bkLen; i++) {
    bkBuf[i] = flashRd(bkStart + i);
    if ((i & 0x7F) == 0) progress("Backing up boot", String(i) + "/" + String(bkLen), -1);
  }
  if (bkStart <= appLen) { ispEnd(); snprintf(det, DL, "Boot overlaps app"); return 0; }

  if (confirm) {      // last chance to cancel - after this point flashing never aborts half-way
    step("Erase+flash, no abort", String(bkLen) + "B boot");
    if (waitMs(1500)) { ispEnd(); snprintf(det, DL, "Stopped before erase"); return 2; }
  }
  // ---- 3. chip erase ----
  ispCmd(0xAC, 0x80, 0, 0); delay(20); ispWait();
  // ---- 4. write app at 0x0000 ----
  uint8_t pg[128];
  for (uint16_t a = 0; a < appLen; a += 128) {
    for (uint8_t i = 0; i < 128; i++) pg[i] = (a + i < appLen) ? pgm_read_byte(&app[a + i]) : 0xFF;
    pageWr(a, pg);
  }
  step(what, String(appLen) + "B");
  // ---- 5. restore bootloader ----
  for (uint16_t off = 0; off < bkLen; off += 128) {
    memcpy(pg, bkBuf + off, 128); pageWr(bkStart + off, pg);
    progress("Restoring boot", String(off + 128) + "/" + String(bkLen), -1);
  }
  // ---- 6. verify ----
  for (uint16_t a = 0; a < appLen; a++)
    if (flashRd(a) != pgm_read_byte(&app[a])) { ispEnd(); snprintf(det, DL, "Verify fail @%04X", a); return 0; }
  for (uint16_t i = 0; i < bkLen; i++) {
    if ((i & 0x7F) == 0) progress("Verifying", String(i) + "/" + String(bkLen), -1);
    if (flashRd(bkStart + i) != bkBuf[i]) { ispEnd(); snprintf(det, DL, "Boot verify @%04X", bkStart + i); return 0; }
  }
  if (lk != 0xFF) { ispCmd(0xAC, 0xE0, 0, lk); delay(10); }      // restore original lock bits
  ispEnd();                                                       // Nano boots: bootloader -> app
  return 1;
}

// Ask the user a YES/NO question: dashboard buttons (K,1 / K,0), OLED (SEL=YES, EXIT=NO), BT (Y / N).
// Returns 1 yes, 0 no, 2 aborted (X), 3 no answer in time.
uint8_t askUser(const char* q, unsigned long tout) {
  ESP_SERIAL.print(F("K,")); ESP_SERIAL.println(q);
  if (!btBusy) { BT_SERIAL.print(q); BT_SERIAL.println(F(" Reply Y or N")); }
  beep(80, 3000); delay(60); beep(80, 3000);
  unsigned long t0 = millis(), lastD = 0; uint8_t ans = 3;
  while (millis() - t0 < tout) {
    if (millis() - lastD > 300) {
      lastD = millis();
      oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
      oled.setCursor(0, 0); oled.print(curTitle); oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
      oled.setCursor(0, 12); oled.print(F("Nano D13 LED:"));
      oled.setCursor(0, 22); oled.print(F("5s ON, 5s OFF ?"));
      oled.setCursor(0, 36); oled.print(F("Watch 10s, answer"));
      oled.setCursor(0, 56); oled.print((tout - (millis() - t0)) / 1000); oled.print(F("s SEL=YES EXIT=NO"));
      oled.display();
      digitalWrite(LED_BUSY, !digitalRead(LED_BUSY));
    }
    int8_t b = getButton();
    if (b == B_SELECT) { ans = 1; break; }
    if (b == B_EXIT) { ans = 0; break; }
    if (readLine(ESP_SERIAL, espL)) {
      if (espL.b[0] == 'K') { ans = (espL.b[2] == '1') ? 1 : 0; break; }
      if (espL.b[0] == 'X') { ans = 2; break; }
    }
    if (!btBusy && readLine(BT_SERIAL, btL)) {
      if (btL.b[0] == 'Y') { ans = 1; break; }
      if (btL.b[0] == 'N') { ans = 0; break; }
      if (btL.b[0] == 'X') { ans = 2; break; }
    }
  }
  ESP_SERIAL.println(F("K,"));                          // clear the question on the dashboard
  click();
  return ans;
}

// TEST 1: load the 5 s blink and let the user confirm it. 1 pass, 0 fail, 2 stopped.
uint8_t nanoBlinkTest(bool confirm, char* det) {
  uint8_t r = nanoFlash(NANO_BLINK, NANO_BLINK_LEN, "Loading LED blink", confirm, det);
  if (r != 1) return r;
  uint8_t a = askUser("Is Nano D13 LED 5s ON / 5s OFF?", 90000UL);
  if (a == 1) { snprintf(det, DL, "LED blink OK (user YES)"); return 1; }
  if (a == 2) { snprintf(det, DL, "Stopped by user"); return 2; }
  snprintf(det, DL, a == 0 ? "LED blink NO (user)" : "LED: no answer 90s");
  return 0;
}

uint8_t testNano(char* det) {
  // ---------- TEST 1: LED blink 5 s ON / 5 s OFF, user confirms ----------
  char d1[DL];
  uint8_t t1 = nanoBlinkTest(true, d1);
  if (t1 == 2) { strcpy(det, d1); return 2; }
  if (t1 == 0 && strncmp(d1, "LED", 3) != 0) { strcpy(det, d1); return 0; }   // flashing itself failed

  // ---------- TEST 2: RX/TX echo test (Mega TX3/RX3 <-> Nano D0/D1) ----------
  uint8_t fr = nanoFlash(NANO_APP, NANO_APP_LEN, "Flashing UART test", false, det);
  if (fr != 1) return fr;
  // Let the Nano's bootloader time out by itself first (optiboot ~1 s, old bootloader ~2-3 s).
  pinMode(14, INPUT); pinMode(15, INPUT);
  unsigned long tb = millis();
  while (millis() - tb < 3000) progress("Nano booting, wait", String((3000 - (long)(millis() - tb)) / 1000 + 1) + "s", -1);
  NanoRes u = nanoUart(false, 7000);
  char d2[DL]; uint8_t t2 = 0;
  if (u.best == 16) { snprintf(d2, DL, "UART 16/16"); t2 = 1; }
  else {
    step("Checking swapped TX/RX", "...");
    NanoRes sw = nanoUart(true, 2500);
    if (sw.best == 16) snprintf(d2, DL, "TX/RX SWAPPED: D0-14 D1-15");
    else if (!u.rx && !sw.rx) snprintf(d2, DL, "UART no reply: 14/15?");
    else if (u.best) {
      if (u.badRx < 0) snprintf(d2, DL, "UART %d/16 %02X:no reply", u.best, u.badTx);
      else snprintf(d2, DL, "UART %d/16 %02X got %02X", u.best, u.badTx, u.badRx);
    }
    else snprintf(d2, DL, "UART got 0x%02X need A5", u.last);
  }
  // full report of both tests to the dashboard info line
  char b[64]; snprintf(b, sizeof(b), "V,Test1 LED: %s | Test2 %s", t1 == 1 ? "YES" : "NO", d2);
  ESP_SERIAL.println(b); Serial.println(b);

  if (t1 == 1 && t2 == 1) { snprintf(det, DL, "LED OK + UART 16/16"); return 1; }
  if (t1 == 1) { strcpy(det, d2); return 0; }                 // only UART failed
  if (t2 == 1) { snprintf(det, DL, "LED FAIL, UART 16/16"); return 0; }
  snprintf(det, DL, "LED FAIL + %s", d2);                     // both failed (truncated)
  return 0;
}

// ================= RUNNERS =================
void sendResult(char type, uint8_t id, uint8_t r, const char* det) {
  char rc = r == 1 ? 'P' : r == 0 ? 'F' : 'S';
  ESP_SERIAL.print(type); ESP_SERIAL.print(',');
  if (type != 'U') { ESP_SERIAL.print(id); ESP_SERIAL.print(','); }
  ESP_SERIAL.print(rc); ESP_SERIAL.print(','); ESP_SERIAL.println(det);
  if (!btBusy) { BT_SERIAL.print(curTitle); BT_SERIAL.print(F(": ")); BT_SERIAL.print(markTxt(r == 2 ? -1 : r)); BT_SERIAL.print(F(" - ")); BT_SERIAL.println(det); }
}
uint8_t runMain(uint8_t i) {
  char det[DL]; strcpy(det, "Stopped by user");
  strcpy(curTitle, NAMES[i]); lastDraw = 0;
  uint8_t r = 0;
  switch (i) {
    case T_MQ2:   r = testAnalog(PIN_MQ2_A, PIN_MQ2_D, "Gas/lighter near it", 6000, det); break;
    case T_IR:    r = testDigital(PIN_IR, "Wave hand at sensor", 10000, det); break;
    case T_PIR:   r = testDigital(PIN_PIR, "Move in front of PIR", 15000, det); break;
    case T_RAIN:  r = testAnalog(PIN_RAIN_A, PIN_RAIN_D, "Drop water on plate", 6000, det); break;
    case T_SOIL:  r = testAnalog(PIN_SOIL, -1, "Dip probe in water", 6000, det); break;
    case T_SOUND: r = testDigital(PIN_SOUND, "Clap near the mic", 10000, det); break;
    case T_DHT:   r = testDHT(dht, det); break;
    case T_SONAR: r = testSonar(PIN_TRIG, PIN_ECHO, 4000, det); break;
    case T_SERVO: r = testServo(det); break;
    case T_BMP:   r = testBMP(det); break;
    case T_BT:    r = testBT(20000, det); break;
  }
  results[i] = r == 1 ? 1 : r == 0 ? 0 : -1;
  sendResult('R', i, r, det);
  drawResult(r, det);
  return r;
}
uint8_t runAdd(uint8_t i) {
  char det[DL]; strcpy(det, "Stopped by user");
  addName(i, curTitle); lastDraw = 0;
  resetAddPins();
  uint8_t r = 0;
  switch (i) {
    case A_ANALOG:  r = testAnalog(X1, X3, "Light/gas/turn knob", 8000, det); break;
    case A_DIGITAL: r = testDigital(X3, "Trigger the module", 10000, det); break;
    case A_JOY:     r = testJoy(det); break;
    case A_DHT22:   dhtX22.begin(); r = testDHT(dhtX22, det); break;
    case A_DS18:    r = testDS(det); break;
    case A_HX711:   r = testHX(det); break;
    case A_ENC:     r = testEnc(det); break;
    case A_OUT:     r = testOut(det); break;
    case A_MPU:     r = testMPU(det); break;
    case A_RC522:   r = testRC522(det); break;
    case A_UART:    r = testUART(det); break;
    case A_I2C:     r = testI2C(det); break;
    case A_RTC:     r = testRTC(det); break;
  }
  resetAddPins();
  addRes[i] = r == 1 ? 1 : r == 0 ? 0 : -1;
  sendResult('Y', i, r, det);
  drawResult(r, det);
  return r;
}
void runMcu() {
  char det[DL]; strcpy(det, "Stopped by user");
  strcpy(curTitle, "NANO MCU"); allMode = false; lastDraw = 0;
  uint8_t r = testNano(det);
  mcuRes = r == 1 ? 1 : r == 0 ? 0 : -1;
  sendResult('U', 0, r, det);
  drawResult(r, det);
  state = ST_RESULT; lastAdd = false;
  ESP_SERIAL.println('I');
}
void runBlink() {
  char det[DL]; strcpy(det, "Stopped by user");
  strcpy(curTitle, "NANO BLINK"); allMode = false; lastDraw = 0;
  uint8_t r = nanoBlinkTest(true, det);
  sendResult('U', 0, r, det);
  drawResult(r, det);
  state = ST_RESULT; lastAdd = false;
  ESP_SERIAL.println('I');
}
void runSingleMain(uint8_t i) { allMode = false; runMain(i); state = ST_RESULT; lastAdd = false; ESP_SERIAL.println('I'); }
void runSingleAdd(uint8_t i) { allMode = false; runAdd(i); state = ST_RESULT; lastAdd = true; ESP_SERIAL.println('I'); }
void runAll() {
  allMode = true;
  for (uint8_t i = 0; i < NUM_TESTS; i++) results[i] = -1;
  for (curIdx = 0; curIdx < NUM_TESTS; curIdx++) {
    if (runMain(curIdx) == 2) break;
    if (waitMs(1200)) break;
  }
  allMode = false;
  uint8_t pass = 0; for (uint8_t i = 0; i < NUM_TESTS; i++) if (results[i] == 1) pass++;
  ESP_SERIAL.print(F("D,")); ESP_SERIAL.print(pass); ESP_SERIAL.print('/'); ESP_SERIAL.print(NUM_TESTS); ESP_SERIAL.println(F(" PASS"));
  BT_SERIAL.print(F("ALL DONE: ")); BT_SERIAL.print(pass); BT_SERIAL.print('/'); BT_SERIAL.println(NUM_TESTS);
  sumTop = 0; state = ST_SUMMARY; drawSummary();
  if (pass == NUM_TESTS) { setLeds(1, 0, 0); beep(100, 2000); beep(100, 2500); beep(250, 3200); }
  else { setLeds(0, 1, 0); beep(400, 700); }
  ESP_SERIAL.println('I');
}

void sendAddonList() {
  for (uint8_t i = 0; i < NUM_ADD; i++) {
    ESP_SERIAL.print(F("N,")); ESP_SERIAL.print(i); ESP_SERIAL.print(',');
    ESP_SERIAL.print((const __FlashStringHelper*)pgm_read_ptr(&ADD_NAME[i])); ESP_SERIAL.print(';');
    ESP_SERIAL.println((const __FlashStringHelper*)addWire(i));
  }
}
void sendLive() {
  float d = readDistanceCm(PIN_TRIG, PIN_ECHO);
  float t = dht.readTemperature(), h = dht.readHumidity();
  int bt = -999, bp = -999;
  if (bmpOk) { bt = (int)bmp.readTemperature(); bp = (int)(bmp.readPressure() / 100.0); }
  ESP_SERIAL.print(F("L,"));
  ESP_SERIAL.print(analogRead(PIN_MQ2_A)); ESP_SERIAL.print(','); ESP_SERIAL.print(digitalRead(PIN_MQ2_D)); ESP_SERIAL.print(',');
  ESP_SERIAL.print(digitalRead(PIN_IR)); ESP_SERIAL.print(','); ESP_SERIAL.print(digitalRead(PIN_PIR)); ESP_SERIAL.print(',');
  ESP_SERIAL.print(analogRead(PIN_RAIN_A)); ESP_SERIAL.print(','); ESP_SERIAL.print(digitalRead(PIN_RAIN_D)); ESP_SERIAL.print(',');
  ESP_SERIAL.print(analogRead(PIN_SOIL)); ESP_SERIAL.print(','); ESP_SERIAL.print(digitalRead(PIN_SOUND)); ESP_SERIAL.print(',');
  ESP_SERIAL.print(d < 0 ? -999 : (int)d); ESP_SERIAL.print(',');
  ESP_SERIAL.print(isnan(t) ? -999 : (int)t); ESP_SERIAL.print(','); ESP_SERIAL.print(isnan(h) ? -999 : (int)h); ESP_SERIAL.print(',');
  ESP_SERIAL.print(bt); ESP_SERIAL.print(','); ESP_SERIAL.println(bp);
}

void redraw() {
  if (state == ST_MENU) drawMenu();
  else if (state == ST_ADDMENU) drawList(true);
  else if (state == ST_WIRING) drawWiring(false);
  else if (state == ST_MCUWIRE) drawWiring(true);
  else if (state == ST_SUMMARY) drawSummary();
}

void handleCmd(const char* c, bool fromBT) {
  if (strchr("ATCMBX", c[0])) click();                  // audible ack for every command
  switch (c[0]) {
    case 'A': runAll(); break;
    case 'T': { int i = atoi(c + 2); if (i >= 0 && i < NUM_TESTS) runSingleMain(i); } break;
    case 'C': { int i = atoi(c + 2); if (i >= 0 && i < NUM_ADD) runSingleAdd(i); } break;
    case 'M': runMcu(); break;
    case 'B': runBlink(); break;
    case 'P': ESP_SERIAL.println('H'); break;
    case 'Q': sendAddonList(); break;
    case 'X': state = ST_MENU; drawMenu(); ESP_SERIAL.println('I'); break;
    case '?':
      if (fromBT) {
        BT_SERIAL.println(F("A=test all  T,n=test n (0-10)  C,n=add-on n (0-12)"));
        BT_SERIAL.println(F("M=Nano test (LED+UART)  B=Nano LED test  X=abort"));
      }
      break;
  }
}

void handleButton(int8_t b) {
  switch (state) {
    case ST_MENU:
      if (b == B_UP) { menuPos = menuPos ? menuPos - 1 : MENU_N - 1; fixTop(menuPos, menuTop); drawMenu(); }
      else if (b == B_DOWN) { menuPos = (menuPos + 1) % MENU_N; fixTop(menuPos, menuTop); drawMenu(); }
      else if (b == B_SELECT) {
        if (menuPos < NUM_TESTS) runSingleMain(menuPos);
        else if (menuPos == M_ADDON) { state = ST_ADDMENU; drawList(true); }
        else { mcuBlinkOnly = (menuPos == M_BLINK); wireTop = 0; state = ST_MCUWIRE; drawWiring(true); }
      }
      else if (b == B_ALL) runAll();
      else if (b == B_EXIT) { sumTop = 0; state = ST_SUMMARY; drawSummary(); }
      break;
    case ST_ADDMENU:
      if (b == B_UP) { addPos = addPos ? addPos - 1 : NUM_ADD - 1; fixTop(addPos, addTop); drawList(true); }
      else if (b == B_DOWN) { addPos = (addPos + 1) % NUM_ADD; fixTop(addPos, addTop); drawList(true); }
      else if (b == B_SELECT) { wireTop = 0; state = ST_WIRING; drawWiring(false); }
      else if (b == B_EXIT) { state = ST_MENU; drawMenu(); }
      break;
    case ST_WIRING:
    case ST_MCUWIRE: {
      bool mcu = (state == ST_MCUWIRE);
      uint8_t n = pLines(mcu ? wMcu : addWire(addPos));
      if (b == B_UP && wireTop) { wireTop--; drawWiring(mcu); }
      else if (b == B_DOWN && wireTop + 4 < n) { wireTop++; drawWiring(mcu); }
      else if (b == B_SELECT) { if (!mcu) runSingleAdd(addPos); else if (mcuBlinkOnly) runBlink(); else runMcu(); }
      else if (b == B_EXIT) { state = mcu ? ST_MENU : ST_ADDMENU; redraw(); }
    } break;
    case ST_RESULT:
      state = lastAdd ? ST_ADDMENU : ST_MENU; redraw();
      break;
    case ST_SUMMARY:
      if (b == B_UP && sumTop) { sumTop--; drawSummary(); }
      else if (b == B_DOWN && sumTop + 4 < NUM_TESTS) { sumTop++; drawSummary(); }
      else if (b == B_EXIT || b == B_SELECT) { state = ST_MENU; drawMenu(); }
      break;
  }
}

// ================= SETUP / LOOP =================
void setup() {
  Serial.begin(115200);
  ESP_SERIAL.begin(57600);
  EEPROM.get(0, btBaud);
  if (btBaud != 9600 && btBaud != 38400) btBaud = 9600;
  BT_SERIAL.begin(btBaud);
  for (uint8_t i = 0; i < 5; i++) pinMode(BTN_PINS[i], INPUT_PULLUP);
  pinMode(PIN_MQ2_D, INPUT); pinMode(PIN_IR, INPUT); pinMode(PIN_PIR, INPUT);
  pinMode(PIN_RAIN_D, INPUT); pinMode(PIN_SOUND, INPUT);
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW); pinMode(PIN_ECHO, INPUT);
  resetAddPins();
  ispEnd();                                   // MCU header pins high-impedance
  pinMode(LED_PASS, OUTPUT); pinMode(LED_FAIL, OUTPUT); pinMode(LED_BUSY, OUTPUT);
  pinMode(PIN_BUZZ, OUTPUT); digitalWrite(PIN_BUZZ, LOW);
  statusSelfTest();
  for (uint8_t i = 0; i < NUM_TESTS; i++) results[i] = -1;
  for (uint8_t i = 0; i < NUM_ADD; i++) addRes[i] = -1;
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000, true);           // a bad I2C module can't freeze the tester
#endif
  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) Serial.println(F("OLED not found"));
  dht.begin();
  bmpOk = initBMP();
  drawMenu();
  ESP_SERIAL.println('H');
  sendAddonList();
  BT_SERIAL.println(F("Sensor tester ready. Send ? for help"));
}

void loop() {
  if (readLine(ESP_SERIAL, espL)) handleCmd(espL.b, false);
  if (!btBusy && readLine(BT_SERIAL, btL)) handleCmd(btL.b, true);
  int8_t b = getButton();
  if (b >= 0) { click(); handleButton(b); }
  if (millis() - lastLive > 1000) { lastLive = millis(); sendLive(); }
}
