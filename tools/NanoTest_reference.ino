/* ===== NANO TEST PROGRAM – reference source =====
 You do NOT need to upload this. The Mega already carries the same program as
 98 bytes of machine code (9600 baud) (NANO_APP[] in Mega_SensorTester.ino) and flashes it
 to the Nano over ISP when you press "TEST NANO".

 Behaviour (identical to the machine code):
   - UART 9600 8N1 on D0/D1
   - every byte received is answered with its bit-complement (~b)
     e.g. Mega sends 0x55 -> Nano replies 0xAA. This proves RX and TX and all 8 bits.
   - D13 LED toggles on every byte and blinks ~1-2 Hz while idle
   - watchdog disabled at start (in case the bootloader left it on) */

void setup() {
  MCUSR = 0;
  WDTCSR = (1 << WDCE) | (1 << WDE);
  WDTCSR = 0;
  pinMode(13, OUTPUT);
  Serial.begin(9600);
}

void loop() {
  static uint32_t n = 0;
  if (Serial.available()) {
    uint8_t b = Serial.read();
    Serial.write((uint8_t)~b);
    digitalWrite(13, !digitalRead(13));
  }
  if (++n >= 250000UL) { n = 0; digitalWrite(13, !digitalRead(13)); }
}
