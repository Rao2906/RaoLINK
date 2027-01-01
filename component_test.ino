/*
  Component test sketch for the LoRa off-grid node (ESP32, 30-pin DevKit)

  Tests: I2C bus, INA219, OLED (optional), LoRa SX1278 (433 MHz), NEO-6M GPS,
         4x4 keypad (on the PCF8574 LCD backpack + column C4 on GPIO32), buzzer.

  Libraries (Arduino Library Manager):
    RadioLib            (Jan Gromes)
    TinyGPSPlus         (Mikal Hart)
    Adafruit INA219
    Adafruit SSD1306    (also installs Adafruit GFX and BusIO)

  Board: "ESP32 Dev Module". Serial Monitor: 115200 baud.
  Send ONE letter (no line ending needed) to pick a test. Send x to stop a test.
*/

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <RadioLib.h>
#include <TinyGPSPlus.h>
#include <Adafruit_INA219.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------------- options ----------------
#define HAS_OLED        1      // set 0 if no OLED is fitted
#define USE_GPS_SWITCH  0      // set 1 if the BC557 (Q1) GPS switch is fitted
#define LORA_FREQ       433.0  // MHz

// ---------------- pins (match the wiring diagrams) ----------------
#define PIN_LORA_SCK   18
#define PIN_LORA_MISO  19
#define PIN_LORA_MOSI  23
#define PIN_LORA_NSS    5
#define PIN_LORA_RST    4
#define PIN_LORA_DIO0  35
#define PIN_LORA_DIO1  34

#define PIN_SDA        21
#define PIN_SCL        22

#define PIN_GPS_RX     16      // GPS TX goes to this pin (RX2)
#define PIN_GPS_SW     27      // Q1 base through 1k (only if fitted)

#define PIN_BUZZER     13
#define PIN_KEY_C4     32      // keypad column 4 (ribbon pin 8), INPUT_PULLUP

#define PCF_ADDR       0x27    // LCD backpack address: use the I2C scan result (0x3F on some boards)

// Keypad on the PCF8574 backpack: rows R1..R4 = P0, P1, P2, P4 ; columns C1..C3 = P5, P6, P7
const uint8_t rowBit[4] = {0, 1, 2, 4};
const uint8_t colBit[3] = {5, 6, 7};
const char keys[4][4] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};

// ---------------- objects ----------------
SX1278 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO0, PIN_LORA_RST, PIN_LORA_DIO1, SPI);
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);
Adafruit_INA219 ina;
#if HAS_OLED
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
#endif

bool loraOk = false, inaOk = false, oledOk = false, pcfOk = false;
char mode = 'h';
uint32_t lastMs = 0;
uint32_t counter = 0;

// ---------------- helpers ----------------
void beep(uint16_t ms) {
  digitalWrite(PIN_BUZZER, HIGH);
  delay(ms);
  digitalWrite(PIN_BUZZER, LOW);
}

void sosPattern() {
  for (int i = 0; i < 3; i++) { beep(150); delay(150); }
  for (int i = 0; i < 3; i++) { beep(450); delay(150); }
  for (int i = 0; i < 3; i++) { beep(150); delay(150); }
}

// ---- keypad through the PCF8574 backpack ----
void pcfWrite(uint8_t v) {
  Wire.beginTransmission(PCF_ADDR);
  Wire.write(v);
  Wire.endTransmission();
}

uint8_t pcfRead() {
  Wire.requestFrom((uint8_t)PCF_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

void keypadInit() {
  pinMode(PIN_KEY_C4, INPUT_PULLUP);
  pcfWrite(0xE0);                       // idle: rows low, columns high, P3 low
}

char keypadScan() {
  for (int r = 0; r < 4; r++) {
    uint8_t out = 0xFF & ~(1 << rowBit[r]) & ~(1 << 3);   // one row low, P3 kept low
    pcfWrite(out);
    delayMicroseconds(100);
    uint8_t in = pcfRead();
    for (int c = 0; c < 3; c++) {
      if (!(in & (1 << colBit[c]))) { pcfWrite(0xE0); return keys[r][c]; }
    }
    if (digitalRead(PIN_KEY_C4) == LOW) { pcfWrite(0xE0); return keys[r][3]; }
  }
  pcfWrite(0xE0);
  return 0;
}

void i2cScan() {
  Serial.println("I2C scan (SDA=21, SCL=22):");
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  found 0x%02X", addr);
      if (addr == 0x40) Serial.print("  (INA219)");
      if (addr == 0x3C || addr == 0x3D) Serial.print("  (OLED)");
      if (addr == 0x27 || addr == 0x3F || (addr >= 0x20 && addr <= 0x26)) Serial.print("  (PCF8574 / LCD backpack)");
      Serial.println();
      found++;
    }
  }
  if (!found) Serial.println("  nothing found: check SDA/SCL wiring and 3.3 V power");
}

bool initLora() {
  SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
  int st = radio.begin(LORA_FREQ, 125.0, 9, 7, 0x12, 10);
  if (st == RADIOLIB_ERR_NONE) return true;
  Serial.printf("  LoRa init error code %d (-2 = chip not found: check SPI wires, NSS, RESET, 3.3 V)\n", st);
  return false;
}

void oledMessage(const char* l1, const char* l2 = "") {
#if HAS_OLED
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextSize(2);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);  oled.println(l1);
  oled.setTextSize(1);
  oled.setCursor(0, 40); oled.println(l2);
  oled.display();
#endif
}

void printHelp() {
  Serial.println();
  Serial.println("=========== COMPONENT TEST MENU ===========");
  Serial.println(" a  auto test (quick pass/fail of everything)");
  Serial.println(" i  I2C scan");
  Serial.println(" p  power: INA219 voltage / current");
  Serial.println(" o  OLED test");
  Serial.println(" b  buzzer (single beep + SOS pattern)");
  Serial.println(" k  keypad: press keys, see them printed");
  Serial.println(" g  GPS: NMEA data, satellites, fix");
  Serial.println(" t  LoRa transmit: sends PING every 2 s");
  Serial.println(" l  LoRa listen: prints packets, RSSI, SNR");
  Serial.println(" x  stop current test      h  show this menu");
  Serial.println("===========================================");
}

// ---------------- auto test ----------------
void runAutoTest() {
  Serial.println("\n=== AUTO TEST ===");
  i2cScan();

  if (inaOk) {
    Serial.printf("INA219 : PASS  bus %.2f V, current %.1f mA\n", ina.getBusVoltage_V(), ina.getCurrent_mA());
  } else {
    Serial.println("INA219 : FAIL  (not found at 0x40)");
  }

#if HAS_OLED
  Serial.println(oledOk ? "OLED   : PASS" : "OLED   : FAIL  (not found at 0x3C)");
#else
  Serial.println("OLED   : skipped (HAS_OLED = 0)");
#endif

  Wire.beginTransmission(PCF_ADDR);
  pcfOk = (Wire.endTransmission() == 0);
  Serial.println(pcfOk ? "Keypad backpack (PCF8574): PASS" : "Keypad backpack (PCF8574): FAIL  (check PCF_ADDR against the I2C scan)");

  Serial.println(loraOk ? "LoRa   : PASS  (radio initialised)" : "LoRa   : FAIL");

  uint32_t t0 = millis();
  while (millis() - t0 < 1500) {
    while (gpsSerial.available()) gps.encode(gpsSerial.read());
  }
  if (gps.charsProcessed() > 20) {
    Serial.printf("GPS    : PASS  (%lu chars of NMEA data; a fix needs sky view)\n", (unsigned long)gps.charsProcessed());
  } else {
    Serial.println("GPS    : FAIL  (no data: check GPS TX to GPIO16, 3.3 V, GND)");
  }

  Serial.println("Buzzer : beeping once, did you hear it?");
  beep(200);

  Serial.println("Keypad keys: run test k and press every key by hand");
  Serial.println("=== END AUTO TEST ===");
}

// ---------------- test modes ----------------
void runPower() {
  if (millis() - lastMs < 500) return;
  lastMs = millis();
  if (!inaOk) { Serial.println("INA219 not found"); return; }
  float busV  = ina.getBusVoltage_V();
  float shunt = ina.getShuntVoltage_mV();
  float mA    = ina.getCurrent_mA();
  float mW    = ina.getPower_mW();
  Serial.printf("Bus %.3f V | shunt %.2f mV | current %.1f mA | power %.1f mW\n", busV, shunt, mA, mW);
}

void runOled() {
#if HAS_OLED
  if (!oledOk) { Serial.println("OLED not found"); mode = 'h'; return; }
  if (millis() - lastMs < 1000) return;
  lastMs = millis();
  char buf[24];
  snprintf(buf, sizeof(buf), "Up %lus", millis() / 1000);
  oledMessage("OLED OK", buf);
#else
  Serial.println("HAS_OLED is 0");
  mode = 'h';
#endif
}

void runBuzzer() {
  Serial.println("Single beep...");
  beep(300);
  delay(600);
  Serial.println("SOS pattern...");
  sosPattern();
  Serial.println("Done. Send b to repeat or x to stop.");
  mode = 'h';
}

void runKeypad() {
  static char last = 0;
  char k = keypadScan();
  if (k != last) {
    if (k) {
      Serial.printf("Key pressed: %c\n", k);
      beep(20);
      char s[2] = {k, 0};
      oledMessage("Key", s);
    }
    last = k;
  }
  delay(10);
}

void runGps() {
  while (gpsSerial.available()) gps.encode(gpsSerial.read());
  if (millis() - lastMs < 1000) return;
  lastMs = millis();
  if (gps.charsProcessed() < 20) {
    Serial.println("No GPS data yet: check wiring (GPS TX to GPIO16)");
    return;
  }
  Serial.printf("chars=%lu sats=%d fix=%s",
                (unsigned long)gps.charsProcessed(),
                (int)gps.satellites.value(),
                gps.location.isValid() ? "YES" : "no");
  if (gps.location.isValid()) {
    Serial.printf("  lat=%.6f lon=%.6f alt=%.1fm hdop=%.1f", gps.location.lat(), gps.location.lng(),
                  gps.altitude.meters(), gps.hdop.hdop());
  }
  Serial.println();
}

void runLoraTx() {
  if (!loraOk) { Serial.println("LoRa not initialised"); mode = 'h'; return; }
  if (millis() - lastMs < 2000) return;
  lastMs = millis();
  String msg = "PING " + String(counter++);
  int st = radio.transmit(msg);
  if (st == RADIOLIB_ERR_NONE) Serial.printf("Sent: %s\n", msg.c_str());
  else Serial.printf("Transmit failed, code %d\n", st);
}

void runLoraRx() {
  if (!loraOk) { Serial.println("LoRa not initialised"); mode = 'h'; return; }
  String s;
  int st = radio.receive(s);
  if (st == RADIOLIB_ERR_NONE) {
    Serial.printf("Got: \"%s\"  RSSI %.1f dBm  SNR %.1f dB\n", s.c_str(), radio.getRSSI(), radio.getSNR());
    beep(30);
  } else if (st == RADIOLIB_ERR_CRC_MISMATCH) {
    Serial.println("Packet received with CRC error");
  }
  // RX timeout: just listen again
}

// ---------------- command handling ----------------
void handleCommand(char c) {
  if (c == 'x' || c == 'h') { mode = 'h'; printHelp(); return; }
  mode = c;
  lastMs = 0;
  switch (c) {
    case 'a': runAutoTest(); mode = 'h'; break;
    case 'i': i2cScan();     mode = 'h'; break;
    case 'p': Serial.println("Power test running (x to stop)"); break;
    case 'o': Serial.println("OLED test running (x to stop)");  break;
    case 'b': break;
    case 'k': Serial.println("Keypad test: press any key (x to stop)"); break;
    case 'g': Serial.println("GPS test running: take the antenna outside (x to stop)"); break;
    case 't': Serial.println("LoRa TX running (x to stop). Antenna must be connected."); break;
    case 'l': Serial.println("LoRa RX running (x to stop)"); break;
    default:  Serial.printf("Unknown command '%c'\n", c); mode = 'h'; break;
  }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

#if USE_GPS_SWITCH
  pinMode(PIN_GPS_SW, OUTPUT);
  digitalWrite(PIN_GPS_SW, LOW);   // low = GPS on (BC557)
#endif

  Wire.begin(PIN_SDA, PIN_SCL);
  keypadInit();                    // needs the I2C bus, so it comes after Wire.begin
  gpsSerial.begin(9600, SERIAL_8N1, PIN_GPS_RX, -1);   // RX only

  inaOk = ina.begin();
  if (inaOk) ina.setCalibration_16V_400mA();

#if HAS_OLED
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledOk) oledMessage("Node test", "ready");
#endif

  loraOk = initLora();

  printHelp();
  runAutoTest();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r' && c != ' ') handleCommand(c);
  }

  switch (mode) {
    case 'p': runPower();   break;
    case 'o': runOled();    break;
    case 'b': runBuzzer();  break;
    case 'k': runKeypad();  break;
    case 'g': runGps();     break;
    case 't': runLoraTx();  break;
    case 'l': runLoraRx();  break;
    default: break;
  }
}
