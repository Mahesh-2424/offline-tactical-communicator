// test_esp32_parts.ino - bring-up test for the ESP32 side, one part at a time (no radio).
// Open Serial Monitor at 115200. Shows: TFT colours, I2C scan, keypad keys, SOS button, PTT button, LED, battery voltage.
// Libraries: Adafruit GFX Library, Adafruit ILI9341.

#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

// ESP32-S3 N16R8 pins (GPIO 26-37 are used by flash/PSRAM and do not exist for you)
#define SPI_SCK 12
#define SPI_MISO 13
#define SPI_MOSI 11
#define I2C_SDA 8
#define I2C_SCL 9
#define TFT_CS 5
#define TFT_DC 16
#define TFT_RST 17
#define PIN_LED 47
#define PIN_SOS 21
#define PIN_PTT 38      // internal pull-up is used
#define PIN_BAT 1       // battery divider: cell + -> R_TOP -> GPIO1 -> R_BOTTOM -> GND (+100 nF to GND)
#define BAT_R_TOP    100000.0f
#define BAT_R_BOTTOM 100000.0f
#define PCF_ADDR 0x20

Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);
const char KEYS[4][4] = { {'1','2','3','A'}, {'4','5','6','B'}, {'7','8','9','C'}, {'*','0','#','D'} };

char scanKeypad() {
  for (uint8_t r = 0; r < 4; r++) {
    Wire.beginTransmission(PCF_ADDR); Wire.write((uint8_t)(0xFF & ~(1 << r)));
    if (Wire.endTransmission() != 0) return 0;
    Wire.requestFrom((uint8_t)PCF_ADDR, (uint8_t)1);
    if (!Wire.available()) return 0;
    uint8_t in = Wire.read();
    for (uint8_t c = 0; c < 4; c++) if (!(in & (1 << (4 + c)))) return KEYS[r][c];
  }
  return 0;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT); pinMode(PIN_SOS, INPUT_PULLUP); pinMode(PIN_PTT, INPUT_PULLUP);

  tft.begin(); tft.setRotation(1);
  uint16_t cols[6] = { ILI9341_RED, ILI9341_GREEN, ILI9341_BLUE, ILI9341_YELLOW, ILI9341_WHITE, ILI9341_BLACK };
  for (int i = 0; i < 6; i++) { tft.fillScreen(cols[i]); delay(400); }
  tft.setTextSize(3); tft.setTextColor(ILI9341_WHITE); tft.setCursor(10, 10); tft.println("TFT OK");
  Serial.println("TFT: you should have seen red, green, blue, yellow, white, then black with TFT OK");

  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI, -1);
  Wire.begin(I2C_SDA, I2C_SCL);
  Serial.println("I2C scan:");
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.print("  found device at 0x"); Serial.println(a, HEX); }
  }
  Serial.println("Expect 0x20 (PCF8574). 0x38-0x3F means a PCF8574A: change PCF_ADDR.");

  digitalWrite(PIN_LED, HIGH); delay(300);
  digitalWrite(PIN_LED, LOW);
  Serial.println("LED pulsed once. Now press keypad keys and the SOS button.");
}

void loop() {
  static char lastK = 0; static bool lastS = false, lastP = false;
  char k = scanKeypad();
  if (k && k != lastK) {
    Serial.print("key: "); Serial.println(k);
    tft.fillRect(0, 60, 320, 40, ILI9341_BLACK);
    tft.setCursor(10, 60); tft.print("key "); tft.print(k);
  }
  lastK = k;
  bool s = (digitalRead(PIN_SOS) == LOW);
  if (s != lastS) { Serial.println(s ? "SOS button PRESSED" : "SOS button released"); lastS = s; }
  bool pt = (digitalRead(PIN_PTT) == LOW);
  if (pt != lastP) { Serial.println(pt ? "PTT button PRESSED" : "PTT button released"); lastP = pt; }
  static uint32_t tb = 0;
  if (millis() - tb > 1000) {                                  // battery calibration: compare "cell" with a multimeter on the cell
    tb = millis(); uint32_t mv = 0;
    for (uint8_t i = 0; i < 16; i++) mv += analogReadMilliVolts(PIN_BAT);
    float pin = mv / 16.0f;
    Serial.printf("battery pin %.0f mV  ->  cell %.2f V  (BAT_CAL = multimeter volts / this value)\n", pin, pin / 1000.0f * (BAT_R_TOP + BAT_R_BOTTOM) / BAT_R_BOTTOM);
  }
  delay(10);
}
