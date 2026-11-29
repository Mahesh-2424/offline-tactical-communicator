// nrf_ping.ino - the SAME sketch runs on the Uno (or Mega) and on the ESP32 to prove the nRF24 radio link.
// Upload to both boards, open Serial Monitor (115200) on both. Each sends "PING n" every second
// and prints what it hears. Needs the "RF24" library by TMRh20.

#include <SPI.h>
#include <RF24.h>

#if defined(ARDUINO_ARCH_ESP32)
  #define NRF_CE  15              // ESP32-S3 N16R8 pins (SPI: SCK 12, MISO 13, MOSI 11)
  #define NRF_CSN 4
  #define TFT_CS_PIN 5
  const char* WHO = "ESP32";
  const uint8_t ADDR_ME[6]   = "FLD01";
  const uint8_t ADDR_PEER[6] = "BASE1";
#elif defined(__AVR_ATmega328P__)       // Arduino Uno: SCK 13, MISO 12, MOSI 11
  #define NRF_CE  9
  #define NRF_CSN 10
  const char* WHO = "UNO";
  const uint8_t ADDR_ME[6]   = "BASE1";
  const uint8_t ADDR_PEER[6] = "FLD01";
#else                                   // Arduino Mega 2560: SCK 52, MISO 50, MOSI 51
  #define NRF_CE  48
  #define NRF_CSN 53
  const char* WHO = "MEGA";
  const uint8_t ADDR_ME[6]   = "BASE1";
  const uint8_t ADDR_PEER[6] = "FLD01";
#endif

RF24 radio(NRF_CE, NRF_CSN);
int counter = 0;
unsigned long lastSend = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial) { }
#if defined(ARDUINO_ARCH_ESP32)
  SPI.begin(12, 13, 11, -1);                   // ESP32-S3 SPI pins: SCK 12, MISO 13, MOSI 11
  pinMode(TFT_CS_PIN, OUTPUT); digitalWrite(TFT_CS_PIN, HIGH);   // keep the (not yet used) TFT deselected on the shared SPI bus
#endif
  Serial.print(WHO); Serial.println(" nRF24 ping test");
  if (!radio.begin()) {
    Serial.println("nRF24 init FAILED. Check: 3.3 V (or 5 V on the adapter), capacitor, CE/CSN wiring, SPI wires.");
    while (1) { }
  }
  radio.setChannel(76); radio.setDataRate(RF24_2MBPS); radio.setPALevel(RF24_PA_LOW);
  radio.setCRCLength(RF24_CRC_16); radio.setAutoAck(true); radio.setRetries(3, 15);
  radio.enableDynamicPayloads();
  radio.openWritingPipe(ADDR_PEER);
  radio.openReadingPipe(1, ADDR_ME);
  radio.startListening();
  Serial.println("nRF24 OK");
}

void loop() {
  if (millis() - lastSend > 1000 + (WHO[0] == 'E' ? 0 : 300)) {      // different timing so the two do not collide forever
    lastSend = millis();
    char msg[24]; snprintf(msg, sizeof(msg), "%s PING %d", WHO, counter++);
    radio.stopListening();
    bool ok = radio.write(msg, strlen(msg));        // true = the other radio acknowledged it
    radio.startListening();
    Serial.print("sent '"); Serial.print(msg); Serial.println(ok ? "'  ACKED" : "'  NO ACK (other unit off / out of range?)");
  }
  while (radio.available()) {
    uint8_t n = radio.getDynamicPayloadSize();
    char buf[33]; if (n > 32) n = 32;
    radio.read(buf, n); buf[n] = 0;
    Serial.print("heard: "); Serial.print(buf);
    Serial.println(radio.testRPD() ? "   (strong signal, above -64 dBm)" : "   (weaker signal)");
  }
}
