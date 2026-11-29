// base_station.ino  -  BASE STATION (Arduino UNO or Arduino Mega 2560 + nRF24L01+ 2.4 GHz radio, USB to PC)
//
// The same sketch runs on both boards. The board is detected automatically (see 'board selection' below).
//   UNO  (ATmega328P):  SCK 13  MISO 12  MOSI 11  CSN 10  CE 9   IRQ 2     <- the board used in the demo
//   MEGA (ATmega2560):  SCK 52  MISO 50  MOSI 51  CSN 53  CE 48  IRQ 21
//
// Job: gateway between the PC GUI (USB serial) and the field unit (nRF24 radio).
// Text, SOS, roll call AND voice memos pass through. The base board never touches audio samples:
// it is a "courier" that moves 28-byte voice chunks between the radio and the PC.
// Register-level code (syllabus): Timer1 CTC tick, INT0 ISR for the radio IRQ pin,
// ADC measurement of the supply voltage (internal 1.1 V reference), MCUSR reset cause, optional watchdog.
// Library: "RF24" by TMRh20 (does the SPI transfers to the radio chip).
//
// Serial frame to/from PC:  0x7E | LEN | TYPE | payload[LEN] | XOR(LEN,TYPE,payload)
//
// IMPORTANT: do not Serial.print() anything else - the PC expects frames only.

#include <SPI.h>
#include <RF24.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/atomic.h>
#include <math.h>
#include "protocol.h"

// ---------------- settings ----------------
#define USE_WATCHDOG  0          // set to 1 ONLY after you have tested the watchdog (see guide)
#define NRF_CHANNEL   76         // 2476 MHz, above the usual Wi-Fi channels 1/6/11. Must match the field unit.

// ---------------- board selection (register names are the same, but pins and one ADC code differ) ----------------
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega328__)          // Arduino UNO (and Nano)
  #define BOARD_NAME    "Uno"
  #define NRF_CE        9
  #define NRF_CSN       10       // pin 10 is the Uno's SS pin: it must be an output for SPI master mode, and here it is
  #define NRF_IRQ       2        // Uno pin 2 = INT0 = PD2 (nRF24 IRQ pin, active LOW)
  #define IRQ_DDR       DDRD
  #define IRQ_BIT       PD2
  #define BANDGAP_MUX   0x0E     // ADMUX MUX3:0 = 1110 selects the internal 1.1 V reference on the ATmega328P
#elif defined(__AVR_ATmega2560__)                                      // Arduino Mega 2560
  #define BOARD_NAME    "Mega"
  #define NRF_CE        48
  #define NRF_CSN       53
  #define NRF_IRQ       21       // Mega pin 21 = INT0 = PD0 (nRF24 IRQ pin, active LOW)
  #define IRQ_DDR       DDRD
  #define IRQ_BIT       PD0
  #define BANDGAP_MUX   0x1E     // ADMUX MUX4:0 = 11110 selects the internal 1.1 V reference on the ATmega2560
#else
  #error "This sketch supports the Arduino Uno and the Arduino Mega 2560 only"
#endif
#define PC_BAUD       250000UL   // voice needs more than 115200
#define MY_ID         NODE_BASE

// Base board -> PC frame types
#define PC_RX_MSG     0x81       // payload: [src][prio][text...]
#define PC_RX_SOS     0x82       // payload: [src][prio][text...]
#define PC_STATUS     0x83       // payload: [vcc_mV hi,lo][resetcause][nodestate][rssi hi,lo][age_s hi,lo]
#define PC_ACKRES     0x84       // payload: [seq][1=delivered, 0=failed, 2=busy]
#define PC_ROLLRESP   0x85       // payload: [src]
#define PC_DEBUG      0x86       // payload: ASCII text
#define PC_RX_VCHUNK  0x87       // payload: [memo id][idx hi][idx lo][28 audio bytes]
#define PC_RX_VCTRL   0x88       // payload: [1=start 2=done][memo id][chunks hi][chunks lo]
#define PC_VTXRES     0x89       // payload: [idx hi][idx lo][1=sent 0=failed]
#define PC_RX_LIVE    0x8A       // payload: [talk id][seq hi][seq lo][28 audio bytes]  (walkie-talkie stream)
// PC -> base board frame types
#define PC_TX_MSG     0x01       // payload: [prio][text...]
#define PC_ROLLCALL   0x02       // payload: none
#define PC_TX_VCTRL   0x03       // payload: [1=start 2=done][memo id][chunks hi][chunks lo]
#define PC_TX_VCHUNK  0x04       // payload: [memo id][idx hi][idx lo][up to 28 audio bytes]
#define PC_TX_LIVE    0x05       // payload: [talk id][seq hi][seq lo][28 audio bytes]  (walkie-talkie stream)
#define PC_MAX_PAYLOAD 50

// ---------------- reset cause (read before anything else) ----------------
uint8_t mcusr_copy __attribute__((section(".noinit")));
void get_mcusr(void) __attribute__((naked)) __attribute__((section(".init3")));
void get_mcusr(void) { mcusr_copy = MCUSR; MCUSR = 0; wdt_disable(); }
// bits: 1=power-on (PORF) 2=external reset (EXTRF) 4=brown-out (BORF) 8=watchdog (WDRF)

// ---------------- Timer1: 1 ms system tick (register level) ----------------
volatile uint32_t g_ms = 0;
ISR(TIMER1_COMPA_vect) { g_ms++; }

static void timer1_init() {
  // CTC mode, prescaler 64: 16 MHz / 64 = 250 kHz -> 250 counts = 1 ms -> OCR1A = 249
  cli();
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10);
  OCR1A  = 249;
  TCNT1  = 0;
  TIMSK1 = (1 << OCIE1A);
  sei();
}
static uint32_t now_ms() {
  uint32_t m;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m = g_ms; }   // 32-bit read must not be interrupted
  return m;
}

// ---------------- INT0: nRF24 IRQ pin goes LOW when a packet arrives (register level) ----------------
volatile bool g_rx = false;
ISR(INT0_vect) { g_rx = true; }                      // keep ISRs tiny: set a flag only

static void int0_init() {
  IRQ_DDR &= ~(1 << IRQ_BIT);                        // IRQ pin as input (Uno pin 2 / Mega pin 21)
  EICRA |=  (1 << ISC01);                            // ISC01:ISC00 = 10 -> falling edge (IRQ is active low)
  EICRA &= ~(1 << ISC00);
  EIFR  |=  (1 << INTF0);                            // clear any old flag
  EIMSK |=  (1 << INT0);                             // enable INT0
}

// ---------------- ADC: measure the board's own supply voltage (register level) ----------------
// No extra part needed. The ADC can measure the chip's internal 1.1 V reference, using AVcc (about 5 V)
// as the ADC reference. Reading = 1.1 V * 1023 / Vcc, so Vcc = 1.1 V * 1023 / reading.
static void adc_init() {
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);  // ADC on, /128 = 125 kHz
}
static void adc_select_bandgap() {
  ADMUX = (1 << REFS0) | BANDGAP_MUX;                             // AVcc reference, input = 1.1 V bandgap
}
static uint16_t adc_read_raw() {
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC)) { }
  return ADC;
}
static int16_t read_vcc_mv() {
  adc_select_bandgap();               // selected EVERY time: Arduino's analogRead() (used for randomSeed) changes ADMUX
  delayMicroseconds(300);             // the bandgap reference needs a moment to settle after being selected
  adc_read_raw();                                                 // first reading after a channel change is unreliable: discard
  uint16_t a = adc_read_raw();
  if (a == 0) return 0;
  return (int16_t)(1125300UL / a);                                // 1.1 V * 1023 * 1000 = 1 125 300
}

// ---------------- PC link ----------------
static void pc_send(uint8_t type, const uint8_t* p, uint8_t len) {
  uint8_t x = len ^ type;
  Serial.write((uint8_t)0x7E); Serial.write(len); Serial.write(type);
  for (uint8_t i = 0; i < len; i++) { Serial.write(p[i]); x ^= p[i]; }
  Serial.write(x);
}
static void pc_debug(const char* s) {
  uint8_t n = strlen(s); if (n > PC_MAX_PAYLOAD) n = PC_MAX_PAYLOAD;
  pc_send(PC_DEBUG, (const uint8_t*)s, n);
}

// ---------------- state ----------------
Pending  pend;                    // the one message we are waiting to be acknowledged
uint8_t  txSeq = 0, lastSeqField = 255;
uint32_t lastHeard = 0, tBeacon = 0, tStatus = 0, tRoll = 0;
bool     heardEver = false, rollActive = false, rollGot = false, rollMissing = false;
int16_t  lastSig = 0;                // 1 = last packet was strong (> -64 dBm), 0 = weaker. nRF24 has no real RSSI.
RF24     radio(NRF_CE, NRF_CSN);
const uint8_t ADDR_BASE[6]  = "BASE1";
const uint8_t ADDR_FIELD[6] = "FLD01";

// ---------------- live voice (walkie-talkie) ----------------
// While the PC user holds the talk button, the radio stays in TRANSMIT mode and each frame from the PC is
// sent at once. When frames stop for 150 ms the radio returns to listening. No retries at this level:
// a late voice packet is useless, a lost one just becomes a tiny gap.
bool     liveTx = false;
uint32_t liveTxLast = 0;
static void live_tx_packet(const uint8_t* p, uint8_t len) {      // p = [talk][seq hi][seq lo][audio...]
  if (len < 3) return;
  if (!liveTx) { radio.stopListening(); liveTx = true; }
  uint8_t pkt[VOICE_PKT];
  live_build(pkt, p[0], ((uint16_t)p[1] << 8) | p[2], p + 3, len - 3);
  radio.write(pkt, VOICE_PKT);
  liveTxLast = now_ms();
}
static void live_tx_poll(uint32_t now) {
  if (liveTx && (uint32_t)(now - liveTxLast) > 150) { radio.startListening(); liveTx = false; }
}

// ---------------- radio ----------------
void radio_send_raw(const uint8_t* d, uint8_t n) {   // used by protocol.h
  radio.stopListening();          // a radio cannot send and listen at the same time
  radio.write(d, n);              // blocks until sent (and hardware-acknowledged or retries used up)
  if (!liveTx) radio.startListening();   // go straight back to listening (unless a live talk is running)
}
bool radio_send_voice(const uint8_t* d, uint8_t n) {  // true = the field unit's radio acknowledged it
  radio.stopListening();
  bool ok = false;
  for (uint8_t t = 0; t < 3 && !ok; t++) ok = radio.write(d, n);
  radio.startListening();
  return ok;
}

static void send_ack(uint8_t dst, uint8_t seq) {
  uint8_t pkt[PROTO_MAX_PKT];
  uint8_t n = proto_build(pkt, T_ACK, MY_ID, dst, 0, 0, &seq, 1);
  radio_send_raw(pkt, n);
}

static void handle_packet(const uint8_t* buf, uint8_t n, int sig) {
  PktHdr h; const uint8_t* pl;
  if (!proto_parse(buf, n, &h, &pl)) return;                     // bad CRC / wrong net: drop
  if (h.src != NODE_FIELD) return;
  if (h.dst != MY_ID && h.dst != NODE_BCAST) return;

  lastHeard = now_ms(); heardEver = true; lastSig = sig; rollMissing = false;

  switch (h.type) {
    case T_ACK:
      if (h.len >= 1 && pend_on_ack(&pend, pl[0])) {
        uint8_t r[2] = { pl[0], 1 };
        pc_send(PC_ACKRES, r, 2);
      }
      break;
    case T_MSG:
    case T_SOS: {
      if (h.flags & FLAG_ACK_REQ) send_ack(h.src, h.seq);        // always re-ACK
      if (is_dup(&lastSeqField, h.seq)) break;                   // but show it only once
      uint8_t out[PC_MAX_PAYLOAD];
      out[0] = h.src; out[1] = h.flags & FLAG_PRIO_MASK;
      memcpy(out + 2, pl, h.len);
      pc_send(h.type == T_SOS ? PC_RX_SOS : PC_RX_MSG, out, h.len + 2);
      break; }
    case T_VSTART:
    case T_VDONE:
      if (h.len == 3) {
        if (h.flags & FLAG_ACK_REQ) send_ack(h.src, h.seq);
        if (is_dup(&lastSeqField, h.seq)) break;
        uint8_t v[4] = { (uint8_t)(h.type == T_VSTART ? 1 : 2), pl[0], pl[1], pl[2] };
        pc_send(PC_RX_VCTRL, v, 4);
      }
      break;
    case T_ROLLRESP:
      rollGot = true;
      pc_send(PC_ROLLRESP, &h.src, 1);
      break;
    default: break;                                              // T_BEACON: lastHeard already updated
  }
}

static void radio_poll() {
  static uint32_t tPoll = 0;
  uint32_t now = now_ms();
  // The INT0 flag says "something arrived". We also look every 5 ms as a safety net
  // (the IRQ pin only gives one falling edge even if several packets are waiting).
  if (!g_rx && (uint32_t)(now - tPoll) < 5) return;
  tPoll = now; g_rx = false;
  while (radio.available()) {
    uint8_t n = radio.getDynamicPayloadSize();
    if (n == 0 || n > 32) { radio.flush_rx(); break; }           // corrupt size: throw it away
    uint8_t buf[32];
    radio.read(buf, n);
    uint8_t sig = radio.testRPD() ? 1 : 0;
    if (buf[0] == LIVE_MARK) {                                   // walkie-talkie packet: forward untouched, as fast as possible
      if (n == VOICE_PKT) pc_send(PC_RX_LIVE, buf + 1, 31);
      lastHeard = now_ms(); heardEver = true; lastSig = sig;
    } else if (buf[0] == VOICE_MARK) {                           // voice memo chunk: forward untouched
      uint8_t id; uint16_t idx; const uint8_t* au;
      if (voice_parse(buf, n, &id, &idx, &au)) pc_send(PC_RX_VCHUNK, buf + 1, 31);
      lastHeard = now_ms(); heardEver = true; lastSig = sig;
    } else {
      handle_packet(buf, n, sig);
    }
  }
}

// ---------------- commands from the PC ----------------
static void pc_handle(uint8_t type, const uint8_t* p, uint8_t len) {
  if (type == PC_TX_MSG && len >= 2) {
    if (pend.active) { uint8_t r[2] = { 0, 2 }; pc_send(PC_ACKRES, r, 2); return; }   // busy
    uint8_t seq = next_seq(&txSeq);
    uint8_t pkt[PROTO_MAX_PKT];
    uint8_t n = proto_build(pkt, T_MSG, MY_ID, NODE_FIELD, seq,
                            (p[0] & FLAG_PRIO_MASK) | FLAG_ACK_REQ, p + 1, len - 1);
    pend_start(&pend, pkt, n, seq, now_ms(), random(0, 100));
  } else if (type == PC_TX_VCTRL && len == 4) {
    if (pend.active) { uint8_t r[2] = { 0, 2 }; pc_send(PC_ACKRES, r, 2); return; }
    uint8_t seq = next_seq(&txSeq);
    uint8_t pkt[PROTO_MAX_PKT];
    uint8_t n = proto_build(pkt, p[0] == 1 ? T_VSTART : T_VDONE, MY_ID, NODE_FIELD, seq,
                            FLAG_ACK_REQ, p + 1, 3);
    pend_start(&pend, pkt, n, seq, now_ms(), random(0, 100));
  } else if (type == PC_TX_VCHUNK && len >= 4) {
    uint8_t pkt[VOICE_PKT];
    voice_build(pkt, p[0], ((uint16_t)p[1] << 8) | p[2], p + 3, len - 3);
    uint8_t r[3] = { p[1], p[2], (uint8_t)(radio_send_voice(pkt, VOICE_PKT) ? 1 : 0) };
    pc_send(PC_VTXRES, r, 3);
  } else if (type == PC_TX_LIVE) {
    live_tx_packet(p, len);
  } else if (type == PC_ROLLCALL) {
    uint8_t pkt[PROTO_MAX_PKT];
    uint8_t n = proto_build(pkt, T_ROLLCALL, MY_ID, NODE_BCAST, next_seq(&txSeq), 0, NULL, 0);
    radio_send_raw(pkt, n);
    rollActive = true; rollGot = false; tRoll = now_ms();
  }
}

static void pc_poll() {                                          // frame parser, one byte at a time
  static uint8_t st = 0, len = 0, type = 0, idx = 0, x = 0;
  static uint8_t buf[PC_MAX_PAYLOAD];
  while (Serial.available()) {
    uint8_t b = Serial.read();
    switch (st) {
      case 0: if (b == 0x7E) st = 1; break;
      case 1: len = b; if (len > PC_MAX_PAYLOAD) { st = 0; break; } x = b; st = 2; break;
      case 2: type = b; x ^= b; idx = 0; st = len ? 3 : 4; break;
      case 3: buf[idx++] = b; x ^= b; if (idx >= len) st = 4; break;
      case 4: if (b == x) pc_handle(type, buf, len); st = 0; break;
    }
  }
}

// ---------------- periodic jobs ----------------
static uint8_t node_state(uint32_t now) {                        // 0 offline, 1 online, 2 missing
  if (rollMissing) return 2;
  if (heardEver && (uint32_t)(now - lastHeard) < OFFLINE_MS) return 1;
  return 0;
}

static void send_status(uint32_t now) {
  int16_t t = read_vcc_mv();
  uint32_t age = heardEver ? (now - lastHeard) / 1000UL : 0xFFFF;
  if (age > 0xFFFE && heardEver) age = 0xFFFE;
  uint8_t p[8];
  p[0] = (uint8_t)(t >> 8);            p[1] = (uint8_t)t;        // supply voltage in mV
  p[2] = mcusr_copy;                   p[3] = node_state(now);
  p[4] = (uint8_t)(lastSig >> 8);      p[5] = (uint8_t)lastSig;
  p[6] = (uint8_t)(age >> 8);          p[7] = (uint8_t)age;
  pc_send(PC_STATUS, p, 8);
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(PC_BAUD);
  timer1_init();
  adc_init();
  int0_init();
  randomSeed(analogRead(A5));

  while (!radio.begin()) {                                       // radio not found: tell the PC and retry
    pc_debug("nRF24 init FAILED - check wiring / 3.3 V / capacitor");
    delay(1000);
  }
  radio.setChannel(NRF_CHANNEL);    // settings below MUST be identical on both units
  radio.setDataRate(RF24_2MBPS);    // 2 Mbit/s: fast enough for 64 kbit/s voice
  radio.setPALevel(RF24_PA_LOW);    // enough for a room; raise only if you need more range
  radio.setCRCLength(RF24_CRC_16);
  radio.setAutoAck(true);           // hardware acknowledge + automatic retries
  radio.setRetries(3, 5);           // wait 1 ms between tries, up to 5 tries (short, so live voice never stalls)
  radio.enableDynamicPayloads();
  radio.openWritingPipe(ADDR_FIELD);
  radio.openReadingPipe(1, ADDR_BASE);
  radio.maskIRQ(1, 1, 0);           // IRQ pin only for "packet received"
  radio.startListening();
  pc_debug("Base station ready (" BOARD_NAME ")");
#if USE_WATCHDOG
  wdt_enable(WDTO_2S);
#endif
}

void loop() {
#if USE_WATCHDOG
  wdt_reset();
#endif
  uint32_t now = now_ms();
  pc_poll();
  radio_poll();
  live_tx_poll(now);

  if (pend_tick(&pend, now) == 2) {                              // gave up after all retries
    uint8_t r[2] = { pend.seq, 0 };
    pc_send(PC_ACKRES, r, 2);
  }
  if (now - tBeacon >= BEACON_MS && !liveTx) {
    tBeacon = now;
    uint8_t pkt[PROTO_MAX_PKT];
    uint8_t n = proto_build(pkt, T_BEACON, MY_ID, NODE_BCAST, 0, 0, NULL, 0);
    radio_send_raw(pkt, n);
  }
  if (rollActive && now - tRoll > 4000) {                        // roll call finished
    rollActive = false;
    if (!rollGot) rollMissing = true;
  }
  if (now - tStatus >= 2000) { tStatus = now; send_status(now); }
}
