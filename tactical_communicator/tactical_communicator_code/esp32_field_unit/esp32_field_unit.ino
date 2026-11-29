// esp32_field_unit.ino  -  FIELD UNIT (ESP32-S3 N16R8 + ILI9341 SPI TFT + nRF24L01+ + keypad via PCF8574
//                                      + INMP441 microphone + MAX98357A amplifier/speaker)
//
// Keys:  0-9 type (multi-tap, like an old phone)   # send   * toggle ROUTINE/PRIORITY
//        A quick codes   B replay last voice memo   C clear   D backspace
//        SOS button: hold 1 second
//        PTT button: WALKIE-TALKIE. Hold it and talk; the other side hears you live. Release to listen.
//                    (set LIVE_VOICE 0 below to use the older 'record a memo, then send' mode instead)
//
// Battery level: cell + -> 100k -> GPIO1 -> 100k -> GND (+100 nF GPIO1 to GND). Set BATTERY_MONITOR 0 if you power it from USB only.
// Libraries: RF24 (TMRh20), Adafruit GFX Library, Adafruit ILI9341.
// Board: "ESP32S3 Dev Module", ESP32 board package 3.x (the I2S code below uses the new driver/i2s_std.h API, as in mic_record_playback_idf.ino).
// Tools menu: Flash Size 16MB, PSRAM "OPI PSRAM", USB CDC On Boot "Enabled" (if you use the native USB port) or "Disabled" (UART port).
 
#include <SPI.h>
#include <Wire.h>
#include <RF24.h>
#include <LittleFS.h>             // message history kept in the on-board flash (survives power loss)
#include <driver/i2s_std.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include "protocol.h"
 
// ---------------- pins (see wiring chapter) ----------------
#define TFT_CS      5
#define TFT_DC      16
#define TFT_RST     17
#define NRF_CSN     4
#define NRF_CE      15
#define SPI_SCK     12            // SPI bus shared by TFT and nRF24 (S3 default FSPI pins)
#define SPI_MISO    13
#define SPI_MOSI    11
#define I2C_SDA     8             // PCF8574 keypad expander
#define I2C_SCL     9
#define I2S_BCLK    40            // shared clock pins of microphone and amplifier
#define I2S_WS      41
#define I2S_MIC_SD  42            // INMP441 data out  -> ESP32-S3
#define I2S_AMP_DIN 14            // ESP32-S3 -> MAX98357A data in
#define PIN_PTT     38            // push-to-talk button to GND (uses the internal pull-up, no resistor needed)
#define PIN_LED     47
#define PIN_SOS     21
#define PIN_BAT     1             // ADC1_CH0: battery voltage divider  (cell + -> R_TOP -> GPIO1 -> R_BOTTOM -> GND, plus 100 nF from GPIO1 to GND)
#define PCF_ADDR   0x20           // PCF8574 with A0=A1=A2=GND ("PCF8574A" chips use 0x38)
// ESP32-S3 N16R8: GPIO 26-37 are used internally by the flash and octal PSRAM and GPIO 22-25 do not exist, so none of them are used.

// ---------------- audio levels (same signal chain as mic_record_playback_idf.ino) ----------------
#define MIC_GAIN_SHIFT 4          // microphone: 24-bit sample -> 16-bit. 8 = unity, each step lower doubles the level (4 = 16x). Raise it if the other side hears clipping.
#define MIC_CHANNEL    0          // INMP441 slot to use: 0 = left, 1 = right. test_audio.ino tells you which one is louder on your board.
#define MIC_SETTLE_MS  250        // audio thrown away at the start of every recording (stale DMA data, microphone start-up)
#define PLAY_VOLUME    2.0f       // speaker: 1.0 = as received, 2.0 = twice as loud. Output is clipped, so lower it if the voice crackles.

// Decode one mu-law byte to a speaker sample with volume; clips instead of wrapping around.
static inline int16_t spk(uint8_t ulaw) {
  int32_t v = (int32_t)((float)ulaw_decode(ulaw) * PLAY_VOLUME);
  if (v > 32767) v = 32767;
  if (v < -32768) v = -32768;
  return (int16_t)v;
}
 
// ---------------- battery level display ----------------
#define BATTERY_MONITOR 1         // 1 = show the battery level in the header (needs the divider on PIN_BAT), 0 = hide it (USB power only)
#define BAT_R_TOP      100000.0f  // ohms: the resistor from the cell + to PIN_BAT. Put your real (measured) values here
#define BAT_R_BOTTOM   100000.0f  // ohms: the resistor from PIN_BAT to GND
#define BAT_CAL        1.00f      // calibration = (cell voltage on a multimeter) / (voltage this code shows). Start at 1.00
#define BAT_LOW_PCT    15         // "Battery low" message at or below this level
#define BAT_CRIT_PCT   5          // "BATTERY CRITICAL" message and red icon at or below this level

#define LIVE_VOICE  1             // 1 = walkie-talkie (live push-to-talk), 0 = record-then-send voice memo
#define NRF_CHANNEL 76            // must match the base station
#define MY_ID      NODE_FIELD
#define PEER_ID    NODE_BASE
 
Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);
RF24 radio(NRF_CE, NRF_CSN);
const uint8_t ADDR_BASE[6]  = "BASE1";
const uint8_t ADDR_FIELD[6] = "FLD01";
 
// ---------------- voice memo buffers (mu-law, 8 kHz, 1 byte per sample) ----------------
static uint8_t  recBuf[VOICE_MAX_BYTES];        // what we record and send
static uint8_t  playBuf[VOICE_MAX_BYTES];       // what we receive from the base
static uint8_t  playMap[(VOICE_MAX_CHUNKS + 7) / 8];
uint32_t recLen = 0, playLen = 0;
uint16_t playChunks = 0, playGot = 0;
uint8_t  playId = 0, myMemoId = 0;
bool     playActive = false, playPending = false;
 
// ---------------- live voice (walkie-talkie) state ----------------
static LiveRing liveRx;                          // receive buffer for the other side's talk
static bool     i2sOnTx = false;                 // the amplifier side of the I2S port is running
static uint8_t  liveTalkId = 0;
static int16_t  liveSt[128]; static uint16_t liveStBytes = 0, liveStOff = 0;   // decoded audio waiting for the I2S DMA
 
// ---------------- messages ----------------
#define MAXM 9
#define MAXDRAFT PROTO_MAX_PAYLOAD
struct Msg { char text[PROTO_MAX_PAYLOAD + 1]; uint8_t from, state, seq, prio; };
// from: 0 = me, 1 = base.  state: 0 none, 1 sending, 2 delivered, 3 failed
Msg     msgs[MAXM];
uint8_t nmsg = 0;
 
Pending  pend;
uint8_t  txSeq = 0, lastSeqBase = 255;
uint32_t lastHeardBase = 0;
bool     heardEver = false;
int      lastSig = 0;                       // 1 = strong (> -64 dBm), 0 = weaker (nRF24 has no real RSSI)
 
char     draft[MAXDRAFT + 1] = "";
uint8_t  draftLen = 0, draftPrio = PRIO_ROUTINE;
int8_t   lastKey = -1; uint8_t tapCount = 0; uint32_t lastTap = 0;
bool     quickMode = false;
 
bool     sosActive = false; uint8_t sosSeq = 0; uint32_t sosDoneUntil = 0;
uint32_t ledUntil = 0, toastUntil = 0;
uint32_t tBeacon = 0, tHeader = 0, tScan = 0, rollRespAt = 0;
bool     rollRespPending = false;
 
const char* QUICK[6] = { "ACK", "MOVING", "HOLD POSITION", "NEED HELP", "ALL CLEAR", "RETURNING" };
const char* MT[10]   = { " 0", ".,?!1", "abc2", "def3", "ghi4", "jkl5", "mno6", "pqrs7", "tuv8", "wxyz9" };
const char  KEYS[4][4] = { {'1','2','3','A'}, {'4','5','6','B'}, {'7','8','9','C'}, {'*','0','#','D'} };
 
// ---------------- radio ----------------
void radio_send_raw(const uint8_t* d, uint8_t n) {
  radio.stopListening();
  radio.write(d, n);              // blocks until sent; hardware auto-ack + retries
  radio.startListening();
}
bool radio_send_voice(const uint8_t* d, uint8_t n) {
  radio.stopListening();
  bool ok = false;
  for (uint8_t t = 0; t < 3 && !ok; t++) ok = radio.write(d, n);
  radio.startListening();
  return ok;
}
 
void sendSimple(uint8_t type, uint8_t seq, const uint8_t* pl, uint8_t len) {
  uint8_t pkt[PROTO_MAX_PKT];
  uint8_t n = proto_build(pkt, type, MY_ID, PEER_ID, seq, 0, pl, len);
  radio_send_raw(pkt, n);
}
 
// ---------------- screen ----------------
void toast(const char* s) {
  toastUntil = millis() + 2000;
  tft.fillRect(0, 222, 320, 18, ILI9341_YELLOW);
  tft.setTextSize(1); tft.setTextColor(ILI9341_BLACK); tft.setCursor(6, 228); tft.print(s);
}
void drawFooter() {
  tft.fillRect(0, 222, 320, 18, 0x2104);
  tft.setTextSize(1); tft.setTextColor(0xBDF7); tft.setCursor(4, 228);
  tft.print("#Send *Prio A:Quick B:Replay C:Clr D:Del PTT:talk");
}
 
// ---------------- battery level: cell voltage through a divider into an ADC pin ----------------
float    batV = 0;                                   // filtered cell voltage in volts (0 = none)
int8_t   batPct = -1;                                // 0..100, -1 = no battery reading
uint32_t tBat = 0;
// Resting Li-ion curve (volts, percent). Approximate: the real curve depends on the cell and on the load.
static const float BAT_CURVE[8][2] = { {4.20f,100}, {4.10f,90}, {3.95f,70}, {3.85f,55}, {3.75f,30}, {3.65f,10}, {3.50f,3}, {3.30f,0} };
static int8_t batPercent(float v) {
  if (v >= BAT_CURVE[0][0]) return 100;
  for (uint8_t i = 1; i < 8; i++)
    if (v >= BAT_CURVE[i][0])
      return (int8_t)(BAT_CURVE[i][1] + (BAT_CURVE[i - 1][1] - BAT_CURVE[i][1]) * (v - BAT_CURVE[i][0]) / (BAT_CURVE[i - 1][0] - BAT_CURVE[i][0]));
  return 0;
}
static void batUpdate() {
#if BATTERY_MONITOR
  uint32_t mv = 0;
  for (uint8_t i = 0; i < 16; i++) mv += analogReadMilliVolts(PIN_BAT);          // average 16 readings
  float v = (mv / 16.0f) / 1000.0f * (BAT_R_TOP + BAT_R_BOTTOM) / BAT_R_BOTTOM * BAT_CAL;
  if (v < 2.5f) { batPct = -1; batV = 0; return; }                               // no cell on the divider (USB power only, or divider not fitted)
  batV = (batV == 0) ? v : batV * 0.8f + v * 0.2f;                               // smooth the dips while transmitting
  int8_t p = batPercent(batV);
  static int8_t lastP = 101;
  if (p <= BAT_LOW_PCT && lastP > BAT_LOW_PCT) toast("Battery low - charge soon");
  if (p <= BAT_CRIT_PCT && lastP > BAT_CRIT_PCT) toast("BATTERY CRITICAL");
  lastP = p; batPct = p;
#endif
}

void drawHeader() {
  bool up = heardEver && (uint32_t)(millis() - lastHeardBase) < OFFLINE_MS;
  tft.setTextSize(1); tft.setTextColor(ILI9341_WHITE, ILI9341_NAVY); tft.setCursor(6, 8); tft.print("FIELD UNIT   ");
  tft.setTextColor(up ? ILI9341_GREEN : ILI9341_RED, ILI9341_NAVY); tft.setCursor(100, 8);
  tft.print(up ? "LINK OK " : "NO LINK ");
  tft.setTextColor(ILI9341_WHITE, ILI9341_NAVY); tft.setCursor(160, 8);
  tft.print(!up ? "SIGNAL ---   " : lastSig ? "SIGNAL STRONG" : "SIGNAL WEAK  ");
#if BATTERY_MONITOR
  tft.fillRect(246, 3, 72, 16, ILI9341_NAVY);
  if (batPct >= 0) {
    uint16_t c = batPct <= BAT_CRIT_PCT ? ILI9341_RED : batPct <= BAT_LOW_PCT ? ILI9341_ORANGE : ILI9341_GREEN;
    tft.setTextColor(ILI9341_WHITE, ILI9341_NAVY); tft.setCursor(246, 8); tft.print((int)batPct); tft.print("%");
    tft.drawRect(284, 5, 28, 12, ILI9341_WHITE); tft.fillRect(312, 8, 3, 6, ILI9341_WHITE);       // battery outline and tip
    tft.fillRect(286, 7, (24 * batPct) / 100, 8, c);                                              // level bar
  } else {
    tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_NAVY); tft.setCursor(246, 8); tft.print("BAT --");
  }
#endif
}
 
void drawBanner(const char* s, uint16_t col) {
  tft.fillRect(0, 26, 320, 34, col);
  tft.setTextSize(3); tft.setTextColor(ILI9341_WHITE); tft.setCursor(14, 33); tft.print(s);
}
 
void drawMsgs() {
  tft.fillRect(0, 24, 320, 148, ILI9341_BLACK);
  tft.setTextSize(1);
  for (uint8_t i = 0; i < nmsg; i++) {
    int y = 28 + i * 16;
    Msg& m = msgs[i];
    uint16_t col = m.prio ? ILI9341_ORANGE : (m.from == 0 ? ILI9341_CYAN : ILI9341_YELLOW);
    tft.setTextColor(col); tft.setCursor(2, y); tft.print(m.from == 0 ? "ME  " : "BASE");
    tft.setTextColor(ILI9341_WHITE); tft.setCursor(34, y); tft.print(m.text);
    if (m.from == 0) {
      const char* st = m.state == 1 ? "..." : m.state == 2 ? "OK" : m.state == 3 ? "FAIL" : "";
      tft.setTextColor(m.state == 2 ? ILI9341_GREEN : m.state == 3 ? ILI9341_RED : ILI9341_LIGHTGREY);
      tft.setCursor(290, y); tft.print(st);
    }
  }
  if (sosActive) drawBanner("SOS SENDING...", ILI9341_RED);
  else if (millis() < sosDoneUntil) drawBanner("SOS DELIVERED", 0x0400);
}
 
void drawQuick() {
  tft.fillRect(0, 24, 320, 148, ILI9341_BLACK);
  tft.setTextSize(2);
  for (int i = 0; i < 6; i++) {
    tft.setTextColor(ILI9341_CYAN);  tft.setCursor(10, 30 + i * 23); tft.print(i + 1); tft.print(":");
    tft.setTextColor(ILI9341_WHITE); tft.setCursor(50, 30 + i * 23); tft.print(QUICK[i]);
  }
}
 
void drawDraft() {
  tft.drawRoundRect(4, 176, 312, 42, 4, draftPrio ? ILI9341_ORANGE : ILI9341_CYAN);
  tft.fillRect(6, 178, 308, 38, ILI9341_BLACK);
  tft.setTextSize(2); tft.setTextColor(ILI9341_GREEN);
  char line[28]; strncpy(line, draft, 26); line[26] = 0;
  tft.setCursor(8, 180); tft.print(line);
  if (draftLen > 26) { tft.setCursor(8, 198); tft.print(draft + 26); }
  else { tft.print("_"); }
  if (draftPrio) { tft.setTextSize(1); tft.setTextColor(ILI9341_ORANGE); tft.setCursor(262, 206); tft.print("PRIORITY"); }
}
 
void drawAll() {
  tft.fillScreen(ILI9341_BLACK);
  tft.fillRect(0, 0, 320, 22, ILI9341_NAVY);
  drawHeader(); drawMsgs(); drawDraft(); drawFooter();
}
 
// ---------------- message history in flash (LittleFS) ----------------
// The message list is saved to /hist.bin after a change (at most once every 2 s, never during a talk), and loaded again at start-up.
// It is written to /hist.tmp first and then renamed, so a power cut in the middle of a save cannot destroy the old copy.
// Hold the SOS button while switching on for 2 s to erase the history.
// The 16 MB partition schemes of the Arduino IDE ("16M Flash (3MB APP/9.9MB FATFS)") name the storage partition "ffat",
// but LittleFS.begin(true) looks for a partition called "spiffs" and would fail silently (history not saved).
// So try the "ffat" label first, then fall back to the default label.
static bool fsBegin() { return LittleFS.begin(true, "/littlefs", 10, "ffat") || LittleFS.begin(true); }
#define HIST_FILE   "/hist.bin"
#define HIST_TMP    "/hist.tmp"
#define HIST_MAGIC  0xA7C1
bool     histOk = false, histDirty = false;
uint32_t tHist = 0;
void histSave() {
  if (!histOk) return;
  File f = LittleFS.open(HIST_TMP, "w");
  if (!f) return;
  uint16_t hdr[3] = { HIST_MAGIC, sizeof(Msg), nmsg };
  size_t want = sizeof(hdr) + sizeof(Msg) * nmsg;
  size_t got  = f.write((uint8_t*)hdr, sizeof(hdr)) + f.write((uint8_t*)msgs, sizeof(Msg) * nmsg);
  f.close();
  if (got != want) return;                            // flash full or write error: keep the old copy, try again later
  LittleFS.remove(HIST_FILE);
  LittleFS.rename(HIST_TMP, HIST_FILE);
  histDirty = false;
}
bool histRead(const char* path) {
  File f = LittleFS.open(path, "r");
  if (!f) return false;
  uint16_t hdr[3];
  bool ok = f.read((uint8_t*)hdr, sizeof(hdr)) == sizeof(hdr) && hdr[0] == HIST_MAGIC && hdr[1] == sizeof(Msg) && hdr[2] <= MAXM
         && f.size() == sizeof(hdr) + sizeof(Msg) * hdr[2];
  if (ok) ok = f.read((uint8_t*)msgs, sizeof(Msg) * hdr[2]) == sizeof(Msg) * hdr[2];
  f.close();
  if (!ok) return false;
  nmsg = hdr[2];
  for (uint8_t i = 0; i < nmsg; i++) {
    msgs[i].text[PROTO_MAX_PAYLOAD] = 0;
    if (msgs[i].state == 1) msgs[i].state = 3;        // was still sending when the power went: show as failed
  }
  return true;
}
void histLoad() { if (histOk && !histRead(HIST_FILE)) histRead(HIST_TMP); }
void histClear() { if (histOk) { LittleFS.remove(HIST_FILE); LittleFS.remove(HIST_TMP); } nmsg = 0; histDirty = false; }

// ---------------- messages and sending ----------------
void addMsg(const char* t, uint8_t from, uint8_t prio, uint8_t seq, uint8_t state) {
  if (nmsg == MAXM) { memmove(&msgs[0], &msgs[1], sizeof(Msg) * (MAXM - 1)); nmsg = MAXM - 1; }
  Msg& m = msgs[nmsg++];
  strlcpy(m.text, t, sizeof(m.text));
  m.from = from; m.prio = prio; m.seq = seq; m.state = state;
  histDirty = true;
  if (!quickMode) drawMsgs();
}
void markState(uint8_t seq, uint8_t st) {
  for (uint8_t i = 0; i < nmsg; i++) if (msgs[i].from == 0 && msgs[i].seq == seq) msgs[i].state = st;
  histDirty = true;
  if (!quickMode) drawMsgs();
}
 
void alertOut(uint8_t prio) {
  digitalWrite(PIN_LED, HIGH);  ledUntil  = millis() + (prio ? 1500 : 400);
}
 
void sendText(const char* t, uint8_t prio) {
  if (pend.active) { toast("Busy - wait for the last message"); return; }
  uint8_t seq = next_seq(&txSeq);
  uint8_t pkt[PROTO_MAX_PKT];
  uint8_t n = proto_build(pkt, T_MSG, MY_ID, PEER_ID, seq, (prio & FLAG_PRIO_MASK) | FLAG_ACK_REQ,
                          (const uint8_t*)t, strlen(t));
  pend_start(&pend, pkt, n, seq, millis(), random(0, 100));
  addMsg(t, 0, prio, seq, 1);
}
 
void startSosPacket() {                       // (re)start sending the SOS packet
  const char* t = "SOS! NEED HELP NOW";
  uint8_t seq = next_seq(&txSeq);
  uint8_t pkt[PROTO_MAX_PKT];
  uint8_t n = proto_build(pkt, T_SOS, MY_ID, PEER_ID, seq, PRIO_FLASH | FLAG_ACK_REQ,
                          (const uint8_t*)t, strlen(t));
  pend_start(&pend, pkt, n, seq, millis(), random(0, 100));
  sosSeq = seq;
}
void triggerSos() {
  if (sosActive) return;
  if (pend.active) markState(pend.seq, 3);    // SOS overrides whatever was pending
  sosActive = true;
  startSosPacket();
  addMsg("SOS! NEED HELP NOW", 0, PRIO_FLASH, sosSeq, 1);
}
 
// ---------------- incoming packets ----------------
void handlePacket(const uint8_t* buf, uint8_t n, int sig) {
  PktHdr h; const uint8_t* pl;
  if (!proto_parse(buf, n, &h, &pl)) return;
  if (h.src != PEER_ID) return;
  if (h.dst != MY_ID && h.dst != NODE_BCAST) return;
  lastHeardBase = millis(); heardEver = true; lastSig = sig;
 
  switch (h.type) {
    case T_ACK:
      if (h.len >= 1 && pend_on_ack(&pend, pl[0])) {
        if (sosActive && pl[0] == sosSeq) {
          sosActive = false; sosDoneUntil = millis() + 4000;
          digitalWrite(PIN_LED, LOW);
        }
        markState(pl[0], 2);
      }
      break;
    case T_MSG: {
      if (h.flags & FLAG_ACK_REQ) sendSimple(T_ACK, 0, &h.seq, 1);
      if (is_dup(&lastSeqBase, h.seq)) break;
      char text[PROTO_MAX_PAYLOAD + 1];
      for (uint8_t i = 0; i < h.len; i++) text[i] = (pl[i] >= 32 && pl[i] < 127) ? pl[i] : '?';
      text[h.len] = 0;
      uint8_t pr = h.flags & FLAG_PRIO_MASK;
      addMsg(text, 1, pr, h.seq, 0);
      alertOut(pr);
      break; }
    case T_VSTART:
      if (h.len == 3) {
        if (h.flags & FLAG_ACK_REQ) sendSimple(T_ACK, 0, &h.seq, 1);
        if (is_dup(&lastSeqBase, h.seq)) break;
        playId = pl[0]; playChunks = ((uint16_t)pl[1] << 8) | pl[2];
        if (playChunks > VOICE_MAX_CHUNKS) playChunks = VOICE_MAX_CHUNKS;
        memset(playBuf, ULAW_SILENCE, sizeof(playBuf)); memset(playMap, 0, sizeof(playMap));
        playGot = 0; playActive = true;
        toast("Voice memo arriving...");
      }
      break;
    case T_VDONE:
      if (h.len == 3) {
        if (h.flags & FLAG_ACK_REQ) sendSimple(T_ACK, 0, &h.seq, 1);
        if (is_dup(&lastSeqBase, h.seq)) break;
        if (playActive && pl[0] == playId) {
          playActive = false;
          playLen = (uint32_t)playChunks * VOICE_CHUNK; if (playLen > VOICE_MAX_BYTES) playLen = VOICE_MAX_BYTES;
          char t[PROTO_MAX_PAYLOAD + 1];
          snprintf(t, sizeof(t), "VOICE %u.%us %u/%u", (unsigned)(playLen / VOICE_RATE), (unsigned)((playLen % VOICE_RATE) / 800), playGot, playChunks);
          addMsg(t, 1, PRIO_PRIORITY, h.seq, 0);
          alertOut(PRIO_PRIORITY);
          playPending = true;                         // loop() plays it
        }
      }
      break;
    case T_ROLLCALL:
      rollRespAt = millis() + random(100, 1500); rollRespPending = true;   // random delay avoids collisions
      break;
    default: break;
  }
}
 
void radioPoll() {
  while (radio.available()) {
    uint8_t n = radio.getDynamicPayloadSize();
    if (n == 0 || n > 32) { radio.flush_rx(); return; }
    uint8_t buf[32];
    radio.read(buf, n);
    int sig = radio.testRPD() ? 1 : 0;
    if (buf[0] == LIVE_MARK) {                        // walkie-talkie packet from the base
      if (n == VOICE_PKT) live_on_packet(&liveRx, buf, millis());
      lastHeardBase = millis(); heardEver = true; lastSig = sig;
    } else if (buf[0] == VOICE_MARK) {                // a chunk of a voice memo
      uint8_t id; uint16_t idx; const uint8_t* au;
      if (playActive && voice_parse(buf, n, &id, &idx, &au) && id == playId && idx < playChunks) {
        memcpy(playBuf + (uint32_t)idx * VOICE_CHUNK, au, VOICE_CHUNK);
        if (!(playMap[idx >> 3] & (1 << (idx & 7)))) { playMap[idx >> 3] |= (1 << (idx & 7)); playGot++; }
        lastHeardBase = millis(); heardEver = true; lastSig = sig;
      }
    } else {
      handlePacket(buf, n, sig);
    }
  }
}
 
// ---------------- voice: microphone, speaker (classic I2S driver) ----------------
// One I2S port is used for the microphone while recording and for the amplifier while playing:
// we simply install the driver in the mode we need, then remove it again.
static i2s_chan_handle_t i2sRx = NULL, i2sTx = NULL;

// While no sound is being played, hold the amplifier's data pin at a firm LOW. Otherwise the pin floats, the MAX98357A
// (which wakes up as soon as the shared BCLK/WS clocks run for the microphone) amplifies the noise and you hear a loud crack.
static void ampIdle() { pinMode(I2S_AMP_DIN, OUTPUT); digitalWrite(I2S_AMP_DIN, LOW); }

static bool i2sStart(bool rx) {
  if (rx) ampIdle();                                   // microphone clocks are about to start: keep the amplifier input quiet
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
  cc.dma_desc_num = 8; cc.dma_frame_num = 128;         // about 128 ms of audio in the DMA at 8 kHz
  cc.auto_clear = true;                                // transmit: send silence instead of repeating old data
  esp_err_t err = rx ? i2s_new_channel(&cc, NULL, &i2sRx) : i2s_new_channel(&cc, &i2sTx, NULL);
  if (err != ESP_OK) return false;
  i2s_chan_handle_t h = rx ? i2sRx : i2sTx;
  i2s_std_config_t sc = {};
  sc.clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(VOICE_RATE);
  sc.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(rx ? I2S_DATA_BIT_WIDTH_32BIT : I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  sc.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  sc.gpio_cfg.bclk = (gpio_num_t)I2S_BCLK;
  sc.gpio_cfg.ws   = (gpio_num_t)I2S_WS;
  sc.gpio_cfg.dout = rx ? I2S_GPIO_UNUSED : (gpio_num_t)I2S_AMP_DIN;
  sc.gpio_cfg.din  = rx ? (gpio_num_t)I2S_MIC_SD : I2S_GPIO_UNUSED;
  if (i2s_channel_init_std_mode(h, &sc) != ESP_OK || i2s_channel_enable(h) != ESP_OK) {
    i2s_del_channel(h); if (rx) i2sRx = NULL; else i2sTx = NULL;
    return false;
  }
  return true;
}
static void i2sStop() {
  if (i2sRx) { i2s_channel_disable(i2sRx); i2s_del_channel(i2sRx); i2sRx = NULL; }
  if (i2sTx) { i2s_channel_disable(i2sTx); i2s_del_channel(i2sTx); i2sTx = NULL; }
  ampIdle();                                           // amplifier data pin back to a quiet, defined LOW
}

// Microphone sample: 32-bit I2S word -> 24-bit -> DC removed -> amplified 16-bit (same as the reference sketch).
static float micDc = 0; static bool micDcInit = false;
static void micReset() { micDcInit = false; }
static inline int16_t micSample(int32_t raw) {
  float x = (float)(raw >> 8);
  if (!micDcInit) { micDc = x; micDcInit = true; }
  micDc += (x - micDc) * 0.001f;
  int32_t v = ((int32_t)(x - micDc)) >> MIC_GAIN_SHIFT;
  if (v > 32767) v = 32767;
  if (v < -32768) v = -32768;
  return (int16_t)v;
}

static void playSilenceMs(uint32_t ms) {               // blocking; the amplifier must be running
  static int16_t z[256];                               // 128 stereo frames of zeros
  size_t bw; uint32_t frames = (uint32_t)VOICE_RATE * ms / 1000;
  for (uint32_t d = 0; d < frames; d += 128) i2s_channel_write(i2sTx, z, sizeof(z), &bw, 1000);
}
 
static void banner(const char* s, uint16_t col) { drawBanner(s, col); }
 
// Record while the PTT button is held (max 5 s). Returns number of bytes recorded.
static uint32_t recordMemo() {
  uint32_t n = 0; int32_t s[256]; size_t br;            // 128 stereo frames per read
  uint32_t skip = (uint32_t)VOICE_RATE * MIC_SETTLE_MS / 1000;
  banner("RECORDING...", ILI9341_RED);
  if (!i2sStart(true)) return 0;
  micReset();
  while (digitalRead(PIN_PTT) == LOW && n < VOICE_MAX_BYTES) {
    if (i2s_channel_read(i2sRx, s, sizeof(s), &br, 100) != ESP_OK) continue;
    for (size_t i = 0; i + 1 < br / 4 && n < VOICE_MAX_BYTES; i += 2) {
      int16_t v = micSample(s[i + MIC_CHANNEL]);        // the filter keeps running while we discard the start
      if (skip) { skip--; continue; }
      recBuf[n++] = ulaw_encode(v);
    }
  }
  i2sStop();
  return n;
}
 
static void playMemo(const uint8_t* buf, uint32_t len) {
  banner("PLAYING VOICE", 0x0400);
  if (!i2sStart(false)) { drawMsgs(); return; }
  playSilenceMs(100);
  int16_t st[256];                                     // 128 stereo frames
  size_t bw;
  for (uint32_t pos = 0; pos < len; pos += 128) {
    uint32_t m = (len - pos < 128) ? (len - pos) : 128;
    for (uint32_t i = 0; i < m; i++) { int16_t v = spk(buf[pos + i]); st[2 * i] = v; st[2 * i + 1] = v; }
    i2s_channel_write(i2sTx, st, m * 4, &bw, 1000);
  }
  playSilenceMs(200);                                  // let the last samples drain before shutting down
  i2sStop();
  drawMsgs();
}
 
// Send one framed packet and wait (blocking) for its ACK. Returns true if acknowledged.
static bool sendFramedWait(uint8_t type, const uint8_t* pl, uint8_t len) {
  uint8_t seq = next_seq(&txSeq);
  uint8_t pkt[PROTO_MAX_PKT];
  uint8_t n = proto_build(pkt, type, MY_ID, PEER_ID, seq, FLAG_ACK_REQ, pl, len);
  pend_start(&pend, pkt, n, seq, millis(), random(0, 100));
  while (pend.active) {
    radioPoll();
    if (pend_tick(&pend, millis()) == 2) return false;
    delay(1);
  }
  return true;
}
 
static void sendMemo(uint32_t len) {
  if (len < VOICE_RATE / 4) { toast("Too short - hold PTT while speaking"); drawMsgs(); return; }   // < 0.25 s
  uint16_t nch = (len + VOICE_CHUNK - 1) / VOICE_CHUNK;
  uint8_t head[3] = { ++myMemoId, (uint8_t)(nch >> 8), (uint8_t)nch };
  banner("SENDING VOICE 0%", ILI9341_BLUE);
  bool ok = sendFramedWait(T_VSTART, head, 3);
  for (uint16_t i = 0; ok && i < nch; i++) {
    uint8_t pkt[VOICE_PKT];
    uint32_t off = (uint32_t)i * VOICE_CHUNK;
    voice_build(pkt, head[0], i, recBuf + off, (len - off > VOICE_CHUNK) ? VOICE_CHUNK : (uint8_t)(len - off));
    ok = radio_send_voice(pkt, VOICE_PKT);
    if (i % 100 == 0) { char b[24]; snprintf(b, sizeof(b), "SENDING VOICE %u%%", (unsigned)(100UL * i / nch)); banner(b, ILI9341_BLUE); }
  }
  if (ok) ok = sendFramedWait(T_VDONE, head, 3);
  char t[PROTO_MAX_PAYLOAD + 1];
  snprintf(t, sizeof(t), "VOICE %u.%us", (unsigned)(len / VOICE_RATE), (unsigned)((len % VOICE_RATE) / 800));
  addMsg(t, 0, PRIO_ROUTINE, 0, ok ? 2 : 3);
  drawMsgs();
}
 
 
// ---------------- live voice: talk (PTT held) and listen ----------------
static void radioWrite(const uint8_t* d, uint8_t n) { radio.write(d, n); }   // radio is already in transmit mode
 
// Hold PTT: stream the microphone to the base until the button is released.
static void liveTalk() {
  banner("TALKING...  release to listen", ILI9341_RED);
  digitalWrite(PIN_LED, HIGH);
  radio.stopListening();                               // half-duplex: nothing can be received while we talk
  if (!i2sStart(true)) { radio.startListening(); digitalWrite(PIN_LED, LOW); drawMsgs(); return; }
  micReset();
  uint8_t id = ++liveTalkId; uint16_t seq = 0;
  uint8_t chunk[LIVE_CHUNK]; uint8_t fill = 0;
  int32_t s[128]; size_t br;                           // 64 stereo frames per read
  uint32_t skip = (uint32_t)VOICE_RATE * MIC_SETTLE_MS / 1000;   // dropped: the microphone is settling
  uint32_t t0 = millis();
  uint8_t pkt[VOICE_PKT];
  while (digitalRead(PIN_PTT) == LOW && millis() - t0 < 60000UL) {
    if (i2s_channel_read(i2sRx, s, sizeof(s), &br, 100) != ESP_OK) continue;
    for (size_t i = 0; i + 1 < br / 4; i += 2) {
      int16_t v = micSample(s[i + MIC_CHANNEL]);
      if (skip) { skip--; continue; }
      chunk[fill++] = ulaw_encode(v);
      if (fill == LIVE_CHUNK) {
        live_build(pkt, id, seq++ & 0x7FFF, chunk, LIVE_CHUNK);
        radioWrite(pkt, VOICE_PKT);
        fill = 0;
      }
    }
  }
  i2sStop();
  if (fill) { live_build(pkt, id, (seq++ & 0x7FFF), chunk, fill); radioWrite(pkt, VOICE_PKT); }
  for (uint8_t k = 0; k < 3; k++) {                    // END marker, sent three times in case one is lost
    live_build(pkt, id, (uint16_t)((seq & 0x7FFF) | LIVE_END), chunk, 0);
    radioWrite(pkt, VOICE_PKT);
  }
  radio.startListening();
  digitalWrite(PIN_LED, LOW);
  drawMsgs();
}
 
// Called every loop: plays whatever the other side is saying. Never blocks.
static void livePump() {
  uint32_t now = millis();
  if (liveRx.active && !i2sOnTx) {                     // a talk has started: switch the I2S port to the amplifier
    i2sOnTx = i2sStart(false); liveStBytes = liveStOff = 0;
    banner("RECEIVING VOICE", 0x0400);
    digitalWrite(PIN_LED, HIGH);
  }
  if (!i2sOnTx) return;
  for (uint8_t guard = 0; guard < 4; guard++) {
    if (liveStOff < liveStBytes) {                     // finish handing over the previous block first
      size_t bw = 0;
      i2s_channel_write(i2sTx, (uint8_t*)liveSt + liveStOff, liveStBytes - liveStOff, &bw, 0);
      liveStOff += bw;
      if (liveStOff < liveStBytes) return;             // DMA is full: try again next loop
    }
    uint8_t au[32];
    int g = live_pull(&liveRx, au, sizeof(au), now);
    if (g < 0) {                                       // the talk is over
      delay(140);                                      // let the queued audio finish (DMA holds about 128 ms)
      i2sStop(); i2sOnTx = false;
      digitalWrite(PIN_LED, LOW);
      drawMsgs();
      return;
    }
    if (g == 0) return;
    for (int i = 0; i < g; i++) { int16_t v = spk(au[i]); liveSt[2 * i] = v; liveSt[2 * i + 1] = v; }
    liveStBytes = (uint16_t)(g * 4); liveStOff = 0;
  }
}
 
void checkPtt() {
#if LIVE_VOICE
  if (digitalRead(PIN_PTT) != LOW || sosActive) return;
  if (liveRx.active) { toast("Channel busy: other side is talking"); delay(300); return; }   // walkie-talkie rule: one talker at a time
  delay(30);                                           // debounce
  if (digitalRead(PIN_PTT) != LOW) return;
  liveTalk();
  while (digitalRead(PIN_PTT) == LOW) delay(10);       // wait for release (also after the 60 s limit)
  return;
#endif
  if (digitalRead(PIN_PTT) != LOW || sosActive || pend.active || playActive) return;
  delay(30);                                           // debounce
  if (digitalRead(PIN_PTT) != LOW) return;
  recLen = recordMemo();
  while (digitalRead(PIN_PTT) == LOW) delay(10);       // wait for release (also after the 5 s limit)
  sendMemo(recLen);
}
 
// ---------------- keypad on PCF8574 (rows P0-P3, columns P4-P7) ----------------
char scanKeypad() {
  for (uint8_t r = 0; r < 4; r++) {
    Wire.beginTransmission(PCF_ADDR);
    Wire.write((uint8_t)(0xFF & ~(1 << r)));          // pull one row low, all other pins high (inputs)
    if (Wire.endTransmission() != 0) return 0;        // expander not answering
    Wire.requestFrom((uint8_t)PCF_ADDR, (uint8_t)1);
    if (!Wire.available()) return 0;
    uint8_t in = Wire.read();
    for (uint8_t c = 0; c < 4; c++) if (!(in & (1 << (4 + c)))) return KEYS[r][c];   // column pulled low
  }
  return 0;
}
char getKey() {                                       // debounced, returns a key once per press
  static char last = 0, stable = 0; static uint32_t t = 0;
  if (millis() - tScan < 8) return 0;
  tScan = millis();
  char k = scanKeypad();
  if (k != last) { last = k; t = millis(); }
  else if (millis() - t > 25 && k != stable) { stable = k; if (k) return k; }
  return 0;
}
 
void multiTap(uint8_t d) {
  uint32_t now = millis();
  if ((int8_t)d == lastKey && now - lastTap < 800 && draftLen > 0) {
    tapCount++;
    draft[draftLen - 1] = MT[d][tapCount % strlen(MT[d])];
  } else if (draftLen < MAXDRAFT) {
    tapCount = 0; lastKey = d;
    draft[draftLen++] = MT[d][0]; draft[draftLen] = 0;
  }
  lastTap = now;
}
 
void handleKey(char k) {
  if (quickMode) {
    quickMode = false;
    if (k >= '1' && k <= '6') sendText(QUICK[k - '1'], k == '4' ? PRIO_PRIORITY : PRIO_ROUTINE);
    drawMsgs();
    return;
  }
  switch (k) {
    case 'A': quickMode = true; drawQuick(); return;
    case 'C': draft[0] = 0; draftLen = 0; lastKey = -1; break;
    case 'D': if (draftLen) draft[--draftLen] = 0; lastKey = -1; break;
    case '*': draftPrio = (draftPrio == PRIO_ROUTINE) ? PRIO_PRIORITY : PRIO_ROUTINE; break;
    case '#':
      if (draftLen) {
        sendText(draft, draftPrio);
        draft[0] = 0; draftLen = 0; draftPrio = PRIO_ROUTINE; lastKey = -1;
      }
      break;
    case 'B': if (playLen) { playMemo(playBuf, playLen); } else toast("No voice memo yet"); break;
    default: if (k >= '0' && k <= '9') multiTap(k - '0');
  }
  drawDraft();
}
 
void checkSosButton() {                               // hold 1 s to trigger (prevents accidents)
  static bool down = false, fired = false; static uint32_t t0 = 0;
  bool p = (digitalRead(PIN_SOS) == LOW);
  if (p && !down) { down = true; fired = false; t0 = millis(); }
  else if (p && down && !fired && millis() - t0 > 1000) { fired = true; triggerSos(); }
  else if (!p) down = false;
}
 
// ---------------- setup / loop ----------------
void splash(const char* s, uint16_t col = ILI9341_WHITE) {
  tft.fillScreen(ILI9341_BLACK); tft.setTextSize(2); tft.setTextColor(col); tft.setCursor(10, 100); tft.print(s);
}
 
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT); pinMode(PIN_SOS, INPUT_PULLUP); pinMode(PIN_PTT, INPUT_PULLUP);   // PTT: pressed = LOW
  digitalWrite(PIN_LED, LOW);
  ampIdle();                                           // quiet amplifier input from the very start
  pinMode(TFT_CS, OUTPUT); digitalWrite(TFT_CS, HIGH);   // both chip-selects idle HIGH before the shared bus is used
  pinMode(NRF_CSN, OUTPUT); digitalWrite(NRF_CSN, HIGH);
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI, -1);         // must be called BEFORE tft.begin() and radio.begin()
  Wire.begin(I2C_SDA, I2C_SCL);
  tft.begin(); tft.setRotation(1);
  histOk = fsBegin();                                 // mounts LittleFS (formats the flash area on the very first start)
  if (digitalRead(PIN_SOS) == LOW) {                  // SOS held at power-on: erase history
    splash("Hold SOS 2 s: erase history", ILI9341_ORANGE);
    uint32_t t0 = millis();
    while (digitalRead(PIN_SOS) == LOW && millis() - t0 < 2000) delay(10);
    if (millis() - t0 >= 2000) { histClear(); splash("History erased"); delay(1000); }
  }
  histLoad();
  splash("Starting radio...");
 
  if (!radio.begin()) { splash("nRF24 FAILED", ILI9341_RED); while (1) delay(1000); }
  radio.setChannel(NRF_CHANNEL);    // settings below MUST be identical on both units
  radio.setDataRate(RF24_2MBPS);
  radio.setPALevel(RF24_PA_LOW);
  radio.setCRCLength(RF24_CRC_16);
  radio.setAutoAck(true);
  radio.setRetries(3, 5);           // short retry window so live voice never stalls
  radio.enableDynamicPayloads();
  radio.openWritingPipe(ADDR_BASE);
  radio.openReadingPipe(1, ADDR_FIELD);
  radio.startListening();
  randomSeed(esp_random());
 
  Wire.beginTransmission(PCF_ADDR);
  if (Wire.endTransmission() != 0) { splash("Keypad chip not found", ILI9341_RED); delay(2000); }
  drawAll();
  batUpdate(); drawHeader();
}
 
void loop() {
  uint32_t now = millis();
  radioPoll();
 
  char k = getKey(); if (k) handleKey(k);
  checkSosButton();
  checkPtt();
  livePump();
  if (playPending) { playPending = false; playMemo(playBuf, playLen); }
 
  uint8_t r = pend_tick(&pend, now);
  if (r == 2) {                                       // gave up
    if (sosActive) { startSosPacket(); }              // SOS repeats until it is acknowledged
    else markState(pend.seq, 3);
  }
  bool busyVoice = liveRx.active;                     // no screen drawing or beacons while a talk is being played
  if (now - tBeacon >= BEACON_MS && !busyVoice) { tBeacon = now; sendSimple(T_BEACON, 0, NULL, 0); }
  if (rollRespPending && (int32_t)(now - rollRespAt) >= 0) {
    rollRespPending = false; sendSimple(T_ROLLRESP, next_seq(&txSeq), NULL, 0);
  }
 
  // outputs: SOS pattern, or short LED pulses
  if (sosActive) {
    bool on = (now / 250) % 2; digitalWrite(PIN_LED, on);
  } else {
    if (ledUntil  && now > ledUntil)  { digitalWrite(PIN_LED,  LOW); ledUntil  = 0; }
  }
  if (sosDoneUntil && now > sosDoneUntil) { sosDoneUntil = 0; drawMsgs(); }
  if (toastUntil && now > toastUntil && !busyVoice) { toastUntil = 0; drawFooter(); }
  if (histDirty && now - tHist >= 2000 && !busyVoice && digitalRead(PIN_PTT) == HIGH) { tHist = now; histSave(); }
  if (now - tBat >= 2000 && !busyVoice) { tBat = now; batUpdate(); }
  if (now - tHeader >= 1000 && !busyVoice) { tHeader = now; drawHeader(); }
}
