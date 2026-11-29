// test_audio.ino - test the INMP441 microphone and the MAX98357A amplifier on the ESP32-S3, nothing else needed.
// HOLD the PTT button (max 5 s) and speak. When you release it, the ESP32 plays your voice back.
// This uses the same I2S driver, microphone processing and volume code as the field unit, so if this works the voice feature will work.
// Board: "ESP32S3 Dev Module" (16MB flash, OPI PSRAM), ESP32 board package 3.x (new driver/i2s_std.h API). protocol.h must be in this folder.

#include <driver/i2s_std.h>
#include "protocol.h"

#define I2S_BCLK    40          // ESP32-S3 N16R8 pins
#define I2S_WS      41
#define I2S_MIC_SD  42
#define I2S_AMP_DIN 14
#define PIN_PTT     38          // internal pull-up is used

#define MIC_GAIN_SHIFT 4        // 8 = unity, each step lower doubles the level (4 = 16x). Same as the field unit.
#define MIC_CHANNEL    0        // 0 = left slot, 1 = right slot. If "loudest sample" is tiny, try the other one.
#define MIC_SETTLE_MS  250      // audio thrown away at the start of every recording
#define PLAY_VOLUME    2.0f     // 1.0 = as received, 2.0 = twice as loud (clipped, never wraps around)

static uint8_t buf[VOICE_MAX_BYTES];

bool radio_send_voice(const uint8_t*, uint8_t) { return true; }   // required by protocol.h, unused here
void radio_send_raw(const uint8_t*, uint8_t) { }

static i2s_chan_handle_t i2sRx = NULL, i2sTx = NULL;
static void ampIdle() { pinMode(I2S_AMP_DIN, OUTPUT); digitalWrite(I2S_AMP_DIN, LOW); }   // quiet amplifier input when not playing

static bool i2sStart(bool rx) {
  if (rx) ampIdle();
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
  cc.dma_desc_num = 8; cc.dma_frame_num = 128;
  cc.auto_clear = true;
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
  ampIdle();
}

static float micDc = 0; static bool micDcInit = false;
static inline int16_t micSample(int32_t raw) {          // 32-bit I2S word -> 24-bit -> DC removed -> amplified 16-bit
  float x = (float)(raw >> 8);
  if (!micDcInit) { micDc = x; micDcInit = true; }
  micDc += (x - micDc) * 0.001f;
  int32_t v = ((int32_t)(x - micDc)) >> MIC_GAIN_SHIFT;
  if (v > 32767) v = 32767;
  if (v < -32768) v = -32768;
  return (int16_t)v;
}
static inline int16_t spk(uint8_t ulaw) {                // mu-law byte -> speaker sample with volume, clipped
  int32_t v = (int32_t)((float)ulaw_decode(ulaw) * PLAY_VOLUME);
  if (v > 32767) v = 32767;
  if (v < -32768) v = -32768;
  return (int16_t)v;
}
static void playSilenceMs(uint32_t ms) {
  static int16_t z[256]; size_t bw; uint32_t frames = (uint32_t)VOICE_RATE * ms / 1000;
  for (uint32_t d = 0; d < frames; d += 128) i2s_channel_write(i2sTx, z, sizeof(z), &bw, 1000);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_PTT, INPUT_PULLUP);
  ampIdle();
  Serial.println("Hold PTT and speak...");
}

void loop() {
  if (digitalRead(PIN_PTT) != LOW) return;
  uint32_t n = 0, skip = (uint32_t)VOICE_RATE * MIC_SETTLE_MS / 1000; int32_t s[256]; size_t br; int32_t peak = 0;
  Serial.println("recording");
  if (!i2sStart(true)) { Serial.println("I2S start failed"); delay(1000); return; }
  micDcInit = false;
  while (digitalRead(PIN_PTT) == LOW && n < VOICE_MAX_BYTES) {
    if (i2s_channel_read(i2sRx, s, sizeof(s), &br, 100) != ESP_OK) continue;
    for (size_t i = 0; i + 1 < br / 4 && n < VOICE_MAX_BYTES; i += 2) {
      int16_t v = micSample(s[i + MIC_CHANNEL]);
      if (skip) { skip--; continue; }
      if (abs(v) > peak) peak = abs(v);
      buf[n++] = ulaw_encode(v);
    }
  }
  i2sStop();
  Serial.print("recorded bytes: "); Serial.print(n); Serial.print("  loudest sample: "); Serial.println(peak);
  Serial.println(peak < 300 ? "VERY QUIET: check microphone wiring (SD pin, L/R to GND, 3.3 V) or try MIC_CHANNEL 1" :
                 peak > 30000 ? "TOO LOUD (clipping): raise MIC_GAIN_SHIFT by 1" : "mic OK");
  Serial.println("playing");
  if (!i2sStart(false)) { Serial.println("I2S start failed"); return; }
  playSilenceMs(100);
  int16_t st[256]; size_t bw;
  for (uint32_t pos = 0; pos < n; pos += 128) {
    uint32_t m = (n - pos < 128) ? (n - pos) : 128;
    for (uint32_t i = 0; i < m; i++) { int16_t v = spk(buf[pos + i]); st[2 * i] = v; st[2 * i + 1] = v; }
    i2s_channel_write(i2sTx, st, m * 4, &bw, 1000);
  }
  playSilenceMs(200);
  i2sStop();
  Serial.println("done");
  while (digitalRead(PIN_PTT) == LOW) delay(10);
}
