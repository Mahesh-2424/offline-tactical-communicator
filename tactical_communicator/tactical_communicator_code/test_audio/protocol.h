// protocol.h  -  shared by the base station (Uno or Mega) AND the ESP32 field unit.
// Put an identical copy of this file in BOTH sketch folders.
//
// Packet on the air (all fields 1 byte except the CRC):
//   [NET][TYPE][SRC][DST][SEQ][FLAGS][LEN][ payload (0..23 bytes) ][CRC_hi][CRC_lo]
// The nRF24L01+ carries at most 32 bytes per packet, so 7 + 23 + 2 = 32.
//
// Voice packets use a different, leaner 32-byte layout (see VOICE section below).
//
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

// ---------- network and node addresses ----------
#define NET_ID      0xA7     // packets with a different NET_ID are ignored
#define NODE_BASE   0x01     // Uno (or Mega) + PC
#define NODE_FIELD  0x02     // ESP32 field unit
#define NODE_BCAST  0xFF

// ---------- packet types ----------
#define T_MSG       0x01     // text message
#define T_ACK       0x02     // acknowledgement (payload[0] = SEQ being acknowledged)
#define T_SOS       0x03     // emergency, highest priority
#define T_BEACON    0x04     // "I am alive" every BEACON_MS
#define T_ROLLCALL  0x06     // base asks everyone to report
#define T_ROLLRESP  0x07     // field answers a roll call
#define T_VSTART    0x08     // voice memo announcement: payload [memo id][chunks hi][chunks lo]
#define T_VDONE     0x09     // voice memo finished:     payload [memo id][chunks hi][chunks lo]

// ---------- flags byte ----------
#define PRIO_ROUTINE   0
#define PRIO_PRIORITY  1
#define PRIO_FLASH     2
#define FLAG_PRIO_MASK 0x03
#define FLAG_ACK_REQ   0x04  // receiver must send an ACK

// ---------- sizes and timing ----------
#define PROTO_HDR          7
#define PROTO_CRC          2
#define PROTO_MAX_PAYLOAD  23
#define PROTO_MAX_PKT      (PROTO_HDR + PROTO_MAX_PAYLOAD + PROTO_CRC)

#define ACK_TIMEOUT_MS   400    // wait this long for an ACK ...
#define MAX_RETRIES      3      // ... then resend, up to 3 times
#define BEACON_MS        5000
#define OFFLINE_MS       16000  // not heard for this long = OFFLINE

typedef struct __attribute__((packed)) {
  uint8_t net, type, src, dst, seq, flags, len;
} PktHdr;

// ---------- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) ----------
static inline uint16_t crc16(const uint8_t* d, uint8_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)(*d++) << 8;
    for (uint8_t i = 0; i < 8; i++)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

// Build a packet into out[]; returns total length in bytes.
static inline uint8_t proto_build(uint8_t* out, uint8_t type, uint8_t src, uint8_t dst,
                                  uint8_t seq, uint8_t flags,
                                  const uint8_t* payload, uint8_t len) {
  if (len > PROTO_MAX_PAYLOAD) len = PROTO_MAX_PAYLOAD;
  out[0] = NET_ID; out[1] = type; out[2] = src; out[3] = dst;
  out[4] = seq;    out[5] = flags; out[6] = len;
  if (len) memcpy(out + PROTO_HDR, payload, len);
  uint16_t c = crc16(out, PROTO_HDR + len);
  out[PROTO_HDR + len]     = (uint8_t)(c >> 8);
  out[PROTO_HDR + len + 1] = (uint8_t)(c & 0xFF);
  return (uint8_t)(PROTO_HDR + len + PROTO_CRC);
}

// Check a received packet. Returns true only if it is complete, ours, and the CRC matches.
static inline bool proto_parse(const uint8_t* in, uint8_t n, PktHdr* h, const uint8_t** payload) {
  if (n < PROTO_HDR + PROTO_CRC) return false;
  if (in[0] != NET_ID) return false;
  uint8_t len = in[6];
  if (len > PROTO_MAX_PAYLOAD) return false;
  if (n != PROTO_HDR + len + PROTO_CRC) return false;
  uint16_t rx = ((uint16_t)in[PROTO_HDR + len] << 8) | in[PROTO_HDR + len + 1];
  if (crc16(in, PROTO_HDR + len) != rx) return false;
  h->net = in[0]; h->type = in[1]; h->src = in[2]; h->dst = in[3];
  h->seq = in[4]; h->flags = in[5]; h->len = len;
  *payload = in + PROTO_HDR;
  return true;
}

// ---------- sequence numbers and duplicate rejection ----------
static inline uint8_t next_seq(uint8_t* s) { *s = (uint8_t)((*s + 1) % 255); return *s; }  // 255 = "none"
static inline bool is_dup(uint8_t* last, uint8_t seq) {
  if (*last == seq) return true;
  *last = seq;
  return false;
}

// ---------- stop-and-wait reliability (one packet in flight) ----------
// Each sketch must define:  void radio_send_raw(const uint8_t* data, uint8_t len);
void radio_send_raw(const uint8_t* data, uint8_t len);

typedef struct {
  uint8_t  buf[PROTO_MAX_PKT];
  uint8_t  len, seq, tries;
  uint16_t jitter;      // small random extra wait so two units do not retry in lock-step
  uint32_t t_sent;
  bool     active;
} Pending;

static inline void pend_start(Pending* p, const uint8_t* pkt, uint8_t len, uint8_t seq,
                              uint32_t now, uint16_t jitter) {
  memcpy(p->buf, pkt, len);
  p->len = len; p->seq = seq; p->tries = 0; p->jitter = jitter;
  p->active = true; p->t_sent = now;
  radio_send_raw(p->buf, p->len);
}

// Call when an ACK arrives. Returns true if it matched the packet we were waiting for.
static inline bool pend_on_ack(Pending* p, uint8_t seq) {
  if (p->active && p->seq == seq) { p->active = false; return true; }
  return false;
}

// Call often. Returns 0 = nothing happened, 1 = packet resent, 2 = gave up (failed).
static inline uint8_t pend_tick(Pending* p, uint32_t now) {
  if (!p->active) return 0;
  if ((uint32_t)(now - p->t_sent) < (uint32_t)(ACK_TIMEOUT_MS + p->jitter)) return 0;
  if (p->tries >= MAX_RETRIES) { p->active = false; return 2; }
  p->tries++;
  p->t_sent = now;
  radio_send_raw(p->buf, p->len);
  return 1;
}


// ====================== VOICE MEMO ======================
// Audio: 8000 samples/s, 8 bits per sample, mu-law (G.711) = 64 kbit/s = 8000 bytes/s.
// A memo is at most 5 s = 40000 bytes, sent as raw 32-byte voice packets:
//   [VOICE_MARK][memo id][idx hi][idx lo][ 28 audio bytes ]
// VOICE_MARK differs from NET_ID, so proto_parse() rejects voice packets and vice versa.
// Each voice packet is protected by the nRF24's own hardware CRC and auto-acknowledge.
#define VOICE_MARK        0xA8
#define VOICE_CHUNK       28
#define VOICE_MAX_BYTES   40000UL
#define VOICE_MAX_CHUNKS  1429          // ceil(40000 / 28)
#define VOICE_RATE        8000
#define VOICE_PKT         32
#define ULAW_SILENCE      0xFF

static inline uint8_t voice_build(uint8_t* out, uint8_t id, uint16_t idx, const uint8_t* audio, uint8_t n) {
  out[0] = VOICE_MARK; out[1] = id; out[2] = (uint8_t)(idx >> 8); out[3] = (uint8_t)idx;
  if (n > VOICE_CHUNK) n = VOICE_CHUNK;
  memcpy(out + 4, audio, n);
  for (uint8_t i = n; i < VOICE_CHUNK; i++) out[4 + i] = ULAW_SILENCE;   // pad the last chunk
  return VOICE_PKT;
}
static inline bool voice_parse(const uint8_t* in, uint8_t n, uint8_t* id, uint16_t* idx, const uint8_t** audio) {
  if (n != VOICE_PKT || in[0] != VOICE_MARK) return false;
  *id = in[1]; *idx = ((uint16_t)in[2] << 8) | in[3]; *audio = in + 4;
  return *idx < VOICE_MAX_CHUNKS;
}

// G.711 mu-law: 16-bit linear <-> 8-bit companded
static inline uint8_t ulaw_encode(int16_t pcm) {
  const int BIAS = 0x84, CLIP = 32635;
  int sign = (pcm >> 8) & 0x80;
  int v = pcm;
  if (sign) v = -v;
  if (v > CLIP) v = CLIP;
  v += BIAS;
  int exp = 7;
  for (int mask = 0x4000; (v & mask) == 0 && exp > 0; exp--, mask >>= 1) { }
  int mant = (v >> (exp + 3)) & 0x0F;
  return (uint8_t)~(sign | (exp << 4) | mant);
}
static inline int16_t ulaw_decode(uint8_t u) {
  u = (uint8_t)~u;
  int sign = u & 0x80, exp = (u >> 4) & 7, mant = u & 0x0F;
  int v = (((mant << 3) + 0x84) << exp) - 0x84;
  return (int16_t)(sign ? -v : v);
}

// Each sketch must also define (nRF24 hardware auto-ack makes it return true when the other side got it):
bool radio_send_voice(const uint8_t* data, uint8_t len);

// ====================== LIVE VOICE (walkie-talkie, push-to-talk) ======================
// Same audio format as the memo (8000 samples/s, mu-law), but streamed while the button is held.
//   [LIVE_MARK][talk id][seq hi][seq lo][ 28 audio bytes ]      (32 bytes)
// seq counts packets from 0. A packet with bit 15 of seq set (0x8000) is an END marker: it carries no audio.
// The nRF24 radio is half-duplex (it cannot send and receive at the same instant), so the two units
// take turns, exactly like a real walkie-talkie: whoever holds PTT talks, the other listens.
#define LIVE_MARK      0xA9
#define LIVE_CHUNK     28
#define LIVE_END       0x8000
#define LIVE_RING      4096              // receive buffer (bytes). 8000 bytes = 1 s of audio
#define LIVE_PREBUF    960               // start playing after 120 ms have arrived (hides jitter)
#define LIVE_TIMEOUT   400               // ms without any packet = the talk is over (END packet lost)
#define LIVE_MAX_GAP   40                // up to this many lost packets are replaced by silence

static inline uint8_t live_build(uint8_t* out, uint8_t talk, uint16_t seq, const uint8_t* audio, uint8_t n) {
  out[0] = LIVE_MARK; out[1] = talk; out[2] = (uint8_t)(seq >> 8); out[3] = (uint8_t)seq;
  if (n > LIVE_CHUNK) n = LIVE_CHUNK;
  if (n) memcpy(out + 4, audio, n);
  for (uint8_t i = n; i < LIVE_CHUNK; i++) out[4 + i] = ULAW_SILENCE;
  return VOICE_PKT;
}

// Receive side: a small ring buffer that smooths out the uneven arrival of packets.
typedef struct {
  uint8_t  buf[LIVE_RING];
  uint16_t head, tail, count;      // write index, read index, bytes stored
  uint8_t  talk;                   // id of the talk being received
  uint16_t expect;                 // next sequence number we expect
  bool     active;                 // a talk is in progress (or its tail is still playing)
  bool     playing;                // pre-buffer reached: audio is being played out
  bool     ending;                 // END packet seen (or timeout): play what is left, then stop
  uint32_t last_ms;                // when the last packet arrived
  uint32_t lost, got;              // statistics
} LiveRing;

static inline void live_reset(LiveRing* r) { memset(r, 0, sizeof(*r)); }

static inline void live_push(LiveRing* r, const uint8_t* d, uint8_t n) {
  for (uint8_t i = 0; i < n; i++) { r->buf[r->head] = d[i]; r->head = (uint16_t)((r->head + 1) % LIVE_RING); }
  r->count = (uint16_t)(r->count + n);
}

// Call for every received live packet (already known to start with LIVE_MARK and be 32 bytes).
static inline void live_on_packet(LiveRing* r, const uint8_t* pkt, uint32_t now_ms) {
  uint8_t  talk = pkt[1];
  uint16_t seqf = (uint16_t)(((uint16_t)pkt[2] << 8) | pkt[3]);
  bool     end  = (seqf & LIVE_END) != 0;
  uint16_t seq  = (uint16_t)(seqf & 0x7FFF);
  if (!r->active || talk != r->talk) {                 // a new talk starts: begin from scratch
    live_reset(r);
    r->active = true; r->talk = talk; r->expect = seq;
  }
  r->last_ms = now_ms;
  uint16_t gap = (uint16_t)((seq - r->expect) & 0x7FFF);
  if (gap >= 0x4000) { if (end) r->ending = true; return; }   // old or duplicate packet: ignore (but a repeated END still counts)
  if (gap > LIVE_MAX_GAP) { gap = 0; }                 // huge jump: resynchronise instead of inserting silence
  uint8_t sil[LIVE_CHUNK]; memset(sil, ULAW_SILENCE, sizeof(sil));
  while (gap--) {                                      // lost packets become silence, so timing stays right
    if (r->count + LIVE_CHUNK > LIVE_RING) break;
    live_push(r, sil, LIVE_CHUNK); r->lost++;
  }
  if (end) r->ending = true;                           // END packets carry no audio
  else if (r->count + LIVE_CHUNK <= LIVE_RING) { live_push(r, pkt + 4, LIVE_CHUNK); r->got++; }
  r->expect = (uint16_t)((seq + 1) & 0x7FFF);
}

// Call often. Copies up to 'maxn' audio bytes to 'out'.
// Returns: >0 bytes available now, 0 = nothing to play right now, -1 = the talk has finished.
static inline int live_pull(LiveRing* r, uint8_t* out, uint16_t maxn, uint32_t now_ms) {
  if (!r->active) return 0;
  if (!r->ending && (uint32_t)(now_ms - r->last_ms) > LIVE_TIMEOUT) r->ending = true;
  if (!r->playing) {
    if (r->count >= LIVE_PREBUF || (r->ending && r->count > 0)) r->playing = true;
    else if (r->ending) { r->active = false; return -1; }
    else return 0;
  }
  uint16_t n = r->count < maxn ? r->count : maxn;
  for (uint16_t i = 0; i < n; i++) { out[i] = r->buf[r->tail]; r->tail = (uint16_t)((r->tail + 1) % LIVE_RING); }
  r->count = (uint16_t)(r->count - n);
  if (n == 0) {
    if (r->ending) { r->active = false; return -1; }
    r->playing = false;                                // ran dry: wait until the buffer refills
    return 0;
  }
  return n;
}

#endif
