// Host-side self-test of protocol.h  (g++ -std=c++11 test_protocol_host.cpp -I.)
#include <cstdio>
#include <cstdlib>
#include "protocol.h"

static int sent = 0;
void radio_send_raw(const uint8_t*, uint8_t) { sent++; }
bool radio_send_voice(const uint8_t*, uint8_t) { return true; }

#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main() {
  int fails = 0;

  // known CRC-16/CCITT-FALSE value for "123456789" is 0x29B1
  CHECK(crc16((const uint8_t*)"123456789", 9) == 0x29B1);

  // build -> parse round trip
  uint8_t pkt[PROTO_MAX_PKT]; const char* txt = "Hello base";
  uint8_t n = proto_build(pkt, T_MSG, NODE_FIELD, NODE_BASE, 7, PRIO_PRIORITY | FLAG_ACK_REQ,
                          (const uint8_t*)txt, 10);
  CHECK(n == 7 + 10 + 2);
  CHECK(PROTO_MAX_PKT == 32);                          // nRF24 limit
  PktHdr h; const uint8_t* pl;
  CHECK(proto_parse(pkt, n, &h, &pl));
  CHECK(h.type == T_MSG && h.src == NODE_FIELD && h.dst == NODE_BASE && h.seq == 7);
  CHECK((h.flags & FLAG_PRIO_MASK) == PRIO_PRIORITY && (h.flags & FLAG_ACK_REQ));
  CHECK(h.len == 10 && memcmp(pl, txt, 10) == 0);

  // every single-bit corruption anywhere must be rejected
  int accepted = 0;
  for (int i = 0; i < n; i++) for (int b = 0; b < 8; b++) {
    uint8_t bad[PROTO_MAX_PKT]; memcpy(bad, pkt, n); bad[i] ^= (1 << b);
    if (proto_parse(bad, n, &h, &pl)) accepted++;
  }
  CHECK(accepted == 0);

  // wrong length / truncated / wrong net id
  CHECK(!proto_parse(pkt, n - 1, &h, &pl));
  CHECK(!proto_parse(pkt, 3, &h, &pl));
  uint8_t other[PROTO_MAX_PKT]; memcpy(other, pkt, n); other[0] = 0x11;
  CHECK(!proto_parse(other, n, &h, &pl));

  // empty payload and oversize payload
  n = proto_build(pkt, T_BEACON, 2, 1, 0, 0, NULL, 0);
  CHECK(n == 9 && proto_parse(pkt, n, &h, &pl) && h.len == 0);
  uint8_t big[100]; memset(big, 'x', sizeof big);
  n = proto_build(pkt, T_MSG, 2, 1, 1, 0, big, 100);
  CHECK(n == 32);
  CHECK(n == PROTO_MAX_PKT && proto_parse(pkt, n, &h, &pl) && h.len == PROTO_MAX_PAYLOAD);

  // sequence numbers wrap and never hit 255
  uint8_t s = 253; for (int i = 0; i < 5; i++) { next_seq(&s); CHECK(s != 255); }
  CHECK(s == 3);   // 254, 0, 1, 2, 3

  // duplicate rejection
  uint8_t last = 255;
  CHECK(!is_dup(&last, 5)); CHECK(is_dup(&last, 5)); CHECK(!is_dup(&last, 6));

  // ack / retry state machine
  Pending p; memset(&p, 0, sizeof p);
  uint8_t d[PROTO_MAX_PKT]; uint8_t dn = proto_build(d, T_MSG, 1, 2, 9, FLAG_ACK_REQ, (const uint8_t*)"x", 1);
  sent = 0; pend_start(&p, d, dn, 9, 1000, 100);
  CHECK(sent == 1 && p.active);
  CHECK(pend_tick(&p, 1000 + ACK_TIMEOUT_MS + 99) == 0);              // timeout is ACK_TIMEOUT_MS + 100 jitter
  CHECK(pend_tick(&p, 1000 + ACK_TIMEOUT_MS + 100) == 1 && sent == 2);
  CHECK(!pend_on_ack(&p, 8));                          // wrong seq ignored
  CHECK(pend_on_ack(&p, 9) && !p.active);              // right seq clears it
  CHECK(pend_tick(&p, 999999) == 0);

  sent = 0; pend_start(&p, d, dn, 9, 0, 0);
  uint32_t t = 0; int resends = 0, result = 0;
  while (!result && t < 100000) { t += 100; uint8_t r = pend_tick(&p, t); if (r == 1) resends++; if (r == 2) result = 2; }
  CHECK(result == 2 && resends == MAX_RETRIES && sent == 1 + MAX_RETRIES);

  // millis() wrap-around must not break the timeout
  sent = 0; pend_start(&p, d, dn, 9, 0xFFFFFF00u, 0);
  CHECK(pend_tick(&p, 0x00000010u) == 0);              // only 272 ms later
  CHECK(pend_tick(&p, 0x00000010u + ACK_TIMEOUT_MS) == 1);   // timeout passed, across the wrap

  // ---- voice ----
  // mu-law: round trip error small, sign and silence correct, monotonic
  CHECK(ulaw_encode(0) == 0xFF && ulaw_decode(0xFF) == 0);
  int maxerr = 0;
  for (int v = -32000; v <= 32000; v += 7) {
    int back = ulaw_decode(ulaw_encode((int16_t)v));
    int err = abs(back - v); int lim = (abs(v) >> 4) + 40;      // mu-law error is about 3 percent of the level
    if (err > lim) { printf("ulaw err %d at %d\n", err, v); fails++; break; }
    if (err > maxerr) maxerr = err;
  }
  CHECK(ulaw_decode(ulaw_encode(1000)) > 0 && ulaw_decode(ulaw_encode(-1000)) < 0);
  // known G.711 vectors: 0x00 decodes to -32124, 0x80 to +32124
  CHECK(ulaw_decode(0x00) == -32124 && ulaw_decode(0x80) == 32124);
  // voice packet round trip
  uint8_t au[28]; for (int i = 0; i < 28; i++) au[i] = (uint8_t)(i * 3);
  uint8_t vp[32]; uint8_t id; uint16_t idx; const uint8_t* ap;
  CHECK(voice_build(vp, 9, 1428, au, 28) == 32);
  CHECK(voice_parse(vp, 32, &id, &idx, &ap) && id == 9 && idx == 1428 && memcmp(ap, au, 28) == 0);
  CHECK(!voice_parse(vp, 31, &id, &idx, &ap));
  CHECK(!proto_parse(vp, 32, &h, &pl));                       // voice is never mistaken for a text packet
  CHECK(!voice_parse(pkt, 32, &id, &idx, &ap));               // and text never for voice
  voice_build(vp, 1, 5, au, 10);                              // short last chunk padded with silence
  CHECK(vp[4 + 27] == ULAW_SILENCE && vp[4 + 9] == au[9]);
  CHECK(VOICE_MAX_CHUNKS * VOICE_CHUNK >= VOICE_MAX_BYTES);

  // ---------------- live voice (walkie-talkie) ----------------
  {
    static LiveRing R; live_reset(&R);
    // sender produces one packet every 3.5 ms (28 bytes at 8 kB/s). Packets 10 and 11 are lost.
    // The receiver pulls 8 bytes per ms (the speaker rate). Audio byte = low 8 bits of the packet number.
    const int TOTAL = 200;                                  // 200 packets = 0.7 s
    uint8_t pk[32], aud[28], out[64]; uint32_t played = 0; int finished = 0;
    uint8_t expected_first[TOTAL]; int nplayed_pkts[1] = {0};
    static uint8_t played_buf[TOTAL * 28 + 64];
    uint32_t sent_pk = 0; double next_tx = 0;
    for (uint32_t ms = 0; ms < 2500 && !finished; ms++) {
      while (sent_pk < (uint32_t)TOTAL + 1 && next_tx <= ms) {         // 200 audio packets, then one END marker
        memset(aud, (uint8_t)sent_pk, 28);
        uint16_t sq = (uint16_t)sent_pk | (sent_pk == (uint32_t)TOTAL ? LIVE_END : 0);
        live_build(pk, 5, sq, aud, 28);
        if (sent_pk != 10 && sent_pk != 11) live_on_packet(&R, pk, ms);
        sent_pk++; next_tx += 3.5;
      }
      int g = live_pull(&R, out, 8, ms);
      if (g < 0) finished = 1;
      else if (g > 0) { memcpy(played_buf + played, out, g); played += g; }
    }
    CHECK(finished);
    CHECK(played == (uint32_t)TOTAL * 28);                  // lost packets were replaced by silence: length is exact
    CHECK(R.lost == 2 && R.got == TOTAL - 2);
    CHECK(played_buf[0] == 0 && played_buf[28 * 9] == 9);   // order preserved
    CHECK(played_buf[28 * 10] == ULAW_SILENCE && played_buf[28 * 11 + 27] == ULAW_SILENCE);
    CHECK(played_buf[28 * 12] == 12 && played_buf[28 * 199 + 27] == (uint8_t)199);
    (void)expected_first; (void)nplayed_pkts;

    // does not start before the 120 ms pre-buffer is full
    live_reset(&R); memset(aud, 1, 28);
    live_build(pk, 6, 0, aud, 28); live_on_packet(&R, pk, 0);
    CHECK(live_pull(&R, out, 8, 1) == 0 && !R.playing);
    for (uint16_t q = 1; q < 35; q++) { live_build(pk, 6, q, aud, 28); live_on_packet(&R, pk, 3 * q); }
    CHECK(live_pull(&R, out, 8, 120) == 8 && R.playing);    // 35 x 28 = 980 >= 960

    // ran dry: waits for the buffer to refill instead of stuttering
    while (live_pull(&R, out, 64, 130) > 0) { }
    CHECK(!R.playing && R.active);

    // END packet lost: the timeout finishes the talk
    live_reset(&R); live_build(pk, 7, 0, aud, 28); live_on_packet(&R, pk, 1000);
    CHECK(live_pull(&R, out, 64, 1100) == 0);
    int r1 = live_pull(&R, out, 64, 1000 + LIVE_TIMEOUT + 5);   // ending: plays the 28 bytes it has
    CHECK(r1 == 28);
    CHECK(live_pull(&R, out, 64, 1000 + LIVE_TIMEOUT + 6) == -1);

    // a new talk id restarts cleanly; duplicate / old packets are ignored
    live_reset(&R); live_build(pk, 8, 100, aud, 28); live_on_packet(&R, pk, 0);
    live_on_packet(&R, pk, 1);                               // exact duplicate
    CHECK(R.got == 1);
    live_build(pk, 8, 99, aud, 28); live_on_packet(&R, pk, 2);   // older packet
    CHECK(R.got == 1);
    live_build(pk, 9, 0, aud, 28); live_on_packet(&R, pk, 3);    // new talk
    CHECK(R.talk == 9 && R.count == 28);
    // sequence number 15-bit wrap
    live_reset(&R); live_build(pk, 1, 0x7FFE, aud, 28); live_on_packet(&R, pk, 0);
    live_build(pk, 1, 0x7FFF, aud, 28); live_on_packet(&R, pk, 1);
    live_build(pk, 1, 0, aud, 28); live_on_packet(&R, pk, 2);
    CHECK(R.got == 3 && R.lost == 0);
    // huge gap resynchronises instead of filling the ring with silence
    live_build(pk, 1, 2000, aud, 28); live_on_packet(&R, pk, 3);
    CHECK(R.lost == 0 && R.got == 4);
    // END repeated three times (the usual case): second and third copies are harmless, a lost first copy is covered
    live_reset(&R); live_build(pk, 2, 0, aud, 28); live_on_packet(&R, pk, 0);
    live_build(pk, 2, 1 | LIVE_END, aud, 28); live_on_packet(&R, pk, 1); live_on_packet(&R, pk, 2);
    CHECK(R.ending && R.got == 1);
    live_reset(&R); live_build(pk, 2, 0, aud, 28); live_on_packet(&R, pk, 0);
    live_build(pk, 2, 1, aud, 28); live_on_packet(&R, pk, 1);
    live_build(pk, 2, 1 | LIVE_END, aud, 28); live_on_packet(&R, pk, 2);   // END copy of an already-seen seq
    CHECK(R.ending && R.got == 2);
    // END flag survives build/parse
    live_build(pk, 1, 5 | LIVE_END, aud, 28);
    CHECK(((pk[2] << 8) | pk[3]) == (0x8005));
  }

  printf(fails ? "%d FAILURES\n" : "ALL TESTS PASSED\n", fails);
  return fails ? 1 : 0;
}
