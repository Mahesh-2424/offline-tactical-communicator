"""Tests for the live walkie-talkie code: python test_live_pc.py
Checks the Python LiveJitter and proves it behaves exactly like LiveRing in protocol.h (same packet trace -> same audio)."""
import os, random, subprocess
import voice_pc as v

here = os.path.dirname(os.path.abspath(__file__))

# ---- a trace: 150 packets every 3.5 ms, some lost, one reordered duplicate, END sent 3 times ----
random.seed(4)
audio = bytes((i * 7 + 3) & 0xFE for i in range(150 * 28))      # never 0xFF, so silence is recognisable
pk = list(v.live_packets(9, audio))                              # 150 data + 3 END
trace = []                                                       # (ms, payload)
t = 0.0
for i, p in enumerate(pk):
    if i in (20, 21, 70, 120):                                   # lost packets
        t += 3.5
        continue
    trace.append((int(t), p))
    if i == 90:
        trace.append((int(t) + 1, p))                            # a duplicate
    t += 3.5
END_MS = int(t) + 600

def run_python():
    j, out, ti, done = v.LiveJitter(), bytearray(), 0, False
    for ms in range(END_MS):
        while ti < len(trace) and trace[ti][0] <= ms:
            j.on_packet(trace[ti][1], now=ms / 1000.0); ti += 1
        d = j.pull(8, now=ms / 1000.0)
        if d is None:
            done = True; break
        out += d
    return bytes(out), done, j.lost, j.got

py_out, py_done, py_lost, py_got = run_python()
assert py_done, "talk never finished"
assert len(py_out) == 150 * 28, len(py_out)                      # lost packets replaced by silence: exact length
assert py_lost == 4 and py_got == 146, (py_lost, py_got)
for i in (20, 21, 70, 120):
    assert py_out[i * 28:(i + 1) * 28] == b"\xff" * 28
assert py_out[:20 * 28] == audio[:20 * 28] and py_out[22 * 28:70 * 28] == audio[22 * 28:70 * 28]
print("python jitter buffer: ok")

# ---- same trace through the C code ----
src = r'''
#include <cstdio>
#include <cstdlib>
#include "protocol.h"
void radio_send_raw(const uint8_t*, uint8_t) {} bool radio_send_voice(const uint8_t*, uint8_t) { return true; }
static LiveRing R;
int main() {
  int n; scanf("%d", &n); static unsigned ms[400]; static uint8_t pk[400][32];
  for (int i = 0; i < n; i++) { scanf("%u", &ms[i]); pk[i][0] = LIVE_MARK; for (int k = 1; k < 32; k++) { unsigned b; scanf("%u", &b); pk[i][k] = b; } }
  int endms; scanf("%d", &endms);
  live_reset(&R); int ti = 0; uint8_t out[8];
  for (int t = 0; t < endms; t++) {
    while (ti < n && ms[ti] <= (unsigned)t) { live_on_packet(&R, pk[ti], t); ti++; }
    int g = live_pull(&R, out, 8, t);
    if (g < 0) break;
    for (int i = 0; i < g; i++) printf("%02x", out[i]);
  }
  printf("\n"); return 0;
}
'''
open("/tmp/live_c.cpp", "w").write(src)
subprocess.check_call(["g++", "-std=c++11", "-I" + here, "/tmp/live_c.cpp", "-o", "/tmp/live_c"])
inp = [str(len(trace))]
for ms, p in trace:
    inp.append(str(ms) + " " + " ".join(str(b) for b in p))
inp.append(str(END_MS))
c_out = subprocess.run(["/tmp/live_c"], input="\n".join(inp), capture_output=True, text=True, check=True).stdout.strip()
assert bytes.fromhex(c_out) == py_out, "C and Python buffers differ"
print("C buffer gives identical audio: ok")

# ---- packets coming from live_packets have the right shape ----
assert all(len(p) == 31 for p in pk)
assert pk[-1][1] & 0x80 and not pk[0][1] & 0x80
assert pk[1][2] == 1
# ---- a stuck "talk" can never block the PC (the bug that showed 'Channel busy' forever) ----
import time as _t, sys as _sys, types as _types
frame = bytes([5, 0, 0]) + bytes([0xFF]) * v.LIVE_CHUNK
errs = []
class _BadSD:                                          # a sounddevice whose speaker cannot be opened
    def OutputStream(self, *a, **k): raise RuntimeError("no output device")
_sys.modules["sounddevice"] = _BadSD()
pl = v.LivePlayer(on_error=errs.append)
pl.feed(frame)
assert not pl.active and errs, "failed speaker must not leave the player 'active'"
class _GoodStream:
    def __init__(self, *a, **k): pass
    def start(self): pass
    def stop(self): pass
    def close(self): pass
class _GoodSD:
    OutputStream = _GoodStream
_sys.modules["sounddevice"] = _GoodSD()
pl = v.LivePlayer()
pl.feed(frame)
assert pl.active
pl.jit.last -= 5                                       # no packet for 5 s but nobody pulled audio (callback dead)
assert not pl.active, "a stale talk must not block the PC"
pl.feed(frame)                                         # a new packet after a long silence starts cleanly
assert pl.jit.active and pl.jit.got == 1
print("stuck-flag protection: ok")
print("live_test: ALL TESTS PASSED")
