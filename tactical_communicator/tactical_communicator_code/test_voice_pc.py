"""Tests for voice_pc.py (no hardware, no audio device): python test_voice_pc.py"""
import queue, subprocess, sys, threading, os, struct
import numpy as np
import voice_pc as v

# 1. mu-law known values (same as the C test): 0 -> 0xFF, 0x00 -> -32124, 0x80 -> +32124
assert v.ulaw_encode(np.array([0])) == b"\xff"
assert list(v.ulaw_decode(b"\x00\x80\xff")) == [-32124, 32124, 0]
# round trip error within the mu-law tolerance, for the whole range
x = np.arange(-32000, 32001, 7, dtype=np.int16)
y = v.ulaw_decode(v.ulaw_encode(x)).astype(int)
assert (np.abs(y - x) <= (np.abs(x) >> 4) + 40).all()

# 2. the Python mu-law must match the C code byte for byte (compile a tiny C++ program)
src = r'''
#include <cstdio>
#include "protocol.h"
void radio_send_raw(const uint8_t*, uint8_t) {} bool radio_send_voice(const uint8_t*, uint8_t) { return true; }
int main() { for (int v = -32768; v <= 32767; v += 13) printf("%d %d\n", v, ulaw_encode((int16_t)v)); }
'''
here = os.path.dirname(os.path.abspath(__file__))
open("/tmp/ulaw_c.cpp", "w").write(src)
subprocess.check_call(["g++", "-std=c++11", "-I" + here, "/tmp/ulaw_c.cpp", "-o", "/tmp/ulaw_c"])
rows = [tuple(map(int, l.split())) for l in subprocess.check_output(["/tmp/ulaw_c"]).decode().splitlines()]
vals = np.array([r[0] for r in rows], dtype=np.int16)
assert v.ulaw_encode(vals) == bytes(r[1] for r in rows), "python and C mu-law differ"

# 3. chunking and reassembly with a lost chunk
data = bytes(range(256)) * 20 + b"\x11" * 4            # 5124 bytes -> 183 chunks
assert v.n_chunks(len(data)) == 183
a = v.MemoAssembler(); a.start(7, 183)
for i, p in v.chunk_payloads(data, 7):
    if i != 50:
        assert a.add(p)
assert not a.add(bytes([9, 0, 1]) + b"x" * 28)           # wrong memo id ignored
out, missing = a.finish()
assert missing == 1 and out[:50 * 28] == data[:50 * 28] and out[50 * 28:51 * 28] == b"\xff" * 28
assert out[51 * 28:len(data)] == data[51 * 28:]

# 4. VoiceSender against a fake base board: loses the first try of chunk 3 and answers everything else
class FakeLink:
    def __init__(self): self.sender = None; self.sent = []; self.lost = False
    def send(self, t, p):
        self.sent.append((t, bytes(p)))
        if t == v.TX_VCTRL:
            threading.Timer(0.01, lambda: self.sender.events.put(("ack", 1))).start()
        else:
            idx = (p[1] << 8) | p[2]
            ok = 1
            if idx == 3 and not self.lost: self.lost = True; ok = 0
            threading.Timer(0.002, lambda: self.sender.events.put(("tx", idx, ok))).start()
res = {}
fl = FakeLink()
s = v.VoiceSender(fl, data, 5, on_done=lambda ok, why: res.update(ok=ok, why=why)); fl.sender = s
s.start(); s.join(20)
assert res.get("ok") is True, res
ctrl = [p for t, p in fl.sent if t == v.TX_VCTRL]
assert ctrl[0] == bytes([1, 5, 0, 183]) and ctrl[1] == bytes([2, 5, 0, 183]), ctrl
chunks = [p for t, p in fl.sent if t == v.TX_VCHUNK]
assert len(chunks) == 183 + 1                              # one retry of chunk 3

# 5. nobody answers -> clean failure, no hang
class DeadLink:
    def send(self, t, p): pass
res = {}
s = v.VoiceSender(DeadLink(), data, 1, on_done=lambda ok, why: res.update(ok=ok, why=why)); s.start(); s.join(30)
assert res["ok"] is False and "start" in res["why"], res

# 6. WAV writer
v.save_wav("/tmp/t.wav", v.tone(0.5))
import wave
w = wave.open("/tmp/t.wav"); assert w.getframerate() == 8000 and w.getnframes() == 4000
print("voice_pc: ALL TESTS PASSED")
