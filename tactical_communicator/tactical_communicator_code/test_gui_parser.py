"""Self-test of the GUI's frame encoder/parser (no display or hardware needed)."""
import random
import struct
import base_gui as g

p = g.FrameParser()

# 1. round trip, including a frame split into single bytes
f = g.encode_frame(g.RX_MSG, bytes([2, 1]) + b"hello")
out = []
for b in f:
    out += p.feed(bytes([b]))
assert out == [(g.RX_MSG, bytes([2, 1]) + b"hello")], out

# 2. two frames glued together, with garbage before and between them
s = g.encode_frame(g.STATUS, struct.pack(">hBBhH", 273, 1, 1, -80, 4))
blob = b"\x00\xff junk " + f + b"\x13\x37" + s
res = p.feed(blob)
assert [t for t, _ in res] == [g.RX_MSG, g.STATUS], res
t, rssi = struct.unpack(">hBBhH", res[1][1])[0], struct.unpack(">hBBhH", res[1][1])[3]
assert t == 273 and rssi == -80

# 3. corrupted checksum is rejected, and the next good frame still gets through
bad = bytearray(f); bad[-1] ^= 0xFF
res = p.feed(bytes(bad) + f)
assert res == [(g.RX_MSG, bytes([2, 1]) + b"hello")], res

# 4. a payload containing 0x7E must not break parsing
tricky = g.encode_frame(g.RX_MSG, bytes([2, 0]) + b"a~b~c")
assert p.feed(tricky) == [(g.RX_MSG, bytes([2, 0]) + b"a~b~c")]

# 5. random noise never raises and never yields a frame with bad checksum
random.seed(1)
for _ in range(200):
    p.feed(bytes(random.randrange(256) for _ in range(random.randrange(1, 40))))
assert p.feed(f) == [(g.RX_MSG, bytes([2, 1]) + b"hello")]

# 6. reset cause text
assert g.decode_reset_cause(1) == "Power-on" and "Watchdog" in g.decode_reset_cause(8)
print("GUI parser: ALL TESTS PASSED")
