"""Checks delivery_test.run_test / summarise against a fake link (no hardware)."""
import queue, random, threading
import base_gui as g
import delivery_test as d

class FakeLink:
    def __init__(self, q, p_ok): self.q, self.p_ok = q, p_ok
    def send(self, ftype, payload=b""):
        ok = 1 if random.random() < self.p_ok else 0
        threading.Timer(0.02, lambda: self.q.put((g.ACKRES, bytes([1, ok])))).start()

random.seed(3)
q = queue.Queue()
rows = d.run_test(FakeLink(q, 0.8), q, 40, gap=0.0, timeout=2.0)
s = d.summarise(rows)
assert s["sent"] == 40 and s["delivered"] + s["failed"] == 40
assert 20 <= s["delivered"] <= 40, s
assert s["delivery_pct"] == round(100.0 * s["delivered"] / 40, 1)
print("delivery_test logic OK:", s)
