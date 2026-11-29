#!/usr/bin/env python3
"""
delivery_test.py - measure delivery rate and latency between the base station and the field unit.

Usage:  python delivery_test.py --port COM5 --n 50 --label 10m --csv results_10m.csv
Keep the field unit powered and at the test position. The script sends N short messages,
waits for the field unit's confirmation of each one, and prints/saves the results.
Needs base_gui.py in the same folder and:  pip install pyserial
"""
import argparse
import csv
import queue
import statistics
import time

from base_gui import ACKRES, TX_MSG

RETRY_THRESHOLD_S = 0.4        # latency above this means at least one retry happened (ACK_TIMEOUT_MS = 400)


def run_test(link, q, n, gap=0.5, timeout=4.0, label=""):
    rows = []
    for i in range(1, n + 1):
        text = f"T{i:03d} {label}".strip()
        while not q.empty():                      # forget old frames (status, beacons ...)
            q.get_nowait()
        t0 = time.time()
        link.send(TX_MSG, bytes([0]) + text.encode("ascii", "replace"))
        result = None
        while time.time() - t0 < timeout:
            try:
                ftype, p = q.get(timeout=0.05)
            except queue.Empty:
                continue
            if ftype == ACKRES and len(p) >= 2:
                result = p[1]
                break
        dt = time.time() - t0
        status = {1: "delivered", 0: "failed", 2: "busy"}.get(result, "no-answer")
        rows.append((i, text, status, round(dt, 3)))
        print(f"{i:3d}/{n}  {text:<14} {status:<9} {dt:6.2f} s")
        time.sleep(gap)
    return rows


def summarise(rows):
    n = len(rows)
    ok = [r for r in rows if r[2] == "delivered"]
    lat = [r[3] for r in ok]
    retried = sum(1 for r in ok if r[3] > RETRY_THRESHOLD_S)
    out = {"sent": n, "delivered": len(ok), "failed": n - len(ok),
           "delivery_pct": round(100.0 * len(ok) / n, 1) if n else 0.0,
           "delivered_after_retry": retried}
    if lat:
        out.update(mean_s=round(statistics.mean(lat), 2), median_s=round(statistics.median(lat), 2), max_s=round(max(lat), 2))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--n", type=int, default=50)
    ap.add_argument("--gap", type=float, default=0.5)
    ap.add_argument("--label", default="")
    ap.add_argument("--csv", default="")
    a = ap.parse_args()

    from base_gui import SerialLink
    q = queue.Queue()
    link = SerialLink(a.port, 250000, q)
    link.start()
    print("Waiting 3 s for the base board to restart ...")
    time.sleep(3)
    rows = run_test(link, q, a.n, a.gap, label=a.label)
    link.close()
    summary = summarise(rows)
    print("\nSUMMARY:", summary)
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["n", "text", "result", "seconds"])
            w.writerows(rows)
            w.writerow([])
            for k, v in summary.items():
                w.writerow([k, v])
        print("Saved", a.csv)


if __name__ == "__main__":
    main()
