#!/usr/bin/env python3
"""
base_gui.py - PC dashboard for the Offline Tactical Communicator (base station).

Run:   python base_gui.py            (real hardware: choose the base board's COM port)
       python base_gui.py --demo     (fake data, no hardware - to test the window)

Needs: Python 3.8+, pyserial, numpy, sounddevice   ->   pip install pyserial numpy sounddevice
(numpy and sounddevice are only needed for voice and the walkie-talkie; text works without them.)
Serial frame:  0x7E | LEN | TYPE | payload[LEN] | XOR(LEN, TYPE, payload)
"""
import os
import queue
import struct
import sys
import threading
import time

# ---- frame types (must match base_station.ino) ----
RX_MSG, RX_SOS, STATUS, ACKRES, ROLLRESP, DEBUG = 0x81, 0x82, 0x83, 0x84, 0x85, 0x86
RX_VCHUNK, RX_VCTRL, VTXRES, RX_LIVE = 0x87, 0x88, 0x89, 0x8A
TX_MSG, ROLLCALL, TX_VCTRL, TX_VCHUNK, TX_LIVE = 0x01, 0x02, 0x03, 0x04, 0x05
BAUD = 250000                       # must match PC_BAUD in base_station.ino
MAX_TEXT = 23                       # an nRF24 packet holds 32 bytes: 7 header + 23 text + 2 CRC
PRIO_NAMES = {0: "ROUTINE", 1: "PRIORITY", 2: "FLASH"}
NODE_STATES = {0: "OFFLINE", 1: "ONLINE", 2: "MISSING"}


def encode_frame(ftype, payload=b""):
    x = len(payload) ^ ftype
    for b in payload:
        x ^= b
    return bytes([0x7E, len(payload), ftype]) + bytes(payload) + bytes([x])


def decode_reset_cause(rc):
    names = []
    if rc & 1: names.append("Power-on")
    if rc & 2: names.append("External reset")
    if rc & 4: names.append("Brown-out")
    if rc & 8: names.append("Watchdog")
    return ", ".join(names) if names else "Unknown/cleared by bootloader"


class FrameParser:
    """Turns a stream of bytes into (type, payload) tuples. Resynchronises after noise."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        out = []
        self.buf += data
        while True:
            i = self.buf.find(b"\x7e")
            if i < 0:
                self.buf.clear()
                return out
            del self.buf[:i]
            if len(self.buf) < 3:
                return out
            ln = self.buf[1]
            if ln > 60:
                del self.buf[0]
                continue
            total = 4 + ln
            if len(self.buf) < total:
                return out
            frame = bytes(self.buf[:total])
            x = 0
            for b in frame[1:-1]:
                x ^= b
            if x == frame[-1]:
                out.append((frame[2], frame[3:3 + ln]))
                del self.buf[:total]
            else:
                del self.buf[0]          # false start byte: skip it and look again


class SerialLink(threading.Thread):
    def __init__(self, port, baud, rx_queue):
        super().__init__(daemon=True)
        import serial                     # imported here so the parser can be tested without pyserial
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.q, self.parser, self.running = rx_queue, FrameParser(), True
        self.on_live = None               # set by the GUI: live audio goes straight to the player, not through the slow GUI queue

    def run(self):
        while self.running:
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except Exception as e:        # cable pulled
                self.q.put((None, str(e)))
                return
            if data:
                for f in self.parser.feed(data):
                    if f[0] == RX_LIVE and self.on_live:
                        self.on_live(f[1])
                    else:
                        self.q.put(f)

    def send(self, ftype, payload=b""):
        self.ser.write(encode_frame(ftype, payload))

    def close(self):
        self.running = False
        try:
            self.ser.close()
        except Exception:
            pass


class DemoLink(threading.Thread):
    """Pretends to be the base board (Uno/Mega) so you can test the GUI with no hardware."""

    def __init__(self, rx_queue):
        super().__init__(daemon=True)
        self.q, self.running, self.n = rx_queue, True, 0
        self.on_live = None

    def run(self):
        while self.running:
            self.n += 1
            temp = 4980 + (self.n % 5) * 10
            self.q.put((STATUS, struct.pack(">hBBhH", temp, 1, 1, -72, self.n % 10)))
            if self.n % 6 == 0:
                self.q.put((RX_MSG, bytes([2, 0]) + b"Demo: reached checkpoint"))
            if self.n == 8:                      # a fake 1.5 s voice memo from the field unit
                import voice_pc as vp
                data = vp.ulaw_encode(vp.tone(1.5))
                nc = vp.n_chunks(len(data))
                hdr = bytes([77, nc >> 8, nc & 0xFF])       # memo id, chunk count high byte, low byte
                self.q.put((RX_VCTRL, bytes([1]) + hdr))
                for i, pl in vp.chunk_payloads(data, 77):
                    self.q.put((RX_VCHUNK, pl))
                self.q.put((RX_VCTRL, bytes([2]) + hdr))
            if self.n == 11:                     # the 'field unit' talks live for 2 s
                import voice_pc as vp
                threading.Thread(target=self._fake_live_talk, args=(vp,), daemon=True).start()
            if self.n == 15:
                self.q.put((RX_SOS, bytes([2, 2]) + b"SOS! NEED HELP NOW"))
            time.sleep(2)

    def _fake_live_talk(self, vp):
        data = vp.ulaw_encode(vp.tone(2.0, 600))
        for pl in vp.live_packets(33, data):
            if self.on_live:
                self.on_live(pl)
            else:
                self.q.put((RX_LIVE, pl))
            time.sleep(vp.LIVE_CHUNK / vp.RATE)

    def send(self, ftype, payload=b""):
        if ftype == TX_LIVE:
            return                               # demo: nothing to do with the live audio we 'send'
        if ftype == TX_MSG:
            self.q.put((ACKRES, bytes([1, 1])))
        elif ftype == ROLLCALL:
            self.q.put((ROLLRESP, bytes([2])))
        elif ftype == TX_VCTRL:
            self.q.put((ACKRES, bytes([1, 1])))
        elif ftype == TX_VCHUNK:
            self.q.put((VTXRES, bytes([payload[1], payload[2], 1])))

    def close(self):
        self.running = False


def main():
    import tkinter as tk
    from tkinter import ttk, messagebox

    demo = "--demo" in sys.argv
    q = queue.Queue()
    state = {"link": None, "sos_flash": False, "sos_on": False}

    root = tk.Tk()
    root.title("Offline Tactical Communicator - Base Station")
    root.geometry("980x640")

    # ---------- top bar: connection ----------
    top = ttk.Frame(root, padding=6)
    top.pack(fill="x")
    ttk.Label(top, text="Serial port:").pack(side="left")
    port_var = tk.StringVar()
    port_box = ttk.Combobox(top, textvariable=port_var, width=28, state="readonly")
    port_box.pack(side="left", padx=4)

    def refresh_ports():
        try:
            from serial.tools import list_ports
            ports = [f"{p.device} - {p.description}" for p in list_ports.comports()]
        except Exception:
            ports = []
        port_box["values"] = ports
        if ports and not port_var.get():
            port_var.set(ports[0])

    conn_label = ttk.Label(top, text="Not connected", foreground="gray")

    def connect():
        if state["link"]:
            state["link"].close()
            state["link"] = None
            conn_label.config(text="Not connected", foreground="gray")
            return
        if demo:
            state["link"] = DemoLink(q)
        else:
            if not port_var.get():
                messagebox.showwarning("Port", "Choose the base board's serial port first.")
                return
            try:
                state["link"] = SerialLink(port_var.get().split(" - ")[0], BAUD, q)
            except Exception as e:
                messagebox.showerror("Cannot open port", str(e))
                return
        state["link"].on_live = live_rx
        state["link"].start()
        conn_label.config(text="Connected" + (" (DEMO)" if demo else ""), foreground="green")

    ttk.Button(top, text="Refresh", command=refresh_ports).pack(side="left")
    ttk.Button(top, text="Connect / Disconnect", command=connect).pack(side="left", padx=6)
    conn_label.pack(side="left", padx=8)

    # ---------- SOS banner ----------
    sos_banner = tk.Label(root, text="", font=("Arial", 20, "bold"), fg="white", bg="red")

    def ack_sos():
        sos_banner.pack_forget()
        state["sos_flash"] = False

    sos_btn = ttk.Button(root, text="Acknowledge SOS", command=ack_sos)

    # ---------- middle: log + status ----------
    mid = ttk.Frame(root, padding=6)
    mid.pack(fill="both", expand=True)
    log_frame = ttk.Frame(mid)
    log_frame.pack(side="left", fill="both", expand=True)
    log = tk.Text(log_frame, state="disabled", wrap="word", font=("Consolas", 11), bg="#101820", fg="#e8e8e8")
    sb = ttk.Scrollbar(log_frame, command=log.yview)
    log.config(yscrollcommand=sb.set)
    sb.pack(side="right", fill="y")
    log.pack(side="left", fill="both", expand=True)
    for tag, col in (("rx", "#ffd54f"), ("tx", "#4dd0e1"), ("sos", "#ff5252"), ("ok", "#69f0ae"),
                     ("warn", "#ffab40"), ("dbg", "#90a4ae")):
        log.tag_config(tag, foreground=col)

    def add_log(text, tag="dbg"):
        log.config(state="normal")
        log.insert("end", time.strftime("[%H:%M:%S] ") + text + "\n", tag)
        log.see("end")
        log.config(state="disabled")

    side = ttk.LabelFrame(mid, text="Field unit (node 2)", padding=10)
    side.pack(side="right", fill="y", padx=(8, 0))
    lbls = {}
    for key, title in (("state", "State"), ("heard", "Last heard"), ("rssi", "Signal"),
                       ("temp", "Base board supply voltage"), ("reset", "Base board reset cause")):
        ttk.Label(side, text=title, foreground="gray").pack(anchor="w")
        lbls[key] = ttk.Label(side, text="-", font=("Arial", 13, "bold"))
        lbls[key].pack(anchor="w", pady=(0, 8))

    def roll_call():
        if state["link"]:
            state["link"].send(ROLLCALL)
            add_log("Roll call sent - waiting up to 4 s for replies", "tx")

    ttk.Button(side, text="Roll Call", command=roll_call).pack(fill="x", pady=4)

    # ---------- walkie-talkie (live push-to-talk) ----------
    live = {"talker": None, "player": None, "id": 0}
    lbox = ttk.LabelFrame(side, text="Walkie-talkie", padding=6)
    lbox.pack(fill="x", pady=(10, 0))
    lstat = ttk.Label(lbox, text="ready", font=("Arial", 10))
    lstat.pack(anchor="w")

    def live_available():
        try:
            import voice_pc as _vp
            return _vp.audio_available()
        except Exception:
            return False

    def live_rx(payload):                                  # called from the serial thread for every live audio frame
        if not live_available() or live["talker"]:         # do not play while we are talking ourselves
            return
        import voice_pc as _vp
        if live["player"] is None:
            live["player"] = _vp.LivePlayer(on_start=lambda: q.put(("lstart", None)),
                                            on_end=lambda: q.put(("lend", None)),
                                            on_error=lambda m: q.put(("log", (m, "warn"))))
        live["player"].feed(bytes(payload))

    def talk_start(_=None):
        if not state["link"]:
            add_log("Walkie-talkie: connect to the base board first", "warn")
            return
        if not live_available():
            add_log("Walkie-talkie needs:  pip install numpy sounddevice", "warn")
            return
        import voice_pc as _vp
        if live["player"] and live["player"].active:
            add_log("Channel busy: the field unit is talking", "warn")
            return
        if live["talker"]:
            return
        live["id"] = (live["id"] + 1) % 256
        live["talker"] = _vp.LiveTalker(state["link"], live["id"])
        live["talker"].start()
        lstat.config(text="TALKING...  release to listen", foreground="red")

    def talk_stop(_=None):
        if live["talker"]:
            live["talker"].stop()
            live["talker"] = None
            lstat.config(text="ready (listening)", foreground="black")

    talk_btn = ttk.Button(lbox, text="HOLD TO TALK")
    talk_btn.pack(fill="x", pady=2, ipady=8)
    talk_btn.bind("<ButtonPress-1>", talk_start)
    talk_btn.bind("<ButtonRelease-1>", talk_stop)
    ttk.Label(lbox, text="Hold the button and speak. Release to hear the other side.\nOne side talks at a time (half-duplex radio).",
              foreground="gray", font=("Arial", 8)).pack(anchor="w")

    # ---------- voice memos ----------
    try:
        import voice_pc as vp
        voice_ok = True
    except Exception as e:                      # numpy missing: text still works
        vp, voice_ok = None, False
        voice_err = str(e)
    voice = {"sender": None, "rx_pcm": None, "rec_pcm": None, "stop": None, "asm": vp.MemoAssembler() if voice_ok else None,
             "id": 0, "mic": voice_ok and vp.audio_available()}
    vbox = ttk.LabelFrame(side, text="Voice memo (max 5 s)", padding=6)
    vbox.pack(fill="x", pady=(10, 0))
    vstat = ttk.Label(vbox, text="ready" if voice_ok else "needs numpy", font=("Arial", 10))
    vstat.pack(anchor="w")

    def send_pcm(pcm):
        if not state["link"]:
            return
        if voice["sender"] and voice["sender"].is_alive():
            add_log("Voice: still sending the previous memo", "warn")
            return
        data = vp.ulaw_encode(pcm)[:vp.MAX_BYTES]
        voice["id"] = (voice["id"] + 1) % 256
        add_log(f"Voice memo {len(data) / vp.RATE:.1f} s -> field unit ...", "tx")
        voice["sender"] = vp.VoiceSender(
            state["link"], data, voice["id"],
            on_progress=lambda pr: q.put(("vprog", pr)),
            on_done=lambda ok, why: q.put(("vdone", (ok, why))))
        voice["sender"].start()

    def rec_start(_=None):
        if not voice_ok or not voice["mic"] or not state["link"]:
            add_log("Voice: no microphone library (pip install sounddevice) or not connected", "warn")
            return
        voice["stop"] = threading.Event()
        vstat.config(text="RECORDING... release to send", foreground="red")

        def worker(ev):
            pcm = vp.record_pcm(ev, 5.0)
            q.put(("vrec", pcm))
        threading.Thread(target=worker, args=(voice["stop"],), daemon=True).start()

    def rec_stop(_=None):
        if voice["stop"]:
            voice["stop"].set()
            voice["stop"] = None
            vstat.config(text="sending...", foreground="black")

    def send_tone():
        if voice_ok:
            send_pcm(vp.tone(1.5))

    def play_last():
        if voice["rx_pcm"] is None:
            add_log("Voice: nothing received yet", "warn")
        elif voice["mic"]:
            vp.play_pcm(voice["rx_pcm"])
        else:
            add_log("Voice: no speaker library; the memo was saved as a WAV file", "warn")

    rec_btn = ttk.Button(vbox, text="Hold to record")
    rec_btn.pack(fill="x", pady=2)
    rec_btn.bind("<ButtonPress-1>", rec_start)
    rec_btn.bind("<ButtonRelease-1>", rec_stop)
    ttk.Button(vbox, text="Send test tone", command=send_tone).pack(fill="x", pady=2)
    ttk.Button(vbox, text="Play last received", command=play_last).pack(fill="x", pady=2)

    # ---------- bottom: send ----------
    bot = ttk.Frame(root, padding=6)
    bot.pack(fill="x")
    prio_var = tk.StringVar(value="ROUTINE")
    ttk.Combobox(bot, textvariable=prio_var, values=list(PRIO_NAMES.values()), width=10, state="readonly").pack(side="left")
    entry = ttk.Entry(bot, font=("Arial", 12))
    entry.pack(side="left", fill="x", expand=True, padx=6)

    def send_msg(_=None):
        text = entry.get().strip()
        if not text or not state["link"]:
            return
        prio = list(PRIO_NAMES.values()).index(prio_var.get())
        state["link"].send(TX_MSG, bytes([prio]) + text.encode("ascii", "replace")[:MAX_TEXT])
        add_log(f"TX [{prio_var.get()}] {text}   (waiting for field unit to confirm...)", "tx")
        entry.delete(0, "end")

    entry.bind("<Return>", send_msg)
    ttk.Button(bot, text="Send", command=send_msg).pack(side="left")

    # ---------- handle frames from the base board ----------
    def beep():
        try:
            import winsound
            winsound.Beep(1800, 300)
        except Exception:
            root.bell()

    def handle(ftype, p):
        if ftype == "lstart":
            lstat.config(text="RECEIVING from field unit...", foreground="green")
        elif ftype == "lend":
            lstat.config(text="ready (listening)", foreground="black")
        elif ftype == "log":                                   # message from a helper thread
            add_log(p[0], p[1])
            lstat.config(text="ready (listening)", foreground="black")
        elif ftype == "vrec":                                  # microphone finished (from the recording thread)
            if len(p) < vp.RATE // 4:
                add_log("Voice: recording too short", "warn")
                vstat.config(text="ready", foreground="black")
            else:
                voice["rec_pcm"] = p
                send_pcm(p)
        elif ftype == "vprog":
            vstat.config(text=f"sending {p:.0f}%", foreground="black")
        elif ftype == "vdone":
            ok, why = p
            add_log("Voice memo delivered to the field unit" if ok else "Voice memo FAILED: " + why, "ok" if ok else "warn")
            vstat.config(text="ready", foreground="black")
        elif ftype == RX_VCTRL and voice_ok and len(p) == 4:
            if p[0] == 1:
                voice["asm"].start(p[1], (p[2] << 8) | p[3])
                add_log("Voice memo arriving from the field unit ...", "rx")
            elif voice["asm"].active and p[1] == voice["asm"].memo_id:
                data, missing = voice["asm"].finish()
                voice["rx_pcm"] = vp.ulaw_decode(data)
                os.makedirs("voice_memos", exist_ok=True)
                path = time.strftime("voice_memos/memo_%H%M%S.wav")
                vp.save_wav(path, voice["rx_pcm"])
                add_log(f"Voice memo received: {len(data) / vp.RATE:.1f} s, {missing} chunk(s) missing, saved {path}", "rx")
                beep()
                if voice["mic"]:
                    vp.play_pcm(voice["rx_pcm"])
        elif ftype == RX_VCHUNK and voice_ok:
            voice["asm"].add(p)
        elif ftype == VTXRES and len(p) == 3:
            if voice["sender"]:
                voice["sender"].events.put(("tx", (p[0] << 8) | p[1], p[2]))
        elif ftype is None:
            add_log("Serial connection lost: " + str(p), "warn")
            conn_label.config(text="Connection lost", foreground="red")
        elif ftype in (RX_MSG, RX_SOS) and len(p) >= 2:
            text = p[2:].decode("ascii", "replace")
            if ftype == RX_SOS:
                add_log(f"*** SOS from node {p[0]}: {text}", "sos")
                sos_banner.config(text="  SOS RECEIVED - " + text + "  ")
                sos_banner.pack(fill="x", before=mid)
                sos_btn.pack(before=mid)
                state["sos_flash"] = True
                beep()
            else:
                add_log(f"RX [{PRIO_NAMES.get(p[1], '?')}] from node {p[0]}: {text}", "rx")
                beep()
        elif ftype == STATUS and len(p) >= 8:
            temp, rc, ns, rssi, age = struct.unpack(">hBBhH", p[:8])
            lbls["state"].config(text=NODE_STATES.get(ns, "?"),
                                 foreground={0: "gray", 1: "green", 2: "red"}.get(ns, "black"))
            lbls["heard"].config(text="never" if age == 0xFFFF else f"{age} s ago")
            lbls["rssi"].config(text="-" if age == 0xFFFF else ("strong" if rssi else "weak"))
            lbls["temp"].config(text="?" if temp <= 0 else f"{temp / 1000:.2f} V")
            lbls["reset"].config(text=decode_reset_cause(rc))
        elif ftype == ACKRES and len(p) >= 2:
            if voice_ok and voice["sender"] and voice["sender"].is_alive():
                voice["sender"].events.put(("ack", p[1]))      # belongs to the voice start/done packet
            elif p[1] == 1:
                add_log(f"Delivered (seq {p[0]}) - field unit confirmed", "ok")
            elif p[1] == 2:
                add_log("Radio busy: wait for the previous message to be confirmed", "warn")
            else:
                add_log(f"FAILED (seq {p[0]}) - no confirmation after retries", "warn")
        elif ftype == ROLLRESP and len(p) >= 1:
            add_log(f"Roll call reply from node {p[0]}", "ok")
        elif ftype == DEBUG:
            add_log("Base: " + p.decode("ascii", "replace"), "dbg")

    def poll():
        try:
            while True:
                handle(*q.get_nowait())
        except queue.Empty:
            pass
        root.after(100, poll)

    def flash():
        if state["sos_flash"]:
            state["sos_on"] = not state["sos_on"]
            sos_banner.config(bg="red" if state["sos_on"] else "#7f0000")
        root.after(500, flash)

    refresh_ports()
    poll()
    flash()
    if demo:
        add_log("DEMO MODE - press Connect to start fake data", "warn")
    root.mainloop()
    if state["link"]:
        state["link"].close()


if __name__ == "__main__":
    main()
