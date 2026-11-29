#!/usr/bin/env python3
"""
voice_pc.py - voice-memo helpers for the PC (base station).  No GUI, no hardware: easy to test.

Audio format (same as protocol.h):  8000 samples/s, mono, 8-bit mu-law (G.711), 28 bytes per radio chunk.
Needs: numpy.   Recording / playback additionally need:  pip install sounddevice
"""
import math
import queue
import threading
import time
import wave

import numpy as np

RATE = 8000
CHUNK = 28
MAX_BYTES = 40000                 # 5 seconds
MAX_CHUNKS = 1429
TX_VCTRL, TX_VCHUNK = 0x03, 0x04  # PC -> base board frame types (must match base_station.ino)
BIAS, CLIP = 0x84, 32635


# ---------------- mu-law (identical maths to ulaw_encode/ulaw_decode in protocol.h) ----------------
def ulaw_encode(pcm):
    """int16 numpy array -> bytes"""
    x = np.asarray(pcm, dtype=np.int32)
    sign = np.where(x < 0, 0x80, 0)
    x = np.minimum(np.abs(x), CLIP) + BIAS
    exp = np.floor(np.log2(x)).astype(np.int32) - 7        # x is in [0x84, 0x7FFF+...]: bit 7..14 -> exponent 0..7
    exp = np.clip(exp, 0, 7)
    mant = (x >> (exp + 3)) & 0x0F
    return bytes((~(sign | (exp << 4) | mant) & 0xFF).astype(np.uint8))


def ulaw_decode(data):
    """bytes -> int16 numpy array"""
    u = (~np.frombuffer(bytes(data), dtype=np.uint8)).astype(np.int32) & 0xFF
    sign, exp, mant = u & 0x80, (u >> 4) & 7, u & 0x0F
    v = (((mant << 3) + BIAS) << exp) - BIAS
    return np.where(sign != 0, -v, v).astype(np.int16)


# ---------------- chunking ----------------
def n_chunks(nbytes):
    return (nbytes + CHUNK - 1) // CHUNK


def chunk_payloads(data, memo_id):
    """Yield (index, payload) for the PC->base board TX_VCHUNK frame: [id][idx hi][idx lo][audio]"""
    for i in range(n_chunks(len(data))):
        part = data[i * CHUNK:(i + 1) * CHUNK]
        yield i, bytes([memo_id, i >> 8, i & 0xFF]) + part


class MemoAssembler:
    """Collects the voice chunks of one incoming memo (silence fills any gaps)."""

    def __init__(self):
        self.active = False

    def start(self, memo_id, chunks):
        self.memo_id, self.chunks = memo_id, min(chunks, MAX_CHUNKS)
        self.buf = bytearray(b"\xff" * (self.chunks * CHUNK))        # 0xFF = mu-law silence
        self.got = set()
        self.active = True

    def add(self, payload):
        """payload = [id][idx hi][idx lo][28 audio bytes]"""
        if not self.active or len(payload) < 4 or payload[0] != self.memo_id:
            return False
        idx = (payload[1] << 8) | payload[2]
        if idx >= self.chunks:
            return False
        audio = payload[3:3 + CHUNK]
        self.buf[idx * CHUNK:idx * CHUNK + len(audio)] = audio
        self.got.add(idx)
        return True

    def finish(self):
        """Returns (mu-law bytes, number of missing chunks)"""
        self.active = False
        return bytes(self.buf), self.chunks - len(self.got)


def save_wav(path, pcm):
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(np.asarray(pcm, dtype="<i2").tobytes())


# ---------------- sending a memo to the field unit ----------------
class VoiceSender(threading.Thread):
    """
    Sends one memo: START (acknowledged by the field unit) -> chunks one by one (each confirmed by
    the base board) -> DONE (acknowledged).  The GUI pushes ("ack", result) and ("tx", idx, ok) tuples into
    self.events when the base board reports them.  result: 1 delivered, 0 failed, 2 busy.
    """

    def __init__(self, link, data, memo_id, on_progress=None, on_done=None):
        super().__init__(daemon=True)
        self.link, self.data, self.id = link, data, memo_id
        self.events = queue.Queue()
        self.on_progress, self.on_done = on_progress or (lambda p: None), on_done or (lambda ok, why: None)

    def _wait(self, kind, idx=None, timeout=3.0):
        end = time.time() + timeout
        while time.time() < end:
            try:
                ev = self.events.get(timeout=0.05)
            except queue.Empty:
                continue
            if ev[0] == kind and (idx is None or ev[1] == idx):
                return ev
        return None

    def _control(self, kind):
        n = n_chunks(len(self.data))
        for _ in range(4):
            self.link.send(TX_VCTRL, bytes([kind, self.id, n >> 8, n & 0xFF]))
            ev = self._wait("ack", timeout=3.0)           # 4 radio tries x 400 ms fit inside this
            if ev and ev[1] == 1:
                return True
            if ev and ev[1] == 2:
                time.sleep(0.3)                           # radio busy: try again shortly
            elif ev and ev[1] == 0:
                return False
        return False

    def run(self):
        n = n_chunks(len(self.data))
        if n == 0 or len(self.data) > MAX_BYTES:
            return self.on_done(False, "memo empty or longer than 5 s")
        if not self._control(1):
            return self.on_done(False, "field unit did not answer (start)")
        for i, payload in chunk_payloads(self.data, self.id):
            ok = False
            for _ in range(3):
                self.link.send(TX_VCHUNK, payload)
                ev = self._wait("tx", idx=i, timeout=1.0)
                if ev and ev[2]:
                    ok = True
                    break
            if not ok:
                return self.on_done(False, f"chunk {i} could not be sent")
            if i % 50 == 0:
                self.on_progress(100.0 * i / n)
        self.on_progress(100.0)
        if not self._control(2):
            return self.on_done(False, "field unit did not confirm the end")
        self.on_done(True, "")


# ---------------- microphone / speaker (optional) ----------------
def audio_available():
    try:
        import sounddevice  # noqa: F401
        return True
    except Exception:
        return False


def play_pcm(pcm):
    import sounddevice as sd
    sd.play(np.asarray(pcm, dtype=np.int16), RATE)


def record_pcm(stop_event, max_seconds=5.0):
    """Record from the default microphone until stop_event is set (or max_seconds). Returns int16 array."""
    import sounddevice as sd
    frames = []
    with sd.InputStream(samplerate=RATE, channels=1, dtype="int16", callback=lambda d, f, t, s: frames.append(d.copy())):
        t0 = time.time()
        while not stop_event.is_set() and time.time() - t0 < max_seconds:
            time.sleep(0.02)
    return np.concatenate(frames).flatten() if frames else np.zeros(0, dtype=np.int16)


def tone(seconds=1.5, hz=440):
    """A test tone as int16 (used by the demo mode)."""
    t = np.arange(int(RATE * seconds)) / RATE
    return (8000 * np.sin(2 * math.pi * hz * t)).astype(np.int16)


# =====================================================================================
#  LIVE WALKIE-TALKIE  (push-to-talk, streamed while the button is held)
#  Packet layout (same as protocol.h):  [talk id][seq hi][seq lo][28 audio bytes]   (seq bit 15 = END)
# =====================================================================================
TX_LIVE = 0x05                    # PC -> base board frame type
LIVE_CHUNK = 28
LIVE_END = 0x8000
LIVE_PREBUF = 960                 # bytes (120 ms) collected before playing starts
LIVE_TIMEOUT = 0.4                # seconds without packets = talk finished
LIVE_MAX_GAP = 40
LIVE_RING = 4096
SILENCE = 0xFF


class LiveJitter:
    """Python twin of LiveRing in protocol.h: re-orders nothing, fills lost packets with silence,
    waits for a 120 ms pre-buffer, and tells the player when the talk is over."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.buf = bytearray()
        self.talk = None
        self.expect = 0
        self.active = self.playing = self.ending = False
        self.last = 0.0
        self.lost = self.got = 0

    def on_packet(self, payload, now=None):
        """payload = [talk][seq hi][seq lo][28 audio]  (31 bytes, as sent by the base board)"""
        if len(payload) < 3 + LIVE_CHUNK:
            return
        now = time.monotonic() if now is None else now
        talk = payload[0]
        seqf = (payload[1] << 8) | payload[2]
        end, seq = bool(seqf & LIVE_END), seqf & 0x7FFF
        if self.active and now - self.last > 2.0:      # a talk that went quiet long ago is over: start fresh
            self.reset()
        if not self.active or talk != self.talk:
            self.reset()
            self.active, self.talk, self.expect = True, talk, seq
        self.last = now
        gap = (seq - self.expect) & 0x7FFF
        if gap >= 0x4000:
            if end:
                self.ending = True
            return
        if gap > LIVE_MAX_GAP:
            gap = 0
        for _ in range(gap):
            if len(self.buf) + LIVE_CHUNK > LIVE_RING:
                break
            self.buf += bytes([SILENCE]) * LIVE_CHUNK
            self.lost += 1
        if end:
            self.ending = True                         # END packets carry no audio
        elif len(self.buf) + LIVE_CHUNK <= LIVE_RING:
            self.buf += payload[3:3 + LIVE_CHUNK]
            self.got += 1
        self.expect = (seq + 1) & 0x7FFF

    def pull(self, maxn, now=None):
        """Returns bytes (may be empty = nothing to play now) or None when the talk has finished."""
        now = time.monotonic() if now is None else now
        if not self.active:
            return b""
        if not self.ending and now - self.last > LIVE_TIMEOUT:
            self.ending = True
        if not self.playing:
            if len(self.buf) >= LIVE_PREBUF or (self.ending and self.buf):
                self.playing = True
            elif self.ending:
                self.active = False
                return None
            else:
                return b""
        if not self.buf:
            if self.ending:
                self.active = False
                return None
            self.playing = False
            return b""
        out = bytes(self.buf[:maxn])
        del self.buf[:maxn]
        return out


def live_packets(talk_id, mulaw, start_seq=0, end=True):
    """Yield the PC->base board frame payloads for a block of mu-law audio (used by tests and the talker)."""
    seq = start_seq
    for i in range(0, len(mulaw), LIVE_CHUNK):
        part = mulaw[i:i + LIVE_CHUNK].ljust(LIVE_CHUNK, bytes([SILENCE]))
        yield bytes([talk_id, (seq >> 8) & 0x7F, seq & 0xFF]) + part
        seq = (seq + 1) & 0x7FFF
    if end:
        for _ in range(3):
            yield bytes([talk_id, ((seq >> 8) & 0x7F) | 0x80, seq & 0xFF]) + bytes([SILENCE]) * LIVE_CHUNK


class LiveTalker:
    """While 'start()' is active: record the microphone, encode to mu-law and send paced frames to the base board.
    Pacing matters: the Uno/Mega serial buffer is small (64 bytes), so one chunk is sent every 3.5 ms, never in bursts."""

    def __init__(self, link, talk_id):
        self.link, self.talk, self.seq = link, talk_id, 0
        self.pcm = queue.Queue()
        self.stop_ev = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()

    def stop(self):
        self.stop_ev.set()

    def _run(self):
        import sounddevice as sd
        pending = b""
        t_next = time.monotonic()
        t_start = t_next

        def cb(indata, frames, t, status):
            self.pcm.put(indata[:, 0].copy())

        with sd.InputStream(samplerate=RATE, channels=1, dtype="int16", blocksize=112, callback=cb):
            while not self.stop_ev.is_set() and time.monotonic() - t_start < 60:
                try:
                    block = self.pcm.get(timeout=0.05)
                except queue.Empty:
                    continue
                pending += ulaw_encode(block)
                while len(pending) >= LIVE_CHUNK:
                    chunk, pending = pending[:LIVE_CHUNK], pending[LIVE_CHUNK:]
                    self._send(chunk)
                    t_next += LIVE_CHUNK / RATE
                    delay = t_next - time.monotonic()
                    if delay > 0:
                        time.sleep(delay)
                    elif delay < -0.2:
                        t_next = time.monotonic()      # fell behind: do not try to catch up with a burst
        if pending:
            self._send(pending)
        for _ in range(3):                              # END marker, three times
            self.link.send(TX_LIVE, bytes([self.talk, ((self.seq >> 8) & 0x7F) | 0x80, self.seq & 0xFF]) + bytes([SILENCE]) * LIVE_CHUNK)
            time.sleep(0.004)

    def _send(self, chunk):
        chunk = chunk.ljust(LIVE_CHUNK, bytes([SILENCE]))
        self.link.send(TX_LIVE, bytes([self.talk, (self.seq >> 8) & 0x7F, self.seq & 0xFF]) + chunk)
        self.seq = (self.seq + 1) & 0x7FFF


class LivePlayer:
    """Feeds a LiveJitter into the speakers using a sounddevice callback."""

    STALE_S = 1.0          # no packet for this long = the other side is no longer talking

    def __init__(self, on_start=None, on_end=None, on_error=None):
        self.jit = LiveJitter()
        self.lock = threading.Lock()
        self.stream = None
        self.on_start, self.on_end = on_start or (lambda: None), on_end or (lambda: None)
        self.on_error = on_error or (lambda msg: None)
        self._was_active = False

    @property
    def active(self):
        """True only while live packets are really arriving (a stuck 'active' flag can never block the PC)."""
        return self.jit.active and (time.monotonic() - self.jit.last) < self.STALE_S

    def feed(self, payload):
        with self.lock:
            was = self.jit.active
            self.jit.on_packet(payload)
            if not was and self.jit.active:
                try:
                    self._open()
                except Exception as e:                    # no speaker, wrong device, driver problem...
                    self.jit.reset()
                    self.stream = None
                    self.on_error("Live audio output failed: %s" % e)
                    return
                self.on_start()

    def _open(self):
        import sounddevice as sd
        if self.stream is None:
            self.stream = sd.OutputStream(samplerate=RATE, channels=1, dtype="int16", blocksize=224, callback=self._cb)
            self.stream.start()

    def _cb(self, outdata, frames, t, status):
        outdata[:] = 0
        try:
            with self.lock:
                data = self.jit.pull(frames)
            if data is None:                                 # talk finished
                threading.Thread(target=self._close, daemon=True).start()
                return
            pcm = ulaw_decode(data) if data else np.zeros(0, dtype=np.int16)
            outdata[:len(pcm), 0] = pcm
        except Exception:                                    # never let an error in the callback leave the flag stuck
            with self.lock:
                self.jit.reset()
            threading.Thread(target=self._close, daemon=True).start()

    def _close(self):
        s, self.stream = self.stream, None
        if s:
            try:
                s.stop(); s.close()
            except Exception:
                pass
        self.on_end()
