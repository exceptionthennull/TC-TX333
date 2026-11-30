"""
esp_tape.py - control a Sony TC-TX333 over S-Link from MicroPython (this originally
used an ESP32 module between the tape deck and whatever the ESP32 is connected to).

The S-Link data line goes to one GPIO (default GPIO 3), driven open-drain: the
ESP32 only pulls the line low or releases it, the deck provides the pull-up.
Share ground with the deck, and do not connect a 5 V line straight to the pin.

    import esp_tape as tape
    tape.play()            # True once the deck reports 11000000 (playing)
    tape.reverse_play()
    tape.fast_forward()
    tape.rewind()          # reverse play, then fast forward: back to the start, then plays
    tape.record()          # True = deck reported recording, False = timed out,
                           # None = uncertain (deck stopped answering play)
    tape.status()          # 'playing' / 'recording' / raw bits / None
    tape.close()

Every command busy-waits for the pulse timing, so a call blocks for 100 ms or more
(rewind() and record() can block for seconds).
The file name uses an underscore on purpose: a hyphen cannot be imported.
"""
from machine import Pin
from array import array
import time

# ---------------- settings ----------------
PIN = 3
SYNC_LOW, ONE_LOW, ZERO_LOW, HIGH_GAP = 2300, 1300, 690, 585   # microseconds
FRAME_US = 45000          # each frame is padded high to 45 ms
REPEATS = 2               # every command is sent twice

PLAY = (0xF0, 0x4E)           # deck replies 11000000
REVERSE_PLAY = (0xF2, 0xCE)
FAST_FORWARD = (0xF2, 0xC1)   # in reverse play it goes back to the start and plays
STOP = None                   # no stop command found yet: set to (id, cmd, ...)

RECORD_PREFIX = (0xF0, 0x4E)  # record = PREFIX + one extra byte from RECORD_RANGE
RECORD_RANGE = range(0xB8, 0xBE)     # 0xB8..0xBD, the smallest range found to work
                              # This range is spammed until the deck decides to record
RECORD_LISTEN_MS = 140        # wait for 11000011 after each attempt (70 was too short)
RECORD_VERIFY_EVERY = 16      # re-check that the deck still answers play
RECORD_SETTLE_MS = 0          # pause after play is confirmed, before the first attempt
PLAY_TIMEOUT_MS = 1000
# ------------------------------------------

PLAYING = "11000000"
RECORDING = "11000011"
NAMES = {PLAYING: "playing", RECORDING: "recording"}

_BUF = 1024
_MASK = _BUF - 1
_t = array('I', [0] * _BUF)
_v = array('B', [0] * _BUF)
_head = 0
_line = None
last_record_value = None      # the extra byte that made the deck record


def _on_edge(p):
    global _head
    i = _head & _MASK
    _t[i] = time.ticks_us()
    _v[i] = p.value()
    _head += 1


def init(pin=None):
    """Sets up the pin. Called automatically on the first command."""
    global _line, PIN
    if pin is not None:
        PIN = pin
    close()
    _line = Pin(PIN, Pin.OPEN_DRAIN, value=1)
    _line.irq(trigger=Pin.IRQ_FALLING | Pin.IRQ_RISING, handler=_on_edge)


def close():
    """Releases the line and removes the interrupt."""
    global _line
    if _line is not None:
        _line.irq(handler=None)
        _line.value(1)
        _line = None


def _wait_us(us):
    t = time.ticks_us()
    while time.ticks_diff(time.ticks_us(), t) < us:
        pass


def _pulse(low_us):
    _line.value(0)
    _wait_us(low_us)
    _line.value(1)
    _wait_us(HIGH_GAP)


def _send_byte(b):
    for i in range(7, -1, -1):                # MSB first
        _pulse(ONE_LOW if (b >> i) & 1 else ZERO_LOW)


def _frame(*data):
    """Sends sync + bytes, REPEATS times. Returns (first edge index, end time)."""
    if _line is None:
        init()
    start = _head
    t_end = time.ticks_us()
    for _ in range(REPEATS):
        t0 = time.ticks_us()
        _pulse(SYNC_LOW)
        for b in data:
            _send_byte(b)
        t_end = time.ticks_us()
        while time.ticks_diff(time.ticks_us(), t0) < FRAME_US:
            pass
    return start, t_end


def _decode(start, t_end):
    """Messages the deck sent after t_end: [(bits, delay_ms), ...]."""
    first = start
    if _head - first > _BUF:
        first = _head - _BUF
    out, bits, low, mt = [], [], None, None
    for k in range(first, _head):
        i = k & _MASK
        t, v = _t[i], _v[i]
        if time.ticks_diff(t, t_end) <= 0:
            continue                          # our own edges
        if v == 0:
            low = t
        elif low is not None:
            w = time.ticks_diff(t, low)
            d = time.ticks_diff(low, t_end) // 1000
            low = None
            if w > 1800:                      # sync starts a new message
                if bits:
                    out.append(("".join(bits), mt))
                bits = []
                mt = d
            elif w >= 400:
                if mt is None:
                    mt = d
                bits.append("1" if w >= 1000 else "0")
    if bits:
        out.append(("".join(bits), mt))
    return out


def _wait(start, t_end, want, timeout_ms):
    """Polls until the deck sends `want`. Returns (messages, found)."""
    t0 = time.ticks_ms()
    nap = 5 if timeout_ms <= 2000 else 50
    while True:
        msgs = _decode(start, t_end)
        for m, d in msgs:
            if m == want:
                return msgs, True
        if time.ticks_diff(time.ticks_ms(), t0) >= timeout_ms:
            return msgs, False
        time.sleep_ms(nap)


def send(*data, listen_ms=150):
    """Sends a raw message (id byte, then command bytes). Returns the deck's replies."""
    s, te = _frame(*data)
    time.sleep_ms(listen_ms)
    return [m for m, d in _decode(s, te)]


def status(listen_ms=300):
    """Listens passively. Returns 'playing', 'recording', raw bits, or None."""
    if _line is None:
        init()
    s = _head
    te = time.ticks_us()
    time.sleep_ms(listen_ms)
    msgs = _decode(s, te)
    if not msgs:
        return None
    m = msgs[-1][0]
    return NAMES.get(m, m)


def play(tries=3):
    """Plays forward. True once the deck confirms with 11000000."""
    for _ in range(tries):
        s, te = _frame(*PLAY)
        _, ok = _wait(s, te, PLAYING, PLAY_TIMEOUT_MS)
        if ok:
            return True
    return False


def reverse_play():
    """Plays in reverse. Returns the deck's replies (no known status for it)."""
    return send(*REVERSE_PLAY)


def fast_forward():
    """Fast forward. In reverse play it goes back to the start and plays."""
    return send(*FAST_FORWARD)


def rewind(wait=True, timeout_s=150, reverse_s=1.5):
    """Back to the start: reverse play, then fast forward (which, in reverse play,
    returns to the start and starts playing). True once playing is confirmed.
    Built from observed behaviour: check it once on your deck."""
    reverse_play()
    time.sleep(reverse_s)
    s, te = _frame(*FAST_FORWARD)
    if not wait:
        return None
    _, ok = _wait(s, te, PLAYING, timeout_s * 1000)
    return ok


def record(timeout_s=30, values=None, play_first=True):
    """Starts recording. Recording only starts while the tape is playing, so this plays
    first (play_first=False skips that if the deck is already playing), then sweeps
    RECORD_PREFIX + one extra byte over RECORD_RANGE (or `values`) until the deck
    reports 11000011.
    True  = deck reported recording (the byte is in last_record_value)
    False = timed out, deck still playing
    None  = uncertain: the deck stopped answering play, so it is probably recording."""
    global last_record_value
    last_record_value = None
    seq = values if values is not None else RECORD_RANGE
    if play_first:
        if not play():
            raise RuntimeError("deck does not confirm play (already recording? stop it by hand)")
        if RECORD_SETTLE_MS:
            time.sleep_ms(RECORD_SETTLE_MS)
    t_start = time.ticks_ms()
    limit = timeout_s * 1000
    attempts = 0
    while time.ticks_diff(time.ticks_ms(), t_start) < limit:
        for b3 in seq:
            s, te = _frame(RECORD_PREFIX[0], RECORD_PREFIX[1], b3)
            attempts += 1
            _, ok = _wait(s, te, RECORDING, RECORD_LISTEN_MS)
            if ok:
                last_record_value = b3
                return True
            if RECORD_VERIFY_EVERY and attempts % RECORD_VERIFY_EVERY == 0:
                if not play(tries=2):
                    return None
            if time.ticks_diff(time.ticks_ms(), t_start) >= limit:
                break
    return False


def stop():
    """No stop command is known yet. Set esp_tape.STOP = (id, cmd, ...) when found."""
    if STOP is None:
        raise NotImplementedError("no stop command found yet: set esp_tape.STOP")
    return send(*STOP)
