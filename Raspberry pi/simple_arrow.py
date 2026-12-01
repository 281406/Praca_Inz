import argparse
import math
import os
import re
import time

# =====================================================================
# SECTION 0 - CONFIGURATION
# =====================================================================
DEFAULT_PORT = "/dev/ttyACM0"
DEFAULT_BAUD = 115200
FALLBACK_PORTS = ["/dev/ttyACM0", "/dev/ttyUSB0", "/dev/ttyAMA0"]

DISPLAY_PERIOD = 1.0 / 1.92        # e-paper partial refresh rate (1.92 fps)
FULL_REFRESH_EVERY = 300.0         # full refresh every 5 min against ghosting

SLICE_DEG = 15.0                   # width of one slice -> 24 slices
WINDOW = 3                         # neighbouring slices summed -> 45 deg
MIN_DIST, MAX_DIST = 0.05, 100.0   # ignore distances outside this range (m)


# =====================================================================
# SECTION 1 - READING THE SERIAL LOG (plumbing)
# Turns text lines into records: (time, 'hdg'|'dist'|'event', values)
# =====================================================================
ANSI_RE = re.compile(r"\x1b\[[0-9;]*m")
FLOAT = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+|nan|inf)"
TS_RE = re.compile(r"\[(\d+):(\d+):(\d+)\.(\d+),(\d+)\]")

DIST_RE = re.compile(
    r"DISTANCE:\s*(" + FLOAT + r")\s*m"
    r"(?:\s+HDG:\s*(" + FLOAT + r")\s*MOV:\s*([01]))?", re.I)
HDG_RE = re.compile(r"HDG:\s*(" + FLOAT + r")\s*MOV:\s*([01])", re.I)

# log lines that change the heading frame / session
EVENT_RES = (
    ("boot", re.compile(r"Starting Channel Sounding Initiator")),
    ("start", re.compile(r"CS procedures enabled")),   # heading is re-zeroed right after
    ("disc", re.compile(r"Disconnected \(reason")),
)


def parse_payload(payload, t):
    """One log message -> (t, kind, values) or None."""
    dm = DIST_RE.search(payload)
    if dm:
        dist = float(dm.group(1))
        if not math.isfinite(dist):
            return None
        hdg = None
        moving = None
        if dm.group(2) is not None:
            hv = float(dm.group(2))
            if math.isfinite(hv):
                hdg = hv
                moving = dm.group(3) == "1"
        return (t, "dist", (dist, hdg, moving))
    hm = HDG_RE.search(payload)
    if hm:
        hv = float(hm.group(1))
        if math.isfinite(hv):
            return (t, "hdg", (hv, hm.group(2) == "1"))
        return None
    for name, rx in EVENT_RES:
        if rx.search(payload):
            return (t, "event", (name,))
    return None


def scan_records(raw):
    """Parse raw log text into time-sorted (t, kind, values) records."""
    clean = ANSI_RE.sub("", raw)
    marks = list(TS_RE.finditer(clean))
    out = []
    for i, m in enumerate(marks):
        h, mi, s, ms, us = (int(m.group(k)) for k in range(1, 6))
        t = h * 3600 + mi * 60 + s + (ms * 1000 + us) / 1e6
        end = marks[i + 1].start() if i + 1 < len(marks) else len(clean)
        rec = parse_payload(clean[m.end():end], t)
        if rec:
            out.append(rec)
    out.sort(key=lambda r: r[0])
    return out


def wrap180(deg):
    """Wrap an angle into [-180, 180)."""
    return (deg + 180.0) % 360.0 - 180.0


def wrap360(deg):
    return deg % 360.0


class LineStreamParser:
    """Incremental, self-resyncing parser for a live serial stream."""

    def __init__(self, max_buf=32768):
        self.buf = ""
        self.max_buf = max_buf

    def feed(self, chunk):
        self.buf += chunk
        if len(self.buf) > self.max_buf:
            self.buf = self.buf[-(self.max_buf // 2):]
        out = []
        while True:
            nl = self.buf.find("\n")
            if nl < 0:
                break
            line = self.buf[:nl]
            self.buf = self.buf[nl + 1:]
            if TS_RE.search(line):
                out.extend(scan_records(line))
            else:
                # firmware built without log timestamps: use host time
                rec = parse_payload(ANSI_RE.sub("", line), time.monotonic())
                if rec:
                    out.append(rec)
        return out




# =====================================================================
# SECTION 2 - THE ALGORITHM: SliceMap
# =====================================================================
class SliceMap:
    """Newest distance measured in each slice.

    self.data maps  slice index (0..23) -> distance in m.
    A slice missing from the dictionary has no measurement yet.
    """

    def __init__(self):
        self.n = int(round(360.0 / SLICE_DEG))   # 24 slices
        self.data = {}

    def add(self, heading_deg, dist):
        """Store a measurement in the slice its heading falls in.
        Example: 7 deg -> slice 0, 15 deg -> slice 1, -10 deg (=350) -> slice 23.
        An older value in the same slice is overwritten; nothing else changes."""
        slice_idx = int((heading_deg % 360.0) // SLICE_DEG) % self.n
        self.data[slice_idx] = dist

    def best_window(self):
        """Find the WINDOW neighbouring slices with the lowest distance sum.

        Try every start slice s: the window is s, s+1, s+2. The "% n" makes the
        circle wrap (slice 23 + 1 = slice 0). A window only counts when all its
        slices have a measurement.

        Returns None if no complete window exists, else (direction, avg, slices):
          direction  middle of the window in degrees (-180..180)
          avg        average distance in the window (m)
          slices     the slice numbers of the window
        """
        best_sum, best_start = None, None
        for s in range(self.n):
            members = [(s + k) % self.n for k in range(WINDOW)]
            if not all(m in self.data for m in members):
                continue
            total = sum(self.data[m] for m in members)
            if best_sum is None or total < best_sum:
                best_sum, best_start = total, s
        if best_start is None:
            return None

        members = [(best_start + k) % self.n for k in range(WINDOW)]
        middle = (best_start + WINDOW / 2.0) * SLICE_DEG   # centre of the window
        return wrap180(middle), best_sum / WINDOW, members


# =====================================================================
# SECTION 3 - APP: log records -> SliceMap -> what the display shows
# =====================================================================
class App:
    def __init__(self, source):
        self.src = source
        self.map = SliceMap()
        self.heading = None          # newest heading from the 10 Hz HDG lines
        self.link_ok = False
        self.last_rx = 0.0

    def step(self, now):
        """Read new serial records, update the slices, return what to draw."""
        if self.last_rx == 0.0:
            self.last_rx = now
        for _t, kind, v in self.src.poll(now):
            self.last_rx = now
            if kind == "hdg":
                self.heading = v[0]                       # remember current heading
            elif kind == "event":
                if v[0] in ("boot", "start", "disc"):     # heading was re-zeroed:
                    self.map.data.clear()                 # old slices are invalid
                    self.heading = None
            else:
                dist, hdg = v[0], v[1]                    # a distance measurement
                if MIN_DIST <= dist <= MAX_DIST and hdg is not None:
                    self.map.add(hdg, dist)               # <-- the algorithm
        self.link_ok = (now - self.last_rx) < 2.0
        return self.status()

    def status(self):
        best = self.map.best_window() if self.heading is not None else None

        arrow = avg = None
        window = []
        if best is not None:
            direction, avg, window = best
            # direction is in the start frame; the dial shows it relative to
            # where the device points NOW, so subtract the current heading.
            arrow = wrap180(direction - self.heading)

        if not self.link_ok:
            label = "LINK LOST"
        elif self.heading is None:
            label = "WAITING"
        elif best is None:
            label = "NEED 3 IN A ROW"
        else:
            label = "TRACKING"

        return {"arrow": arrow, "avg": avg, "heading": self.heading,
                "measured": sorted(self.map.data), "window": window,
                "slices_total": self.map.n, "status": label}


# =====================================================================
# SECTION 4 - DRAWING (plumbing: 1-bit canvas, tiny font, dial)
# =====================================================================
class Canvas1bit:
    """1-bit packed framebuffer (Waveshare buffer layout)."""

    def __init__(self, w, h):
        self.w = w
        self.h = h
        self.stride = (w + 7) // 8
        self.buf = bytearray(self.stride * h)

    def clear(self, color=1):
        self.buf[:] = b"\xff" * len(self.buf) if color else b"\x00" * len(self.buf)

    def pixel(self, x, y, color=0):
        if 0 <= x < self.w and 0 <= y < self.h:
            i = y * self.stride + (x >> 3)
            bit = 0x80 >> (x & 7)
            if color:
                self.buf[i] |= bit
            else:
                self.buf[i] &= (~bit) & 0xFF

    def hline(self, x0, x1, y, color=0):
        if x1 < x0:
            x0, x1 = x1, x0
        for x in range(x0, x1 + 1):
            self.pixel(x, y, color)

    def vline(self, x, y0, y1, color=0):
        if y1 < y0:
            y0, y1 = y1, y0
        for y in range(y0, y1 + 1):
            self.pixel(x, y, color)

    def line(self, x0, y0, x1, y1, color=0):
        x0, y0, x1, y1 = int(round(x0)), int(round(y0)), int(round(x1)), int(round(y1))
        dx = abs(x1 - x0)
        dy = -abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx + dy
        while True:
            self.pixel(x0, y0, color)
            if x0 == x1 and y0 == y1:
                break
            e2 = 2 * err
            if e2 >= dy:
                err += dy
                x0 += sx
            if e2 <= dx:
                err += dx
                y0 += sy

    def thick_line(self, x0, y0, x1, y1, width=2, color=0):
        steps = int(math.hypot(x1 - x0, y1 - y0)) + 1
        r = max(0, (width - 1) // 2)
        for s in range(steps + 1):
            f = s / steps if steps else 0.0
            x = x0 + (x1 - x0) * f
            y = y0 + (y1 - y0) * f
            if r == 0:
                self.pixel(int(round(x)), int(round(y)), color)
            else:
                for ox in range(-r, r + 1):
                    for oy in range(-r, r + 1):
                        if ox * ox + oy * oy <= r * r + 1:
                            self.pixel(int(round(x)) + ox, int(round(y)) + oy, color)

    def circle(self, cx, cy, radius, color=0):
        x, y, err = radius, 0, 0
        while x >= y:
            for px, py in ((cx + x, cy + y), (cx + y, cy + x), (cx - y, cy + x),
                           (cx - x, cy + y), (cx - x, cy - y), (cx - y, cy - x),
                           (cx + y, cy - x), (cx + x, cy - y)):
                self.pixel(px, py, color)
            y += 1
            if err <= 0:
                err += 2 * y + 1
            if err > 0:
                x -= 1
                err -= 2 * x + 1

    def to_mono_png(self, path):
        import struct
        import zlib
        raw = bytearray()
        for y in range(self.h):
            raw.append(0)
            raw += self.buf[y * self.stride:(y + 1) * self.stride]
        ihdr = struct.pack(">IIBBBBB", self.w, self.h, 1, 0, 0, 0, 0)

        def chunk(tag, data):
            return (struct.pack(">I", len(data)) + tag + data
                    + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF))

        png = b"\x89PNG\r\n\x1a\n"
        png += chunk(b"IHDR", ihdr)
        png += chunk(b"PLTE", b"\x00\x00\x00\xff\xff\xff")
        png += chunk(b"IDAT", zlib.compress(bytes(raw), 6))
        png += chunk(b"IEND", b"")
        with open(path, "wb") as f:
            f.write(png)


_GLYPHS = {
    "0": ["01110", "10001", "10011", "10101", "11001", "10001", "01110"],
    "1": ["00100", "01100", "00100", "00100", "00100", "00100", "01110"],
    "2": ["01110", "10001", "00001", "00010", "00100", "01000", "11111"],
    "3": ["11111", "00010", "00100", "00010", "00001", "10001", "01110"],
    "4": ["00010", "00110", "01010", "10010", "11111", "00010", "00010"],
    "5": ["11111", "10000", "11110", "00001", "00001", "10001", "01110"],
    "6": ["00110", "01000", "10000", "11110", "10001", "10001", "01110"],
    "7": ["11111", "00001", "00010", "00100", "01000", "01000", "01000"],
    "8": ["01110", "10001", "10001", "01110", "10001", "10001", "01110"],
    "9": ["01110", "10001", "10001", "01111", "00001", "00010", "01100"],
    ".": ["00000", "00000", "00000", "00000", "00000", "00110", "00110"],
    "-": ["00000", "00000", "00000", "11111", "00000", "00000", "00000"],
    "+": ["00000", "00100", "00100", "11111", "00100", "00100", "00000"],
    " ": ["00000", "00000", "00000", "00000", "00000", "00000", "00000"],
    "A": ["01110", "10001", "10001", "11111", "10001", "10001", "10001"],
    "B": ["11110", "10001", "11110", "10001", "10001", "10001", "11110"],
    "C": ["01110", "10001", "10000", "10000", "10000", "10001", "01110"],
    "D": ["11110", "10001", "10001", "10001", "10001", "10001", "11110"],
    "E": ["11111", "10000", "11110", "10000", "10000", "10000", "11111"],
    "F": ["11111", "10000", "11110", "10000", "10000", "10000", "10000"],
    "G": ["01110", "10001", "10000", "10111", "10001", "10001", "01111"],
    "H": ["10001", "10001", "10001", "11111", "10001", "10001", "10001"],
    "I": ["11111", "00100", "00100", "00100", "00100", "00100", "11111"],
    "J": ["00111", "00010", "00010", "00010", "00010", "10010", "01100"],
    "K": ["10001", "10010", "10100", "11000", "10100", "10010", "10001"],
    "L": ["10000", "10000", "10000", "10000", "10000", "10000", "11111"],
    "M": ["10001", "11011", "10101", "10101", "10001", "10001", "10001"],
    "N": ["10001", "11001", "10101", "10011", "10001", "10001", "10001"],
    "O": ["01110", "10001", "10001", "10001", "10001", "10001", "01110"],
    "P": ["11110", "10001", "10001", "11110", "10000", "10000", "10000"],
    "Q": ["01110", "10001", "10001", "10001", "10101", "10010", "01101"],
    "R": ["11110", "10001", "10001", "11110", "10100", "10010", "10001"],
    "S": ["01111", "10000", "10000", "01110", "00001", "00001", "11110"],
    "T": ["11111", "00100", "00100", "00100", "00100", "00100", "00100"],
    "U": ["10001", "10001", "10001", "10001", "10001", "10001", "01110"],
    "V": ["10001", "10001", "10001", "10001", "10001", "01010", "00100"],
    "W": ["10001", "10001", "10001", "10101", "10101", "11011", "10001"],
    "X": ["10001", "10001", "01010", "00100", "01010", "10001", "10001"],
    "Y": ["10001", "10001", "01010", "00100", "00100", "00100", "00100"],
    "Z": ["11111", "00001", "00010", "00100", "01000", "10000", "11111"],
    "!": ["00100", "00100", "00100", "00100", "00100", "00000", "00100"],
    "?": ["01110", "10001", "00010", "00100", "00100", "00000", "00100"],
    "/": ["00001", "00010", "00010", "00100", "01000", "01000", "10000"],
    ":": ["00000", "00110", "00110", "00000", "00110", "00110", "00000"],
    "%": ["10001", "10010", "00100", "00100", "01000", "10001", "10001"],
    "*": ["00000", "10101", "01110", "11111", "01110", "10101", "00000"],
    "~": ["00000", "00000", "01000", "10101", "00010", "00000", "00000"],
    "d": ["00001", "00001", "01111", "10001", "10001", "10011", "01101"],
    "e": ["00000", "01110", "10001", "11111", "10000", "10001", "01110"],
    "g": ["00000", "01111", "10001", "01111", "00001", "10001", "01110"],
    "m": ["00000", "11010", "10101", "10101", "10101", "10101", "10101"],
    "o": ["00000", "00000", "01110", "10001", "10001", "10001", "01110"],
    "s": ["00000", "01111", "10000", "01110", "00001", "00001", "11110"],
    "t": ["00100", "00100", "11111", "00100", "00100", "00101", "00010"],
    "u": ["00000", "00000", "10001", "10001", "10001", "10011", "01101"],
    "c": ["00000", "00000", "01111", "10000", "10000", "10000", "01111"],
    "n": ["00000", "00000", "10110", "11001", "10001", "10001", "10001"],
    "r": ["00000", "00000", "10110", "11001", "10000", "10000", "10000"],
    "f": ["00110", "01001", "01000", "11100", "01000", "01000", "01000"],
    "i": ["00100", "00000", "01100", "00100", "00100", "00100", "01110"],
    "a": ["00000", "00000", "01110", "00001", "01111", "10001", "01111"],
    "l": ["01100", "00100", "00100", "00100", "00100", "00100", "01110"],
    "h": ["10000", "10000", "10110", "11001", "10001", "10001", "10001"],
    "p": ["00000", "00000", "11110", "10001", "11110", "10000", "10000"],
    "w": ["00000", "00000", "10001", "10101", "10101", "10101", "01010"],
    "k": ["10000", "10000", "10010", "10100", "11000", "10100", "10010"],
    "v": ["00000", "00000", "10001", "10001", "10001", "01010", "00100"],
}
CHAR_W, CHAR_H = 6, 7


def draw_text(c, x, y, text, color=0, scale=1):
    cx = x
    for ch in text:
        g = _GLYPHS.get(ch) or _GLYPHS.get(ch.upper()) or _GLYPHS["?"]
        for row in range(7):
            gr = g[row]
            for col in range(5):
                if gr[col] == "1":
                    if scale == 1:
                        c.pixel(cx + col, y + row, color)
                    else:
                        for oy in range(scale):
                            for ox in range(scale):
                                c.pixel(cx + col * scale + ox, y + row * scale + oy, color)
        cx += CHAR_W * scale
    return cx


def _draw_outer_slice_arc(c, cx, cy, outer_r, start_deg, end_deg, color=0):
    """Outer arc along [start_deg, end_deg] (0 = up, CW positive)."""
    span = wrap360(end_deg - start_deg)
    if span < 0.5:
        span = 15.0
    steps = max(4, int(math.ceil(span / 2.0)))
    prev_pt = None
    for i in range(steps + 1):
        ang = start_deg + (span * i) / steps
        rad = math.radians(ang)
        px = cx + math.sin(rad) * outer_r
        py = cy - math.cos(rad) * outer_r
        if prev_pt is not None:
            c.line(prev_pt[0], prev_pt[1], px, py, color)
        prev_pt = (px, py)


def _arrow_segment(c, cx, cy, angle_deg, length, width=3, head_frac=0.34,
                   color=0, head=True):
    a = math.radians(angle_deg)
    dx, dy = math.sin(a), -math.cos(a)
    tipx, tipy = cx + dx * length, cy + dy * length
    if length > 0:
        c.thick_line(cx, cy, tipx, tipy, width=width, color=color)
    if head and length > 6:
        head_len = max(5.0, length * head_frac)
        for off in (150.0, -150.0):
            b = math.radians(angle_deg + off)
            c.thick_line(tipx, tipy, tipx + math.sin(b) * head_len,
                         tipy - math.cos(b) * head_len, width=width, color=color)
    return tipx, tipy




def render(c, w, h, st):
    """Draw one frame: dial, ring of measured slices, arrow, text."""
    c.clear(1)
    c.hline(0, w - 1, 0, 0)
    c.hline(0, w - 1, h - 1, 0)
    c.vline(0, 0, h - 1, 0)
    c.vline(w - 1, 0, h - 1, 0)

    cx, cy = 60, h // 2
    outer_r = min(cx - 3, cy - 3)
    radius = outer_r - 3
    c.circle(cx, cy, radius, 0)

    # Ring: the dial is body-fixed (top = where the device points), so slice
    # number i, which lives at i*15 deg in the start frame, is drawn at
    # i*15 - heading. Slices WITH a measurement get an outer line ...
    heading = st.get("heading")
    if heading is not None:
        sd = SLICE_DEG
        for idx in st["measured"]:
            a0 = wrap180(idx * sd - heading)
            _draw_outer_slice_arc(c, cx, cy, outer_r, a0, a0 + sd)
        # ... and the 3 winning slices get two extra lines = a thicker band.
        for idx in st["window"]:
            a0 = wrap180(idx * sd - heading)
            _draw_outer_slice_arc(c, cx, cy, outer_r - 1, a0, a0 + sd)
            _draw_outer_slice_arc(c, cx, cy, outer_r - 2, a0, a0 + sd)

    # 30-degree ticks and the "front" marker at the top
    for ang in range(0, 360, 30):
        a = math.radians(ang)
        inner = radius - (6 if ang % 90 == 0 else 3)
        c.line(cx + math.sin(a) * inner, cy - math.cos(a) * inner,
               cx + math.sin(a) * radius, cy - math.cos(a) * radius, 0)
    c.thick_line(cx, cy - radius + 1, cx, cy - radius + 6, width=3, color=0)

    # Arrow to the reflector
    arrow = st.get("arrow")
    if arrow is not None:
        _arrow_segment(c, cx, cy, arrow, radius - 7, width=3, head_frac=0.35)

    # Text panel on the right
    x0, y = 106, 8
    draw_text(c, x0, y, "REFLECTOR", 0, 1)
    y += 12
    if arrow is None:
        draw_text(c, x0, y, "NO ESTIMATE", 0, 1)
    else:
        mag = int(round(abs(arrow)))
        if mag <= 10:
            draw_text(c, x0, y, "AHEAD", 0, 1)
        elif mag >= 170:
            draw_text(c, x0, y, "BEHIND YOU", 0, 1)
        else:
            draw_text(c, x0, y, ("TURN R " if arrow > 0 else "TURN L ") + "%d" % mag, 0, 1)
    y += 12
    avg = st.get("avg")
    draw_text(c, x0, y, "AVG " + ("?" if avg is None else "%.2fm" % avg), 0, 1)
    y += 12
    draw_text(c, x0, y, "SLICES %d/%d" % (len(st["measured"]), st["slices_total"]), 0, 1)
    y += 12
    draw_text(c, x0, y, (st.get("status") or "")[:int((w - x0 - 6) / CHAR_W)], 0, 1)
    return c


# =====================================================================
# SECTION 5 - E-PAPER DISPLAY AND SERIAL PORT (plumbing)
# =====================================================================
# ---- display
class Display:
    def __init__(self, outdir=None):
        self.epd = None
        self.W, self.H = 250, 122
        self.outdir = outdir
        self.frame_idx = 0
        self.last_full = 0.0
        self.first = True
        try:
            from waveshare_epd import epd2in13_V4
            self.epd = epd2in13_V4.EPD()
            self.epd.init()
            self.epd.Clear(0xFF)
            self.W, self.H = self.epd.height, self.epd.width
            print("display: epd2in13_V4 %dx%d" % (self.W, self.H))
        except Exception as e:
            print("display: no e-paper panel (%s); using stdout/PNG" % type(e).__name__)
        self.canvas = Canvas1bit(self.W, self.H)

    def _full(self):
        self.epd.init()
        self.epd.display(self.epd.getbuffer(_to_pil(self.canvas, self.W, self.H)))

    def _partial(self):
        self.epd.displayPartial(self.epd.getbuffer(_to_pil(self.canvas, self.W, self.H)))

    def show(self, st, force_full=False):
        render(self.canvas, self.W, self.H, st)
        if self.epd is not None:
            now = time.time()
            want_full = (self.first or force_full
                         or (now - self.last_full) > FULL_REFRESH_EVERY)
            try:
                if want_full:
                    self._full()
                    self.last_full = now
                    self.first = False
                else:
                    try:
                        self._partial()
                    except Exception:
                        self._full()
                        self.last_full = now
            except Exception as e:
                print("display: refresh failed: %s" % e)
        else:
            if self.outdir:
                self.canvas.to_mono_png(
                    os.path.join(self.outdir, "frame_%04d.png" % self.frame_idx))
            self.frame_idx += 1


def _to_pil(canvas, w, h):
    from PIL import Image
    return Image.frombytes("1", (w, h), bytes(canvas.buf))


# ---- sources
class ReplaySource:
    def __init__(self, path, speed=1.0):
        self.records = scan_records(open(path, "r", errors="replace").read())
        self.i = 0
        self.speed = speed
        self.t0 = self.records[0][0] if self.records else 0.0
        self.wall0 = None

    def poll(self, now):
        if self.wall0 is None:
            self.wall0 = now
        out = []
        elapsed = (now - self.wall0) * self.speed
        while self.i < len(self.records):
            t, kind, v = self.records[self.i]
            if t - self.t0 <= elapsed:
                out.append((t, kind, v))
                self.i += 1
            else:
                break
        return out


class SerialSource:
    def __init__(self, port=None, baud=DEFAULT_BAUD):
        import serial
        import serial.tools.list_ports  # noqa: F401
        self.serial_mod = serial
        self.port = port
        self.baud = baud
        self.ser = None
        self.parser = LineStreamParser()
        self.next_try = 0.0

    def _candidates(self):
        found = []
        try:
            for p in self.serial_mod.tools.list_ports.comports():
                found.append(p.device)
        except Exception:
            pass
        order = [self.port] if self.port else []
        order += [p for p in found if p not in order]
        order += [p for p in FALLBACK_PORTS if p not in order]
        return order

    def poll(self, now):
        if self.ser is None:
            if now < self.next_try:
                return []
            for dev in self._candidates():
                if not dev:
                    continue
                try:
                    self.ser = self.serial_mod.Serial(dev, self.baud, timeout=0)
                    print("serial: connected %s @ %d" % (dev, self.baud))
                    self.port = dev
                    break
                except Exception:
                    continue
            if self.ser is None:
                self.next_try = now + 2.0
                return []
        try:
            n = self.ser.in_waiting
            chunk = self.ser.read(n if n > 0 else 1)
        except Exception as e:
            print("serial: lost link (%s); reconnecting" % e)
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            self.parser = LineStreamParser()
            self.next_try = now + 2.0
            return []
        if not chunk:
            return []
        return self.parser.feed(chunk.decode("utf-8", errors="replace"))




# =====================================================================
# SECTION 6 - MAIN LOOP
# =====================================================================
def main(argv=None):
    ap = argparse.ArgumentParser(description="Slice-map arrow to the reflector.")
    ap.add_argument("--port", default=DEFAULT_PORT, help="serial port")
    ap.add_argument("--replay", metavar="LOG", help="replay a captured log instead of serial")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed multiplier")
    ap.add_argument("--preview", action="store_true", help="print a status line each refresh")
    ap.add_argument("--png-dir", metavar="DIR", help="write PNG frames when no panel is present")
    ap.add_argument("--duration", type=float, default=0.0, help="stop after N seconds (0=forever)")
    args = ap.parse_args(argv)

    if args.png_dir:
        os.makedirs(args.png_dir, exist_ok=True)

    source = ReplaySource(args.replay, args.speed) if args.replay else SerialSource(args.port)
    disp = Display(outdir=args.png_dir)
    app = App(source)

    t_start = time.time()
    next_frame = t_start
    try:
        while True:
            now = time.time()
            st = app.step(now)            # reads serial, updates slices (fast loop)
            if now >= next_frame:         # the panel can only redraw ~2x per second
                disp.show(st)
                if args.preview:
                    print("arrow=%s avg=%s slices=%d/%d %s" % (
                        "None" if st["arrow"] is None else "%+.1f" % st["arrow"],
                        "None" if st["avg"] is None else "%.2f" % st["avg"],
                        len(st["measured"]), st["slices_total"], st["status"]))
                next_frame += DISPLAY_PERIOD
                if next_frame < now:
                    next_frame = now + DISPLAY_PERIOD
            if args.replay and source.i >= len(source.records):
                disp.show(st)
                break
            if args.duration and (now - t_start) >= args.duration:
                break
            time.sleep(0.005)
    except KeyboardInterrupt:
        pass
    finally:
        if disp.epd is not None:
            try:
                disp.epd.sleep()
            except Exception:
                pass
        print("stopped")


if __name__ == "__main__":
    main()
