#!/usr/bin/env python3
"""
sim_sweep.py - what the firmware puts on the DACs and the HSIO pins.

A transcription of Helpers.c and the DMA/BSRR behaviour of sweep_engine.cpp,
run over FIELDS passes of YDAC (six frames of 272 beats each) and drawn to SVG.

This is a check on the *table maths and the HSIO encoding*, not on the C. It
mirrors the C by hand; if you change Helpers.c, change this too.

Arduino ignores every sketch subfolder except src/ and data/, so nothing here
reaches the firmware build.

    python tools/sim_sweep.py [out.svg]
"""

import sys

# ------------------------------------------------------------------ config --
# Mirrors tables.h and the defaults in CurveController.ino.

TABLE_LEN     = 272
SWEEP_POINTS  = 256
RETRACE_START = 256
YDAC_STEPS    = 6

HSIO_SET_SHIFT = 0
HSIO_CLR_SHIFT = 8

HSIO_MARKER1_POS = 0x01
HSIO_MARKER1_NEG = 0x02
HSIO_BLANKING    = 0x04
HSIO_MARKER2_POS = 0x08
HSIO_MARKER2_NEG = 0x10
HSIO_MARKER_BITS = 0x1B          # the four marker bits, gated per frame
HSIO_PIN_MASK    = 0x1F

X_SWEEP_END    = 4095   # CTRL_X_SWEEP_END
Y_STEP_END     = 2048   # CTRL_Y_STEP_END
X_MARKER1      = 80     # CTRL_X_MARKER1
X_MARKER2      = 200    # CTRL_X_MARKER2
SELECTED_TRACE = 3      # CTRL_SELECTED_TRACE - markers appear on this step only

# Channel mode, mirroring the enum in sweep_engine.h.
CHANNEL_A, CHANNEL_B, CHANNEL_ALT = 0, 1, 2
CHANNEL_MODE = CHANNEL_ALT

FIELDS = 2              # how many YDAC passes to simulate

# ------------------------------------------------------------- Helpers.c ----

XDAC = [0] * TABLE_LEN
HSIO = [0] * TABLE_LEN
YDAC = [0] * YDAC_STEPS


def hsio_set_bit(index, bit):
    """Name this pin in the set mask, and take it out of the clear mask."""
    if index >= TABLE_LEN:
        return
    HSIO[index] |= (bit & HSIO_PIN_MASK) << HSIO_SET_SHIFT
    HSIO[index] &= 0xFFFF & ~((bit & HSIO_PIN_MASK) << HSIO_CLR_SHIFT)


def hsio_clear_bit(index, bit):
    if index >= TABLE_LEN:
        return
    HSIO[index] |= (bit & HSIO_PIN_MASK) << HSIO_CLR_SHIFT
    HSIO[index] &= 0xFFFF & ~((bit & HSIO_PIN_MASK) << HSIO_SET_SHIFT)


def change_x_sweep(endpoint):
    for i in range(SWEEP_POINTS):
        XDAC[i] = (i * endpoint) // 255
    for i in range(RETRACE_START, TABLE_LEN):
        XDAC[i] = 0


def change_y_sweep(endpoint):
    for i in range(YDAC_STEPS):
        YDAC[i] = (i * endpoint) // (YDAC_STEPS - 1)


def apply_marker(location, pos_bit, neg_bit):
    hsio_set_bit(location + 0, pos_bit)
    hsio_clear_bit(location + 2, pos_bit)
    hsio_set_bit(location + 3, neg_bit)
    hsio_clear_bit(location + 5, neg_bit)


def apply_blanking():
    for i in range(RETRACE_START, TABLE_LEN - 1):
        hsio_set_bit(i, HSIO_BLANKING)
    hsio_clear_bit(TABLE_LEN - 1, HSIO_BLANKING)


def change_x_marker(location):
    apply_marker(location, HSIO_MARKER1_POS, HSIO_MARKER1_NEG)
    apply_blanking()


def change_x_marker2(location):
    apply_marker(location, HSIO_MARKER2_POS, HSIO_MARKER2_NEG)
    apply_blanking()


# ------------------------------------------------------------ the DMA -------

def build_hsio_shadow():
    """
    The field-length shadow the DMA actually walks: six segments of 272.

    Selected_Trace is the whole reason this is a field long rather than a frame.
    It is expressed by one AND - on every segment but the chosen one the marker
    bits are struck out of both masks, which under this encoding means "say
    nothing about these pins". Saying nothing leaves them where they were, and
    they were low, so no marker appears. Blanking survives because it is not in
    HSIO_MARKER_BITS.
    """
    shadow = []
    for segment in range(YDAC_STEPS):
        selected = (segment == SELECTED_TRACE)
        gate = HSIO_PIN_MASK if selected else (HSIO_PIN_MASK & ~HSIO_MARKER_BITS)
        for i in range(TABLE_LEN):
            entry = HSIO[i]
            shadow.append((
                (entry >> HSIO_SET_SHIFT) & gate,
                (entry >> HSIO_CLR_SHIFT) & gate,
            ))
    return shadow


def run_fields(n_fields):
    """
    n_fields passes down YDAC, six frames of 272 beats each.

    Per beat the X DMA stores XDAC[index] into the DAC and the HSIO DMA stores
    one BSRR word. A pin named in neither mask is left exactly as it was - which
    is the whole point of the encoding, and why blanking holds across the
    retrace instead of being redriven every beat.

    Y advances once per frame, driven by TIM7 at 1/272 of the beat rate.

    The relays follow the firmware exactly: the Y DMA's transfer-complete fires
    as the last YDAC entry is loaded, which is the first beat of the last frame;
    that raises a flag, and the pins actually move at the following retrace
    crossing. So the change lands 16 beats before the field ends, entirely
    inside blanking, and holds for the whole of the next field.
    """
    shadow = build_hsio_shadow()
    field_beats = YDAC_STEPS * TABLE_LEN

    state = 0                 # gpioSetup() drives all five HSIO pins low
    channel_is_b = False      # and starts the relays on channel A
    field_end_pending = False
    trace = []

    for beat in range(n_fields * field_beats):
        pos_in_field = beat % field_beats
        field = beat // field_beats
        frame_in_field, index = divmod(pos_in_field, TABLE_LEN)

        set_mask, clr_mask = shadow[pos_in_field]
        state = (state | set_mask) & ~clr_mask

        # Y DMA transfer-complete: the last YDAC word has just been loaded.
        if frame_in_field == YDAC_STEPS - 1 and index == 0:
            field_end_pending = True

        # Retrace crossing: apply the pending channel decision.
        if index == RETRACE_START and field_end_pending:
            field_end_pending = False
            if CHANNEL_MODE == CHANNEL_ALT:
                channel_is_b = not channel_is_b
            else:
                channel_is_b = (CHANNEL_MODE == CHANNEL_B)

        trace.append({
            "beat":    beat,
            "field":   field,
            "frame":   frame_in_field,
            "index":   index,
            "x":       XDAC[index],
            "y":       YDAC[frame_in_field],
            "m1pos":   1 if state & HSIO_MARKER1_POS else 0,
            "m1neg":   1 if state & HSIO_MARKER1_NEG else 0,
            "m2pos":   1 if state & HSIO_MARKER2_POS else 0,
            "m2neg":   1 if state & HSIO_MARKER2_NEG else 0,
            "blank":   1 if state & HSIO_BLANKING else 0,
            "relay_a": 0 if channel_is_b else 1,
            "relay_b": 1 if channel_is_b else 0,
        })

    return trace


# ------------------------------------------------------------------ SVG -----

W          = 1180
PAD_L      = 96
PAD_R      = 24
ROW_GAP    = 14
TITLE_H    = 30
SECTION_GAP = 34

FG    = "#1a1a1a"
GRID  = "#d8d8d8"
FRAME = "#b0b8c4"
COL   = {
    "y":     "#2f6fb0",
    "x":     "#b8502f",
    "blank": "#4a7f3f",
    "m1pos": "#8a4fa8",
    "m1neg": "#b06fc8",
    "m2pos": "#a8862f",
    "m2neg": "#c8a84f",
    "rel_a": "#1f7a7a",
    "rel_b": "#c04a6a",
}


def step_path(samples, x0, span, px_w, y_top, h, vmax):
    """Step-and-hold polyline: a DAC holds its value for the whole beat."""
    pts = []
    for i, v in enumerate(samples):
        xa = x0 + (i / span) * px_w
        xb = x0 + ((i + 1) / span) * px_w
        yy = y_top + h - (v / vmax) * h
        pts.append(f"{xa:.2f},{yy:.2f}")
        pts.append(f"{xb:.2f},{yy:.2f}")
    return " ".join(pts)


def draw_section(out, title, trace, lo, hi, y0, row_h, frame_marks):
    span  = hi - lo
    px_w  = W - PAD_L - PAD_R
    sub   = trace[lo:hi]

    out.append(f'<text x="{PAD_L}" y="{y0 - 10}" class="h">{title}</text>')

    rows = [
        ("YDAC 11:8",      [s["y"] >> 8 for s in sub], 15, COL["y"],     True),
        ("XDAC 11:8",      [s["x"] >> 8 for s in sub], 15, COL["x"],     True),
        ("BLANKING PB2",   [s["blank"] for s in sub],   1, COL["blank"], False),
        ("MARKER1_POS PB0",[s["m1pos"] for s in sub],   1, COL["m1pos"], False),
        ("MARKER1_NEG PB1",[s["m1neg"] for s in sub],   1, COL["m1neg"], False),
        ("MARKER2_POS PB3",[s["m2pos"] for s in sub],   1, COL["m2pos"], False),
        ("MARKER2_NEG PB4",[s["m2neg"] for s in sub],   1, COL["m2neg"], False),
        ("RELAY_A PB5",    [s["relay_a"] for s in sub], 1, COL["rel_a"], False),
        ("RELAY_B PB6",    [s["relay_b"] for s in sub], 1, COL["rel_b"], False),
    ]

    y = y0
    for label, data, vmax, colour, analog in rows:
        h = row_h if analog else row_h * 0.42

        out.append(f'<rect x="{PAD_L}" y="{y:.1f}" width="{px_w}" '
                   f'height="{h:.1f}" fill="#fafafa" stroke="{GRID}"/>')

        # frame boundaries, so the six X sweeps per field are countable
        for fb in frame_marks:
            if lo <= fb <= hi:
                fx = PAD_L + ((fb - lo) / span) * px_w
                out.append(f'<line x1="{fx:.2f}" y1="{y:.1f}" x2="{fx:.2f}" '
                           f'y2="{y + h:.1f}" stroke="{FRAME}" '
                           f'stroke-width="1" stroke-dasharray="3 3"/>')

        out.append(f'<polyline points="{step_path(data, PAD_L, span, px_w, y, h, vmax)}" '
                   f'fill="none" stroke="{colour}" stroke-width="1.6" '
                   f'stroke-linejoin="round"/>')

        out.append(f'<text x="{PAD_L - 10}" y="{y + h / 2 + 4:.1f}" '
                   f'class="lbl">{label}</text>')
        if analog:
            out.append(f'<text x="{PAD_L - 10}" y="{y + 10:.1f}" class="tick">15</text>')
            out.append(f'<text x="{PAD_L - 10}" y="{y + h:.1f}" class="tick">0</text>')

        y += h + ROW_GAP

    return y


def render(trace, path):
    field_beats = YDAC_STEPS * TABLE_LEN
    frame_marks = [f * TABLE_LEN for f in range(len(trace) // TABLE_LEN + 1)]

    body = []
    y = TITLE_H + 44

    y = draw_section(body,
                     f"{FIELDS} fields &#8212; {FIELDS} &#215; 6 frames &#215; 272 beats. "
                     f"Dashed lines are frame boundaries; the relays swap once per field.",
                     trace, 0, len(trace), y, 78, frame_marks)

    y += SECTION_GAP
    lo = SELECTED_TRACE * TABLE_LEN
    y = draw_section(body,
                     f"Zoom: field 0, step {SELECTED_TRACE} &#8212; the selected trace. "
                     f"Marker 1 at {X_MARKER1}, marker 2 at {X_MARKER2}. "
                     f"Relays static on A across the whole frame.",
                     trace, lo, lo + TABLE_LEN, y, 78, [])

    y += SECTION_GAP
    # The field boundary: last frame's retrace, where the relays actually move.
    edge = (YDAC_STEPS - 1) * TABLE_LEN
    y = draw_section(body,
                     "Zoom: the field 0 / field 1 boundary. The relay swap lands at "
                     "index 256 of the last frame &#8212; 16 beats early, inside "
                     "blanking, so the beam is dark while the optoMOS settles.",
                     trace, edge + 200, edge + TABLE_LEN + 72, y, 78, [field_beats])

    height = int(y + 46)

    hdr = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{height}" '
        f'viewBox="0 0 {W} {height}" font-family="ui-sans-serif,Segoe UI,Helvetica,Arial">',
        f'<rect width="{W}" height="{height}" fill="#ffffff"/>',
        '<style>'
        f'.h{{font-size:13px;fill:{FG};font-weight:600}}'
        f'.lbl{{font-size:11px;fill:{FG};text-anchor:end}}'
        '.tick{font-size:9px;fill:#888;text-anchor:end}'
        '.t{font-size:16px;font-weight:700;fill:#111}'
        '.s{font-size:11px;fill:#666}'
        '</style>',
        f'<text x="{PAD_L}" y="26" class="t">CurveController &#8212; simulated sweep output, ALT mode</text>',
        f'<text x="{PAD_L}" y="44" class="s">'
        f'X endpoint {X_SWEEP_END}, Y endpoint {Y_STEP_END}. '
        f'Selected_Trace = {SELECTED_TRACE}; markers at {X_MARKER1} and {X_MARKER2}. '
        f'DACs shown as bits 11:8.</text>',
        f'<text x="{PAD_L}" y="60" class="s">'
        f'720 Hz frame, 5.106 &#181;s per beat &#8212; a field is 8.33 ms, '
        f'so the relays toggle at 120 Hz and each channel is redrawn 60 times a second.</text>',
    ]

    nl = chr(10)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(nl.join(hdr + body) + nl + "</svg>" + nl)


# ------------------------------------------------------------- checks -------

def checks(trace):
    ok = True
    field_beats = YDAC_STEPS * TABLE_LEN

    def check(name, cond, detail=""):
        nonlocal ok
        ok = ok and cond
        print(f"  [{'ok ' if cond else 'FAIL'}] {name}{'  ' + detail if detail else ''}")

    print("XDAC")
    check("XDAC[0] == 0", XDAC[0] == 0, f"= {XDAC[0]}")
    check("XDAC[255] == endpoint", XDAC[255] == X_SWEEP_END, f"= {XDAC[255]}")
    check("retrace 256..271 all zero", all(v == 0 for v in XDAC[256:]))

    print("YDAC")
    check("YDAC[0] == 0", YDAC[0] == 0)
    check(f"YDAC[{YDAC_STEPS - 1}] == endpoint", YDAC[-1] == Y_STEP_END)
    print(f"         values: {YDAC}")

    def abs_frame(n):
        return trace[n * TABLE_LEN:(n + 1) * TABLE_LEN]

    total_frames = len(trace) // TABLE_LEN

    print(f"markers, Selected_Trace = {SELECTED_TRACE}")
    for n in range(total_frames):
        fr = abs_frame(n)
        carries = any(s["m1pos"] or s["m1neg"] or s["m2pos"] or s["m2neg"]
                      for s in fr)
        want = (n % YDAC_STEPS) == SELECTED_TRACE
        check(f"field {n // YDAC_STEPS} step {n % YDAC_STEPS}: "
              f"{'markers' if want else 'no markers':<10}", carries == want)

    sel = abs_frame(SELECTED_TRACE)
    check(f"MARKER1 pulses at {X_MARKER1} / {X_MARKER1 + 3}",
          all(sel[i]["m1pos"] for i in (X_MARKER1, X_MARKER1 + 1))
          and all(sel[i]["m1neg"] for i in (X_MARKER1 + 3, X_MARKER1 + 4)))
    check(f"MARKER2 pulses at {X_MARKER2} / {X_MARKER2 + 3}",
          all(sel[i]["m2pos"] for i in (X_MARKER2, X_MARKER2 + 1))
          and all(sel[i]["m2neg"] for i in (X_MARKER2 + 3, X_MARKER2 + 4)))
    check("the two markers do not overlap",
          not any(sel[i]["m1pos"] and sel[i]["m2pos"] for i in range(TABLE_LEN)))

    print("relays, ALT mode")
    check("A and B are always complementary",
          all(s["relay_a"] != s["relay_b"] for s in trace))
    check("starts on channel A", trace[0]["relay_a"] == 1)

    edges = [i for i in range(1, len(trace))
             if trace[i]["relay_a"] != trace[i - 1]["relay_a"]]
    check(f"one toggle per field ({len(edges)} in {FIELDS} fields)",
          len(edges) == FIELDS)

    for e in edges:
        f, rem = divmod(e, field_beats)
        fr, idx = divmod(rem, TABLE_LEN)
        check(f"toggle at beat {e} is in the last frame's retrace",
              fr == YDAC_STEPS - 1 and idx == RETRACE_START,
              f"(step {fr}, index {idx})")
        check(f"beam is blanked at beat {e}", trace[e]["blank"] == 1)

    print("one channel per field")
    for f in range(FIELDS):
        # sample mid-field, away from the boundary switch
        mid = f * field_beats + 2 * TABLE_LEN
        print(f"         field {f}: channel "
              f"{'B' if trace[mid]['relay_b'] else 'A'}")

    print("blanking, on every frame")
    bad = [n for n in range(total_frames)
           if not (all(abs_frame(n)[i]["blank"] for i in range(256, 271))
                   and not abs_frame(n)[271]["blank"]
                   and not any(abs_frame(n)[i]["blank"] for i in range(256)))]
    check("every frame blanks 256..270 only", not bad, f"bad: {bad}")

    return ok


def main():
    change_x_sweep(X_SWEEP_END)
    change_y_sweep(Y_STEP_END)
    change_x_marker(X_MARKER1)
    change_x_marker2(X_MARKER2)

    trace = run_fields(FIELDS)

    mode = {CHANNEL_A: "A", CHANNEL_B: "B", CHANNEL_ALT: "ALT"}[CHANNEL_MODE]
    print(f"{FIELDS} field(s) x {YDAC_STEPS} frames x {TABLE_LEN} beats "
          f"= {len(trace)} beats, channel mode {mode}")
    print()
    ok = checks(trace)

    path = sys.argv[1] if len(sys.argv) > 1 else "sweep_sim.svg"
    render(trace, path)
    print(f"\nwrote {path}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
