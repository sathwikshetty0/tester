# Tiny AVR assembler + simulator for the Nano test program (ATmega328P @16 MHz)
# Program: disable WDT, UART 9600 8N1, reply to every received byte with its bit-complement,
# toggle D13 LED on each byte, and blink D13 (~1.7 Hz) when idle.

prog = [
    ("label", "start"),
    ("ldi", 16, 0x00),
    ("out", 0x34, 16),        # MCUSR = 0
    ("ldi", 17, 0x18),
    ("sts", 0x60, 17),        # WDTCSR = WDCE|WDE
    ("sts", 0x60, 16),        # WDTCSR = 0  (watchdog off)
    ("ldi", 16, 0x20),
    ("out", 0x04, 16),        # DDRB = PB5 (D13) output
    ("ldi", 16, 0x00),
    ("sts", 0xC5, 16),        # UBRR0H = 0
    ("ldi", 16, 103),
    ("sts", 0xC4, 16),        # UBRR0L = 103 -> 9600 baud
    ("ldi", 16, 0x00),
    ("sts", 0xC0, 16),        # UCSR0A = 0 (clear U2X left by bootloader)
    ("ldi", 16, 0x06),
    ("sts", 0xC2, 16),        # UCSR0C = 8N1
    ("ldi", 16, 0x18),
    ("sts", 0xC1, 16),        # UCSR0B = RXEN|TXEN
    ("clr", 24), ("clr", 25), ("clr", 26),
    ("label", "loop"),
    ("lds", 17, 0xC0),
    ("sbrs", 17, 7),          # RXC0?
    ("rjmp", "blink"),
    ("lds", 18, 0xC6),        # r18 = UDR0
    ("com", 18),              # r18 = ~r18
    ("label", "txw"),
    ("lds", 17, 0xC0),
    ("sbrs", 17, 5),          # UDRE0?
    ("rjmp", "txw"),
    ("sts", 0xC6, 18),        # UDR0 = ~byte
    ("sbi", 0x03, 5),         # toggle LED
    ("label", "blink"),
    ("adiw", 24, 1),
    ("brne", "loop"),
    ("inc", 26),
    ("cpi", 26, 8),
    ("brne", "loop"),
    ("clr", 26),
    ("sbi", 0x03, 5),         # PINB write -> toggle PB5
    ("rjmp", "loop"),
]

# ---- second program: plain LED blink (D13 1 s period), loaded at the end of the Nano test ----
blink = [
    ("label", "start"),
    ("ldi", 16, 0x00),
    ("out", 0x34, 16),        # MCUSR = 0
    ("ldi", 17, 0x18),
    ("sts", 0x60, 17),        # WDTCSR = WDCE|WDE
    ("sts", 0x60, 16),        # WDTCSR = 0  (watchdog off)
    ("ldi", 16, 0x20),
    ("out", 0x04, 16),        # DDRB = PB5 (D13) output
    ("label", "loop"),
    ("sbi", 0x03, 5),         # toggle LED -> 5 s ON, 5 s OFF
    ("ldi", 27, 10),          # 10 x 508 ms = 5.08 s
    ("label", "l3"),
    ("ldi", 26, 31),          # 31 x 65536 x 4 cycles = 508 ms
    ("label", "outer"),
    ("clr", 24), ("clr", 25),
    ("label", "inner"),
    ("adiw", 24, 1),
    ("brne", "inner"),
    ("dec", 26),
    ("brne", "outer"),
    ("dec", 27),
    ("brne", "l3"),
    ("rjmp", "loop"),
]
import sys
BLINK = len(sys.argv) > 1 and sys.argv[1] == "blink"
if BLINK: prog = blink

def size(ins):
    return 0 if ins[0] == "label" else (2 if ins[0] in ("sts", "lds") else 1)

labels, pc = {}, 0
for ins in prog:
    if ins[0] == "label": labels[ins[1]] = pc
    pc += size(ins)

words, pc, listing = [], 0, []
for ins in prog:
    op = ins[0]
    if op == "label":
        listing.append(f"{ins[1]}:"); continue
    w = []
    if op == "ldi":
        d, K = ins[1], ins[2]; assert 16 <= d <= 31
        w = [0xE000 | ((K & 0xF0) << 4) | ((d - 16) << 4) | (K & 0x0F)]
    elif op == "cpi":
        d, K = ins[1], ins[2]
        w = [0x3000 | ((K & 0xF0) << 4) | ((d - 16) << 4) | (K & 0x0F)]
    elif op == "out":
        A, r = ins[1], ins[2]
        w = [0xB800 | ((A & 0x30) << 5) | (r << 4) | (A & 0x0F)]
    elif op == "sts":
        k, r = ins[1], ins[2]; w = [0x9200 | (r << 4), k]
    elif op == "lds":
        d, k = ins[1], ins[2]; w = [0x9000 | (d << 4), k]
    elif op == "sbrs":
        r, b = ins[1], ins[2]; w = [0xFE00 | (r << 4) | b]
    elif op == "com":
        w = [0x9400 | (ins[1] << 4)]
    elif op == "dec":
        w = [0x940A | (ins[1] << 4)]
    elif op == "inc":
        w = [0x9403 | (ins[1] << 4)]
    elif op == "clr":
        d = ins[1]; w = [0x2400 | ((d & 0x10) << 5) | ((d & 0x10) << 4) | ((d & 0x0F) << 4) | (d & 0x0F)]
    elif op == "sbi":
        A, b = ins[1], ins[2]; w = [0x9A00 | (A << 3) | b]
    elif op == "adiw":
        d, K = ins[1], ins[2]; w = [0x9600 | ((K & 0x30) << 2) | (((d - 24) // 2) << 4) | (K & 0x0F)]
    elif op == "rjmp":
        k = labels[ins[1]] - (pc + 1); assert -2048 <= k < 2048
        w = [0xC000 | (k & 0x0FFF)]
    elif op == "brne":
        k = labels[ins[1]] - (pc + 1); assert -64 <= k < 64
        w = [0xF401 | ((k & 0x7F) << 3)]
    else:
        raise ValueError(op)
    listing.append(f"  {pc*2:04X}: {' '.join(f'{x:04X}' for x in w):10s} {op} {', '.join(str(a) for a in ins[1:])}")
    words += w; pc += len(w)

code = []
for w in words: code += [w & 0xFF, w >> 8]

# ---------------- simulator ----------------
def simulate(rx_bytes, cycles=3_000_000):
    R = [0] * 32; io = {}; Z = False; C = False; p = 0; tx = []; rxq = list(rx_bytes)
    led_toggles = 0; cyc = 0; stats = {}; global toggle_cycles; toggle_cycles = []
    def rd(a):
        if a == 0xC0: return (0x80 if rxq else 0) | 0x20
        if a == 0xC6: return rxq.pop(0)
        return io.get(a, 0)
    def wr(a, v):
        nonlocal led_toggles
        if a == 0xC6: tx.append(v)
        io[a] = v
    while cyc < cycles:
        w = words[p]
        if (w & 0xF000) == 0xE000:
            R[16 + ((w >> 4) & 15)] = ((w >> 4) & 0xF0) | (w & 15); p += 1; cyc += 1
        elif (w & 0xF000) == 0x3000:
            d = 16 + ((w >> 4) & 15); K = ((w >> 4) & 0xF0) | (w & 15); Z = R[d] == K; p += 1; cyc += 1
        elif (w & 0xF800) == 0xB800:
            A = ((w >> 5) & 0x30) | (w & 15); wr(A + 0x20, R[(w >> 4) & 31]); p += 1; cyc += 1
        elif (w & 0xFE0F) == 0x9200:
            wr(words[p + 1], R[(w >> 4) & 31]); p += 2; cyc += 2
        elif (w & 0xFE0F) == 0x9000:
            R[(w >> 4) & 31] = rd(words[p + 1]); p += 2; cyc += 2
        elif (w & 0xFE08) == 0xFE00:
            if R[(w >> 4) & 31] & (1 << (w & 7)):
                nxt = words[p + 1]; p += 3 if (nxt & 0xFC0F) in (0x9000, 0x9200) else 2; cyc += 2
            else: p += 1; cyc += 1
        elif (w & 0xFE0F) == 0x9400:
            d = (w >> 4) & 31; R[d] = (~R[d]) & 0xFF; p += 1; cyc += 1
        elif (w & 0xFE0F) == 0x940A:
            d = (w >> 4) & 31; R[d] = (R[d] - 1) & 0xFF; Z = R[d] == 0; p += 1; cyc += 1
        elif (w & 0xFE0F) == 0x9403:
            d = (w >> 4) & 31; R[d] = (R[d] + 1) & 0xFF; Z = R[d] == 0; p += 1; cyc += 1
        elif (w & 0xFC00) == 0x2400:
            d = (w >> 4) & 31; R[d] = 0; Z = True; p += 1; cyc += 1
        elif (w & 0xFF00) == 0x9A00:
            A = (w >> 3) & 31; b = w & 7
            if A == 0x03 and b == 5: led_toggles += 1; toggle_cycles.append(cyc)
            p += 1; cyc += 2
        elif (w & 0xFF00) == 0x9600:
            d = 24 + ((w >> 4) & 3) * 2; K = ((w >> 2) & 0x30) | (w & 15)
            v = (R[d] | (R[d + 1] << 8)) + K; R[d] = v & 0xFF; R[d + 1] = (v >> 8) & 0xFF
            Z = (v & 0xFFFF) == 0; p += 1; cyc += 2
        elif (w & 0xF000) == 0xC000:
            k = w & 0xFFF; k = k - 4096 if k & 0x800 else k; p += 1 + k; cyc += 2
        elif (w & 0xFC07) == 0xF401:
            k = (w >> 3) & 0x7F; k = k - 128 if k & 0x40 else k
            if not Z: p += 1 + k; cyc += 2
            else: p += 1; cyc += 1
        else:
            raise ValueError(f"bad op {w:04X} at {p}")
    return tx, led_toggles, io

if BLINK:
    tx, tog, io = simulate([], cycles=16_000_000 * 21)  # 21 s of CPU time
    assert io[0x24] == 0x20 and io[0x60] == 0 and tx == []
    gaps = [(b - a) / 16e6 * 1000 for a, b in zip(toggle_cycles, toggle_cycles[1:])]
    print("blink OK: toggles", tog, "in 21 s, ON/OFF time ms:", [round(g, 1) for g in gaps])
    assert all(4900 < g < 5200 for g in gaps) and len(gaps) >= 3
else:
    pat = [0x5A, 0x00, 0xFF, 0x55, 0xAA, 0x01, 0x80, ord('N')]
    tx, tog, io = simulate(pat, cycles=16_000_000)   # 1 s of CPU time
    assert tx == [(~b) & 0xFF for b in pat], tx
    assert io[0xC4] == 103 and io[0xC1] == 0x18 and io[0xC2] == 0x06 and io[0x24] == 0x20 and io[0x60] == 0
    print("echo OK:", [hex(x) for x in tx])
    print("LED toggles in 1 s:", tog, "(", (tog - len(pat)) / 2, "Hz idle blink )")
print("\n".join(listing))
print(len(code), "bytes")
lines = []
for i in range(0, len(code), 12):
    lines.append("  " + ",".join(f"0x{b:02X}" for b in code[i:i + 12]) + ",")
open("nano_blink.inc" if BLINK else "nano_app.inc", "w").write("\n".join(lines))
print("\n".join(lines))
