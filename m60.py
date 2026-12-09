#!/usr/bin/env python3
"""
m60.py - Mercedes M256 electric auxiliary compressor (M60/1) CAN helper.

Dependency-free. Builds valid 0x6D command frames (CRC-8 + rolling counter),
decodes the 0x6B / 0x17B status frames, and brute-forces an unknown CRC-8 over
a capture (useful when the December car log turns up other ME messages).

Run it directly to execute the self-test:  python3 m60.py

Status: the COMMAND is confirmed (it spun the unit). Standalone ARMING is not
solved - see m60_compressor_can_config.yaml -> arming_gate. Don't rabbit-hole on
bench power sequencing; that path is exhausted. The missing piece is the set of
messages the engine ECU sends, which the car capture will reveal.
"""

# --- command checksum --------------------------------------------------------
# CRC-8, poly 0x1D, init 0x05, MSB-first, no reflection, no final XOR, over the
# first 7 bytes. init 0x05 was the ONLY accepted start value out of 0..255.
CRC_POLY = 0x1D
CRC_INIT = 0x05

def _crc_table(poly=CRC_POLY):
    tab = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ poly) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        tab.append(c)
    return tab

_TAB = _crc_table()

def crc8(data7, poly=CRC_POLY, init=CRC_INIT):
    """CRC-8 over the 7 payload bytes -> value for byte 7."""
    tab = _TAB if poly == CRC_POLY else _crc_table(poly)
    c = init
    for b in data7:
        c = tab[c ^ b]
    return c

# --- command frame builder ---------------------------------------------------
def build_command(payload6, counter, high_nibble=0x1):
    """
    Build an 8-byte 0x6D frame.
      payload6    : 6 data bytes (bytes 0..5). The confirmed spin used [0x11]*6.
      counter     : 0..14, placed in byte 6 low nibble.
      high_nibble : byte 6 high nibble (was 0x1 during the spin; effect unknown).
    Returns a list of 8 ints. Byte 7 is the CRC.
    """
    if len(payload6) != 6:
        raise ValueError("payload6 must be exactly 6 bytes")
    if not 0 <= counter <= 14:
        raise ValueError("counter must be 0..14 (0xF unverified)")
    b6 = ((high_nibble & 0xF) << 4) | (counter & 0xF)
    d = list(payload6) + [b6]
    return d + [crc8(d)]

def command_stream(payload6, high_nibble=0x1, start_counter=0):
    """Infinite generator of frames with the counter rolling 0..14. Send at 10 ms."""
    c = start_counter % 15
    while True:
        yield build_command(payload6, c, high_nibble)
        c = (c + 1) % 15

# --- status decoders ---------------------------------------------------------
STATE_LABELS = {
    0x40: "12V-only (48V not accepted - NOT armed)",
    0x41: "12V-only (bit0 flicker)",
    0x43: "48V, command stream being accepted",
    0x44: "48V idle / ready",
    0x45: "48V idle / ready",
    0x3F: "running",
}

def decode_6b(data8):
    """Decode 0x6B STATUS_FAST."""
    return {
        "command_missing":        bool(data8[0] & 0x40),  # ~120 ms after cmd stops
        "no_command_since_power":  bool(data8[1] & 0x40),
        "speed_raw":              data8[3],                # climbs during spin; scale unknown
        "current_raw":            data8[5],                # 00->03 during spin; scale unknown
    }

def decode_17b(data8):
    """Decode 0x17B STATUS_IDENT."""
    state = data8[2]
    return {
        "counter":     data8[1] & 0x1F,
        "state":       state,
        "state_label": STATE_LABELS.get(state, "unknown"),
        "armed":       state not in (0x40, 0x41),
        "volts_48":    round(data8[3] * 0.25, 2),         # 0xC8 = 50.0 V
    }

# --- generic CRC-8 finder (for the car capture) ------------------------------
def find_crc8(frames, crc_index=-1, data_slice=slice(0, 7)):
    """
    Brute-force CRC-8 params over a set of frames (each a list/bytes of 8).
    Tries every poly 0x00..0xFF and init 0x00..0xFF; returns the (poly, init)
    pairs for which crc(frame[data_slice]) == frame[crc_index] for ALL frames.
    Handy when the capture exposes another ME message with its own checksum.
    """
    hits = []
    frames = [list(f) for f in frames]
    for poly in range(256):
        tab = _crc_table(poly)
        for init in range(256):
            ok = True
            for f in frames:
                c = init
                for b in f[data_slice]:
                    c = tab[c ^ b]
                if c != f[crc_index]:
                    ok = False
                    break
            if ok:
                hits.append((poly, init))
    return hits

# --- self-test ---------------------------------------------------------------
def _selftest():
    # worked examples from the bench (data bytes 0..6 -> expected byte 7)
    cases = [
        ([0x11]*6 + [0x10], 0x1C),
        ([0x11]*6 + [0x11], 0x01),
        ([0x11]*6 + [0x12], 0x26),
        ([0x11]*6 + [0x13], 0x3B),
        ([0x00]*7,          0x34),
    ]
    for d7, want in cases:
        got = crc8(d7)
        assert got == want, "CRC mismatch for %s: got %02X want %02X" % (d7, got, want)
    # the confirmed spin frame, counter 0
    frame = build_command([0x11]*6, 0)
    assert frame == [0x11,0x11,0x11,0x11,0x11,0x11,0x10,0x1C], frame
    # counter rolls 0..14 then wraps
    seq = [f[6] & 0xF for f, _ in zip(command_stream([0]*6), range(16))]
    assert seq == list(range(15)) + [0], seq
    # decoders
    assert decode_17b([0,0,0x40,0xC8,0,0,0,0])["armed"] is False
    assert decode_17b([0,0,0x44,0xC8,0,0,0,0])["armed"] is True
    assert decode_17b([0,0,0x44,0xC8,0,0,0,0])["volts_48"] == 50.0
    assert decode_6b([0x40,0x40,0,0x70,0,0x03,0,0])["speed_raw"] == 0x70
    # the finder recovers our own params from valid frames
    frames = [build_command([0x11]*6, c) for c in range(15)]
    assert (0x1D, 0x05) in find_crc8(frames), "finder failed"
    print("m60.py self-test: all checks passed")

if __name__ == "__main__":
    _selftest()
    print("\nexample confirmed spin frame (counter 0):")
    print("  " + " ".join("%02X" % b for b in build_command([0x11]*6, 0)))
