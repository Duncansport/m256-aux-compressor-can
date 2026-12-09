#!/usr/bin/env python3
"""
m60.py - Mercedes M256 electric auxiliary compressor (M60/1) CAN helper.

Bench-verified standalone protocol (2026-12-08):
  - 0x6D (10 ms, 8 bytes, ME -> M60/1):
      * bytes 2..3 (LE16): Target Speed (`d[2] | (d[3] << 8)`) + Fault Clear (`0x0004`):
          - 0x0000  = Standby / Stop (stream >=300 ms to pre-arm; hold until speed==0 before opening contactor)
          - 0x0004  = Software CAN Fault Reset (clears 0x6B byte 1 bit 7 `FAULT80!` when speed==0)
          - ~0x0060 = Closed-loop run floor (below ~0x0060 start-kicks and coasts)
          - >=0x0060 = Closed-loop target speed (slew-limit in gateway for soft-start & regen control)
      * bytes 0, 1, 4, 5, byte 6 high nibble: 0x00 (swept 0x00..0xFF; no current/ramp clamp)
      * byte 6 low nibble: rolling counter 0..14 (mod 15)
      * byte 7: CRC-8 (poly 0x1D, init 0x05, xorout 0x00) over bytes 0..6
  - 0x6B (10 ms, M60/1 -> ME): fast status, 48V UV, FAULT80!, 16-bit BE speed & current, thermal model
  - 0x17B (100 ms, M60/1 -> ME): muxed HW/SW/Part ASCII ID, Inverter PCB temp (raw - 40 C), 48V rail (0.25 V/bit)

NOT YET CALIBRATED / VERIFIED (see README caveats): speed & current are RAW COUNTS
(no rpm/count factor - bench was current-limited, so peak counts were not max speed);
status-speed endianness (decoded BE here) is only distinguishable above 255 counts;
0x6B byte 7 temperature is a soft assignment. Confirm all of these on the 48V pack.
"""

CRC_POLY = 0x1D
CRC_INIT = 0x05
CMD_FAULT_CLEAR = 0x0004
CMD_MIN_CLOSED_LOOP = 0x0060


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
    """CRC-8 over bytes 0..6 -> value for byte 7."""
    tab = _TAB if poly == CRC_POLY else _crc_table(poly)
    c = init
    for b in data7:
        c = tab[c ^ b]
    return c


def build_command(payload6, counter, high_nibble=0x0, ctr_mod=15):
    """Build a raw 8-byte 0x6D frame from 6 payload bytes + counter."""
    if len(payload6) != 6:
        raise ValueError("payload6 must be exactly 6 bytes")
    if ctr_mod not in (15, 16):
        raise ValueError("ctr_mod must be 15 or 16")
    if not 0 <= counter < ctr_mod:
        raise ValueError(f"counter must be 0..{ctr_mod - 1}")
    b6 = ((high_nibble & 0xF) << 4) | (counter & 0xF)
    d = list(payload6) + [b6]
    return d + [crc8(d)]


def build_speed_command(speed_raw16, counter, ctr_mod=15):
    """Build a 0x6D frame for a 16-bit little-endian speed command in bytes 2..3."""
    if not 0 <= speed_raw16 <= 0xFFFF:
        raise ValueError("speed_raw16 must be 0..65535")
    b2 = speed_raw16 & 0xFF
    b3 = (speed_raw16 >> 8) & 0xFF
    return build_command([0x00, 0x00, b2, b3, 0x00, 0x00], counter, high_nibble=0x0, ctr_mod=ctr_mod)


def build_standby(counter, ctr_mod=15):
    """Build a valid-CRC zero/standby 0x6D frame (0x0000)."""
    return build_speed_command(0x0000, counter, ctr_mod=ctr_mod)


def build_fault_clear(counter, ctr_mod=15):
    """Build a software CAN fault-reset 0x6D frame (00 00 04 00 00 00 0c CRC)."""
    return build_speed_command(CMD_FAULT_CLEAR, counter, ctr_mod=ctr_mod)


def slew_speed_stream(target_fn, step_up=3, step_down=3, prearm_frames=40, start_counter=0):
    """
    Gateway-style 10 ms generator with zero pre-arm and slew-rate-limited speed transitions.
    `target_fn(frame_idx)` returns the desired `speed_raw16` at each 10 ms tick.
    """
    c = start_counter % 15
    cur = 0
    for idx in range(prearm_frames):
        yield build_standby(c)
        c = (c + 1) % 15
    idx = prearm_frames
    while True:
        tgt = max(0, min(0xFFFF, int(target_fn(idx))))
        if cur < tgt:
            cur = min(tgt, cur + step_up)
        elif cur > tgt:
            cur = max(tgt, cur - step_down)
        yield build_speed_command(cur, c)
        c = (c + 1) % 15
        idx += 1


def decode_6b(data8):
    """Decode 0x6B STATUS_FAST (10 ms)."""
    spd16 = (data8[2] << 8) | data8[3]
    cur16 = (data8[4] << 8) | data8[5]
    b0, b1 = data8[0], data8[1]
    return {
        "command_missing":        bool(b0 & 0x40),
        "undervoltage_48v":       bool(b0 & 0x02),
        "active_or_coasting":     bool(b0 & 0x01),
        "fault_latched":          bool(b1 & 0x80),
        "no_command_since_power": bool(b1 & 0x40),
        "ready_48v":              not bool(b0 & 0x02) and not bool(b1 & 0x80),
        "speed_raw16":            spd16,
        "speed_raw":              data8[3],
        "current_raw16":          cur16,
        "current_raw":            data8[5],
        "thermal_temp_c":         data8[7] - 40,
    }


def decode_17b(data8):
    """Decode 0x17B STATUS_IDENT (100 ms)."""
    raw_t = data8[2]
    return {
        "ident_char": chr(data8[0]) if 32 <= data8[0] < 127 else None,
        "counter":    data8[1] & 0x1F,
        "temp_raw":   raw_t,
        "temp_c":     raw_t - 40,
        "volts_48":   round(data8[3] * 0.25, 2),
    }


def find_crc8(frames, crc_index=-1, data_slice=slice(0, 7)):
    """Brute-force CRC-8 (poly, init) over a list of 8-byte frames."""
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


def _selftest():
    cases = [
        ([0x11] * 6 + [0x10], 0x1C),
        ([0x11] * 6 + [0x11], 0x01),
        ([0x11] * 6 + [0x12], 0x26),
        ([0x11] * 6 + [0x13], 0x3B),
        ([0x00] * 7,          0x34),
    ]
    for d7, want in cases:
        assert crc8(d7) == want

    assert build_command([0x11] * 6, 0, high_nibble=0x1) == [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x10, 0x1C]
    assert build_standby(0) == [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x34]
    assert build_fault_clear(0)[:6] == [0x00, 0x00, 0x04, 0x00, 0x00, 0x00]
    assert build_speed_command(0x0120, 3)[:6] == [0x00, 0x00, 0x20, 0x01, 0x00, 0x00]

    gen = slew_speed_stream(lambda i: 0x0060 if i < 60 else 0x0000, step_up=0x20, step_down=0x20, prearm_frames=5)
    sample = [next(gen) for _ in range(10)]
    assert [f[2] for f in sample[:8]] == [0, 0, 0, 0, 0, 0x20, 0x40, 0x60]

    assert decode_17b([0, 0, 0x42, 0xBE, 0, 0, 0, 0])["temp_c"] == 26
    assert decode_6b([0x01, 0x80, 0, 0x5A, 0, 0x0A, 0, 0x3F])["fault_latched"] is True
    print("m60.py self-test: all checks passed")


if __name__ == "__main__":
    _selftest()
