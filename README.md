# M60/1 Electric Supercharger — Standalone CAN Control Kit (Cracked)

Bench-verified standalone control kit for the **Mercedes M256 48V BorgWarner eBooster** (`M60/1`, `A 256 090 27 00`) on Teensy 4.1 (`CAN3`, 500 kbps classic CAN).

## Summary of What We Cracked (2026-12-08)
1. **Standalone Arming (No Car Capture Needed):**
   - `0x17B` byte 2 is **Inverter Temperature (`raw - 40 °C`)**, *not* an arming state gate (watched live walking `0x3F`=23°C → `0x42`=26°C while running).
   - Real readiness/fault bits live in `0x6B`: byte 0 bit 1 (`0x02`) = 48V undervoltage, byte 0 bit 0 (`0x01`) = active/coasting, **byte 1 bit 7 (`0x80`) = latched fault (`FAULT80!`)**.
   - **Arming rule:** Stream a valid-CRC standby frame — bytes `00 00 00 00 00 00 0X`, where the last data byte's low nibble `X` is the rolling counter, followed by the CRC byte (full frame `00 00 00 00 00 00 00 34` at `ctr=0`) — for `>=300 ms`, then command speed for `>=300 ms` (sensorless rotor alignment takes `~270 ms` before spin-up).
2. **Software CAN Fault Reset (`0x0004`):**
   - Pulsing **`00 00 04 00 00 00 0X`** (`byte 2 bit 2`; last byte low nibble `X` = counter) for ~100 ms once `spd16 == 0` clears `0x6B` byte 1 `0x80` (`FAULT80!`) in software over CAN—no 12V power cycle needed.
3. **16-Bit Little-Endian Speed Control (`bytes 2..3`):**
   - `raw16 = d[2] | (d[3] << 8)`: `0x0000` = Stop, `0x0004` = Clear Fault80, `~0x0060` = closed-loop run floor, `0x0100+` = high-speed driven range.
   - `bytes 0, 1, 4, 5` and `byte 6` high nibble (`0x00..0xFF`) were swept both at `0x0060` and under driven load at `0x0100`: **none act as an external current/ramp clamp** (the unit appears to enforce its own internal current limit; an internal $I^2 t$ thermal derating — "tapers after ~25 rapid starts, recovers in ~20 s" — is **inferred, not yet isolated by a dedicated test**).
   - **Gateway strategy:** Implement soft-start and gentle decel by slew-limiting `bytes 2..3` LE in the Teensy gateway (`+3/-3 counts per 10 ms`).

## Files
- `firmware/m60_crack.ino` — Teensy 4.1 control firmware: arming, software fault-reset (byte 2 bit 2), byte/nibble knockout, and an interactive armed `run` console for live throttle (`go`, `run` → `all B0..B6`). A `sweep16` curve-mapper and a control dashboard are coming in the next update.
- `firmware/m60_probe.ino`, `firmware/m60_logger.ino` — original discovery tool and listen-only CAN→SD logger (for capturing a car).
- `m60_compressor_can_config.yaml` — Complete protocol & operational spec.
- `m60.py` — Dependency-free Python library (`build_speed_command`, `build_fault_clear`, `slew_speed_stream`, `decode_6b`, `decode_17b`).
- `m60.dbc` — SavvyCAN / Vector CAN database.

## Next Step on 48V Battery Pack
1. Connect via precharged contactor + fuse (remove bench 1-quadrant PSU limit so pack sinks regen).
2. Open the Serial Monitor at `115200` and run (commands in the published `m60_crack.ino`):
   - `go 1500 00 00 80 00 00 00 00` then `go 1500 00 00 C0 00 00 00 00` — pre-armed speed steps with a clean ramp-down; read `peakSpd16` / `cur` / `Vmax` in each summary.
   - `run` → `all 00 00 80 00 00 00 00` → `all 00 00 C0 00 00 00 00` → `z` → `q` — interactive armed throttle.
   - **Safety:** always ramp to `z` / `q` and confirm `spd16 = 0x0` before opening the 48V contactor.
   - RPM is still **raw counts** — calibrate rpm/count with a tach or optical strobe on the pack.

## Not yet bench-verified (treat as estimates, confirm on the 48V pack)
- **RPM scaling.** Everything is raw speed/current *counts*; there is no calibrated rpm/count factor. The bench was current-limited, so peak counts were **not** top speed — don't back-derive RPM from them.
- **Magnet material** ("SmCo") and the exact **$I^2 t$ derating** figures are inferred, not measured.
- **`0x6B` byte 7** as a second temperature is a soft assignment (it barely moved in the logs).
- **Status speed endianness** (decoded big-endian) only matters above 255 counts — confirm against the little-endian command at real speed.
- **`0x6D` bytes 0/1/4/5** read as "no external clamp," but were only swept at two speed points.

## Context
Reverse-engineered for a standalone build; **no OEM firmware or code** is included, and diagnostic security access (seed/key) was deliberately not touched. Not affiliated with Mercedes-Benz or BorgWarner. 48V and a spinning turbine — current-limit your supply, clamp the unit, keep the inlet/outlet clear. Contributions and corrections welcome, especially a car-side CAN capture that confirms the ME's native arming sequence.
