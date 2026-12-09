# Mercedes M256 electric auxiliary compressor (M60/1) — standalone CAN control

Reverse-engineering notes and tooling for running the Mercedes-Benz M256
electric auxiliary compressor (the "eBooster" / EQ Boost e-compressor, part
**A 256 090 27 00**, MB designation **M60/1**) **standalone over CAN**, outside
the car.

This is community/hobbyist interoperability work on a part you own. It contains
**no OEM firmware or code**, and deliberately does **not** touch diagnostic
security access (seed/key). Not affiliated with or endorsed by Mercedes-Benz or
BorgWarner.

> ⚠️ **48V and a spinning turbine.** This hardware runs on a 48V rail and the
> command here will physically spin the compressor. Current-limit your supply,
> clamp the unit, keep the inlet/outlet clear, and read the safety section of
> the config before sending anything.

## Status
- **Solved:** the command. `0x6D`, 8 bytes, every 10 ms. Byte 7 is a CRC-8
  (poly `0x1D`, init `0x05`) over bytes 0–6; byte 6 low nibble is a rolling
  counter (0–14). This has physically spun the unit on the bench.
- **Open:** standalone **arming**. The compressor only obeys the command when
  it's in its 48V-ready state (`0x17B` byte 2). From a cold bench start it sits
  in "12V-only" (`0x40`) and ignores the valid command. Bench power sequencing
  does **not** move it — the trigger is other messages the engine ECU sends,
  which a car CAN capture will reveal (planned on an M256 GLE53).

## Contents
| File | What it is |
|---|---|
| `m60_compressor_can_config.yaml` | The spec: device, bus, pinout, the confirmed command, status decode, the open problem, safety. **Start here.** |
| `m60.py` | Dependency-free Python: build valid command frames, decode `0x6B`/`0x17B` status, brute-force an unknown CRC-8 over a capture. `python3 m60.py` runs a self-test. |
| `m60.dbc` | CAN database for SavvyCAN / Vector / python-can / cantools. |
| `firmware/m60_logger.ino` | Teensy 4.x listen-only CAN→SD logger for capturing a car. |
| `firmware/m60_probe.ino` | Teensy 4.x bench discovery tool (how the command was found; messy but complete). |

## Quick start
```bash
python3 m60.py
```
```python
from m60 import build_command, decode_17b, find_crc8
build_command([0x11]*6, 0)            # -> [0x11,0x11,0x11,0x11,0x11,0x11,0x10,0x1C]
decode_17b([0,0,0x40,0xC8,0,0,0,0])   # -> armed: False (12V-only)
```

## Hardware notes
Teensy 4.x on a CAN transceiver, classic CAN @ 500 kbit/s, 11-bit IDs. The
compressor sits on a private bus wired directly between the engine ECU and the
unit — **not** the OBD port — so captures are backprobed at the compressor's
4-pin signal plug (pins 2 = CAN-L, 3 = CAN-H). Full pinout in the YAML.

## Contributions
Findings, captures, and corrections welcome — especially a car-side CAN log that
shows the arming handshake. Open an issue or PR.

## License
MIT — see `LICENSE`.
