---
name: Arduino firmware
description: Conventions for the servo controller sketch.
applyTo: "**/*.{ino,cpp,h}"
---

# Firmware conventions

## Protocol

- Baud 115200, must match the host constant.
- One command per line: six integers separated by commas, terminated by `\n`:
  `thumb,index,middle,ring,pinky,wrist`
- Parse with a fixed `char` buffer and `strtok`. Never use `String` — heap
  fragmentation will crash an Uno after a few hours of streaming.
- Discard any malformed line silently. A partial line must not move a servo.

## Safety invariants

These are the reason the firmware exists as a separate layer — enforce them
here even though the host also clamps:

- Hard per-servo `MIN_ANGLE` / `MAX_ANGLE` constants, applied with `constrain()`
  as the last operation before `write()`. The host is not trusted.
- Watchdog: if no valid line has arrived for `TIMEOUT_MS` (500), move all
  servos to `NEUTRAL` and stay there until a new line arrives.
- Slew limiting: no servo moves more than `MAX_STEP_DEG` per update, so a
  bad packet cannot slam a joint to its stop.
- On startup, attach servos and write `NEUTRAL` before entering the loop.

## Style

- Servo config lives in one `const` array of structs (pin, min, max, invert),
  indexed by an enum — not six loose variables.
- The main loop is non-blocking. No `delay()` anywhere; use `millis()` deltas.
- Update servos on a fixed interval (20 ms) rather than immediately on parse.
- Keep serial reading incremental — one `Serial.read()` per loop iteration into
  the buffer, never a blocking `readStringUntil`.