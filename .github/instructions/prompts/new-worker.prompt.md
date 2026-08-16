---
name: new-worker
description: Scaffold a new QObject worker that runs on its own QThread.
argument-hint: describe what the worker should do
agent: agent
---

# Scaffold a threaded worker

Create a new worker for: ${input:purpose:what should this worker do?}

Follow the architecture in [AGENTS.md](../../AGENTS.md) and the worker pattern
in the Python instructions. Produce:

1. A `QObject` subclass in `core/`, with:
   - Typed `Signal` declarations for everything it emits
   - `@Slot()`-decorated `start()` and `stop()` methods
   - A `_running` flag checked in the work loop
   - Explicit exception handling around any I/O, emitting an error signal
     rather than raising across the thread boundary
2. The wiring code for `main.py` — `QThread` creation, `moveToThread()`,
   `started` connection, and the shutdown sequence
   (`stop()` → `quit()` → `wait()`)
3. A note on which signals must connect to GUI slots and which must not

Do not construct any widget inside the worker. Do not subclass `QThread`.
Do not use `time.sleep()` in the work loop — use the `_running` flag with a
short poll interval so `stop()` takes effect promptly.