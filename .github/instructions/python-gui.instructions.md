---
name: Python / PySide6
description: Conventions for the desktop app, vision pipeline, and serial layer.
applyTo: "**/*.py"
---

# Python conventions

## PySide6

- Import from `PySide6.QtWidgets`, `PySide6.QtCore`, `PySide6.QtGui` — never
  `PyQt5`, `PyQt6`, or the `qtpy` shim.
- Signals are class attributes: `frame_ready = Signal(QImage)`. Declare the
  payload type explicitly; never use a bare `Signal()` for data.
- Slots are decorated with `@Slot(...)` matching the signal signature.
- Build layouts in code (`QVBoxLayout`, `QGridLayout`). No `.ui` files, no
  `pyside6-uic` step.
- Widget construction happens only in the GUI thread, including in workers'
  constructors — construct the worker before `moveToThread()`, and let it own
  no widgets at all.

## Worker pattern

Every worker follows this shape:

```python
class SomeWorker(QObject):
    finished = Signal()

    def __init__(self, state: AngleState) -> None:
        super().__init__()
        self._state = state
        self._running = False

    @Slot()
    def start(self) -> None:
        self._running = True
        ...

    @Slot()
    def stop(self) -> None:
        self._running = False
```

Wire it up with `thread.started.connect(worker.start)` and shut down via
`worker.stop()` → `thread.quit()` → `thread.wait()`.

## Shared state

- All reads and writes of `AngleState` go through its lock. Never expose a
  mutable field for direct access; use methods that acquire the lock.
- The lock is held for assignment only — never across I/O or computation.

## Vision

- Landmark indices: wrist 0, thumb tip 4, index tip 8, middle tip 12,
  ring tip 16, pinky tip 20, middle MCP 9.
- Guard for the no-hand-detected case on every access — `result.gestures` and
  `result.hand_landmarks` are empty lists, not `None`, when nothing is found.

## Serial

- Enumerate ports with `serial.tools.list_ports.comports()`.
- Open with `timeout=0.1, write_timeout=0.1` so a disconnected board raises
  instead of hanging the worker.
- Skip the write when no angle has moved more than 1 degree since the last one.
- On `serial.SerialException`, emit a `connection_lost` signal and stop the
  timer — do not retry in a tight loop.