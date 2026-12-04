# plant

The drone as a set of coefficients behind a narrow loop: `Plant::run(step)` hands each tick's `PlantState` to the caller and applies the `PlantCommand` it returns. Ctrl+C parks the throttle.

- `PlantState`: time, current stick, new point cloud, cloud shift since the previous one, latest vertical report.
- `PlantCommand`: vertical channel only, either a raw `Throttle` or `HoldHeight` at `hRefPx` by the model's hold law. Yaw, pitch and roll stay neutral in Angle mode.

## Layers

```
Plant.*                      facade: channels, loop, Ctrl+C park, vertical estimate, telemetry tag, journal
io/                          HID controller, vision points / observation / track reset IPC, session log, clock
estimate/                    visual vertical channel (height px, speed px/s over kSpeedWindowUs), cloud shift
journal/                     flight journal journal.bin: format, writer, reader
replay/                      replay.exe: the estimators over a journal, without the simulator
model/                       PlantModel file: stick operating points and vertical coefficients
control/                     stick composition and the altitude hold law
models/active.json           the active model (schema 3)
```

Hold law: `u = uEq - (kH/kU)(h - hRef) - (kV/kU) v`, with `uEq` = `sticks.stopClimbThrottle`.

The model file holds coefficients only; how they were measured stays in the calibrate session. There is one profile for now (VelociDrone); see `ROADMAP.md`, "Единственный профиль".

## Flight journal

`sessions\<id>\journal.bin` is the raw record of a flight, for code only (never for an LLM, see `ROADMAP.md`, "Главное правило"). The layout is `journal/JournalFormat.hpp`; `analysis/flightlog/journal.py` mirrors it and checks every record's size.

- `Plant` writes what the loop saw and sent: every point cloud with the throttle handed to the estimator, the vertical report the plant acted on, estimator restarts, every stick written to the controller.
- The flight runner (`calibrate`) writes the session (experiment, model JSON at start), the flight start, each phase with its intent, the phases' notes and the outcome (`completed`, `failed`, `aborted`).
- About 40-55 KB/s at 22 Hz and 80-100 points.

`replay` feeds the journal's clouds to a fresh vertical estimator the way `Plant::run` does and compares each report with the one from the flight, bit for bit. It is built together with `calibrate` (`calibrate\scripts\build.ps1`):

```powershell
.\calibrate\out\debug\replay.exe sessions\<id>
```

Exit code 0: identical; 3: different (the first mismatches are printed); 1: unreadable journal.
