# plant

The drone as a set of coefficients behind a narrow loop: `Plant::run(step)` hands each tick's `PlantState` to the caller and applies the `PlantCommand` it returns. Ctrl+C parks the throttle.

- `PlantState`: time, current stick, new point cloud, cloud shift since the previous one, latest vertical report.
- `PlantCommand`: vertical channel only, either a raw `Throttle` or `HoldHeight` at `hRefPx` moving at `vRefPxPerSecond` by the model's hold law \(u = u_{eq} - (k_h/k_u)(h - h_{ref}) - (k_v/k_u)(v - v_{ref})\). Yaw, pitch and roll stay neutral in Angle mode.
- `estimate/VerticalObserver`: the hold law runs on the height and speed of a model observer, not on the estimator's own speed: \(h' = v,\ v' = k_u(u - u_{eq}) - k_v v + d,\ d' = 0\), corrected by each measured height, error poles at \(-3\)/s (S4; `analysis/observer_check.py`: at hover 0.30 px/s from the truth against 0.47, cloud-to-cloud jitter 0.15 against 0.68 px/s). \(d\) takes up an acceleration the model misses. It starts at the first valid height with zero speed and restarts with the vertical scale; `analysis/vertical/observer.py` is the same code.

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
- The flight runner (`calibrate`) writes the session (experiment, model JSON at start), the flight start, each phase with its intent, the phases' notes, the outcome of the measuring phases (`completed`, `failed`, `aborted`) and the ending (`landed` or `throttle cut`; version 1 journals have none).
- About 40-55 KB/s at 22 Hz and 80-100 points.

`replay` feeds the journal's clouds to a fresh vertical estimator the way `Plant::run` does and compares each report with the one from the flight, bit for bit. It is built together with `calibrate` (`calibrate\scripts\build.ps1`):

```powershell
.\calibrate\out\debug\replay.exe sessions\<id>
```

Exit code 0: identical; 3: different (the first mismatches are printed); 1: unreadable journal. For each flight it also prints the wall time of `observe` (median, p99, max), when the flown and the replayed estimator first saw a height, a clean climb and, after it, a clean descent (time and throttle), and the ratio of replayed to flown height: a ratio far from 1 means the two locked different height scales.

## Vertical estimator

The scale of visual height locks once a reference point has moved down by `kMotionThresholdPx`. The fit uses the reference frame (the first after a restart) and the frames of the last second only: heights are measured from the reference, so older frames would add cost, not information. This keeps `observe` within the frame interval for any flight length.

The height scale in px is set by the points locked first: a lock at a different moment gives the same flight a different px scale (seen in replay: up to 2.5x on the S3b flights). Coefficients in px (`kU`, `kH`) carry that scale; throttle values and `kV` do not.
