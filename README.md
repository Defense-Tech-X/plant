# plant

The drone as a set of coefficients behind a narrow loop: `Plant::run(step)` hands each tick's `PlantState` to the caller and applies the `PlantCommand` it returns. Ctrl+C parks the throttle.

- `PlantState`: time, current stick, new point cloud, its shift since the previous one, latest vertical report.
- `PlantCommand`: vertical channel only, a raw `Throttle` or `HoldHeight` at `hRefPx` moving at `vRefPxPerSecond`. Yaw, pitch and roll stay neutral in Angle mode.

## Layers

```
Plant.*      facade: channels, loop, Ctrl+C park, vertical estimate, journal
io/          HID controller, vision points / observation / track reset / flight signal IPC, session log, clock
estimate/    vertical estimator (height px, speed px/s), its model observer, cloud shift
model/       PlantModel: stick operating points and vertical coefficients
control/     stick composition and the altitude hold law
journal/     flight journal journal.bin: format, writer, reader
replay/      replay.exe: the estimators over a journal, without the simulator
models/      active.json, the active model (schema 3)
```

## Model

`models/active.json` is **read-only for the code**: `PlantModel` can load it and print it, but neither change nor save it. The coefficients come from `analysis/model_check.py` over accepted flights and are written by hand (`ROADMAP.md`, «Как строится модель»).

- `sticks`: `liftoffThrottle` (\(u_{lift}\)), the least throttle that lifts the drone off the ground; `stopClimbThrottle` (\(u_{eq}\)), hover in free air; `climbOutThrottle` (\(u_{climb}\)), the takeoff throttle.
- `vertical`: `kU`, `kV` of \(\dot v = k_u(u - u_{eq}) - k_v v\) and `kH` of the hold law.
- `basis`: the scales they are expressed in; not checked on load yet.

Hold law: \(u = u_{eq} - d/k_u - (k_h/k_u)(h - h_{ref}) - (k_v/k_u)(v - v_{ref})\). It runs on the height, speed and disturbance of `VerticalObserver`, the same model with a disturbance \(d\) (\(d' = 0\)), corrected by each measured height, error poles at \(-3\)/s. \(-d/k_u\) cancels a constant acceleration the model misses, such as an inexact \(u_{eq}\), which would hold the drone off the target height. `analysis/vertical/observer.py` is the same code.

## Vertical estimator

The scale of visual height locks once a reference point has moved down by `kMotionThresholdPx`. The fit uses the reference frame and the frames of the last second, so `observe` does not grow with the flight.

The scale is set by the points locked first: another moment of locking gives the same flight another px scale (up to 2.5x seen in replay). `kU` and `kH` carry that scale; throttle values and `kV` do not.

## Flight journal

`sessions\<id>\journal.bin` is the raw record of a flight, for code only (never for an LLM). The layout is `journal/JournalFormat.hpp`; `analysis/flightlog/journal.py` mirrors it.

- `Plant` writes every point cloud with its throttle, the vertical report it acted on, estimator restarts, every stick sent.
- `calibrate` writes the experiment, the model at the start, the phases with their intent and notes, the outcome (`completed`, `failed`, `aborted`) and the ending (`landed`, `throttle cut`).

The flight mode in it is the one sent to the simulator, not the one the simulator is in.

`replay` feeds the clouds to a fresh estimator and compares every report with the flown one, bit for bit. It is built with `calibrate`:

```powershell
.\calibrate\out\debug\replay.exe sessions\<id>
```

Exit code 0: identical; 3: different; 1: unreadable journal. It also prints the time of `observe` and when the flown and the replayed estimator first saw a height, a climb and a descent.
