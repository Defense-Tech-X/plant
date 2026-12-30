# plant

The drone as a set of coefficients behind a narrow loop: `Plant::run(step)` hands each tick's `PlantState` to the caller and applies the `PlantCommand` it returns. Ctrl+C cuts the throttle and centers the tilt sticks.

- `PlantState`: time, current stick, new point cloud, its shift since the previous one, latest vertical report, all motion channels once the scene is anchored.
- `PlantCommand`: the vertical channel, a raw `Throttle` or `HoldHeight` at `hRefPx` moving at `vRefPxPerSecond`; and the two horizontal axes, `sideways` on the roll stick and `forward` on the pitch stick, each in one of three modes: `Stick`, the raw stick (neutral unless the tick sets it); `HoldPlace`, the hold law along a moving reference; `Forecast`, the model alone along the reference. Yaw stays neutral in Angle mode.

## Layers

```
Plant.*      facade: channels, loop, Ctrl+C park, vertical estimate, journal
io/          HID controller, vision points / observation / tracking requests / flight signal IPC, session log, clock
estimate/    MotionEstimator: takeoff height, then all motion channels together; the observers, PushLearner, cloud shift
model/       PlantModel: stick operating points, vertical and horizontal coefficients
control/     stick composition, the hold laws of the height and of the place
journal/     flight journal journal.bin: format, writer, reader
replay/      replay.exe: the estimators over a journal, without the simulator
models/      active.json, the active model (schema 4)
```

## Model

`models/active.json` is **read-only for the code**: `PlantModel` can load it and print it, but neither change nor save it. The coefficients come from `analysis/model_check.py` and `analysis/horizontal_check.py` over accepted flights and are written by hand (`ROADMAP.md`, «Как строится модель»).

- `sticks`: `liftoffThrottle` (\(u_{lift}\)), the least throttle that lifts the drone off the ground; `stopClimbThrottle` (\(u_{eq}\)), hover in free air; `climbOutThrottle` (\(u_{climb}\)), the takeoff throttle.
- `vertical`: `kU`, `kV` of \(\dot v = k_u(u - u_{eq}) - k_v v\) and `kH` of the hold law.
- `sideways`, `forward`: `deadZone`, `kTilt`, `delayS`, `lagS` from the stick to the tilt, `kA`, `kX`, `trim` from the tilt to the place, `kPlace`, `kSpeed` of the hold law (`model/HorizontalDynamics.hpp`).
- `basis`: the scales they are expressed in; not checked on load yet.

### Hold laws

**Height:** \(u = u_{eq} - d/k_u - (k_h/k_u)(h - h_{ref}) - (k_v/k_u)(v - v_{ref})\). It runs on the height, speed and disturbance of `VerticalObserver`, the same model with a disturbance \(d\) (\(d' = 0\)), corrected by each measured height, error poles at \(-3\)/s. It starts at the first valid height with the speed measured there: the drone is already climbing then, and a start from zero would brake it early. \(-d/k_u\) cancels a constant acceleration the model misses, such as an inexact \(u_{eq}\), which would hold the drone off the target height. `analysis/vertical/observer.py` is the same code.

**Place** (`control/PlaceHold.hpp`), the same on both horizontal axes: the tilt is \((a_{ref} + k_x v_{ref} - d - k_{place}(x - x_{ref}) - k_{speed}(v - v_{ref}))/k_a - trim\), at most 3.5 degrees, and the stick is the one that gives this tilt, across the dead zone. The first two terms are the model's forecast of the push the way takes. They are taken `responseS()` ahead of the reference, because the stick acts that much later. \(x\), \(v\) and \(d\) come from `HorizontalObserver`.

**`PushLearner`** finds \(k_a\) in the px of the flight: those are set by the points of the takeoff and differ between flights by about 10 %. It fits every 6 s of flight; hovering teaches it nothing, a move of a few px does. `Plant::learnt` gives the result.

## Motion estimator

The picture moves for several reasons at once, and one estimated alone takes the others for its own: a drone tilted to the right used to read as lower. So `MotionEstimator` solves all channels together and every consumer reads its own (`PictureMotion.hpp`).

**Scene:** the place of every point in a reference picture and its depth, in px of visual height. **Channels:** `Height`, `Sideways`, `Forward`, px; `Roll`, `Pitch`, `Yaw`, degrees; right, nose down and ahead are positive. `CameraPose` puts the camera where the six values say and projects the points exactly; the channels are found by weighted least squares on the places of the points, starting from the picture before. A new channel is a new entry in `MotionChannel` and its part in the pose.

- **Camera** (`kCamera`): a pinhole with \(f = 114.1\) px of the 320 px matrix, looking 35° up, from the simulator's quad settings (field of view 109°, camera angle 35°). They must follow the settings: a focal length 5 % off reads a tilt as a way ahead, 0.2-0.4 px per degree, and the place hold swings.
- **Heading:** points at like distances hardly tell a turn from a way sideways. With the yaw stick neutral the heading only changes by the roll times the change of the pitch, so the estimate leans on that and lets the points correct it within a few seconds.

1. **Takeoff:** the depths are unknown, only the height is seen, by `VisualVerticalChannel` on the 100 strongest points.
2. **`Plant::anchorScene()`**, called at the start position once vision has taken its reference picture: the mean picture of the last 0.5 s becomes the reference, and the depths come from the way of each point down from the ground picture. The px of height stay those of the takeoff.
3. **From then on**, landing included, `PlantState::vertical` and `PlantState::motion` come from the joint solution; a point that moves against the rest loses weight.

The estimate relies on every point belonging to the scene and staying on its spot. `vision` takes none on the simulator's HUD (`hud_rect`) and places each against the reference picture, so nothing slips however long the flight is.

Checked against the pictures themselves, matched directly with the one at the anchor: in 5 minutes of `long_hold` 1687897134689 the estimate and the pictures differ by 0.1 px. Away from the anchor the place is 5-10 % off, because the depths take the climb for a vertical one.

### Height at the takeoff

The scale of visual height locks once a reference point has moved down by `kMotionThresholdPx`. The fit uses the reference frame and the frames of the last second, so `observe` does not grow with the flight.

The scale is set by the points locked first: another moment of locking gives the same flight another px scale (up to 2.5x seen in replay, on flights with points on the HUD). `kU`, `kH` and `kA` carry that scale; the sticks, `kV` and `kX` do not. The weaker points are left out: with those of the horizon among them the nod of the drone at the liftoff was taken for the climb.

## Flight journal

`sessions\<id>\journal.bin` is the raw record of a flight, for code only (never for an LLM). The layout is `journal/JournalFormat.hpp`; `analysis/flightlog/journal.py` mirrors it.

- `Plant` writes every point cloud with its throttle, the vertical report it acted on, the motion channels, estimator restarts and scene anchors, every stick sent.
- `calibrate` writes the experiment, the model at the start, the phases with their intent and notes, the outcome (`completed`, `failed`, `aborted`) and the ending (`landed`, `throttle cut`).

The flight mode in it is the one sent to the simulator, not the one the simulator is in.

`replay` feeds the clouds to a fresh estimator, anchors the scene where the flight did, and compares every vertical report with the flown one, bit for bit. Flights recorded before the anchor existed replay on the takeoff height alone, as they flew. 1680267673960, 1682603334982, 1683811178302, 1684570246257 and 1684734957018 flew earlier forms of the channels and differ from their anchor on; 1685809649688 and 1686111120512 also at the takeoff, on 200 points. It is built with `calibrate`:

```powershell
.\calibrate\out\debug\replay.exe sessions\<id>
```

Exit code 0: identical; 3: different; 1: unreadable journal. It also prints the time of `observe` and when the flown and the replayed estimator first saw a height, a climb and a descent.
