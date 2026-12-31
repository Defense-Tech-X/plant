# plant

The drone as a set of coefficients behind a narrow loop: `Plant::run(step)` hands each tick's `PlantState` to the caller and applies the `PlantCommand` it returns. Ctrl+C cuts the throttle and centers the tilt sticks.

- `PlantState`: time, current stick, new point cloud, its shift since the previous one, latest vertical report, all motion channels once the height has its scale (3.5 px).
- `PlantCommand`: the vertical channel, a raw `Throttle` or `HoldHeight` at `hRefPx` moving at `vRefPxPerSecond`; and the two horizontal axes, `sideways` on the roll stick and `forward` on the pitch stick, each in one of three modes: `Stick`, the raw stick (neutral unless the tick sets it); `HoldPlace`, the hold law along a moving reference; `Forecast`, the model alone along the reference. Yaw stays neutral in Angle mode.

## Layers

```
Plant.*      facade: channels, loop, Ctrl+C park, vertical estimate, journal
io/          HID controller, vision points / observation / tracking requests / flight signal IPC, session log, clock
estimate/    MotionEstimator: the liftoff, TakeoffScene with SceneSolver, PictureMotion; the camera, StickTilt, the observers, PushLearner
model/       PlantModel: stick operating points, vertical and horizontal coefficients
control/     stick composition, the hold laws of the height and of the place, TiltLift
journal/     flight journal journal.bin: format, writer, reader
replay/      replay.exe: the estimators over a journal, without the simulator
models/      active.json, the active model (schema 4)
```

## Model

`models/active.json` is **read-only for the code**: `PlantModel` can load it and print it, but neither change nor save it. The coefficients come from `analysis/model_check.py` and `analysis/horizontal_check.py` over accepted flights and are written by hand (`README.md` of the project, «Методика»).

- `sticks`: `liftoffThrottle` (\(u_{lift}\)), the least throttle that lifts the drone off the ground; `stopClimbThrottle` (\(u_{eq}\)), hover in free air; `climbOutThrottle` (\(u_{climb}\)), the takeoff throttle.
- `vertical`: `kU`, `kV` of \(\dot v = k_u(u - u_{eq}) - k_v v\) and `kH` of the hold law.
- `sideways`, `forward`: `deadZone`, `kTilt`, `delayS`, `lagS` from the stick to the tilt, `kA`, `kX`, `trim` from the tilt to the place, `kPlace`, `kSpeed` of the hold law (`model/HorizontalDynamics.hpp`).
- `basis`: the scales they are expressed in; not checked on load yet.

What is known of the numbers (2026-12-31):

- **Height:** \(k_u\) stays within 0.0084-0.0088 whichever of the eight fitted flights is left out. The forecast errs by 0.35, 0.74 and 1.21 px after 1, 2 and 3 s. The thrust is slightly bent (\(k_u(w + 1.6\cdot10^{-4}w^2)\), \(w = u - u_{eq}\)); the law leaves that out, a quiet throttle does not show it.
- **Hover throttle** grows as the battery drains, by about 70 counts a minute. The hold law cancels it, the model does not describe it. `climbOutThrottle` is set by hand, no experiment checks it.
- **Tilt:** 3.4° per 1000 counts beyond the dead zone of 155, checked up to ±20° with an error of 0.6°. Both horizontal axes share one set of numbers, only the trim differs.
- **Push:** `kA` 0.85 px/s² per degree is the middle of 0.70-1.2 found in calm flights. There is no threshold in it.
- **Forecast alone** (`blind_move`), 8 px in 9.5 s: 0.1-1.1 px off along the way, 0.9-1.4 px across. A tilt that is 0.05-0.1° off is enough for that.

### Hold laws

**Height:** \(u = u_{eq} - d/k_u - (k_h/k_u)(h - h_{ref}) - (k_v/k_u)(v - v_{ref})\). It runs on the height, speed and disturbance of `VerticalObserver`, the same model with a disturbance \(d\) (\(d' = 0\)), corrected by each measured height, error poles at \(-3\)/s. It starts at the first valid height with the speed measured there: the drone is already climbing then, and a start from zero would brake it early. \(-d/k_u\) cancels a constant acceleration the model misses, such as an inexact \(u_{eq}\), which would hold the drone off the target height. `analysis/vertical/observer.py` is the same code.

`TiltLift` adds the throttle a tilted drone needs to keep its height: one over the cosine of the tilt the sticks have given by now.

**Place** (`control/PlaceHold.hpp`), the same on both horizontal axes. The wanted tilt is \((a_{ref} + k_x v_{ref} - d - k_{place}(x - x_{ref}) - k_{speed}(v - v_{ref}))/k_a - trim\), at most 25 degrees, nose up at most 20: further back the camera loses the ground. The first two terms are the model's forecast of the push the way takes. Two things make the law fast enough for gusts, which reach their full force within 0.8 s:

- **Forecast over the delay:** \(x\), \(v\) and the tilt are those of the moment the stick acts, `delayS` from now (`HorizontalObserver::whenStickActs`).
- **Tilt lead:** the stick is moved `kTiltLead` times the way from the present tilt to the wanted one, so the drone gets there sooner than with its own lag.

**`HorizontalObserver`** is a Kalman filter over the model with four unknowns: place, speed, the disturbance \(d\) (the wind) and the px of false place per degree of tilt. The camera and the depths are never exact, each flight leaves up to 0.015 px per degree, and a law that took that for a way of the drone would swing it after its own tilts.

**`Departure`** sets how strongly the drone is held: how far it is from the place the model expects and how fast it leaves it (the distance 0.1 s ahead). It is one law for calm air and for wind, without a memory of what was before. Up to 0.10 px the model is believed: such errors are the picture's own, and following them shakes the drone by half a degree for 5 mm. There the filter is slow, and the law damps the speed almost in full but draws the drone to its place with a third of the force (`kSpeedNear`, `kPlaceNear`). From 0.15 px on both answer in full, in between smoothly. Softer still is worse: the drone then wanders with a period of 5-8 s (1755456305036).

The gains, the speed of the filter and the lead are chosen together, for a drone whose \(k_a\) is 0.75-1.4 of the model's: the px differ that much between flights. **Late estimates eat the same margin.** Healthy are 120-190 estimates per second, 8-15 ms old; at 20-50 ms the drone swings.

**`PushLearner`** finds \(k_a\) in the px of the flight, for `Forecast` only. It fits every 6 s of flight and learns in calm air only: a gust that tilts the drone looks like a push that does not work. `Plant::learnt` gives the result.

## Motion estimator

The picture moves for several reasons at once, and one estimated alone takes the others for its own: a drone tilted to the right used to read as lower. So `MotionEstimator` solves all channels together and every consumer reads its own (`PictureMotion.hpp`).

**Scene:** the direction of every point from the drone and its depth, in px of visual height. On the present track about 80 of 120 points are clouds, too far to show a way: they hold the tilt and the heading, the place rests on things 90-160 px away. **Channels:** `Height`, `Sideways`, `Forward`, px from the takeoff point; `Roll`, `Pitch`, `Yaw`, degrees; right, nose down and ahead are positive. `CameraPose` puts the camera where the six values say and projects the points exactly; the channels are found by weighted least squares on the places of the points, starting from the picture before. Every point has its own trust, learnt from what it leaves unexplained (`PointNoise`). A new channel is a new entry in `MotionChannel` and its part in the pose.

- **Camera** (`kCamera`): a pinhole, focal length 113.3 px, looking 35.0° up, its axis 0.75 px left and 0.95 px above the middle of the matrix. The simulator's quad settings (field of view 109°, camera angle 35°) give the start, the rest is fitted on hard swings of the sticks. The center matters: 1 px off reads a tilt of 20° as a way of 1-2 px.
- **Heading:** points at like distances hardly tell a turn from a way sideways. With the yaw stick neutral the heading only changes by the roll times the change of the pitch, so the estimate leans on that and lets the points correct it within a few seconds.

1. **Liftoff:** only the height is seen, by `VisualVerticalChannel` on the 100 strongest points. It sets the px.
2. **Takeoff**, from the first height on: `TakeoffScene` keeps up to 24 pictures of the climb, and `SceneSolver` solves the depths, the motion in each of them and the tilt of the resting drone together, a step for every new picture. No vertical climb is assumed, a wind may carry the drone from the first moment. The tilt is expected where the sticks put it (`StickTilt`).
3. **`Plant::anchorScene()`**, called at the start position once vision has taken its reference picture, fixes the depths. From then on only the six channels are solved.

The estimate relies on every point belonging to the scene and staying on its spot. `vision` takes none on the simulator's HUD (`hud_rect`) and places each against the reference picture, so nothing slips however long the flight is.

Checked against the pictures themselves (`analysis/film_check.py`): in calm air and in a wind of 30 from the side the estimate and the film differ by 0.1-0.3 px at the place of the takeoff, in a wind from behind by 0.3-0.4 px; at the end of a way of 8 px by 0.2-0.5 px.

### Vertical speed

The measured one is the slope of the height over the last 0.2 s (`kSpeedWindowUs`). It starts `VerticalObserver` and feeds the crash guard and the takeoff of `calibrate`; the hold laws take their speeds from the observers, new with every estimate.

### Height at the takeoff

The scale of visual height locks once a reference point has moved down by `kMotionThresholdPx`. The fit uses the reference frame and the frames of the last second, so `observe` does not grow with the flight.

The scale is set by the points locked first: another moment of locking gives the same flight another px scale. \(k_a\) was 0.7-1.2 in the calm flights of 2026-12-31. `kU`, `kH` and `kA` carry that scale; the sticks, `kV` and `kX` do not. The weaker points are left out: with those of the horizon among them the nod of the drone at the liftoff was taken for the climb.

## Conclusions

What the way to a hold in a wind of 30 has taught (2026-12-31); the flights are in `sessions/FLIGHTS.md`.

- **One form fits every axis:** stick, tilt or thrust, acceleration, way, with a drag and a delay. A new channel starts from it.
- **One disturbance stands for all the model does not know.** Estimated in flight and cancelled by the law, it takes care of the wind, an inexact hover throttle and the battery alike.
- **In a wind the reaction time decides, not the balance.** The mean offset is near zero, the largest ones come while a strong gust grows. A forecast over the delay, a tilt lead and a fast filter helped; without them there is no margin for gains this stiff.
- **Gain and late estimates spend the same margin.** Make the estimate faster before the law stiffer.
- **In calm air the drone shakes itself.** The picture errs by 0.02 px, and a law stiff enough for gusts turns that into half a degree of tilt. Believing the model near the expected place took the shaking down three to five times; softer still, the drone wanders.
- **A swinging drone is first of all a wrong estimate:** late, with a wrong camera center, or with depths that assume a vertical climb. The gains come last.
- **The hold must not depend on the push per degree being exact.** It is made for 0.75-1.4 of the model's. A push learnt in gusts is wrong, so only the blind forecast uses the learnt one.
- **The tilt is almost used up:** a side wind of 30 takes up to 23.6 of the 25 degrees. A stronger wind needs a larger limit, and there the camera begins to lose the ground.

## Flight journal

`sessions\<id>\journal.bin` is the raw record of a flight, for code only (never for an LLM). The layout is `journal/JournalFormat.hpp`; `analysis/flightlog/journal.py` mirrors it.

- `Plant` writes every point cloud with its throttle, the vertical report it acted on, the motion channels, estimator restarts and scene anchors, every stick sent.
- `calibrate` writes the experiment, the model at the start, the phases with their intent and notes, the outcome (`completed`, `failed`, `aborted`) and the ending (`landed`, `throttle cut`).

The flight mode in it is the one sent to the simulator, not the one the simulator is in.

`replay` feeds the clouds to a fresh estimator, anchors the scene where the flight did, and compares every vertical report with the flown one, bit for bit. Flights before 1721769161471 flew earlier forms of the estimate and differ. A second argument is a file for the motion as CSV. It is built with `calibrate`:

```powershell
.\calibrate\out\release\replay.exe sessions\<id> motion.csv
```

Exit code 0: identical; 3: different; 1: unreadable journal. It also prints the time of `observe` and when the flown and the replayed estimator first saw a height, a climb and a descent.
