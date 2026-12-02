# plant

The drone as a set of coefficients behind a narrow loop: `Plant::run(step)` hands each tick's `PlantState` to the caller and applies the `PlantCommand` it returns. Ctrl+C parks the throttle.

- `PlantState`: time, current stick, new point cloud, cloud shift since the previous one, latest vertical report.
- `PlantCommand`: vertical channel only, either a raw `Throttle` or `HoldHeight` at `hRefPx` by the model's hold law. Yaw, pitch and roll stay neutral in Angle mode.

## Layers

```
Plant.*                      facade: channels, loop, Ctrl+C park, vertical estimate, telemetry tag
io/                          HID controller, vision points / observation / track reset IPC, session log, clock
estimate/                    visual vertical channel (height px, speed px/s over kSpeedWindowUs), cloud shift
model/                       PlantModel file: stick operating points and vertical coefficients
control/                     stick composition and the altitude hold law
models/active.json           the active model (schema 3)
```

Hold law: `u = uEq - (kH/kU)(h - hRef) - (kV/kU) v`, with `uEq` = `sticks.stopClimbThrottle`.

The model file holds coefficients only; how they were measured stays in the calibrate session. There is one profile for now (VelociDrone); see `ROADMAP.md`, "Единственный профиль".
