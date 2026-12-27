# Reference results of V3Kite.jl

SingleLineKites.jl must fly the V3 kite as V3Kite.jl does. These files are the results to compare with.
They were recorded with [V3Kite.jl](https://github.com/OpenSourceAWE/V3Kite.jl), pull request 87 at commit `801efcf`,
with the package versions of its `Manifest-v1.13.toml.default`. That file pins SymbolicAWEModels.jl at commit `bd6430c`.

| File                | Content                                                                             |
|:--------------------|:------------------------------------------------------------------------------------|
| `v3_start.arrow`    | the settled kite, one `SysState` in double precision, for `update_from_sysstate!`   |
| `v3_flight.arrow`   | 5 s of flight from this state, one row for each time step of 0.05 s                 |
| `v3_parked.arrow`   | mean values of the parked kite, and the largest deviation from the mean             |
| `record_v3kite.jl`  | the script that writes these files                                                  |

## Conditions

- Project `system_psm.yaml`: tether of 250 m, elevation 60°, depower 30 %, constant wind of 15.4 m/s at all heights
- The winch is braked, and the aerodynamics are solved after each time step (`vsm_interval = 1`)
- The absolute and the relative tolerance of the solver are 1e-6. The kite was settled with the 0.01 of the project
- **Flight:** from 0.5 s, the steering goes from 0 to 10 % with 20 %/s; from 2.5 s, the depower from 30 % to 35 %
  with 7.5 %/s. Both are constant during a time step
- **Parked kite:** 180 s from the same state, with the heading controller of `examples/simple_auto_parking.jl` of
  V3Kite.jl: a PD controller with the gain 1.1 at an apparent wind speed of 13.1 m/s, scheduled with the inverse of that
  speed, a derivative time of 0.15 s and at most 17.5 % steering. The other conditions are those above, not those of the
  example. Without control, the kite turns away and reaches the ground after 22 s. The mean is that of the last 33 s,
  one period of a slow oscillation of the elevation

## Settings that are not in the start state

V3Kite.jl changes the kite of its `struc_geometry.yaml` in its code. In SingleLineKites.jl, the first two of these values
are in `data/v3/struc_geometry.yaml`, and the last follows from the `depower` of the settings:

- `body_frame_damping` of `[0, 0, 20]` 1/s for all points that have a damping in the file, instead of 30 on all axes
- `compression_frac` of 0.01 for all segments but those of the tether
- a depower tape (segment 88) of 1.7 m, which is 30 %, instead of 2.2 m

## Agreement

`test/test_reference.jl` repeats the flight with the recorded lengths of the tapes. The limits are 1 cm for the position
of any point and 1 % for the winch force. In December 2026 the largest differences were 9.7 mm and 0.47 %.

The difference of the positions is below 0.1 mm in straight flight and grows during the turn. It is not an error of the
solver: it stays the same with a tolerance of 1e-7 and with FBDF. It is also not caused by `body_frame_damping`: without
it, the difference is still about 9 mm. The cause is not known.

It also settles the kite and flies it parked, with the same controller, but only for 80 s. In December 2026, the settled
kite was at most 4.2 mm away from `v3_start.arrow`, and its winch force was 0.09 % lower. This needs the solver and the
tolerance of the reference, FBDF and 0.01: with a tolerance of 0.001, or with `dnordsieckbdf_schur`, the force is 1.6 to 1.8 %
higher. After 180 s, the elevation, azimuth
and heading of the parked kite differed from `v3_parked.arrow` by less than 0.001° and the winch force by 0.01 N.

## Columns of `v3_flight.arrow`

- `time` [s]
- `positions` [m] and `velocities` [m/s] of the points, as x1, y1, z1, x2, ...
- `elevation`, `azimuth` and `heading` [rad]
- `winch_force` [N], and `tether_length` [m], unstretched
- `aero_force_b` [N] and `va_b` [m/s], the force of the panels and the apparent wind in the frame of the wing
- `lift` and `drag` [N] of the wing. The drag includes that of the points of the wing
- `steering_left`, `steering_right` and `depower_tape` [m], the lengths of the tapes in the time step that ends at `time`

The metadata of the files has the versions, and for the flight also the largest change of a position [m] and of the
winch force (relative) with ten times larger tolerances.

## Recording again

In a clone of V3Kite.jl at the commit above, with Julia 1.13:

```bash
cp Manifest-v1.13.toml.default Manifest-v1.13.toml
julia +1.13 --project -e 'using Pkg; Pkg.instantiate()'
julia +1.13 --project <path of SingleLineKites.jl>/test/reference/record_v3kite.jl
```

The script takes about three minutes. It writes to its own folder, or to the folder given as argument.
