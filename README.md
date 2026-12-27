# SingleLineKites.jl

Julia package for the simulation of kites that fly on one main tether, with a kite
control unit below the bridle. It is built on
[SymbolicAWEModels2.jl](https://github.com/ufechner7/SymbolicAWEModels2.jl) and started
as a copy of the plant of [V3Kite.jl](https://github.com/OpenSourceAWE/V3Kite.jl).

It has two kites: a small test kite with two plates in `data/2plate`, and the V3 kite in `data/v3`, which flies as in
V3Kite.jl, see [test/reference](test/reference/README.md). Another kite needs only data files, see
[Add your own kite](#add-your-own-kite).

The package simulates the kite, the tether and the winch. Controllers for the winch and the flight are not part of it. It also
has no beam wings and no replay of flight data; use V3Kite.jl for these.

## Requirements

- Julia 1.13 or 1.14, installed with [juliaup](https://github.com/JuliaLang/juliaup)
- Bash, for the scripts in `bin/`
- [Revise.jl](https://github.com/timholy/Revise.jl) in your global Julia environment,
  because `bin/run_julia` loads it

## Installation

From the root folder of the repository:

```bash
./bin/install
./bin/run_julia
```

`./bin/install -i` asks what to install, and can also add Revise. SymbolicAWEModels2.jl
is not registered. The commit that is used is in the section `[sources]` of
`Project.toml`.

## First flight

In the Julia session:

```julia
using SingleLineKites
kite = init(15.5, 50.0; system_yaml = "data/2plate/system.yaml", sim_time = 2)
for _ in 1:kite.steps
    SingleLineKites.step!(kite; rel_steering = 0.5)
end
rad2deg(calc_heading(kite)), winch_force(kite)
```

`init` settles the kite for this wind speed [m/s] and tether length [m], and saves the settled state. The next time, it
loads this state. Without a controller, this kite soon turns back and dives.

Use `?init`, `?warmup!` and `?SingleLineKites.step!` for the arguments, for example for turbulence.

## Examples

| Script                            | Content                                                                                                                  |
|:----------------------------------|:-------------------------------------------------------------------------------------------------------------------------|
| `examples/parking.jl`             | park the V3 kite with controllers for the heading and the tether length                                                  |
| `examples/steering_step.jl`       | the V3 kite flies straight, and then turns after a step of the steering                                                  |
| `examples/plot_log.jl`            | plot the log of `parking.jl` or `steering_step.jl`                                                                       |
| `examples/simple_parking.jl`      | park the V3 kite with a constant steering, and report the compression of the lines and the ripple of the angle of attack |
| `examples/simple_auto_parking.jl` | the same with a controller for the heading                                                                               |
| `examples/simple_sinus.jl`        | the heading of the V3 kite follows a sinusoidal setpoint                                                                 |

The `simple_*.jl` scripts are copies of those of V3Kite.jl, with the flight condition of `data/v3/system_reelout.yaml`. Each one
has a script to plot its log, for example `examples/simple_parking_plots.jl`.

In the Julia session of `bin/run_julia`, type `menu()` to run them and to plot their logs. The plots use
[MakieControlPlotsClient.jl](https://github.com/OpenSourceAWE/MakieControlPlots.jl/tree/main/lib/MakieControlPlotsClient).
Before the first plot, choose `install_plots` in the menu. This is needed once for each version of Julia, and takes several
minutes. Or without the menu:

```julia
include("examples/parking.jl")
include("examples/plot_log.jl")
install_worker()                 # once for each version of Julia
plot_log("parking")
```

The entry `select_solver` changes the solver of all examples. It is saved in `data/gui.yml`, which is created from
`data/gui.yml.default` and not in git. All solvers start from the same settled state.

## Add your own kite

The kite must fly on one tether from its kite control unit (KCU) to one winch. Its wing is made of points and springs, and it
has two steering tapes. A depower tape is optional.

1. Copy the folder `data/2plate`, or `data/v3` for a kite with a depower tape, to any place. It does not have to be in this
   package.
2. Describe the structure in the file `structural_geometry`: the points, the segments between them, the pulleys, the tether,
   the winch and the wing. The tether starts at the point of the KCU. Each tape is one segment. `stations` has the pairs of
   points at the leading and the trailing edge.
3. Describe the wing in the file `aero_geometry`: the leading and the trailing edge of each section, at the same places as the
   `stations`, and the file with the polar of its airfoil. In `vsm_settings`, keep the panel distribution `BILLOWING`, and set
   the number of panels.
4. Name the parts of the kite in the file `kite_settings`, by their name or index in the structure, and give the lengths of the
   tapes:

   ```yaml
   kite_settings:
     name: my_kite
     components:
       kcu: kcu                            # point
       steering_left: kcu_steering_left    # segment
       steering_right: kcu_steering_right  # segment
       depower: null                       # segment, or null for a kite without a depower tape
     actuation:
       steering_l0: 0.7                    # [m] length of each steering tape without steering
       steering_gain: 0.2                  # [m] change of this length at a steering of 1
       # depower_l0: 0.2                   # [m] length of the depower tape at a depower of 0
       # depower_gain: 5.0                 # [m] added length at a depower of 1
   ```

   With positive steering, the left tape gets shorter and the right one longer.
5. Set the winch, the wind, the elevation, and the speed of the tapes in the file `sim_settings`: `v_steering` and, with a
   depower tape, also `v_depower` in the block `kcu`.
6. Check that `system.yaml` names all of these files. It can have another name.
7. Settle the kite:

   ```julia
   kite = init(10.0, 100.0; system_yaml = "path/to/my_kite/system.yaml", sim_time = 10)
   ```

   Choose an elevation at which the kite can be parked, or it moves there after the start. If the settling fails, try to change the
   file `settle_settings`: a higher `body_start_damping`, a shorter `dt` with more steps, or a higher
   `start_depower_offset`. Only points that have a `body_frame_damping` in the structure are damped; zero is enough.

`init` settles the kite again after a change of one of the files. A mistake in `kite_settings` or `settle_settings` is an error
that names the file and the key.

## Tests

In the Julia session:

```julia
include("test/runtests.jl")
```

## License

MPL-2.0, see [LICENSE](LICENSE). The scripts in `bin/` state their own license in the
file header. The two-plate kite in `data/2plate` is under the
[LGPL-3.0-only](data/2plate/LICENSE).
