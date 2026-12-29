# Changelog

## v0.1.0 (unreleased)

- Create the package from parts of V3Kite.jl, pull request 87 at commit `801efcf`, with
  SymbolicAWEModels2.jl instead of SymbolicAWEModels.jl.
- Add reference results of V3Kite.jl in `test/reference`, and a test that SymbolicAWEModels2.jl can start from its
  settled V3 kite.
- Add `SingleLineKite`, which loads a kite from data files, `step!`, and functions that read its state. A new file
  `kite_settings` names the KCU and the tapes of a kite and gives their lengths. The kite starts from the position in
  its geometry file.
- Add `drag_coeffs`, the separate drag coefficients of the wing, the tether, the bridle and the KCU, which `step!` also logs.
  Unlike in V3Kite.jl, the drag of the KCU is not also counted for the tether.
- Add the V3 kite in `data/v3`, only with data files. The damping and the pretension that V3Kite.jl sets in its code are
  now in `struc_geometry.yaml`. In the reference flight of 5 s, the points are less than 1 cm and the winch force is less
  than 1 % away from V3Kite.jl.
- Add `init`, which settles a kite and saves its state for the next time, and `warmup!`. A new file `settle_settings` has the
  schedule of the settling. The name of a saved state has a hash of all files of the kite and of the flight condition. The
  settled V3 kite differs by less than 1 cm from that of V3Kite.jl.
  Differences from `init` of V3Kite.jl: `system_yaml` is required; `aero_mode`, `gc`, `remake_model` and `data_path` are gone;
  the default of `depower_setpoint` is the depower of the settings; the kite is placed downwind also if the wind does not
  come from the west; the default of the turbulence is that of the settings.
- Add turbulence, with `use_turbulence` of `init` or of the settings.
- Fix `v_wind_kite`, which was an error with a wind that changes with the height.
- Remove the copied files of V3Kite.jl that are replaced or not needed.
- Add the examples `parking.jl`, `steering_step.jl` and `plot_log.jl`, a `menu()` for them, and a guide in the
  README to add another kite. The plots use MakieControlPlotsClient.jl.
- Add the examples `simple_parking.jl`, `simple_auto_parking.jl` and `simple_sinus.jl` of V3Kite.jl and their plot scripts,
  with the flight condition `data/v3/system_reelout.yaml`. The largest compression force is logged in `var_02`, because
  `var_01` is the drag coefficient of the wing here.
- Use the `kcu_mass` of the settings, if it is not zero, instead of the mass of the KCU in the geometry file.
- Calculate the drag of all parts at once in `step!`, `lift_drag`, `total_drag` and `drag_coeffs`, which takes much less time.
- Update SymbolicAWEModels2.jl to commit `ec390ef`, which no longer collects the loads again after each change of the tape lengths.
  With the change above, a step of `simple_sinus.jl` takes 1.2 ms instead of 4.4 ms.
- Update SymbolicAWEModels2.jl to commit `6f30ae0`, which sets the lengths of the tapes about six times faster. With it,
  `simple_sinus.jl` runs about 26 times faster than real time instead of 19 times (without compilation), with the same
  results.
- Precompile the simulation of the kite with two plates. This makes the first `init` of a session more than two times faster.
- Add the dependency PrecompileTools, and replace the dependency Parameters by Rotations.
- Add the argument `solver` of `init`, and the menu entry `select_solver`, which saves the solver of the examples in
  `data/gui.yml`. All solvers use the same settled state.
- Use the solver `dnordsieckbdf_schur` instead of `FBDF` by default, in the settings of both kites and in `data/gui.yml.default`.
  With it, `simple_sinus.jl` runs 10 to 16 % faster. Each kite is settled again once.
- BREAKING: `calc_course` and the course in the logs are 0 for a kite that flies towards the zenith, as the heading. They differ
  by 180° from before. This is the convention of KiteUtils 0.15, which is now required, and comes with commit `52c52cb` of
  SymbolicAWEModels2.jl.
