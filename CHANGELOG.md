# Changelog

## Unreleased

- Create the package from parts of V3Kite.jl, pull request 87 at commit `801efcf`, with
  SymbolicAWEModels2.jl instead of SymbolicAWEModels.jl.
- Add reference results of V3Kite.jl in `test/reference`, and a test that SymbolicAWEModels2.jl can start from its
  settled V3 kite.
- Add `SingleLineKite`, which loads a kite from data files, `step!`, and functions that read its state. A new file
  `kite_settings` names the KCU and the tapes of a kite and gives their lengths. The kite starts from the position in
  its geometry file; settling and turbulence follow later.
- Add `drag_coeffs`, the separate drag coefficients of the wing, the tether, the bridle and the KCU, which `step!` also logs.
  Unlike in V3Kite.jl, the drag of the KCU is not also counted for the tether.
- Add the V3 kite in `data/v3`, only with data files. The damping and the pretension that V3Kite.jl sets in its code are
  now in `struc_geometry.yaml`. In the reference flight of 5 s, the points are less than 1 cm and the winch force is less
  than 1 % away from V3Kite.jl.
- Replace the dependency Parameters by Rotations.
