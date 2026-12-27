# The kite with two plates

A small test kite. `kite_settings.yaml` and `settle_settings.yaml` are new. The other files are copies from the folder `data/2plate_kite` of
[SymbolicAWEModels.jl](https://github.com/OpenSourceAWE/SymbolicAWEModels.jl), commit
`492d79b4`. `system.yaml` names the others. Changes:

- `system.yaml` also names the two new files
- `settings.yaml` has the speed of the steering tapes and the elevation at which the kite is settled
- `vsm_settings.yaml` has the panel distribution `BILLOWING`, which SymbolicAWEModels2.jl needs,
  with a billowing of 0, because otherwise the forces on the left and the right half differ by 2.5 %

The copies are under the LGPL-3.0-only, see [LICENSE](LICENSE), and not under the license of
this repository.
