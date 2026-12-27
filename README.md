# SingleLineKites.jl

Julia package for the simulation of kites that fly on one main tether, with a kite
control unit below the bridle. It is built on
[SymbolicAWEModels2.jl](https://github.com/ufechner7/SymbolicAWEModels2.jl) and started
as a copy of the plant of [V3Kite.jl](https://github.com/OpenSourceAWE/V3Kite.jl).

> **Status:** early development. The package can be installed, but cannot simulate a kite
> yet. The [plan](https://github.com/ufechner7/Plans/blob/main/SingleLineKites/PlanSingleLineKites.md)
> lists the steps.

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

## Tests

In the Julia session:

```julia
include("test/runtests.jl")
```

## License

MPL-2.0, see [LICENSE](LICENSE). The scripts in `bin/` state their own license in the
file header. The two-plate kite in `data/2plate` is under the
[LGPL-3.0-only](data/2plate/LICENSE).
