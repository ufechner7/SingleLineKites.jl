# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# SymbolicAWEModels2.jl must be able to start from the settled V3 kite of V3Kite.jl, see reference/README.md.

using Pkg
if dirname(Pkg.project().path) == dirname(@__DIR__)
    Pkg.activate(@__DIR__)
end

using KiteUtils: Settings, load_log, set_data_path
using SingleLineKites, SymbolicAWEModels2, Test
using SymbolicAWEModels2: ContinuousAero, load_authoring, VortexStepMethod

"""A new run of the V3 kite in `folder`, with the brake of the winch on."""
function v3_run(folder)
    set_data_path(folder)
    set = Settings("system_psm.yaml")
    set.solver = "dnordsieckbdf_schur"
    definition, transforms = load_authoring(joinpath(folder, "struc_geometry.yaml"); set)
    foreach(winch -> winch.model.brake = 1.0, definition.winches)
    vsm_set = VortexStepMethod.VSMSettings(joinpath(folder, "vsm_settings.yaml"); data_prefix = false)
    aero = Dict(wing.name => ContinuousAero() for wing in definition.wings)
    sam = SymbolicAWEModel(set, definition; transforms, vsm_set, aero)
    init!(sam; prn = false)
    return sam
end

@testset "start from the settled kite of V3Kite.jl" begin
    sam = v3_run(joinpath(pkgdir(SingleLineKites), "data", "v3"))
    state = only(load_log("v3_start"; path = joinpath(@__DIR__, "reference")).syslog)
    @test update_from_sysstate!(sam, state) === nothing
    points = eachindex(sam.definition.points)
    @test all(i -> run_value(sam, :points, i, :pos_w) ≈ [state.X[i], state.Y[i], state.Z[i]], points)
    @test all(i -> run_value(sam, :points, i, :vel_w) ≈ [state.VX[i], state.VY[i], state.VZ[i]], points)
    @test run_value(sam, :tethers, 1, :len) ≈ only(state.l_tether)
    next_step!(sam; dt = 0.05, vsm_interval = 1)
    @test all(i -> all(isfinite, run_value(sam, :points, i, :pos_w)), points)
end
nothing
