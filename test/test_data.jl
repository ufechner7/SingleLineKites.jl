# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# SymbolicAWEModels2.jl must be able to read the kites in data/.

using Pkg
if dirname(Pkg.project().path) in (dirname(@__DIR__), joinpath(dirname(@__DIR__), "examples"))  # examples: after the menu
    Pkg.activate(@__DIR__)
end

using KiteUtils: Settings, set_data_path
using SingleLineKites, Test
using SymbolicAWEModels2: load_authoring

@testset "the geometry of the kite $kite" for (kite, project, geometry, points, segments) in (
        ("2plate", "system.yaml", "particle_structural_geometry.yaml", 15, 27),
        ("v3", "system_psm.yaml", "struc_geometry.yaml", 44, 95))
    folder = joinpath(pkgdir(SingleLineKites), "data", kite)
    set_data_path(folder)
    definition, transforms = load_authoring(joinpath(folder, geometry); set = Settings(project))
    @test length(definition.points) == points
    @test length(definition.segments) == segments
    @test length(definition.winches) == length(definition.wings) == length(transforms) == 1
end
nothing
