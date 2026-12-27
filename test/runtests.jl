# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

using Pkg
if dirname(Pkg.project().path) in (dirname(@__DIR__), joinpath(dirname(@__DIR__), "examples"))  # examples: after the menu
    Pkg.activate(@__DIR__)
end

using Test
using SingleLineKites

@testset "SingleLineKites.jl" begin
    include("test_data.jl")
    include("test_settings.jl")
    include("test_gui_settings.jl")
    include("test_two_plates.jl")
    include("test_settling.jl")
    include("test_reference.jl")
end
nothing
