# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# The settings file of the examples: create it from its default, read it, and change it.

using Pkg
if dirname(Pkg.project().path) in (dirname(@__DIR__), joinpath(dirname(@__DIR__), "examples"))  # examples: after the menu
    Pkg.activate(@__DIR__)
end

using Test

module GuiSettings
    include(joinpath(dirname(@__DIR__), "examples", "gui_settings.jl"))
end

@testset "gui settings" begin
    default = GuiSettings.gui_file() * ".default"
    file = joinpath(mktempdir(), "gui.yml")
    cp(default, "$file.default")
    @test GuiSettings.gui_setting("solver", file) == "dnordsieckbdf_schur"
    @test read(file) == read(default)
    GuiSettings.set_gui_setting("solver", "fbdf", file)
    @test GuiSettings.gui_setting("solver", file) == "fbdf"
    @test read(file, String) == replace(read(default, String), "solver: dnordsieckbdf_schur " => "solver: fbdf ")
    @test_throws "gui has no grid" GuiSettings.gui_setting("grid", file)
    @test_throws "gui has no grid" GuiSettings.set_gui_setting("grid", "10", file)
end
nothing
