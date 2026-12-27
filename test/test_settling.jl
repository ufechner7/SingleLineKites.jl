# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# Settle the kite with two plates, save and load its state, and fly it with a warm-up and with turbulence.

using Pkg
if dirname(Pkg.project().path) in (dirname(@__DIR__), joinpath(dirname(@__DIR__), "examples"))  # examples: after the menu
    Pkg.activate(@__DIR__)
end

using KiteUtils: load_log, save_log
using SingleLineKites, SymbolicAWEModels2, Test
using SingleLineKites: fnv1a, settled_state_name, step!

@testset "settling" begin
    folder = joinpath(pkgdir(SingleLineKites), "data", "2plate")
    project = joinpath(folder, "system.yaml")
    cache_path = mktempdir()
    settled(; system_yaml = project, sim_time = 3, options...) = init(15.51, 50.0; system_yaml, cache_path, sim_time, options...)
    solver_state(s) = copy(s.sam.integrator.u)
    speed(s) = maximum(i -> hypot(run_value(s.sam, :points, i, :vel_w)...), eachindex(s.sam.definition.points))

    """A copy of the kite. `changes` are pairs of a file and a change of its text, which must have it."""
    function copied(changes...)
        path = joinpath(mktempdir(), "kite")
        cp(folder, path)
        for (name, change) in changes
            text = read(joinpath(path, name), String)
            @test occursin(first(change), text)
            write(joinpath(path, name), replace(text, change))
        end
        return joinpath(path, "system.yaml")
    end

    @testset "solver" begin
        states = mktempdir()
        s = settled(; cache_path = states)
        @test s.set.solver == "dnordsieckbdf_schur"
        @test nameof(typeof(s.sam.integrator.alg)) == :DNordsieckBDF
        file = joinpath(states, only(readdir(states)))
        saved = mtime(file)
        s = settled(; solver = "fbdf", cache_path = states)
        @test mtime(file) == saved && length(readdir(states)) == 1  # the same settled state
        @test s.set.solver == "fbdf"
        @test nameof(typeof(s.sam.integrator.alg)) == :FBDF
        @test_throws "unknown solver" settled(; solver = "euler", cache_path = mktempdir())
    end

    @testset "saved state" begin
        s = settled()
        file = joinpath(cache_path, only(readdir(cache_path)))
        saved = mtime(file)
        @test startswith(basename(file), "2plate_")
        again = settled()
        @test mtime(file) == saved && length(readdir(cache_path)) == 1  # loaded and not settled again
        @test solver_state(again) == solver_state(s)
        @test solver_state(settled(; remake_settled_state = true)) == solver_state(s)
        @test mtime(file) > saved
        # a file that cannot be read
        write(file, "no log")
        s = @test_logs (:warn, r"Cannot read") match_mode = :any settled()
        @test solver_state(s) == solver_state(again)
    end

    @testset "settled kite" begin
        s = settled()
        @test rad2deg(run_value(s.sam, :wings, 1, :elevation)) ≈ 50 atol = 1e-3
        @test calc_azimuth(s) ≈ 0 atol = 1e-4
        @test calc_heading(s) ≈ 0 atol = 1e-4
        @test unstretched_length(s) ≈ 50
        @test run_value(s.sam, :winches, 1, :brake) == false
        @test run_value(s.sam, :points, :le_left, :body_frame_damping) ≈ [10, 10, 10]
        # it moves much less than the kite that starts from its geometry file
        force = winch_force(s)
        @test speed(s) < 1
        foreach(_ -> step!(s), 1:s.steps)
        @test speed(s) < 0.2
        @test winch_force(s) ≈ force rtol = 0.1
        @test rad2deg(calc_elevation(s)) ≈ 51 atol = 1.5
    end

    @testset "wind from another direction" begin
        s, turned = settled(), settled(; upwind_dir = deg2rad(-50))
        @test calc_azimuth_east(turned) ≈ deg2rad(-40) atol = 1e-3
        @test calc_azimuth(turned) ≈ 0 atol = 1e-3
        @test winch_force(turned) ≈ winch_force(s) rtol = 0.01
        @test calc_height(turned) ≈ calc_height(s) rtol = 1e-3
    end

    @testset "damping" begin
        s = settled(; body_start_damping = 20, body_sim_damping = [1, 2, 5], damping_per_stiffness = 0.001)
        @test run_value(s.sam, :points, :le_left, :body_frame_damping) ≈ [1, 2, 5]
        ratio(name) = run_value(s.sam, :segments, name, :unit_damping) / run_value(s.sam, :segments, name, :unit_stiffness)
        @test ratio(:kcu_steering_left) ≈ ratio(first(only(s.sam.definition.tethers).segments)) ≈ 0.001
        @test ratio(:strut_left) ≈ 0.002  # of the wing, unchanged
        @test_throws "body_sim_damping must be" settled(; body_sim_damping = [1, 2])
        @test_throws "body_start_damping must be" settled(; body_start_damping = -1)
    end

    @testset "warm-up" begin
        lengths = Float64[]
        s = settled(; warmup_time = 0.5, warmup_torque = (s, l_hold) -> (push!(lengths, l_hold); -winch_force(s) * 0.11))
        @test lengths ≈ fill(50, 10)
        @test s.sys_state.time == 0
        foreach(_ -> step!(s), 1:s.steps)
        path = mktempdir()
        save_log(s.logger, "warmup", false; path)
        states = load_log("warmup"; path).syslog
        @test states.time ≈ 0:0.05:3
        @test states.heading_rate[1] == 0
        # it is longer than the flight
        warmup!(s, 3.5)
        @test s.sys_state.time == 0
        @test warmup!(s, 0) === nothing
    end

    @testset "turbulence" begin
        models = parentmodule(SingleLineKites.AtmosphericModel)
        # a small wind field, only for this test
        models.set_windfield_path!(mktempdir())
        try
            field = "    v_wind_gnds: [15.51]\n    rel_turbs: [0.6]\n    i_ref: 0.14\n    v_ref: 42.9\n    avg_height: 200.0\n" *
                    "    h_ref: 6.0\n    grid: [50, 100, 50, 10]\n    height_step: 2.0\n    grid_step: 2.0\n"
            system_yaml = copied("settings.yaml" => "environment:\n" => "environment:\n" * field)
            calm, s = settled(; system_yaml), settled(; system_yaml, use_turbulence = 1.0)
            @test solver_state(s) == solver_state(calm)
            winds = map(1:20) do _
                step!(s; v_wind_gnd = 15.0)
                @test s.set.wind_vec ≈ [15, 0, 0]
                copy(s.sys_state.v_wind_gnd)
            end
            mean = sum(winds) / 20
            @test all(n -> 0.05 < maximum(wind -> abs(wind[n] - mean[n]), winds) < 8, 1:3)
            @test_throws "must not be negative" settled(; system_yaml, use_turbulence = -0.1)
        finally
            models.set_windfield_path!("")
        end
    end

    @testset "wind profile" begin
        profile = "profile_law: 1\n    h_ref: 6.0\n    alpha: 0.1 #"
        s = settled(; system_yaml = copied("settings.yaml" => "profile_law: 0 " => profile))
        @test v_wind_kite(s) ≈ [15.51 * (calc_height(s) / 6)^0.1, 0, 0]
        @test v_wind_kite(s) ≈ run_value(s.sam, :points, :le_center, :wind_vec) rtol = 0.01
    end

    @testset "name of the state" begin
        @test fnv1a(codeunits("foobar")) == 0x85944171f73967e8  # a published test value
        name = settled_state_name("kite", project; l_tether = 50.0)
        @test occursin(r"^kite_[0-9a-f]{16}$", name)
        @test settled_state_name("kite", copied(); l_tether = 50.0) == name
        @test settled_state_name("kite", project; l_tether = 51.0) != name
        # the files have the same names, but not the same content
        for change in ("settings.yaml" => "rho_tether: 724.0" => "rho_tether: 725.0",
                       "particle_structural_geometry.yaml" => "0.0, 2.8" => "0.0, 2.9",
                       "aero_geometry.yaml" => "1e6" => "2e6", "polars/1.csv" => "\n" => "\n\n",
                       "vsm_settings.yaml" => "n_panels: 10" => "n_panels: 12", "kite_settings.yaml" => "0.2 " => "0.3 ",
                       "settle_settings.yaml" => "num_steps: 40" => "num_steps: 41")
            @test settled_state_name("kite", copied(change); l_tether = 50.0) != name
        end
    end

    @testset "errors" begin
        file(change) = SettleConfig(joinpath(dirname(copied("settle_settings.yaml" => change)), "settle_settings.yaml"))
        @test SettleConfig(joinpath(folder, "settle_settings.yaml")).num_steps == 40
        @test_throws "no key `dt`" file("dt: 0.05" => "")
        @test_throws "unknown key `dT`" file("dt: 0.05" => "dt: 0.05\n  dT: 1")
        @test_throws "must be an integer" file("num_steps: 40" => "num_steps: 4.5")
        @test_throws "must be positive" file("dt: 0.05" => "dt: 0")
        @test_throws "must not be larger" file("decay_steps: 30" => "decay_steps: 50")
        @test_throws "body_start_damping` must be" file("[0.0, 0.0, 40.0]" => "[0.0, 40.0]")
        @test_throws "no entry `settle_settings`" settled(; system_yaml = copied("system.yaml" => "settle_settings:" => "other:"))
        @test_throws "elevation must be" settled(; elevation = 95)
        @test_throws "must be positive" init(0.0, 50.0; system_yaml = project, cache_path)
    end
end
nothing
