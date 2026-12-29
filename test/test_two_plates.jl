# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# The kite with two plates: load it, step it, and read its state.

using Pkg
if dirname(Pkg.project().path) in (dirname(@__DIR__), joinpath(dirname(@__DIR__), "examples"))  # examples: after the menu
    Pkg.activate(@__DIR__)
end

using KiteUtils: KiteUtils, load_log, save_log
using SingleLineKites, SymbolicAWEModels2, Test
using SingleLineKites: load_kite, step!

@testset "the kite with two plates" begin
    folder = joinpath(pkgdir(SingleLineKites), "data", "2plate")
    project = joinpath(folder, "system.yaml")

    """Fly `time` seconds with this steering. Without a controller, the kite soon turns back and dives."""
    function fly(rel_steering; time = 2.0)
        s = SingleLineKite(project; sim_time = time)
        foreach(_ -> step!(s; rel_steering), 1:s.steps)
        return s
    end
    right, left, straight = fly(0.5), fly(-0.5), fly(0.0)

    @testset "steering" begin
        # the default tolerance of this kite is 0.01
        @test rad2deg(calc_heading(right)) > 20
        @test calc_heading(left) ≈ -calc_heading(right) rtol = 0.05
        @test calc_heading(straight) ≈ 0 atol = 0.01
        # the KCU moves the tapes with 0.2 1/s, and slower in the end
        segment(s, name) = run_value(s.sam, :segments, name, :rest_length)
        steering = right.sys_state.steering
        @test 0.39 < steering < 0.41
        @test segment(right, :kcu_steering_left) ≈ sqrt(0.5) - 0.2steering atol = 1e-6
        @test segment(right, :kcu_steering_right) ≈ sqrt(0.5) + 0.2steering atol = 1e-6
        @test_throws "has no depower tape" step!(straight; rel_depower = 0.2)
    end

    @testset "state queries" begin
        s, state = right, right.sys_state
        @test pos_kite(s) ≈ 0.7run_value(s.sam, :points, :le_center, :pos_w) + 0.3run_value(s.sam, :points, :te_center, :pos_w)
        @test calc_height(s) == pos_kite(s)[3] > 10
        @test calc_elevation(s) ≈ atan(calc_height(s), hypot(pos_kite(s)[1:2]...))
        @test calc_azimuth(s) ≈ calc_azimuth_east(s) ≈ atan(pos_kite(s)[2], pos_kite(s)[1])
        @test upwind_dir(s) ≈ -π / 2
        @test isnan(upwind_dir([0.0, 0.0, 1.0]))
        @test calc_heading(s) ≈ state.heading atol = 1e-6
        @test calc_course(s) ≈ state.course atol = 1e-6
        # both are 0 towards the zenith, and positive to the right seen from the ground station
        wing(quantity) = run_value(s.sam, :wings, 1, quantity)
        place = (wing(:elevation), wing(:azimuth))  # of the origin of the wing, which is not that of pos_kite
        @test calc_heading(s) ≈ KiteUtils.calc_heading(wing(:Q_b_to_w), place...; respos = false) atol = 1e-6
        @test calc_course(s) ≈ KiteUtils.calc_course(wing(:vel_w), place...; respos = false) atol = 1e-6
        @test winch_force(s) ≈ state.winch_force[1] rtol = 1e-6
        @test unstretched_length(s) ≈ state.l_tether[1] rtol = 1e-6
        @test unstretched_length(s) < tether_length(s) < 1.01unstretched_length(s)
        @test reel_out_speed(s) ≈ state.v_reelout[1] atol = 1e-6
        @test all(spring_forces(s) .> 0) && length(spring_forces(s)) == 6
        @test drum_params(s)[1:2] == (0.11, 1.0)
        lift, drag = lift_drag(s)
        @test lift > drag > 0
        wing_drag, tether_drag, total = total_drag(s)
        @test wing_drag == drag && tether_drag > 0 && total == wing_drag + tether_drag
        @test state.var_15 ≈ lift / drag rtol = 1e-6
        @test state.var_16 ≈ lift / total rtol = 1e-6
        cl, cd = cl_cd(s)
        @test cl / cd ≈ lift / drag
        @test 0.1 < cl < 2
        coeffs = drag_coeffs(s)
        @test coeffs.wing ≈ cd
        @test sum(coeffs) ≈ total * cd / drag
        @test all(>(0), coeffs)
        @test [state.var_01, state.var_09, state.var_10, state.var_11] ≈ collect(coeffs) rtol = 1e-6
        @test v_wind_kite(s) == s.set.wind_vec
        x, y, z = kite_ref_frame(s)
        @test [y[2] * z[3] - y[3] * z[2], y[3] * z[1] - y[1] * z[3], y[1] * z[2] - y[2] * z[1]] ≈ x
        @test sum(abs2, calc_orient_quat(s)) ≈ sum(abs2, calc_orient_quat(s; viewer = true)) ≈ 1
        @test all(isfinite, orient_euler(s))
    end

    @testset "log" begin
        path = mktempdir()
        save_log(right.logger, "two_plates", false; path)
        states = load_log("two_plates"; path).syslog
        @test states.time ≈ 0:0.05:2
        @test states.set_steering[2:end] == fill(0.5f0, 40)
        @test issorted(states.steering) && states.steering[1] == 0
        @test last(states.heading) == right.sys_state.heading
        rates = diff(states.heading) ./ 0.05
        @test states.heading_rate[2:end] ≈ rates atol = 1e-3
    end

    @testset "wind and winch" begin
        s = SingleLineKite(project; sim_time = 1)
        for use_wind_vec in (false, true)
            s.set.use_wind_vec = use_wind_vec
            step!(s; v_wind_gnd = 12.0, upwind_dir = deg2rad(-80))
            @test upwind_dir(s) ≈ deg2rad(-80)
            @test hypot(s.set.wind_vec...) ≈ 12
            @test run_value(s.sam, :points, :kcu, :wind_vec) ≈ s.set.wind_vec
            step!(s; v_wind_gnd = 14.0)
            @test upwind_dir(s) ≈ deg2rad(-80)
            @test s.set.v_wind ≈ 14
        end
        # a torque that pulls more than the kite reels in
        foreach(_ -> step!(s; set_torque = -50.0), 1:5)
        @test reel_out_speed(s) < 0
    end

    @testset "a kite with a depower tape" begin
        copied = joinpath(mktempdir(), "kite")
        cp(folder, copied)
        """Change the text of a file of the copy, which must have it."""
        function edit(name, change)
            text = read(joinpath(copied, name), String)
            @test occursin(first(change), text)
            write(joinpath(copied, name), replace(text, change))
        end
        system = joinpath(copied, "system.yaml")
        edit("kite_settings.yaml", "depower: null" => "depower: te_center")
        edit("kite_settings.yaml", "steering_gain: 0.2" => "steering_gain: 0.2\n    depower_l0: 2.8\n    depower_gain: 0.5")
        @test_throws "v_depower" SingleLineKite(system; sim_time = 1)
        edit("settings.yaml", "v_steering: 0.2" => "v_steering: 0.2\n    v_depower: 0.075")
        s = SingleLineKite(system; rel_depower = 0.1, sim_time = 1)
        tape() = run_value(s.sam, :segments, :te_center, :rest_length)
        @test tape() ≈ 2.85
        @test s.sys_state.depower ≈ 0.1
        foreach(_ -> step!(s; rel_depower = 0.3), 1:10)
        @test s.sys_state.depower ≈ 0.1 + 0.5 * 0.075
        @test tape() ≈ 2.8 + 0.5s.sys_state.depower atol = 1e-6
        @test s.sys_state.var_14 ≈ 0.3

        # the mass of the KCU of the settings replaces that in the geometry
        edit("settings.yaml", "v_steering: 0.2" => "v_steering: 0.2\n    kcu_mass: 3.5")
        for (file, mass) in ((project, 1.0), (system, 3.5))
            (; definition, parts) = load_kite(file)
            @test definition.points[parts.kcu].extra_mass ≈ mass
        end
    end

    @testset "errors" begin
        @test_throws "does not exist" SingleLineKite("no_such_file.yaml")
        @test_throws "sim_time" SingleLineKite(project)
        @test_throws "no entry `kite_settings`" mktempdir() do path
            write(joinpath(path, "settings.yaml"), read(joinpath(folder, "settings.yaml")))
            write(joinpath(path, "system.yaml"), "system:\n  sim_settings: settings.yaml\n")
            SingleLineKite(joinpath(path, "system.yaml"); sim_time = 1)
        end
    end
end
nothing
