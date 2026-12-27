# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# The V3 kite must fly as in V3Kite.jl: the same start and the same lengths of the tapes, see reference/README.md.

using Pkg
if dirname(Pkg.project().path) in (dirname(@__DIR__), joinpath(dirname(@__DIR__), "examples"))  # examples: after the menu
    Pkg.activate(@__DIR__)
end

using KiteUtils: KiteUtils, SysState, load_log
using SingleLineKites, SymbolicAWEModels2, Test
using SingleLineKites: length_to_depower, lengths_to_steering, step!

@testset "the V3 kite flies as in V3Kite.jl" begin
    folder = joinpath(@__DIR__, "reference")
    flight = KiteUtils.Arrow.Table(joinpath(folder, "v3_flight.arrow"))
    s = SingleLineKite(joinpath(pkgdir(SingleLineKites), "data", "v3", "system_psm.yaml"); sim_time = last(flight.time))
    (; sam, kcu) = s
    points = eachindex(sam.definition.points)
    positions() = reduce(vcat, run_value(sam, :points, i, :pos_w) for i in points)
    @test s.sys_state.depower ≈ 0.3
    @test run_value(sam, :segments, s.parts.depower, :rest_length) ≈ 1.7

    # the conditions of the reference
    s.set.solver, s.set.abs_tol, s.set.rel_tol = "dnordsieckbdf_schur", 1e-6, 1e-6
    only(sam.definition.winches).model.brake = 1.0
    init!(sam; prn = false)
    state = only(load_log("v3_start"; path = folder).syslog)
    update_from_sysstate!(sam, state)
    @test positions() ≈ flight.positions[1]
    @test unstretched_length(s) ≈ only(state.l_tether)
    @test winch_force(s) ≈ flight.winch_force[1] rtol = 1e-3
    @test all(isapprox.(lift_drag(s), (flight.lift[1], flight.drag[1]); rtol = 1e-3))
    distances, force_errors, heading_errors = Float64[], Float64[], Float64[]
    for k in eachindex(flight.time)[2:end]
        # the KCU is already where the tapes of the reference are in this step
        kcu.steering = lengths_to_steering(s.config.actuation, flight.steering_left[k], flight.steering_right[k])
        kcu.depower = length_to_depower(s.config.actuation, flight.depower_tape[k])
        step!(s; rel_steering = kcu.steering, rel_depower = kcu.depower)
        change = reshape(positions() - flight.positions[k], 3, :)
        push!(distances, maximum(sqrt.(sum(abs2, change; dims = 1))))
        push!(force_errors, abs(winch_force(s) / flight.winch_force[k] - 1))
        push!(heading_errors, abs(calc_heading(s) - flight.heading[k]))
    end
    @info "largest differences from V3Kite.jl" position_mm = 1000maximum(distances) winch_force_percent = 100maximum(force_errors)
    @test maximum(distances) < 0.01      # [m], of any point
    @test maximum(force_errors) < 0.01
    @test maximum(heading_errors) < 1e-3
    @test rad2deg(calc_heading(s)) > 100  # it has turned a lot
end

@testset "the V3 kite settles as in V3Kite.jl" begin
    folder = joinpath(@__DIR__, "reference")
    project = joinpath(pkgdir(SingleLineKites), "data", "v3", "system_psm.yaml")
    cache_path = mktempdir()
    # the conditions of the reference, which are those of the settings, but with its solver: at the tolerance of 0.01, the
    # winch force of the settled kite depends on the solver by up to 2 %
    s = init(15.4, 250.0; system_yaml = project, solver = "fbdf", cache_path, sim_time = 80)
    (; sam) = s
    state = only(load_log("v3_start"; path = folder).syslog)
    distances = [hypot((run_value(sam, :points, i, :pos_w) - [state.X[i], state.Y[i], state.Z[i]])...)
                 for i in eachindex(sam.definition.points)]
    @info "settled, compared with V3Kite.jl" position_mm = 1000maximum(distances) winch_force = winch_force(s) reference = state.winch_force[1]
    @test maximum(distances) < 0.02      # [m]
    @test winch_force(s) ≈ state.winch_force[1] rtol = 0.005
    @test calc_heading(s) ≈ state.heading atol = deg2rad(0.02)
    @test unstretched_length(s) ≈ 250

    @testset "parked" begin
        s.set.solver, s.set.abs_tol, s.set.rel_tol = "dnordsieckbdf_schur", 1e-6, 1e-6
        only(sam.definition.winches).model.brake = 1.0
        start = SysState(sam; precision = Float64)
        init!(sam; prn = false)
        update_from_sysstate!(sam, start)
        # the controller of the reference, see record_v3kite.jl
        wing(quantity) = run_value(sam, :wings, 1, quantity)
        values = map(1:s.steps) do _
            heading, rate = calc_heading(s), s.sys_state.heading_rate
            gain = 1.1 * 13.1 / max(hypot(wing(:va_b)...), 5)
            step!(s; rel_depower = 0.3, rel_steering = clamp(-gain * (heading + 0.15rate), -0.175, 0.175))
            [wing(:elevation), wing(:azimuth), calc_heading(s), winch_force(s), /(lift_drag(s)...)]
        end
        # the mean over one period of the slow oscillation, as in the reference, but after 80 s instead of 180 s
        values = values[(end - round(Int, 33 / s.dt) + 1):end]
        elevation, azimuth, heading, force, lift_over_drag = sum(values) / length(values)
        parked = KiteUtils.Arrow.Table(joinpath(folder, "v3_parked.arrow"))
        reference(name) = parked.mean[findfirst(==(name), parked.name)]
        @test elevation ≈ reference("elevation") atol = deg2rad(0.02)
        @test azimuth ≈ reference("azimuth") atol = deg2rad(0.01)
        @test heading ≈ reference("heading") atol = deg2rad(0.005)
        @test force ≈ reference("winch_force") rtol = 0.01
        @test lift_over_drag ≈ reference("lift_over_drag") rtol = 0.001
    end
end
nothing
