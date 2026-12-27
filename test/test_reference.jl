# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# The V3 kite must fly as in V3Kite.jl: the same start and the same lengths of the tapes, see reference/README.md.

using Pkg
if dirname(Pkg.project().path) == dirname(@__DIR__)
    Pkg.activate(@__DIR__)
end

using KiteUtils: KiteUtils, load_log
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
nothing
