# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# Record the reference results of V3Kite.jl in this folder. See README.md for how to run it.

using Dates, LinearAlgebra, V3Kite
using V3Kite: KiteUtils, SymbolicAWEModels, run_value
using V3Kite.DiscretePIDs: set_K!

const Arrow = KiteUtils.Arrow
const PROJECT = "system_psm.yaml"
const DT = 0.05             # [s]
const FLIGHT_TIME = 5.0     # [s]
# The tapes move with the rate limits of the KCU, constant during each time step
const STEERING = (; start = 0.5, from = 0.0, to = 0.1, rate = 0.2)      # [s], [-], [-], [1/s]
const DEPOWER = (; start = 2.5, from = 0.3, to = 0.35, rate = 0.075)    # [s], [-], [-], [1/s]
# The parked kite is kept at the heading 0 with the controller of examples/simple_auto_parking.jl of V3Kite.jl. The mean is
# taken over one period of its slow, damped oscillation of the elevation.
const PARKING = (; time = 180.0, average = 33.0)    # [s]
const HEADING_P, HEADING_D, V_APP_REF, V_APP_MIN, MAX_STEERING = 1.1, 0.15, 13.1, 5.0, 0.175

command(input, t) = input.from + clamp(input.rate * (t - input.start), 0.0, input.to - input.from)

"""The settled kite, with the solver tolerance `tol`, or that of the project if `tol` is `nothing`."""
function settled_kite(cache_path; tol = nothing)
    settle = V3Kite.load_settle(PROJECT)
    set = V3Kite.Settings(V3Kite.project_path(PROJECT))
    settle.v_wind, settle.tether_length, settle.g_earth = set.v_wind, set.l_tether, set.g_earth
    settle.start_depower = set.depower + 10.0
    elevation = deg2rad(set.elevation)
    sam, _, failed = settle_wing(settle; position = set.l_tether .* [cos(elevation), 0.0, sin(elevation)],
                                 velocity = zeros(3), heading = 0.0, steering = STEERING.from,
                                 depower = DEPOWER.from, wind_vec = [set.v_wind, 0.0, 0.0], cache_path)
    failed && error("the settling failed")
    # a restart takes the brake from the definition
    sam.definition.winches[1].brake = true
    tol === nothing || (sam.set.abs_tol = sam.set.rel_tol = tol)
    V3Kite.with_model_cache(cache_path) do
        SymbolicAWEModels.init!(sam; remake = false, analytic_jacobian = settle.kite_set.analytic_jacobian, prn = false)
    end
    run_value(sam, :winches, 1, :brake) > 0.5 || error("the winch is not braked")
    return sam, settle.kite_set.geom
end

"""One row of the reference: the state of `sam` at the time `t` after the start of the flight."""
function row(sam, t)
    points = eachindex(sam.definition.points)
    vectors(quantity) = reduce(vcat, [collect(Float64, run_value(sam, :points, i, quantity)) for i in points])
    wing(quantity) = run_value(sam, :wings, 1, quantity)
    lift, drag = compute_lift_drag(sam)
    tape(k) = Float64(run_value(sam, :segments, k, :rest_length))
    return (; time = t, positions = vectors(:pos_w), velocities = vectors(:vel_w),
            elevation = wing(:elevation), azimuth = wing(:azimuth), heading = wing(:heading),
            winch_force = norm(run_value(sam, :winches, 1, :force)), tether_length = run_value(sam, :tethers, 1, :len),
            aero_force_b = collect(Float64, wing(:aero_force_b)), va_b = collect(Float64, wing(:va_b)), lift, drag,
            steering_left = tape(V3Kite.V3_STEERING_LEFT_IDX), steering_right = tape(V3Kite.V3_STEERING_RIGHT_IDX),
            depower_tape = tape(V3Kite.V3_DEPOWER_IDX))
end

"""Fly the maneuver: a step of the steering and one of the depower."""
maneuver(sam, t) = command(STEERING, t), command(DEPOWER, t)

"""A function that keeps the kite parked, with the gain scheduled with the apparent wind speed."""
function parking()
    pid = create_heading_pid(; K = HEADING_P, Ti = false, Td = HEADING_D, dt = DT, umin = -MAX_STEERING, umax = MAX_STEERING)
    return function (sam, t)
        heading, v_app = run_value(sam, :wings, 1, :heading), norm(run_value(sam, :wings, 1, :va_b))
        set_K!(pid, HEADING_P * V_APP_REF / max(v_app, V_APP_MIN), 0.0, heading)
        return pid(0.0, heading, 0.0), DEPOWER.from
    end
end

"""Fly from the state in the file `start`, with the steering and depower `control(sam, t)`, and return one row for each
time step."""
function fly(start, cache_path, control; tol, time)
    sam, geom = settled_kite(cache_path; tol)
    start_from_state!(sam, start) || error("cannot read $start")
    rows = [row(sam, 0.0)]
    for step in 1:round(Int, time / DT)
        steering, depower = control(sam, (step - 1) * DT)
        set_steering!(sam, steering, geom)
        set_depower!(sam, depower, steering, geom)
        SymbolicAWEModels.next_step!(sam; dt = DT, vsm_interval = 1)
        push!(rows, row(sam, step * DT))
    end
    return rows
end

"""The mean values of the parked kite over the last `PARKING.average` seconds, and their largest deviation from it."""
function parked_values(rows)
    last_rows = filter(r -> r.time > PARKING.time - PARKING.average, rows)
    values = (; elevation = r -> r.elevation, azimuth = r -> r.azimuth, heading = r -> r.heading,
              winch_force = r -> r.winch_force, lift_over_drag = r -> r.lift / r.drag)
    return map(collect(pairs(values))) do (name, value)
        samples = value.(last_rows)
        mean = sum(samples) / length(samples)
        (; name = string(name), mean, deviation = maximum(abs, samples .- mean))
    end
end

"""The largest distance of a point [m] and the largest relative difference of the winch force of two flights."""
function difference(a, b)
    distance(p, q) = maximum(norm, eachcol(reshape(p - q, 3, :)))
    return (; position = maximum(distance(x.positions, y.positions) for (x, y) in zip(a, b)),
            winch_force = maximum(abs(x.winch_force / y.winch_force - 1) for (x, y) in zip(a, b)))
end

"""Settle and fly the kite, and write `v3_start.arrow`, `v3_flight.arrow` and `v3_parked.arrow` to `folder`."""
function record(folder, cache_path; tol = 1e-6)
    set_data_path(joinpath(pkgdir(V3Kite), "data"))
    sam, _ = settled_kite(cache_path)
    start = joinpath(folder, "v3_start.arrow")
    save_state_log(sam, start)
    flight, coarse = [fly(start, cache_path, maneuver; tol = t, time = FLIGHT_TIME) for t in (tol, 10tol)]
    converged = difference(flight, coarse)
    parked = fly(start, cache_path, parking(); tol, time = PARKING.time)
    versions = ["$package" => string(pkgversion(package)) for package in (SymbolicAWEModels, KiteUtils,
                                                                          V3Kite.VortexStepMethod)]
    metadata = ["V3Kite" => readchomp(`git -C $(pkgdir(V3Kite)) rev-parse HEAD`), versions...,
                "julia" => string(VERSION), "date" => string(today()), "project" => PROJECT, "tolerance" => string(tol)]
    changes = ["position_change_10x_tolerance" => string(converged.position),
               "winch_force_change_10x_tolerance" => string(converged.winch_force)]
    Arrow.write(joinpath(folder, "v3_flight.arrow"), flight; metadata = [metadata; changes], compress = :zstd)
    Arrow.write(joinpath(folder, "v3_parked.arrow"), parked_values(parked); metadata)
    return (; flight, parked, converged)
end

if abspath(PROGRAM_FILE) == @__FILE__
    folder = isempty(ARGS) ? @__DIR__() : abspath(ARGS[1])
    mktempdir(cache -> record(folder, cache))
end
nothing
