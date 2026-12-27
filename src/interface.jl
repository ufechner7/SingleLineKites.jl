# Copyright (c) 2025 Jelle Poland, Bart van de Lint
# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# The kite as a plant: step it, and read its state. Controllers of the winch and the flight are not part of this package.

"""
    SingleLineKite(system_yaml; rel_depower = nothing, dt = nothing, sim_time = nothing) -> SingleLineKite

The kite of the project file `system_yaml`, ready for [`step!`](@ref SingleLineKites.step!), at the position in its geometry
file. It is not settled, so it starts with a transient.

`rel_depower` (0 to 1) is the initial depower, by default the `depower` of the settings. `dt` [s] is the time step, by default
`1 / sample_freq` of the settings, and `sim_time` [s] the longest time that can be logged, by default that of the settings.
"""
Base.@kwdef mutable struct SingleLineKite <: AbstractKiteModel
    "The settings, also those of `sam`"
    const set::Settings
    "The actuators of the kite control unit, with the speed limits `v_steering` and `v_depower` of the settings"
    const kcu::KCU
    "The model and its run"
    const sam::SymbolicAWEModel
    "The description of the kite from its `kite_settings` file"
    const config::KiteConfig
    "The indices of its parts"
    const parts::KiteParts
    "Time step of `step!` [s]"
    const dt::Float64
    "The present state, updated by `step!`"
    sys_state::SysState
    "The log, with the start and each step"
    logger::Logger
    "Number of steps that the log has space for"
    const steps::Int
    "Time and heading at the last update of a state, for the heading rate [s], [rad]"
    t_prev::Float64 = NaN
    heading_prev::Float64 = NaN
end

function SingleLineKite(system_yaml::AbstractString; rel_depower = nothing, dt = nothing, sim_time = nothing)
    (; sam, config, parts, rel_depower) = load_model(system_yaml; rel_depower)
    set = sam.set
    set.use_turbulence > 0 && error("$system_yaml: turbulence is not supported yet, set `use_turbulence` to 0")
    dt = Float64(something(dt, 1 / set.sample_freq))
    sim_time = something(sim_time, set.sim_time)
    sim_time > 0 || error("$system_yaml: its settings have no `sim_time`, so give it as an argument")
    steps = round(Int, sim_time / dt)
    kcu = KCU(set)
    kcu.set_depower = kcu.depower = rel_depower
    kcu.set_steering = kcu.steering = 0.0
    s = SingleLineKite(; set, kcu, sam, config, parts, dt, steps, sys_state = SysState(sam), logger = Logger(sam, steps + 1))
    update_sys_state!(s.sys_state, s)
    log!(s.logger, s.sys_state)
    return s
end

Base.show(io::IO, s::SingleLineKite) =
    print(io, "SingleLineKite ", s.config.name, " at ", round(s.sys_state.time; digits = 3), " s")

"""
    step!(s::SingleLineKite; rel_depower = 0.0, rel_steering = 0.0, v_wind_gnd = nothing, upwind_dir = nothing,
          set_torque = nothing, vsm_interval = 1)

Advance the simulation by `s.dt`, update `s.sys_state` and log it.

`rel_depower` (0 to 1) and `rel_steering` (-1 to 1) are commands: the KCU moves the tapes towards them with a limited speed.
Positive steering shortens the left tape. For a kite without a depower tape, `rel_depower` must be 0. `v_wind_gnd` [m/s] and
`upwind_dir` [rad] change the wind from this step on.

The winch gets the torque `set_torque` [Nm], or without it the one that holds the present force of the tether. To hold a length
or a speed, use a controller, for example of WinchControllers.jl with [`drum_params`](@ref).

The aerodynamics are solved every `vsm_interval` steps, 0 for never.

The log has the commands and what the KCU did:

| quantity | commanded      | actual     |
|:---------|:---------------|:-----------|
| steering | `set_steering` | `steering` |
| depower  | `var_14`       | `depower`  |

`var_01`, `var_09`, `var_10` and `var_11` are the drag coefficients of the wing, the tether, the bridle and the KCU, see
[`drag_coeffs`](@ref). `var_15` is the ratio of lift and drag of the wing, and `var_16` that with the drag of the tether, the
bridle and the KCU. Both are `NaN` while the wing carries nothing, see [`drag_floor`](@ref).
"""
function step!(s::SingleLineKite; rel_depower = 0.0, rel_steering = 0.0, v_wind_gnd = nothing, upwind_dir = nothing,
               set_torque = nothing, vsm_interval = 1)
    (; set, kcu, sam, dt) = s
    # the command, because the KCU would reach a wrong one only slowly
    s.parts.depower == 0 && tape_lengths(s.config, s.parts, rel_depower, 0.0)
    v_wind_gnd === nothing && upwind_dir === nothing || set_wind!(set, v_wind_gnd, upwind_dir)
    set_depower_steering(kcu, rel_depower, rel_steering)
    on_timer(kcu, dt)
    for (k, len) in tape_lengths(s.config, s.parts, get_depower(kcu), get_steering(kcu))
        set_run_value!(sam, :segments, k, :rest_length, len)
    end
    torque = set_torque === nothing ? only(calc_steady_torque(sam)) : set_torque
    next_step!(sam; set_values = [torque], dt, vsm_interval)

    state = s.sys_state
    update_sys_state!(state, s)
    state.set_steering, state.var_14 = rel_steering, rel_depower
    lift, wing_drag = lift_drag(s)
    total, smallest = total_drag(s)[3], drag_floor(sam)
    state.var_15 = wing_drag > smallest ? lift / wing_drag : NaN
    state.var_16 = total > smallest ? lift / total : NaN
    state.var_01, state.var_09, state.var_10, state.var_11 = drag_coeffs(s)
    log!(s.logger, state)
    return nothing
end

"""Change the speed [m/s] or the direction [rad] of the horizontal wind, `nothing` keeps the present one. The settings have the
wind as `wind_vec`, or as speed and direction, and refuse to set the other one."""
function set_wind!(set, v_wind_gnd, upwind_dir)
    v_wind, direction = something(v_wind_gnd, set.v_wind), something(upwind_dir, deg2rad(set.upwind_dir))
    if set.use_wind_vec
        set.wind_vec = wind_vec_from_angles(v_wind, direction, 0.0)
    else
        set.v_wind, set.upwind_dir, set.upwind_elevation = v_wind, rad2deg(direction), 0.0
    end
    return nothing
end

"""
    update_sys_state!(state::SysState, s::SingleLineKite, zoom = 1.0)

Write the present state of `s` into `state`, as the method for the model does, and also the `steering` and `depower` of the
KCU and the `heading_rate` [rad/s], the change of the heading since the last call.
"""
function KiteUtils.update_sys_state!(state::SysState, s::SingleLineKite, zoom = 1.0)
    update_sys_state!(state, s.sam, zoom)
    dt = state.time - s.t_prev
    dt > 0 && (state.heading_rate = wrap2pi(state.heading - s.heading_prev) / dt)
    s.t_prev, s.heading_prev = state.time, state.heading
    state.steering, state.depower = get_steering(s.kcu), get_depower(s.kcu)
    return nothing
end

# ============================ State queries ============================ #

"""
    pos_kite(s::SingleLineKite)

The position of the kite [m]: 30 % of the chord behind the leading edge in the middle of the wing, where about its centre of
pressure is. With an even number of stations, that is the mean of the two in the middle.
"""
function pos_kite(s::SingleLineKite)
    struts = only(s.sam.aero).wing_segments
    n = length(struts)
    middle = (struts[(n + 1) ÷ 2], struts[n ÷ 2 + 1])
    pos(i) = run_value(s.sam, :points, i, :pos_w)
    return sum(0.7pos(le) + 0.3pos(te) for (le, te) in middle) / 2
end

"""
    calc_height(s::SingleLineKite) -> Float64

The height of the kite above the ground station [m].
"""
calc_height(s::SingleLineKite) = pos_kite(s)[3]

"""
    calc_elevation(s::SingleLineKite) -> Float64

The elevation angle of the kite [rad].
"""
KiteUtils.calc_elevation(s::SingleLineKite) = calc_elevation(pos_kite(s))

"""
    upwind_dir(s::SingleLineKite) -> Float64
    upwind_dir(v_wind_gnd::AbstractVector) -> Float64

The direction the wind comes from [rad], clockwise from north, `NaN` without a horizontal wind.
"""
upwind_dir(s::SingleLineKite) = upwind_dir(s.set.wind_vec)
upwind_dir(v_wind_gnd::AbstractVector) =
    iszero(v_wind_gnd[1]) && iszero(v_wind_gnd[2]) ? NaN : -(atan(v_wind_gnd[2], v_wind_gnd[1]) + π / 2)

"""
    calc_azimuth(s::SingleLineKite) -> Float64

The azimuth of the kite in the wind reference frame [rad], positive anti-clockwise seen from above.
"""
calc_azimuth(s::SingleLineKite) = azn2azw(calc_azimuth_north(s); upwind_dir = upwind_dir(s))

"""
    calc_azimuth_east(s::SingleLineKite) -> Float64

The azimuth of the kite from east [rad], positive anti-clockwise seen from above.
"""
calc_azimuth_east(s::SingleLineKite) = azimuth_east(pos_kite(s))

"""
    calc_azimuth_north(s::SingleLineKite) -> Float64

The azimuth of the kite from north [rad], positive anti-clockwise seen from above.
"""
calc_azimuth_north(s::SingleLineKite) = azimuth_north(pos_kite(s))

"""
    kite_ref_frame(s::SingleLineKite) -> (x, y, z)

The axes of the wing in the frame of the world.
"""
function kite_ref_frame(s::SingleLineKite)
    R_b_to_w = wing_value(s.sam, :R_b_to_w)
    return R_b_to_w[:, 1], R_b_to_w[:, 2], R_b_to_w[:, 3]
end

"""
    calc_orient_quat(s::SingleLineKite; viewer = false)

The orientation of the kite with respect to north, east and down as a quaternion, the real part first. With `viewer = true`,
that of a camera at the kite that looks along its z-axis.
"""
function calc_orient_quat(s::SingleLineKite; viewer = false)
    x, y, z = kite_ref_frame(s)
    if viewer
        position = pos_kite(s)
        rotation = rot(position, position + z, -x)
    else
        ax, ay, az = SVector(1, 0, 0), SVector(0, 1, 0), SVector(0, 0, 1)
        rotation = rot3d(ax, ay, az, fromENU2NED(x), fromENU2NED(y), fromENU2NED(z))
    end
    return Rotations.params(QuatRotation(rotation))
end

"""
    orient_euler(s::SingleLineKite) -> SVector

The roll, pitch and yaw angle of the kite [rad].
"""
orient_euler(s::SingleLineKite) = SVector(quat2euler(QuatRotation(calc_orient_quat(s))))

"""
    calc_heading(s::SingleLineKite) -> Float64

The heading of the kite [rad], 0 towards a higher elevation, and positive towards a higher azimuth.
"""
KiteUtils.calc_heading(s::SingleLineKite) = wing_value(s.sam, :heading)

"""
    calc_course(s::SingleLineKite) -> Float64

The direction of the velocity of the kite [rad], counted as the heading.
"""
KiteUtils.calc_course(s::SingleLineKite) = wing_value(s.sam, :course)

"""
    v_wind_kite(s::SingleLineKite)

The wind at the height of the kite [m/s].
"""
v_wind_kite(s::SingleLineKite) = s.set.profile_law == 0 ? s.set.wind_vec :
                                 calc_wind_factor(s.sam.am, calc_height(s)) * s.set.wind_vec

"""
    lift_drag(s::SingleLineKite) -> (lift, drag)

The lift and the drag of the wing [N].
"""
lift_drag(s::SingleLineKite) = compute_lift(s.sam), compute_drag(s.sam)

"""
    cl_cd(s::SingleLineKite) -> (cl, cd)

The lift and drag coefficients of the wing, for its projected area and an air density of 1.225 kg/m³. Zero without apparent
wind.
"""
function cl_cd(s::SingleLineKite)
    force = dynamic_force(s.sam)
    return force > 0 ? lift_drag(s) ./ force : (0.0, 0.0)
end

"""
    total_drag(s::SingleLineKite) -> (wing_drag, tether_drag, total)

The drag of the wing, that of the tether, the bridle and the KCU, and the sum [N].
"""
function total_drag(s::SingleLineKite)
    wing_drag, tether_drag = compute_drag(s.sam), compute_tether_drag(s.sam)
    return wing_drag, tether_drag, wing_drag + tether_drag
end

"""
    drag_coeffs(s::SingleLineKite) -> (; wing, tether, bridle, kcu)

The drag coefficients of the parts of the kite, all for the projected area of the wing, its apparent wind and an air density of
1.225 kg/m³. Each point counts for one part, so their sum is the coefficient of [`total_drag`](@ref). Half of the drag of a
line belongs to each of its ends: the first half segment of the tether counts for the KCU. Zero without apparent wind.
"""
function drag_coeffs(s::SingleLineKite)
    (; sam) = s
    force = dynamic_force(sam)
    force > 0 || return (; wing = 0.0, tether = 0.0, bridle = 0.0, kcu = 0.0)
    (; kcu) = s.parts
    (; segments, tethers) = sam.definition
    on_tether = Set(i for k in only(tethers).segments for i in segments[k].points if i != kcu)
    return (; wing = compute_drag(sam) / force, tether = point_drag(in(on_tether), sam) / force,
            bridle = point_drag(i -> i != kcu && !(i in on_tether) && !is_wing_node(sam, i), sam) / force,
            kcu = point_drag(==(kcu), sam) / force)
end

"""
    winch_force(s::SingleLineKite) -> Float64

The force of the tether at the winch [N].
"""
SymbolicAWEModels2.winch_force(s::SingleLineKite) = norm(run_value(s.sam, :winches, 1, :force))

"""
    tether_length(s::SingleLineKite) -> Float64

The stretched length of the tether [m].
"""
SymbolicAWEModels2.tether_length(s::SingleLineKite) = run_value(s.sam, :tethers, 1, :stretched_len)

"""
    unstretched_length(s::SingleLineKite) -> Float64

The unstretched length of the tether [m].
"""
SymbolicAWEModels2.unstretched_length(s::SingleLineKite) = run_value(s.sam, :tethers, 1, :len)

"""
    reel_out_speed(s::SingleLineKite) -> Float64

The reel-out speed of the winch [m/s].
"""
reel_out_speed(s::SingleLineKite) = run_value(s.sam, :winches, 1, :vel)

"""
    drum_params(s::SingleLineKite) -> (drum_radius, gear_ratio, friction)

What a torque controller needs to know about the winch: the radius of the drum [m], the gear ratio, and the present friction
torque [Nm], which has the sign of the reel-out speed.
"""
function drum_params(s::SingleLineKite)
    winch(quantity) = run_value(s.sam, :winches, 1, quantity)
    return winch(:drum_radius), winch(:gear_ratio), winch(:friction)
end

"""
    states(s::SingleLineKite) -> Int

The number of states of the solver.
"""
states(s::SingleLineKite) = length(s.sam.integrator.u)

"""
    spring_forces(s::SingleLineKite) -> Vector{Float64}

The tension of each segment of the tether [N].
"""
spring_forces(s::SingleLineKite) = [run_value(s.sam, :segments, k, :force) for k in s.sam.definition.tethers[1].segments]
