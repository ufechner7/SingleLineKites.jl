# Copyright (c) 2025 Jelle Poland, Bart van de Lint
# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# The kite as a plant: step it, and read its state. Controllers of the winch and the flight are not part of this package.

"""
    SingleLineKite(system_yaml; rel_depower = nothing, dt = nothing, sim_time = nothing) -> SingleLineKite

The kite of the project file `system_yaml`, ready for [`step!`](@ref SingleLineKites.step!), at the position in its geometry
file. It is not settled, so it starts with a transient. Use [`init`](@ref) for a settled kite.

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
    "The mean wind profile, and the wind field if there is turbulence"
    const am::AtmosphericModel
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
    "Time of the model at the start of the log [s], not 0 after `warmup!`"
    t_start::Float64 = 0.0
end

function SingleLineKite(system_yaml::AbstractString; rel_depower = nothing, dt = nothing, sim_time = nothing)
    kite = load_kite(system_yaml; rel_depower)
    return SingleLineKite(kite, build_model(kite); dt, sim_time)
end

"""The kite with the initialised model `sam`, whose tapes have the lengths of the `kite` from [`load_kite`](@ref)."""
function SingleLineKite((; project, set, config, parts, rel_depower), sam::SymbolicAWEModel; dt, sim_time)
    dt = Float64(something(dt, 1 / set.sample_freq))
    sim_time = something(sim_time, set.sim_time)
    sim_time > 0 || error("$project: its settings have no `sim_time`, so give it as an argument")
    am = load_atmosphere(set)
    steps = round(Int, sim_time / dt)
    kcu = KCU(set)
    kcu.set_depower = kcu.depower = rel_depower
    kcu.set_steering = kcu.steering = 0.0
    s = SingleLineKite(; set, kcu, sam, am, config, parts, dt, steps, sys_state = SysState(sam), logger = Logger(sam, steps + 1))
    update_sys_state!(s.sys_state, s)
    log!(s.logger, s.sys_state)
    return s
end

"""
    init(v_wind_gnd, l_tether; system_yaml, elevation = nothing, upwind_dir = -π / 2, depower_setpoint = nothing, dt = nothing,
         sim_time = nothing, body_start_damping = nothing, body_sim_damping = nothing, damping_per_stiffness = nothing,
         use_turbulence = nothing, solver = nothing, warmup_time = 0.0, warmup_torque = nothing, cache_path = nothing,
         remake_settled_state = false) -> SingleLineKite

The settled kite of the project file `system_yaml`, ready for [`step!`](@ref SingleLineKites.step!), with its winch not braked.

`v_wind_gnd` is the wind speed at the reference height [m/s], and `l_tether` the length of the tether [m]. `upwind_dir` is the
direction the wind comes from [rad], clockwise from north. The kite is settled downwind of the ground station at the
`elevation` [deg], by default that of the settings, with the heading 0 and the depower `depower_setpoint` (0 to 1), by default
that of the settings. `dt` and `sim_time` [s] are those of [`SingleLineKite`](@ref).

How it is settled is in the file `settle_settings` of the project, see [`SettleConfig`](@ref). These keywords change it, or
the damping with which the kite then flies:

- `body_start_damping` [1/s]: the `body_frame_damping` at the start of the settling, for each axis of the wing
- `body_sim_damping` [1/s]: the `body_frame_damping` during the flight, instead of that in the geometry file. Damping in the
  plane of the wing, the first two axes, suppresses oscillations but also reduces the turn rate
- `damping_per_stiffness` [s]: that of the tether and the bridle, instead of the values in the geometry file

The settled state is saved in the folder `cache_path`, by default in the scratch space of this package, and loaded the next
time that the files of the kite and the arguments are the same. `remake_settled_state = true` settles the kite again.

`use_turbulence` is the relative turbulence, 0 for none and by default that of the settings. The first time, creating the wind
field takes about a minute, and its file has about 0.6 GB with the default grid. The kite is settled without turbulence.

`solver` is the name of the solver, by default that of the settings: `"fbdf"`, `"rodas5p"` or `"dnordsieckbdf"`, each also
with `_schur` appended. All solvers use the same settled state, that of the solver with which the kite was settled first.

`warmup_time` [s] and `warmup_torque` are the arguments of [`warmup!`](@ref), which is called if the time is not 0.
"""
function init(v_wind_gnd, l_tether; system_yaml, elevation = nothing, upwind_dir = -π / 2, depower_setpoint = nothing,
              dt = nothing, sim_time = nothing, body_start_damping = nothing, body_sim_damping = nothing,
              damping_per_stiffness = nothing, use_turbulence = nothing, solver = nothing, warmup_time = 0.0,
              warmup_torque = nothing, cache_path = nothing, remake_settled_state = false)
    kite = load_kite(system_yaml; rel_depower = depower_setpoint)
    (; project, set, definition, transforms, rel_depower) = kite
    settle = SettleConfig(project_entry(project, "settle_settings"))
    if body_start_damping !== nothing
        append!(empty!(settle.body_start_damping), damping_vector(body_start_damping, "body_start_damping"))
    end
    v_wind_gnd > 0 && l_tether > 0 || error("init: the wind speed and the length of the tether must be positive")
    elevation = something(elevation, isempty(set.elevations) ? 0.0 : set.elevation)
    0 < elevation < 90 || error("init: the elevation must be between 0° and 90°, but is $(elevation)°; the settings of " *
                                "$project are used if it is not an argument")
    set_wind!(set, v_wind_gnd, upwind_dir)
    use_turbulence === nothing || (set.use_turbulence = use_turbulence)
    solver === nothing || (set.solver = solver)

    if body_sim_damping !== nothing
        body_sim_damping = damping_vector(body_sim_damping, "body_sim_damping")
        foreach(i -> definition.points[i].model.body_frame_damping = copy(body_sim_damping), damped_points(definition))
    end
    only(definition.tethers).init_stretched_length = l_tether
    transform = only(transforms)
    transform.elevation, transform.azimuth = deg2rad(elevation), atan(set.wind_vec[2], set.wind_vec[1])
    transform.heading = 0.0
    KiteGeometry.place!(definition, transforms)
    sam = build_model(kite)
    if damping_per_stiffness !== nothing
        for k in line_segments(sam)
            model = sam.definition.segments[k].model  # the model has a copy of the definition
            model.unit_damping, model.damping_per_stiffness = nothing, damping_per_stiffness
        end
    end
    name = settled_state_name(kite.config.name, project; v_wind_gnd = Float64(v_wind_gnd), upwind_dir = Float64(upwind_dir),
                              l_tether = Float64(l_tether), elevation = Float64(elevation), rel_depower,
                              settle.body_start_damping, body_sim_damping, damping_per_stiffness)
    settled_model!(sam, kite, settle; name, cache_path = something(cache_path, default_cache_path()),
                   remake = remake_settled_state, rel_depower, damping_per_stiffness)
    s = SingleLineKite(kite, sam; dt, sim_time)
    warmup_time > 0 && warmup!(s, warmup_time; winch_torque = warmup_torque)
    return s
end

"""
    warmup!(s::SingleLineKite, warmup_time; depower = nothing, winch_torque = nothing)

Fly `warmup_time` seconds without steering, and then start the log and its time again. The settled kite is in the equilibrium of
a model with a braked winch, so without this a flight starts with a small transient.

`depower` is the commanded depower, by default the present one. `winch_torque` is a function `(s, l_hold) -> torque` [Nm], which
is called for each step with the unstretched length of the tether at the start [m]. It should control the winch as the flight
that follows. Without it, the winch holds the present force of the tether, as [`step!`](@ref SingleLineKites.step!).
"""
function warmup!(s::SingleLineKite, warmup_time; depower = nothing, winch_torque = nothing)
    steps = round(Int, warmup_time / s.dt)
    steps < 1 && return nothing
    rel_depower = something(depower, get_depower(s.kcu))
    l_hold = unstretched_length(s)
    s.logger = Logger(s.sam, steps)
    for _ in 1:steps
        step!(s; rel_depower, set_torque = winch_torque === nothing ? nothing : winch_torque(s, l_hold))
    end
    s.t_start += s.sys_state.time
    s.t_prev = NaN  # no heading rate in the first row
    s.sys_state = SysState(s.sam)
    s.logger = Logger(s.sam, s.steps + 1)
    update_sys_state!(s.sys_state, s)
    log!(s.logger, s.sys_state)
    return nothing
end

"""The model of the atmosphere for the settings `set`. With turbulence, it loads the wind field, or creates it."""
function load_atmosphere(set)
    set.use_turbulence >= 0 || error("`use_turbulence` must not be negative, but is $(set.use_turbulence)")
    set.use_turbulence > 0 || return AtmosphericModel(set)
    set.profile_law == 6 && error("turbulence is not supported with the wind profile 6")
    hypot(set.wind_vec[1], set.wind_vec[2]) > 0 || error("turbulence needs a horizontal wind")
    set.use_wind_vec = true  # the turbulent wind has a vertical part
    return AtmosphericModel(set)
end

"""The wind with turbulence at the kite, as the wind at the reference height that gives it. The turbulent wind is the same for all
parts of the kite and the tether, but they have the mean wind profile."""
function turbulent_wind(s::SingleLineKite)
    (; am) = s
    position = pos_kite(s)
    wind, _ = calc_turbulent_wind(am, position, s.sys_state.time; upwind_dir = upwind_dir(s))
    # calc_turbulent_wind also uses the wind at 10 m if the kite is lower
    return wind / calc_wind_factor(am, max(position[3], 10.0))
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

With turbulence, the wind is constant during a step. The settings keep the mean wind, and the log has the turbulent one.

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
    state = s.sys_state
    mean_wind = copy(set.wind_vec)
    turbulent = set.use_turbulence > 0
    turbulent && (set.wind_vec = turbulent_wind(s))
    try
        next_step!(sam; set_values = [torque], dt, vsm_interval)
        update_sys_state!(state, s)  # with the turbulent wind
    finally
        turbulent && (set.wind_vec = mean_wind)
    end
    state.set_steering, state.var_14 = rel_steering, rel_depower
    # calculated once, because it needs the loads of the whole kite
    (; lift, drags) = aero_forces(sam, s.parts.kcu)
    force, total = dynamic_force(sam), sum(drags)
    smallest = drag_floor(force)
    state.var_15 = drags.wing > smallest ? lift / drags.wing : NaN
    state.var_16 = total > smallest ? lift / total : NaN
    state.var_01, state.var_09, state.var_10, state.var_11 = drag_coeffs(drags, force)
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
KCU and the `heading_rate` [rad/s], the change of the heading since the last call. The time is that since the start of the log.
"""
function KiteUtils.update_sys_state!(state::SysState, s::SingleLineKite, zoom = 1.0)
    update_sys_state!(state, s.sam, zoom)
    state.time -= s.t_start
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

The heading of the kite [rad]: the direction of its nose, 0 towards the zenith, and positive to the right as seen from the
ground station.
"""
KiteUtils.calc_heading(s::SingleLineKite) = wing_value(s.sam, :heading)

"""
    calc_course(s::SingleLineKite) -> Float64

The course of the kite [rad]: the direction of its velocity, counted as the heading.
"""
KiteUtils.calc_course(s::SingleLineKite) = wing_value(s.sam, :course)

"""
    v_wind_kite(s::SingleLineKite)

The mean wind at the height of the kite [m/s], without turbulence.
"""
v_wind_kite(s::SingleLineKite) = s.set.profile_law == 0 ? s.set.wind_vec :
                                 calc_wind_factor(s.am, calc_height(s)) * s.set.wind_vec

"""
    lift_drag(s::SingleLineKite) -> (lift, drag)

The lift and the drag of the wing [N].
"""
function lift_drag(s::SingleLineKite)
    (; lift, drags) = aero_forces(s.sam, s.parts.kcu)
    return lift, drags.wing
end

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
    (; wing, tether, bridle, kcu) = aero_forces(s.sam, s.parts.kcu).drags
    tether_drag = tether + bridle + kcu
    return wing, tether_drag, wing + tether_drag
end

"""
    drag_coeffs(s::SingleLineKite) -> (; wing, tether, bridle, kcu)

The drag coefficients of the parts of the kite, all for the projected area of the wing, its apparent wind and an air density of
1.225 kg/m³. Each point counts for one part, so their sum is the coefficient of [`total_drag`](@ref). Half of the drag of a
line belongs to each of its ends: the first half segment of the tether counts for the KCU. Zero without apparent wind.
"""
drag_coeffs(s::SingleLineKite) = drag_coeffs(aero_forces(s.sam, s.parts.kcu).drags, dynamic_force(s.sam))
drag_coeffs(drags, force) = map(drag -> force > 0 ? drag / force : 0.0, drags)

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
