# Copyright (c) 2025 Bart van de Lint
# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# Settle a kite: fly it with a high damping and a braked winch until its shape is in equilibrium, and save this state.

"""
    SettleConfig

How a kite is settled, from the block `settle_settings` of a file. At which wind, tether length, elevation and depower it is
settled is not part of it, see [`init`](@ref).
"""
Base.@kwdef struct SettleConfig
    "Number of steps"
    num_steps::Int
    "Duration of a step [s]"
    dt::Float64
    "Number of steps until the damping has decayed to that of the geometry file"
    decay_steps::Int
    "`body_frame_damping` at the start, along the axes of the wing [1/s]"
    body_start_damping::Vector{Float64}
    "The depower starts higher by this, and goes linearly to its final value [-]"
    start_depower_offset::Float64
    "Change of the heading at which the kite is placed for each step, per deviation of its heading"
    heading_gain::Float64
    "Least `damping_per_stiffness` of the tether and the bridle while settling, if `init` gets a value for it [s]"
    min_damping_per_stiffness::Float64
end

"""
    SettleConfig(path) -> SettleConfig

The block `settle_settings` of the file `path`. A missing or unknown key is an error.
"""
function SettleConfig(path::AbstractString)
    block = get(YAML.load_file(path), "settle_settings", nothing)
    check_keys(block, string.(fieldnames(SettleConfig)), (), path, "settle_settings")
    function value(key)
        type = fieldtype(SettleConfig, key)
        given = block[string(key)]
        type == Vector{Float64} && return damping_vector(given, "$path: `settle_settings.$key`")
        given isa Real && isfinite(given) && (type != Int || isinteger(given)) ||
            error("$path: `settle_settings.$key` must be a$(type == Int ? "n integer" : " number"), not $(repr(given))")
        return type(given)
    end
    config = SettleConfig(; (key => value(key) for key in fieldnames(SettleConfig))...)
    config.num_steps > 0 && config.decay_steps > 0 && config.dt > 0 ||
        error("$path: `num_steps`, `decay_steps` and `dt` must be positive")
    config.decay_steps <= config.num_steps || error("$path: `decay_steps` must not be larger than `num_steps`")
    return config
end

"""A damping as one number for each axis. `name` is for the error message."""
function damping_vector(damping, name)
    values = damping isa Real ? fill(damping, 3) : damping
    values isa AbstractVector && length(values) == 3 && all(x -> x isa Real && isfinite(x) && x >= 0, values) ||
        error("$name must be one number for all axes or one for each of the three, not negative, but is $(repr(damping))")
    return Float64[values...]
end

"""The points whose `body_frame_damping` is higher while settling: those that have a value in the geometry file, zero is
enough, and are not on the tether."""
function damped_points(definition)
    (; points, segments, tethers) = definition
    on_tether = Set(i for k in only(tethers).segments for i in segments[k].points)
    return [i for i in eachindex(points) if !(i in on_tether) && !(points[i].model isa KiteGeometry.NoModel) &&
            points[i].model.body_frame_damping !== nothing]
end

"""The segments of the tether and the bridle: all without those between two points of the wing."""
line_segments(sam) = [k for (k, segment) in enumerate(sam.definition.segments) if !all(i -> is_wing_node(sam.definition, i), segment.points)]

"""
    settle!(sam, kite, settle; rel_depower, damping_per_stiffness = nothing)

Settle the kite of the initialised model `sam` at the present angles of its transform, and with the present wind. `kite` is its
`KiteConfig` and `KiteParts`.

The aerodynamics of a kite far from its equilibrium push it away. Therefore, each step starts with turning the whole kite back
to the elevation and azimuth of its transform. The heading of the transform is changed until the kite holds the heading that
the transform had at the start.
"""
function settle!(sam, (; config, parts), settle::SettleConfig; rel_depower, damping_per_stiffness = nothing)
    transform = only(sam.transforms)
    heading = transform.heading
    set_run_value!(sam, :winches, 1, :brake, true)
    if damping_per_stiffness !== nothing
        ratio = max(damping_per_stiffness, settle.min_damping_per_stiffness)
        for k in line_segments(sam)
            set_run_value!(sam, :segments, k, :unit_damping, ratio * run_value(sam, :segments, k, :unit_stiffness))
        end
    end
    damped = [i => damping_vector(run_value(sam, :points, i, :body_frame_damping), "body_frame_damping")
              for i in damped_points(sam.definition)]
    for step in 1:settle.num_steps
        decay = max(0.0, 1 - step / settle.decay_steps)
        for (i, flown) in damped
            set_run_value!(sam, :points, i, :body_frame_damping, max.(decay * settle.body_start_damping, flown))
        end
        if parts.depower != 0
            offset = settle.start_depower_offset * (settle.num_steps - step) / max(settle.num_steps - 1, 1)
            for (k, len) in tape_lengths(config, parts, min(rel_depower + offset, 1.0), 0.0)
                set_run_value!(sam, :segments, k, :rest_length, len)
            end
        end
        # a missed solve of the circulation is no problem here, the next one continues from the last result
        reposition!(sam; vsm_warn_on_fail = true)
        next_step!(sam; dt = settle.dt, vsm_interval = 1, vsm_warn_on_fail = true)
        transform.heading = wrap2pi(transform.heading + settle.heading_gain * wrap2pi(heading - wing_value(sam, :heading)))
    end
    reposition!(sam)
    return nothing
end

"""
    settled_model!(sam, kite, settle; name, cache_path, remake, options...)

Put the initialised model `sam` into its settled state: that of the file `name` in the folder `cache_path`, or if it does not
exist or `remake` is true, a new one, which is then saved there. `options` are those of [`settle!`](@ref).
"""
function settled_model!(sam, kite, settle; name, cache_path, remake, options...)
    path = joinpath(cache_path, name * ".arrow")
    if remake || !isfile(path)
        @info "Settling the kite $(kite.config.name)..."
        try
            settle!(sam, kite, settle; options...)
        catch
            @error "The kite $(kite.config.name) cannot be settled. Try a higher `body_start_damping`, or another wind, elevation or depower."
            rethrow()
        end
        save_state(sam, path)
    end
    state = read_state(path)
    if state === nothing
        @warn "Cannot read the settled state $path, so settle again"
        return settled_model!(sam, kite, settle; name, cache_path, remake = true, options...)
    end
    # also after settling, so that the flight does not depend on whether the state is new
    init!(sam; prn = false)
    update_from_sysstate!(sam, state)
    only(sam.transforms).heading = wing_value(sam, :heading)
    return sam
end

"""Save the present state of `sam` as a log with one row, in double precision: single precision is not enough for the stiff
bridle."""
function save_state(sam, path)
    logger = Logger(sam, 1; precision = Float64)
    log!(logger, SysState(sam; precision = Float64))
    folder, file = splitdir(path)
    mkpath(folder)
    # first under another name, because another process can read the file or be interrupted while writing
    mktempdir(folder) do temporary
        save_log(logger, first(splitext(file)), false; path = temporary)
        mv(joinpath(temporary, file), path; force = true)
    end
    return nothing
end

"""The state that [`save_state`](@ref) wrote to `path`, `nothing` if it cannot be read."""
function read_state(path)
    folder, file = splitdir(path)
    try
        return only(load_log(first(splitext(file)); path = folder).syslog)
    catch exception
        exception isa InterruptException && rethrow()
        return nothing
    end
end

"""The folder of the settled states: in the first depot, because the folder of an installed package cannot be written."""
default_cache_path() = joinpath(first(DEPOT_PATH), "scratchspaces", string(Base.PkgId(@__MODULE__).uuid), "settled")

"""
    settled_state_name(name, project; condition...) -> String

The file name of a settled state, without extension: the `name` of the kite and a hash of everything that the state depends on.
That is the content of all files of the `project`, of the polars that they name, the flight `condition`, and the versions of
the packages for the simulation. So kites in different folders never share a state, unless they are the same.
"""
function settled_state_name(name, project; condition...)
    hash = FNV_START
    for key in ("sim_settings", "structural_geometry", "aero_geometry", "vsm_settings", "kite_settings", "settle_settings")
        path = project_entry(project, key)
        for file in [path; named_files(YAML.load_file(path), dirname(path))]
            hash = fnv1a(read(file), hash)
        end
    end
    for package in (SymbolicAWEModels2, VortexStepMethod, KiteGeometry)
        # the name of the folder of an installed package depends on its content, but its version is not always changed
        hash = fnv1a(codeunits(string(nameof(package), pkgversion(package), basename(pkgdir(package)))), hash)
    end
    for (key, value) in pairs(condition)
        hash = fnv1a(codeunits("$key=$(repr(value));"), hash)
    end
    return string(name, "_", string(hash; base = 16, pad = 16))
end

"""The files that the strings in the `content` of a YAML file name, relative to its `folder`."""
named_files(content::AbstractString, folder) = (path = joinpath(folder, content); isfile(path) ? [path] : String[])
named_files(content::AbstractDict, folder) = named_files([content[key] for key in sort!(collect(keys(content)); by = string)], folder)
named_files(content::AbstractVector, folder) = reduce(vcat, (named_files(item, folder) for item in content); init = String[])
named_files(_, _) = String[]

"""The 64 bit FNV-1a hash, which is the same for all versions of Julia, unlike `hash`."""
fnv1a(bytes, start = FNV_START) = foldl((hash, byte) -> (hash ⊻ byte) * 0x00000100000001b3, bytes; init = start)
const FNV_START = 0xcbf29ce484222325
