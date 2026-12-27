# Copyright (c) 2026 Bart van de Lint, Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# The description of a kite: the project file (system.yaml) names the other files, and the `kite_settings` file names the
# parts of the kite and the lengths of its tapes.

"""
    project_entry(project, key) -> String

The absolute path of the file that the block `system` of the project file `project` names as `key`, relative to the folder
of the project file.
"""
function project_entry(project, key)
    system = get(YAML.load_file(project), "system", nothing)
    system isa AbstractDict || error("$project has no block `system`")
    haskey(system, key) || error("$project has no entry `$key` in its block `system`")
    path = joinpath(dirname(abspath(project)), system[key])
    isfile(path) || error("$project: the file of `$key`, $path, does not exist")
    return path
end

"""
    KiteComponents

The parts of the kite that the KCU moves, each as a name or an index in the structural geometry. `depower` is `nothing` for a
kite without a depower tape.
"""
Base.@kwdef struct KiteComponents
    "Point of the kite control unit, where the tether starts"
    kcu::Union{Int, Symbol}
    "Segment of the left steering tape"
    steering_left::Union{Int, Symbol}
    "Segment of the right steering tape"
    steering_right::Union{Int, Symbol}
    "Segment of the depower tape"
    depower::Union{Nothing, Int, Symbol}
end

"""
    KiteActuation

The lengths of the tapes [m]. The last two are `nothing` for a kite without a depower tape.
"""
Base.@kwdef struct KiteActuation
    "Length of each steering tape without steering"
    steering_l0::Float64
    "Change of the length of each steering tape at `rel_steering = 1`"
    steering_gain::Float64
    "Length of the depower tape at `rel_depower = 0`"
    depower_l0::Union{Nothing, Float64} = nothing
    "Added length of the depower tape at `rel_depower = 1`"
    depower_gain::Union{Nothing, Float64} = nothing
end

"""
    KiteConfig(path) -> KiteConfig

The block `kite_settings` of the file `path`. A missing or unknown key is an error, so that no kite gets the values of
another one.
"""
Base.@kwdef struct KiteConfig
    name::String
    components::KiteComponents
    actuation::KiteActuation
    "The file this was read from, for the error messages"
    source::String
end

function KiteConfig(path::AbstractString)
    block = get(YAML.load_file(path), "kite_settings", nothing)
    check_keys(block, ("name", "components", "actuation"), (), path, "kite_settings")
    parts, lengths = block["components"], block["actuation"]
    check_keys(parts, string.(fieldnames(KiteComponents)), (), path, "components")
    depower_keys = ("depower_l0", "depower_gain")
    has_depower = parts["depower"] !== nothing
    check_keys(lengths, ("steering_l0", "steering_gain", (has_depower ? depower_keys : ())...),
               has_depower ? () : depower_keys, path, "actuation")
    part(key) = parts[key] isa Integer ? Int(parts[key]) : parts[key] isa AbstractString ? Symbol(parts[key]) :
                error("$path: `components.$key` must be a name or an index, not $(repr(parts[key]))")
    len(key) = lengths[key] isa Real && isfinite(lengths[key]) ? Float64(lengths[key]) :
               error("$path: `actuation.$key` must be a length in m, not $(repr(lengths[key]))")
    has_depower || all(key -> get(lengths, key, nothing) === nothing, depower_keys) ||
        error("$path: `actuation` has a depower length, but `components.depower` is null")
    components = KiteComponents(; kcu = part("kcu"), steering_left = part("steering_left"),
                                steering_right = part("steering_right"), depower = has_depower ? part("depower") : nothing)
    actuation = KiteActuation(; steering_l0 = len("steering_l0"), steering_gain = len("steering_gain"),
                              depower_l0 = has_depower ? len("depower_l0") : nothing,
                              depower_gain = has_depower ? len("depower_gain") : nothing)
    actuation.steering_l0 > abs(actuation.steering_gain) ||
        error("$path: `actuation.steering_l0` must be larger than `steering_gain`, or a tape has no length at full steering")
    has_depower && min(actuation.depower_l0, actuation.depower_l0 + actuation.depower_gain) <= 0 &&
        error("$path: the depower tape must have a positive length from `rel_depower` 0 to 1")
    return KiteConfig(; name = string(block["name"]), components, actuation, source = String(path))
end

"""An error if the `block` called `name` of the file `path` lacks one of the keys `needed`, or has one that is neither
`needed` nor `optional`."""
function check_keys(block, needed, optional, path, name)
    block isa AbstractDict || error("$path has no block `$name`")
    for key in needed
        haskey(block, key) || error("$path: `$name` has no key `$key`")
    end
    for key in keys(block)
        key in needed || key in optional || error("$path: `$name` has an unknown key `$key`; known are " *
                                                  join(("`$k`" for k in (needed..., optional...)), ", "))
    end
    return nothing
end
