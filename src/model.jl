# Copyright (c) 2025 Jelle Poland, Bart van de Lint
# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# Load a kite from its project file.

"""The parts of a loaded kite as indices of its definition, `depower` is 0 without a depower tape."""
struct KiteParts
    kcu::Int
    steering_left::Int
    steering_right::Int
    depower::Int
end

"""The index of the component `key` of `config` in the `rows` of the definition, which are `kind`."""
function component_index(config, key, rows, kind)
    id = getproperty(config.components, key)
    found = id isa Int ? id in eachindex(rows) : haskey(rows, id)
    found || error("$(config.source): `components.$key` is $id, but the geometry has no such $kind")
    return id isa Int ? id : KiteGeometry.row_index(rows, id)
end

"""
    KiteParts(config::KiteConfig, definition) -> KiteParts

Find the parts of the kite in its `definition`. It is an error if one of them does not exist, or if the kite is not one that
flies on a single tether from its KCU to a winch.
"""
function KiteParts(config::KiteConfig, definition::SystemDefinition)
    (; points, segments, tethers, winches, wings) = definition
    fail(message) = error("$(config.source): $message")
    length(wings) == 1 || fail("the geometry must have one wing, not $(length(wings))")
    length(winches) == 1 || fail("the geometry must have one winch, not $(length(winches))")
    length(only(winches).tethers) == 1 && length(tethers) == 1 || fail("the geometry must have one tether, on its winch")
    kcu = component_index(config, :kcu, points, "point")
    tether = only(tethers)
    tether.start_point == kcu || fail("the tether must start at the KCU, the point $(points[kcu].name)")
    tapes = [key => component_index(config, key, segments, "segment") for key in (:steering_left, :steering_right, :depower)
             if getproperty(config.components, key) !== nothing]
    allunique(last.(tapes)) || fail("two of the tapes in `components` are the same segment")
    for (key, k) in tapes
        k in tether.segments && fail("`components.$key` is a segment of the tether")
    end
    left, right = last(tapes[1]), last(tapes[2])
    return KiteParts(kcu, left, right, length(tapes) == 3 ? last(tapes[3]) : 0)
end

"""
    load_kite(system_yaml; rel_depower = nothing) -> (; project, set, config, parts, rel_depower, definition, transforms)

Read the kite of the project file `system_yaml`, at the position in its geometry file and without steering. `rel_depower` is
the initial depower, by default the `depower` of the settings.
"""
function load_kite(system_yaml; rel_depower = nothing)
    project = abspath(system_yaml)
    isfile(project) || error("the project file $project does not exist")
    set = Settings(project)
    config = KiteConfig(project_entry(project, "kite_settings"))
    set.v_steering > 0 || error("$project: its settings must have a positive `v_steering` in the block `kcu`")
    has_depower = config.components.depower !== nothing
    has_depower && set.v_depower <= 0 && error("$project: its settings must have a positive `v_depower` in the block `kcu`")
    rel_depower = Float64(something(rel_depower, has_depower ? set.depower / 100 : 0.0))

    definition, transforms = load_authoring(project_entry(project, "structural_geometry"); name = config.name, set)
    parts = KiteParts(config, definition)
    set.kcu_mass > 0 && (definition.points[parts.kcu].extra_mass = set.kcu_mass)
    foreach(((k, len),) -> definition.segments[k].rest_length = len, tape_lengths(config, parts, rel_depower, 0.0))
    return (; project, set, config, parts, rel_depower, definition, transforms)
end

"""The initialised `SymbolicAWEModel` of the `kite` from [`load_kite`](@ref)."""
function build_model((; project, set, definition, transforms))
    vsm_set = VortexStepMethod.VSMSettings(project_entry(project, "vsm_settings"); data_prefix = false)
    only(vsm_set.wings).geometry_file = project_entry(project, "aero_geometry")
    aero = Dict(only(definition.wings).name => ContinuousAero())
    sam = SymbolicAWEModel(set, definition; transforms, vsm_set, aero)
    init!(sam; prn = false)
    return sam
end
