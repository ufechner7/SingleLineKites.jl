# Copyright (c) 2025 Jelle Poland, Bart van de Lint
# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# Lift and drag of the kite of a run.

const RHO_SL = 1.225  # [kg/m³], for the coefficients

"""The smallest drag coefficient of the wing for which the ratio of lift and drag means something. Below it, the wing carries
nothing. That of a flying kite is of the order of 0.1."""
const LD_CD_MIN = 0.01

wing_value(sam, quantity) = run_value(sam, :wings, 1, quantity)

"""The point `i` of the `definition` belongs to the wing, because a station has it."""
is_wing_node(definition, i) = any(station -> i in station.points, definition.spanwise_stations)

"""
    aero_forces(sam, kcu) -> (; lift, drags = (; wing, tether, bridle, kcu))

The lift of the wing, the force of its panels across the apparent wind, and the drag of the parts of the kite along the apparent
wind of the wing [N]. The drag of the wing is that of its panels and of its points. Each other point counts for one part, and
half of the drag of a line belongs to each of its ends. `kcu` is the point of the KCU. All are zero without apparent wind.
"""
function aero_forces(sam, kcu)
    va_b, force = wing_value(sam, :va_b), wing_value(sam, :aero_force_b)
    v_app = norm(va_b)
    v_app < 1e-6 && return (; lift = 0.0, drags = (; wing = 0.0, tether = 0.0, bridle = 0.0, kcu = 0.0))
    direction_b = va_b / v_app
    panel_drag = dot(force, direction_b)
    direction = wing_value(sam, :R_b_to_w) * direction_b
    # The `:drag_force` of all points at once: `run_value` calculates the loads of the whole kite to return that of one point.
    point_drags = SymbolicAWEModels2.point_loads!(sam).drags
    (; definition) = sam
    (; segments, tethers) = definition
    on_tether = Set(i for k in only(tethers).segments for i in segments[k].points)
    wing, tether, bridle, kcu_drag = panel_drag, 0.0, 0.0, 0.0
    for (i, point_drag) in enumerate(point_drags)
        drag = dot(point_drag, direction)
        if i == kcu
            kcu_drag += drag
        elseif i in on_tether
            tether += drag
        elseif is_wing_node(definition, i)
            wing += drag
        else
            bridle += drag
        end
    end
    return (; lift = norm(force - panel_drag * direction_b), drags = (; wing, tether, bridle, kcu = kcu_drag))
end

"""The dynamic pressure of the apparent wind times the projected area of the wing [N]."""
dynamic_force(sam) = RHO_SL / 2 * norm(wing_value(sam, :va_b))^2 *
                     VortexStepMethod.calculate_projected_area(only(sam.aero).vsm_wing)

"""
    drag_floor(dynamic_force; cd_min = LD_CD_MIN) -> Float64

The smallest drag [N] for which the ratio of lift and drag means something, for the [`dynamic_force`](@ref) of the wing. The
drag is the part of a force along the wind, so it can pass zero, where the ratio would have a spike. `Inf` without apparent wind.
"""
drag_floor(dynamic_force; cd_min = LD_CD_MIN) = dynamic_force > 0 ? cd_min * dynamic_force : Inf
