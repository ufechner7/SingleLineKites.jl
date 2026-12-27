# Copyright (c) 2025 Jelle Poland, Bart van de Lint
# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# Lift and drag of the kite of a run.

const RHO_SL = 1.225  # [kg/m³], for the coefficients

"""The smallest drag coefficient of the wing for which the ratio of lift and drag means something. Below it, the wing carries
nothing. That of a flying kite is of the order of 0.1."""
const LD_CD_MIN = 0.01

wing_value(sam, quantity) = run_value(sam, :wings, 1, quantity)

"""The direction of the apparent wind in the frame of the wing, zero if there is none."""
function wind_direction_b(sam)
    va_b = wing_value(sam, :va_b)
    v_app = norm(va_b)
    return v_app < 1e-6 ? zero(va_b) : va_b / v_app
end

"""The air drag of the points for which `is_part(i)` is true, along the apparent wind of the wing [N]."""
function point_drag(is_part, sam)
    direction = wing_value(sam, :R_b_to_w) * wind_direction_b(sam)
    return sum((dot(run_value(sam, :points, i, :drag_force), direction) for i in eachindex(sam.definition.points)
                if is_part(i)); init = 0.0)
end
is_wing_node(sam, i) = run_value(sam, :points, i, :is_wing_node)

"""
    compute_drag(sam) -> Float64

The drag of the wing [N]: that of its panels and of its points.
"""
compute_drag(sam) = dot(wing_value(sam, :aero_force_b), wind_direction_b(sam)) + point_drag(i -> is_wing_node(sam, i), sam)

"""
    compute_lift(sam) -> Float64

The lift of the wing [N], the force of its panels across the apparent wind.
"""
function compute_lift(sam)
    force, direction = wing_value(sam, :aero_force_b), wind_direction_b(sam)
    iszero(direction) && return 0.0
    return norm(force - dot(force, direction) * direction)
end

"""
    compute_tether_drag(sam) -> Float64

The drag of the tether, the bridle and the KCU along the apparent wind of the wing [N].
"""
compute_tether_drag(sam) = point_drag(i -> !is_wing_node(sam, i), sam)

"""The dynamic pressure of the apparent wind times the projected area of the wing [N]."""
dynamic_force(sam) = RHO_SL / 2 * norm(wing_value(sam, :va_b))^2 *
                     VortexStepMethod.calculate_projected_area(only(sam.aero).vsm_wing)

"""
    drag_floor(sam; cd_min = LD_CD_MIN) -> Float64

The smallest drag [N] for which the ratio of lift and drag means something. The drag is the part of a force along the wind,
so it can pass zero, where the ratio would have a spike. `Inf` without apparent wind.
"""
function drag_floor(sam; cd_min = LD_CD_MIN)
    force = dynamic_force(sam)
    return force > 0 ? cd_min * force : Inf
end
