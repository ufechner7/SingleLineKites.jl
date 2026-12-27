# Copyright (c) 2025 Jelle Poland, Bart van de Lint
# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# The steering and depower tapes: from the relative values to the lengths of the segments, and back.

"""
    steering_to_lengths(actuation, rel_steering) -> (left, right)

The lengths of the steering tapes [m]. Positive steering shortens the left one.
"""
function steering_to_lengths(actuation::KiteActuation, rel_steering)
    change = actuation.steering_gain * rel_steering
    return actuation.steering_l0 - change, actuation.steering_l0 + change
end

"""
    lengths_to_steering(actuation, left, right) -> Float64

The relative steering, from the lengths of the steering tapes [m].
"""
lengths_to_steering(actuation::KiteActuation, left, right) = (right - left) / 2actuation.steering_gain

"""
    depower_to_length(actuation, rel_depower) -> Float64

The length of the depower tape [m].
"""
depower_to_length(actuation::KiteActuation, rel_depower) = actuation.depower_l0 + actuation.depower_gain * rel_depower

"""
    length_to_depower(actuation, len) -> Float64

The relative depower, from the length of the depower tape [m].
"""
length_to_depower(actuation::KiteActuation, len) = (len - actuation.depower_l0) / actuation.depower_gain

"""The segment of each tape and its length [m]. It is an error to depower a kite without a depower tape."""
function tape_lengths(config, parts, rel_depower, rel_steering)
    left, right = steering_to_lengths(config.actuation, rel_steering)
    steering = (parts.steering_left => left, parts.steering_right => right)
    if parts.depower == 0
        iszero(rel_depower) || error("the kite $(config.name) has no depower tape, so rel_depower must be 0, not $rel_depower")
        return steering
    end
    return (steering..., parts.depower => depower_to_length(config.actuation, rel_depower))
end
