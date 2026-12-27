# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# What the examples need to fly a kite: a controller for the heading and one for the length of the tether. SingleLineKites.jl
# has none, because it only simulates the kite.

using DiscretePIDs: DiscretePID, set_K!
using SingleLineKites
using WinchControllers: WCSettings, WinchPosController, winch_acc_limit, winch_position_torque!

"""Keeps the heading of the V3 kite, as examples/simple_auto_parking.jl of V3Kite.jl. The turn rate of a kite is about
proportional to the steering and the apparent wind speed, so the gain is scheduled with the inverse of this speed."""
struct HeadingController
    pid::DiscretePID{Float64}
    gain::Float64       # at the apparent wind speed `v_ref`
    v_ref::Float64      # [m/s]
    v_min::Float64      # [m/s], limits the gain
end

HeadingController(dt; gain = 1.1, derivative_time = 0.15, v_ref = 13.1, v_min = 5.0, max_steering = 0.175) =
    HeadingController(DiscretePID(; K = gain, Ti = false, Td = derivative_time, Ts = dt, umin = -max_steering,
                                  umax = max_steering), gain, v_ref, v_min)

"""The steering (-1 to 1) of the kite `s` towards the `heading` [rad]."""
function rel_steering!(controller::HeadingController, s::SingleLineKite, heading)
    (; pid, gain, v_ref, v_min) = controller
    set_K!(pid, gain * v_ref / max(s.sys_state.v_app, v_min), heading, s.sys_state.heading)
    return pid(heading, s.sys_state.heading, 0.0)
end

"""A controller for the length of the tether of the kite `s`, for [`winch_torque!`](@ref)."""
winch_controller(s::SingleLineKite) = WinchPosController(WCSettings(; dt = s.dt); dt = s.dt)

"""The torque of the winch [Nm] that keeps the unstretched `length` of the tether [m]."""
winch_torque!(controller, s::SingleLineKite, length) =
    winch_position_torque!(controller, length, unstretched_length(s), reel_out_speed(s), winch_force(s), drum_params(s)...,
                           s.dt, Inf, winch_acc_limit(s.set.max_acc))
