# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# Fly the V3 kite straight, and then steer with a step. The KCU moves the tapes with a limited speed, so the steering is a ramp.
# Writes the log output/steering_step.arrow. To plot it: include("examples/plot_log.jl"); plot_log("steering_step")
#
#     bin/run_julia examples/steering_step.jl

using Pkg
if dirname(Pkg.project().path) != @__DIR__
    Pkg.activate(@__DIR__)
end

using KiteUtils: save_log
using SingleLineKites
using SingleLineKites: step!
include("controllers.jl")
include("gui_settings.jl")

v_wind = 15.4           # at the reference height [m/s]
l_tether = 250.0        # [m]
rel_depower = 0.3
steering = 0.1          # after the step
step_time = 5.0         # [s]
sim_time = 8.0          # [s]

project = joinpath(pkgdir(SingleLineKites), "data", "v3", "system_psm.yaml")
s = init(v_wind, l_tether; system_yaml = project, depower_setpoint = rel_depower, sim_time,
         solver = gui_setting("solver"))
heading_controller, winch = HeadingController(s.dt), winch_controller(s)
for i in 1:s.steps
    rel_steering = i * s.dt <= step_time ? rel_steering!(heading_controller, s, 0.0) : steering
    step!(s; rel_depower, rel_steering, set_torque = winch_torque!(winch, s, l_tether))
end

folder = mkpath(joinpath(dirname(@__DIR__), "output"))
save_log(s.logger, "steering_step"; path = folder)
println("$(sim_time - step_time) s after the step: heading $(round(rad2deg(calc_heading(s)); digits = 1))°, ",
        "turn rate $(round(rad2deg(s.sys_state.heading_rate); digits = 1)) °/s, ",
        "apparent wind speed $(round(s.sys_state.v_app; digits = 1)) m/s")
nothing
