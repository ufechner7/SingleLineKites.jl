# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# Park the V3 kite: a controller keeps the heading at zero, and the winch the length of the tether. Writes the log
# output/parking.arrow. To plot it: include("examples/plot_log.jl"); plot_log("parking")
#
#     bin/run_julia examples/parking.jl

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
sim_time = 60.0         # [s]

project = joinpath(pkgdir(SingleLineKites), "data", "v3", "system_psm.yaml")
s = init(v_wind, l_tether; system_yaml = project, depower_setpoint = rel_depower, sim_time,
         solver = gui_setting("solver"))
heading_controller, winch = HeadingController(s.dt), winch_controller(s)
for _ in 1:s.steps
    step!(s; rel_depower, rel_steering = rel_steering!(heading_controller, s, 0.0), set_torque = winch_torque!(winch, s, l_tether))
end

folder = mkpath(joinpath(dirname(@__DIR__), "output"))
save_log(s.logger, "parking"; path = folder)
println("After $sim_time s: elevation $(round(rad2deg(s.sys_state.elevation); digits = 2))°, ",
        "heading $(round(rad2deg(calc_heading(s)); digits = 2))°, winch force $(round(winch_force(s); digits = 1)) N, ",
        "tether length $(round(unstretched_length(s); digits = 2)) m, lift/drag $(round(/(lift_drag(s)...); digits = 2))")
nothing
