# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# Plot a log of the examples over the time. Run the example before.
#
#     include("examples/plot_log.jl")
#     plot_log("parking")
#
# Or as a script, which runs until the window is closed:
#
#     bin/run_julia examples/plot_log.jl parking
#
# MakieControlPlotsClient.jl plots in another Julia process, because Makie invalidates compiled code of the simulation. It needs
# `install_worker()` once for each version of Julia.

using Pkg
if dirname(Pkg.project().path) != @__DIR__
    Pkg.activate(@__DIR__)
end

using KiteUtils: load_log
using MakieControlPlotsClient

"""Show the log `name` of the folder output in a window, and return the plot, for example for `savefig`."""
function plot_log(name)
    states = load_log(name; path = joinpath(dirname(@__DIR__), "output")).syslog
    curves = ["elevation [°]" => rad2deg.(states.elevation), "heading [°]" => rad2deg.(states.heading),
              "steering [%]" => 100states.steering, "winch force [N]" => first.(states.winch_force),
              "tether length [m]" => first.(states.l_tether), "apparent wind [m/s]" => states.v_app]
    p = plotx(states.time, last.(curves)...; ylabels = first.(curves), title = replace(name, "_" => " "), fig = name,
              yzoom = 0.8)
    display(p)
    return p
end

if abspath(PROGRAM_FILE) == @__FILE__
    plot_log(only(ARGS))
    wait_for_figures()
end
nothing
