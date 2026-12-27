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

using Pkg
if dirname(Pkg.project().path) != @__DIR__
    Pkg.activate(@__DIR__)
end

using GLMakie
using KiteUtils: load_log

"""Plot the log `name` of the folder output, and return the figure."""
function plot_log(name)
    states = load_log(name; path = joinpath(dirname(@__DIR__), "output")).syslog
    curves = ["elevation [°]" => rad2deg.(states.elevation), "heading [°]" => rad2deg.(states.heading),
              "steering [%]" => 100states.steering, "winch force [N]" => first.(states.winch_force),
              "tether length [m]" => first.(states.l_tether), "apparent wind [m/s]" => states.v_app]
    fig = Figure(; size = (900, 1000))
    Label(fig[0, 1], name; font = :bold, tellwidth = false)
    axes = map(enumerate(curves)) do (row, (ylabel, values))
        last_row = row == length(curves)
        axis = Axis(fig[row, 1]; ylabel, xlabel = last_row ? "time [s]" : "", xticklabelsvisible = last_row)
        lines!(axis, states.time, values)
        axis
    end
    linkxaxes!(axes...)
    display(fig)
    return fig
end

if abspath(PROGRAM_FILE) == @__FILE__
    fig = plot_log(only(ARGS))
    wait(GLMakie.Makie.getscreen(fig.scene))
end
nothing
