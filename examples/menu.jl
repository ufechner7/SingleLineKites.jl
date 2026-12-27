# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# A menu to run the examples and to plot their logs.
# In a session of bin/run_julia, type `menu()`.

using Pkg
if dirname(Pkg.project().path) != @__DIR__
    Pkg.activate(@__DIR__)
end

using REPL.TerminalMenus
include("plot_log.jl")

"""Park the V3 kite. Leaves the kite `s` in the session."""
parking() = include(joinpath(@__DIR__, "parking.jl"))

"""Fly the V3 kite straight, and then steer with a step. Leaves the kite `s` in the session."""
steering_step() = include(joinpath(@__DIR__, "steering_step.jl"))

"""Plot the log of the last run of the `example`, or run it before if there is none."""
function plot_example(example)
    name = string(nameof(example))
    isfile(joinpath(dirname(@__DIR__), "output", "$name.arrow")) || example()
    try
        plot_log(name)
    catch exception
        exception isa ErrorException || rethrow()
        println("Cannot plot: ", exception.msg)  # for example without the environment of the plot process
    end
    return nothing
end

"""Install the packages of the plot process, or update them."""
function install_plots()
    println("This takes several minutes.\n")
    install_worker()
    return nothing
end

function example_menu()
    entries = ["parking:            park the V3 kite for 60 s" => parking,
               "steering_step:      fly the V3 kite straight, and then steer with a step" => steering_step,
               "plot_parking:       plot the last run of parking" => () -> plot_example(parking),
               "plot_steering_step: plot the last run of steering_step" => () -> plot_example(steering_step),
               "install_plots:      install what the plots need, once for each version of Julia" => install_plots]
    menu = RadioMenu([first.(entries); "quit"])
    while true
        choice = request("\nChoose what to run, or `q` to quit:", menu)
        choice in eachindex(entries) || break  # quit, or -1 for `q`
        println()
        last(entries[choice])()
    end
    println("Left the menu. Type `menu()` to open it again, or press <ctrl><d> to quit Julia.")
    return nothing
end

example_menu()
