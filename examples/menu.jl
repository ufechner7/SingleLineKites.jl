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
include("gui_settings.jl")

"""Park the V3 kite. Leaves the kite `s` in the session."""
parking() = include(joinpath(@__DIR__, "parking.jl"))

"""Fly the V3 kite straight, and then steer with a step. Leaves the kite `s` in the session."""
steering_step() = include(joinpath(@__DIR__, "steering_step.jl"))

"""Plot the log of the last run of the `example`, or run it before if there is none."""
function plot_example(example)
    name = string(nameof(example))
    isfile(joinpath(dirname(@__DIR__), "output", "$name.arrow")) || example()
    show_plot(() -> plot_log(name))
end

function show_plot(plot)
    try
        plot()
    catch exception
        # an error in an included script is in a LoadError
        exception isa LoadError && (exception = exception.error)
        exception isa ErrorException || rethrow()
        println("Cannot plot: ", exception.msg)  # for example without the environment of the plot process
    end
    return nothing
end

"""Run the example `name`, for example "simple_parking". Leaves the kite `s` in the session."""
run_simple(name) = include(joinpath(@__DIR__, "$name.jl"))

"""Plot the log of the last run of the example `name`, for example "simple_parking", or run it before if there is none."""
function plot_simple(name)
    log = replace(name, "simple" => "tmp") * ".arrow"
    isfile(joinpath(dirname(@__DIR__), "output", log)) || run_simple(name)
    show_plot(() -> include(joinpath(@__DIR__, "$(name)_plots.jl")))
end

"""Install the packages of the plot process, or update them."""
function install_plots()
    println("This takes several minutes.\n")
    install_worker()
    return nothing
end

"""Let the user select one of `options` for the setting `key` in data/gui.yml."""
function select_setting(key, options)
    current = gui_setting(key)
    menu = RadioMenu([options; "cancel"])
    cursor = something(findfirst(==(current), options), 1)
    choice = request("Select $key (current: $current):", menu; cursor)
    if choice in eachindex(options)
        set_gui_setting(key, options[choice])
        println("$key is now $(options[choice]).")
    else  # cancel, or -1 for `q`
        println("$key is still $current.")
    end
    return nothing
end

"""Select the solver of all examples."""
select_solver() =
    select_setting("solver", ["fbdf", "fbdf_schur", "rodas5p", "rodas5p_schur", "dnordsieckbdf", "dnordsieckbdf_schur"])

function example_menu()
    entries = ["select_solver:             select the solver of all examples" => select_solver,
               "parking:                   park the V3 kite for 60 s" => parking,
               "steering_step:             fly the V3 kite straight, and then steer with a step" => steering_step,
               "simple_parking:            park the V3 kite for 10 s with a constant steering" => () -> run_simple("simple_parking"),
               "simple_auto_parking:       park the V3 kite for 60 s with a heading controller" => () -> run_simple("simple_auto_parking"),
               "simple_sinus:              follow a sinusoidal heading for 120 s" => () -> run_simple("simple_sinus"),
               "plot_parking:              plot the last run of parking" => () -> plot_example(parking),
               "plot_steering_step:        plot the last run of steering_step" => () -> plot_example(steering_step),
               "simple_parking_plots:      plot the last run of simple_parking" => () -> plot_simple("simple_parking"),
               "simple_auto_parking_plots: plot the last run of simple_auto_parking" => () -> plot_simple("simple_auto_parking"),
               "simple_sinus_plots:        plot the last run of simple_sinus" => () -> plot_simple("simple_sinus"),
               "install_plots:             install what the plots need, once for each version of Julia" => install_plots]
    menu = RadioMenu([first.(entries); "quit"]; pagesize = length(entries) + 1)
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
