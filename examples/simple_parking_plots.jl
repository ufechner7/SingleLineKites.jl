# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

"""
Plotting for simple_parking.jl results.

Loads the "tmp_parking" log saved by simple_parking.jl in the `output` folder
(`examples/../output`) and plots it, entirely from logged data — no re-simulation needed.
v_reelout, winch_force, elevation, heading and AoA come straight from the
syslog; the L/D ratios come from the SysState spare slots that `step!` fills
during simple_parking.jl's simulation loop (var_15 = L/D_wing, var_16 =
L/D_eff). F_c is the largest compression force over all tether and bridle
segments, which simple_parking.jl writes into var_02 (positive means a segment
is in compression, 0 means all are in tension). The single-winch V3 model has
no l_diff panel; the depower panel
instead shows the actual value (`depower`, the KCU's tape-lagged fraction)
against the command (`var_14`, written by `step!`). Both
come from the log, so nothing here needs to be kept in sync with
simple_parking.jl by hand.

Also reprints the AoA ripple metrics (see `examples/log_tools.jl`) from the log on
disk, so the oscillation can be re-measured without re-simulating. The solver
cost and wall clock are *not* part of the log; for those, run simple_parking.jl.

Run from the REPL after (or instead of, if "tmp_parking" already exists) running
simple_parking.jl:

    include("simple_parking_plots.jl")
"""

using Pkg
if dirname(Pkg.project().path) != @__DIR__
    Pkg.activate(@__DIR__)
end

using KiteUtils: load_log
using LaTeXStrings
using MakieControlPlotsClient  # plots in another process, see plot_log.jl
include(joinpath(@__DIR__, "log_tools.jl"))

@info "Loading simulation results..."
OUTPUT_DIR = joinpath(@__DIR__, "..", "output")
syslog = load_log("tmp_parking"; path=OUTPUT_DIR)
sl = syslog.syslog

created_at = log_created_at("tmp_parking"; path=OUTPUT_DIR)
fig_name = "V3 Kite Parking"
if !isnothing(created_at)
    fig_name *= " – " * replace(first(split(created_at, '.')), "T" => "_")
end

# Skip the t=0 initial log entry (depower/var_14/var_15/var_16 are only
# filled from the first `step!` call onward).
rng = 2:length(sl.time)

@info "Plotting results..."
p = plotx(
    sl.time[rng],
    first.(sl.v_reelout[rng]),
    first.(sl.winch_force[rng]),
    sl.var_02[rng],
    rad2deg.(sl.elevation[rng]),
    rad2deg.(sl.heading[rng]),
    rad2deg.(sl.AoA[rng]),
    (sl.depower[rng], sl.var_14[rng]),
    (sl.var_15[rng], sl.var_16[rng]);
    xlabel = L"\mathrm{time}~[\mathrm{s}]",
    ysize = 18,
    legendsize = 18,
    ylabels = [
        L"v_{\mathrm{ro}}~[\mathrm{m/s}]",
        L"F_{\mathrm{t}}~[\mathrm{N}]",
        L"F_{\mathrm{c}}~[\mathrm{N}]",
        L"\mathrm{elevation}~[°]",
        L"\mathrm{heading}~[°]",
        L"\mathrm{AoA}~[°]",
        L"u_{\mathrm{d}}~[-]",
        L"L/D~[-]",
    ],
    labels = [
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
        [L"u_{\mathrm{d}}", L"u_{\mathrm{d,set}}"],
        [L"L/D_{\mathrm{wing}}", L"L/D_{\mathrm{eff}}"],
    ],
    fig = fig_name,
)
display(p)

F_compr_max, i_compr = findmax(sl.var_02[rng])
if F_compr_max > 0
    @info "Peak compression: $(round(F_compr_max, digits=2)) N " *
          "at t=$(round(sl.time[rng][i_compr], digits=2)) s"
else
    @info "No compression: all tether and bridle segments stayed in tension."
end

print_ripple_report(sl)

nothing
