# Copyright (c) 2025 Bart van de Lint
# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# Settle and fly the kite with two plates while the package is precompiled, so that Julia saves the compiled code with it. This
# makes the first `init` of a session faster, also for other kites. VortexStepMethod.jl has the number of panels in its types,
# so a part of its code is compiled again for a kite with another number of them.
# To switch it off while working on the package, write to LocalPreferences.toml in the root folder:
#
#     [SingleLineKites]
#     precompile_workload = false

"""Use the main functions of the package with the kite of the project file `system_yaml`."""
function fly_shortly(system_yaml)
    mktempdir() do cache_path
        arguments = (; system_yaml, cache_path, sim_time = 0.2)
        init(15.5, 50.0; arguments..., damping_per_stiffness = 0.002, body_sim_damping = [0.0, 0.0, 10.0])
        init(15.5, 50.0; arguments...)
        s = init(15.5, 50.0; arguments..., warmup_time = 0.05)  # with the saved state
        step!(s; rel_steering = 0.1)
        step!(s; rel_steering = 0.1, v_wind_gnd = 15.0, set_torque = -first(drum_params(s)) * winch_force(s), vsm_interval = 0)
        foreach(query -> query(s), (pos_kite, calc_height, calc_elevation, calc_azimuth, calc_heading, calc_course, orient_euler,
                                    v_wind_kite, lift_drag, cl_cd, drag_coeffs, tether_length, unstretched_length,
                                    reel_out_speed, spring_forces))
        save_log(s.logger, "precompile", false; path = cache_path)
        load_log("precompile"; path = cache_path)
    end
    return nothing
end

@compile_workload begin
    try
        Base.CoreLogging.with_logger(() -> fly_shortly(joinpath(dirname(@__DIR__), "data", "2plate", "system.yaml")),
                                     Base.CoreLogging.NullLogger())
    catch exception
        # the package also works without it
        @warn "The precompilation of the simulation failed, so the first one takes longer" exception
    end
end
