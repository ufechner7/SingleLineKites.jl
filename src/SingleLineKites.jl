# Copyright (c) 2025 Jelle Poland, Bart van de Lint
# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

"""
Simulation of kites that fly on one main tether, with a kite control unit below the
bridle. Built on SymbolicAWEModels2.jl.
"""
module SingleLineKites

using AtmosphericModels: calc_wind_factor
using KitePodModels: KCU, get_depower, get_steering, on_timer, set_depower_steering
using KiteUtils: KiteUtils, AbstractKiteModel, Logger, Settings, SysState, azimuth_east, azimuth_north, azn2azw
using KiteUtils: calc_course, calc_elevation, calc_heading, fromENU2NED, init!, log!, next_step!, quat2euler, rot, rot3d
using KiteUtils: update_sys_state!, wind_vec_from_angles, wrap2pi
using LinearAlgebra: dot, norm
using Rotations: Rotations, QuatRotation
using StaticArrays: SVector
using SymbolicAWEModels2: SymbolicAWEModels2, ContinuousAero, KiteGeometry, SymbolicAWEModel, SystemDefinition
using SymbolicAWEModels2: calc_steady_torque, load_authoring, run_value, set_run_value!, tether_length, unstretched_length
using SymbolicAWEModels2: winch_force
using VortexStepMethod: VortexStepMethod
using YAML: YAML

export SingleLineKite, KiteConfig, KiteComponents, KiteActuation
export pos_kite, calc_height, calc_elevation, calc_azimuth, calc_azimuth_east, calc_azimuth_north, upwind_dir
export calc_heading, calc_course, calc_orient_quat, orient_euler, kite_ref_frame, v_wind_kite
export lift_drag, cl_cd, drag_coeffs, total_drag, winch_force, tether_length, unstretched_length, reel_out_speed, drum_params
export spring_forces

include("settings.jl")
include("tapes.jl")
include("model.jl")
include("sim_helpers.jl")
include("interface.jl")

# model_setup.jl, precompile.jl, stabilization.jl and SurfplanAdapter.jl are unchanged copies from V3Kite.jl, pull request
# 87 (commit 801efcf), written for SymbolicAWEModels.jl. They are not loaded yet. Neither ported yet are `init`, `warmup!`
# and `apply_turbulence!` of its interface.jl.

end # module SingleLineKites
