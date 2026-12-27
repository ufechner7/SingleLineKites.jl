# Copyright (c) 2025 Jelle Poland, Bart van de Lint
# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

"""
Simulation of kites that fly on one main tether, with a kite control unit below the
bridle. Built on SymbolicAWEModels2.jl.
"""
module SingleLineKites

using SymbolicAWEModels2: SymbolicAWEModels2

# The other files in this folder are unchanged copies from V3Kite.jl, pull request 87
# (commit 801efcf), written for the main branch of SymbolicAWEModels.jl. They are not
# loaded. Each one is included here once it is ported to SymbolicAWEModels2.jl;
# SurfplanAdapter.jl is kept only for `apply_bridle_material!`.

end # module SingleLineKites
