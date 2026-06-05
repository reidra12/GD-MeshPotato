#pragma once
#include "types.h"

void reset_mesh_to_base(MeshVertexPool* mesh);
void apply_morph_deltas(
    MeshVertexPool* mesh,
    const ParameterMatrixSolver* solver,
    const KeyframeDeltaPool* delta_pool
);

void update_keyframe_delta_from_editor(
    KeyframeDeltaPool* delta_pool,
    const MeshVertexPool* mesh,
    const ParameterMatrixSolver* solver,
    uint32_t keyframe_index,
    uint32_t vertex_index,
    float editor_x,
    float editor_y
);
