#include "pipeline.h"
#include "deformers/warp_grid.h"
#include "morph.h"
#include "gpu_output.h"

void evaluate_deformation_pipeline(
    DeformationPipelineContext* ctx,
    const ParameterMatrixSolver* solver,
    const KeyframeDeltaPool* delta_pool
) {
    resolve_warp_grid_hierarchy(ctx->warps, ctx->warp_count);
    for (uint32_t m = 0; m < ctx->mesh_count; ++m) {
        MeshVertexPool& mesh = ctx->meshes[m];
        uint32_t vertex_count = mesh.vertex_count;

        // LANGKAH 1: Reset ke Base Position
        reset_mesh_to_base(&mesh);

        // LANGKAH 2: Akumulasi Delta Morphs (Linear/Phase 2)
        apply_morph_deltas(&mesh, solver, delta_pool);

        // LANGKAH 3: Jalankan Forward Hierarchical Warping (Bilinear/Phase 3)
        int32_t deformer_idx = ctx->mesh_deformer_map[m]; 
        if (deformer_idx != -1) {
            evaluate_warp_grid_forward(&mesh, &ctx->warps[deformer_idx]);
        }
        
        // LANGKAH 4: Marshal to GPU Output Buffer (Phase 4)
        if (mesh.gpu_output != nullptr) {
            marshal_gpu_output(&mesh);
        }
    }
}

void evaluate_deformation_pipeline_no_resolve(
    DeformationPipelineContext* ctx,
    const ParameterMatrixSolver* solver,
    const KeyframeDeltaPool* delta_pool
) {
    for (uint32_t m = 0; m < ctx->mesh_count; ++m) {
        MeshVertexPool& mesh = ctx->meshes[m];
        uint32_t vertex_count = mesh.vertex_count;

        // LANGKAH 1: Reset ke Base Position
        reset_mesh_to_base(&mesh);

        // LANGKAH 2: Akumulasi Delta Morphs (Linear/Phase 2)
        apply_morph_deltas(&mesh, solver, delta_pool);

        // LANGKAH 3: Jalankan Forward Hierarchical Warping (Bilinear/Phase 3)
        int32_t deformer_idx = ctx->mesh_deformer_map[m]; 
        if (deformer_idx != -1) {
            evaluate_warp_grid_forward(&mesh, &ctx->warps[deformer_idx]);
        }
        
        // LANGKAH 4: Marshal to GPU Output Buffer (Phase 4)
        if (mesh.gpu_output != nullptr) {
            marshal_gpu_output(&mesh);
        }
    }
}