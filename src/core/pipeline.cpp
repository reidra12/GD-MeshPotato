#include "pipeline.h"
#include "deformers/warp_grid.h"
#include "gpu_output.h"
#include "morph.h"

// Implementation details are documented in the header.

void evaluate_deformation_pipeline(
		DeformationPipelineContext *ctx,
		const ParameterMatrixSolver *solver,
		const KeyframeDeltaPool *delta_pool)
{
	// Pre-process: Calculate the world-space positions of all warp grids in the hierarchy
	resolve_warp_grid_hierarchy(ctx->warps, ctx->warp_count);

	// Process each mesh in the context
	for (uint32_t m = 0; m < ctx->mesh_count; ++m)
	{
		MeshVertexPool &mesh = ctx->meshes[m];

		// STEP 1: Reset to Base Position
		// Reverts current vertex positions to the original bind pose (base_x, base_y)
		reset_mesh_to_base(&mesh);

		// STEP 2: Accumulate Delta Morphs (Phase 2)
		// Applies shape keys by adding weighted deltas from the KeyframeDeltaPool
		apply_morph_deltas(&mesh, solver, delta_pool);

		// STEP 3: Run Forward Hierarchical Warping (Phase 3)
		// If the mesh is attached to a deformer, warp its vertices using bilinear interpolation
		int32_t deformer_idx = ctx->mesh_deformer_map[m];
		if (deformer_idx != -1)
		{
			evaluate_warp_grid_forward(&mesh, &ctx->warps[deformer_idx]);
		}

		// STEP 4: Marshal to GPU Output Buffer (Phase 4)
		// Interleaves [X, Y, U, V] data into the buffer ready for the graphics API
		if (mesh.gpu_output != nullptr)
		{
			marshal_gpu_output(&mesh);
		}
	}
}

// Implementation details are documented in the header.

void evaluate_deformation_pipeline_no_resolve(
		DeformationPipelineContext *ctx,
		const ParameterMatrixSolver *solver,
		const KeyframeDeltaPool *delta_pool)
{
	for (uint32_t m = 0; m < ctx->mesh_count; ++m)
	{
		MeshVertexPool &mesh = ctx->meshes[m];

		// STEP 1: Reset to Base Position
		reset_mesh_to_base(&mesh);

		// STEP 2: Accumulate Delta Morphs
		apply_morph_deltas(&mesh, solver, delta_pool);

		// STEP 3: Run Forward Hierarchical Warping
		int32_t deformer_idx = ctx->mesh_deformer_map[m];
		if (deformer_idx != -1)
		{
			evaluate_warp_grid_forward(&mesh, &ctx->warps[deformer_idx]);
		}

		// STEP 4: Marshal to GPU Output Buffer
		if (mesh.gpu_output != nullptr)
		{
			marshal_gpu_output(&mesh);
		}
	}
}