/** @file pipeline.h - The central orchestration logic for the mesh deformation system. */
#pragma once
#include "types.h"

// ==========================================================
// GEOMETRY EVALUATION PIPELINE
// This pipeline transforms raw mesh data into final deformed positions
// by applying morphs (shape keys) and hierarchical warps in sequence.
// ==========================================================

/**
 * @brief Executes the complete deformation chain from base pose to final per-frame positions.
 *
 * This is the standard entry point for the engine's update loop. It performs:
 * 1. Warp Hierarchy Resolution (calculating world positions of deformers).
 * 2. Mesh Reset (returning to bind pose).
 * 3. Morph Accumulation (applying weighted vertex deltas).
 * 4. Forward Warping (applying grid-based deformations).
 * 5. GPU Marshalling (packing data for the graphics API).
 *
 * @param ctx The pipeline context containing the array of meshes and deformer mappings.
 * @param solver The solver providing current global keyframe weights based on inputs.
 * @param delta_pool The data pool containing all artist-defined vertex offsets.
 */
void evaluate_deformation_pipeline(
		DeformationPipelineContext *ctx,
		const ParameterMatrixSolver *solver,
		const KeyframeDeltaPool *delta_pool);

/**
 * @brief An optimized version of the pipeline that skips the warp hierarchy resolution.
 *
 * Use this "fast path" when you know the deformer grids haven't moved, but vertex
 * morphs or weights have changed, saving CPU cycles on matrix/grid calculations.
 */
void evaluate_deformation_pipeline_no_resolve(
		DeformationPipelineContext *ctx,
		const ParameterMatrixSolver *solver,
		const KeyframeDeltaPool *delta_pool);