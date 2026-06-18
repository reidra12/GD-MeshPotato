/** @file morph.h - Core logic for vertex-based shape keys and morph targets. */
#pragma once
#include "types.h"

// Threshold for considering a keyframe weight as "negligible" and skipping its contribution
#define MORPH_WEIGHT_EPSILON 1e-6f

/**
 * @brief Resets the current mesh vertex positions to their original base (bind) pose.
 * This is the first step in the deformation pipeline before applying any morphs or warps.
 */
void reset_mesh_to_base(MeshVertexPool *mesh);

/**
 * @brief Accumulates vertex offsets (deltas) from all active keyframes based on solver weights.
 * Uses a linear additive approach: Final Position = Base + Sum(Delta_i * Weight_i).
 */
void apply_morph_deltas(
		MeshVertexPool *mesh,
		const ParameterMatrixSolver *solver,
		const KeyframeDeltaPool *delta_pool);

/**
 * @brief Updates a specific keyframe's delta based on manual vertex manipulation in the editor.
 *
 * This function "reverses" the morph calculation to determine what the delta should be
 * for a specific keyframe so that the resulting vertex ends up at the editor's target position.
 *
 * @param keyframe_index The index of the keyframe being edited.
 * @param vertex_index The index of the vertex being moved.
 * @param editor_x, editor_y The target world-space position from the editor.
 */
void update_keyframe_delta_from_editor(
		KeyframeDeltaPool *delta_pool,
		const MeshVertexPool *mesh,
		const ParameterMatrixSolver *solver,
		uint32_t keyframe_index,
		uint32_t vertex_index,
		float editor_x,
		float editor_y);
