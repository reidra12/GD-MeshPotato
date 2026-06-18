/** @file types.h - Central data structures for the mesh deformation engine.
 *  This file defines the memory layout (Structure of Arrays) for vertices,
 *  parameters, morphs, and hierarchical warp grids. */
#pragma once
#include <stdint.h>
#include <vector>

// ==========================================================
// 1. MESH CONFIGURATION & POOLS (SoA Layout)
// Manages the raw geometry data for individual drawable layers.
// ==========================================================
struct MeshVertexPool
{
	uint32_t vertex_count; ///< Number of vertices in this mesh.

	// Base geometry (Bind Pose) - read-only during normal playback loop
	float *base_x = nullptr;
	float *base_y = nullptr;
	float *texture_u = nullptr;
	float *texture_v = nullptr;

	// Transformed position evaluated per frame (Current Pose)
	float *curr_x = nullptr;
	float *curr_y = nullptr;

	// GPU Output Buffer (Phase 4): Interleaved [X, Y, U, V, X, Y, U, V, ...]
	// Allocated by allocate_gpu_output_buffer(), marshalled by marshal_gpu_output()
	float *gpu_output = nullptr;
	// Optional RAII storage for GPU output to enable safe ownership while preserving
	// `gpu_output` pointer compatibility for tests and external APIs.
	std::vector<float> gpu_output_storage;
};

// ==========================================================
// 2. PARAMETER MATRIX & SOLVER CONFIGS (Phase 1 Solver Core)
// Defines how input sliders (parameters) map to keyframe weights.
// ==========================================================
struct ParameterConfig
{
	float min_value; ///< Minimum valid value for the input slider (e.g., -1.0).
	float max_value; ///< Maximum valid value for the input slider (e.g., 1.0).

	// For 1D parameters, this is the number of keyframes along the parameter axis.
	// For 2D parameters, this is the X-axis keyframe count.
	uint32_t keyframe_count;
	uint32_t secondary_keyframe_count; // Y-axis keyframe count for 2D parameters.

	// Offset inside ParamMatrixSolver::global_keyframe_weights
	uint32_t global_weight_offset;

	// Points to the start index in a global flat array storing keyframe positions.
	// For 1D: X coordinate array offset.
	// For 2D: X coordinate array offset.
	uint32_t coordinate_values_offset;
	uint32_t coordinate_values_offset_y; // Y coordinate array offset for 2D parameters.

	// The index into the input value stream where this parameter starts.
	// For 2D parameters, the second component must reside at input_values[input_values_offset + 1].
	uint32_t input_values_offset;

	// 1 = 1D parameter, 2 = 2D parameter.
	uint8_t parameter_dim;
};

/** @brief State container for the interpolation engine. */
struct ParameterMatrixSolver
{
	uint32_t total_parameters;
	uint32_t total_keyframes;

	// Continuous sorted float array housing all keyframe marker values across all parameters
	// e.g., [-1.0, 0.0, 1.0, -1.0, 1.0] clustered by ParameterConfigs
	float *global_keyframe_coordinates = nullptr;

	// Flat global active weight buffer [0.0, 1.0] populated fresh every frame
	float *global_keyframe_weights = nullptr;

	// BI-DIRECTIONAL / RIGGING MODE FLAGS (Added for Phase 2 Editing support)
	uint8_t is_edit_mode; // 0 = Runtime Animation playback, 1 = Rigging Edit Mode
	int32_t active_edit_keyframe; // ID of keyframe currently receiving mouse/gizmo modifications (-1 if none)
};

// ==========================================================
// 3. MORPH DELTAS (Phase 2 Vertex Blend Core)
// Stores the relative offsets (deltas) for every vertex at every keyframe.
// ==========================================================
struct KeyframeDeltaPool
{
	uint32_t total_keyframes; ///< Total number of keyframes across all parameters.
	uint32_t vertex_count; ///< Must match the vertex_count of the associated mesh.
	// Flat 2D array: Indexed strictly by [keyframe_index * vertex_count + vertex_index]
	float *delta_x = nullptr;
	float *delta_y = nullptr;
};

// ==========================================================
// 4. FREE-FORM DEFORMATION POOLS (Warp Grids)
// Handles grid-based warping and hierarchical deformer relationships.
// ==========================================================
struct WarpGridVertexBinding
{
	// Indices of the 4 control grid intersections forming the enclosing quad cell
	uint32_t control_indices[4];

	// Precomputed Bilinear weights (u, v) resolved completely at file load time
	float u_weight;
	float v_weight;
};

struct WarpGridControlBinding
{
	// Parent grid cell control indices used to morph this child control point
	uint32_t control_indices[4];
	float u_weight;
	float v_weight;
};

/** @brief A grid of control points that deforms attached meshes or child grids. */
struct WarpGridPool
{
	uint32_t total_grid_points;
	uint32_t total_bound_vertices; // Matches parent MeshVertexPool vertex_count

	// Base control handle locations before any hierarchical parent transform.
	float *control_x_base = nullptr;
	float *control_y_base = nullptr;

	// Active control handle locations after parent hierarchy resolution.
	float *control_x = nullptr;
	float *control_y = nullptr;

	// Optional scratch arrays for storing runtime-transformed child controls.
	float *transformed_control_x = nullptr;
	float *transformed_control_y = nullptr;
	// RAII storage backing the transformed_control pointers when allocated.
	std::vector<float> transformed_control_storage_x;
	std::vector<float> transformed_control_storage_y;

	// Parent dependency map: -1 = root warp grid, otherwise index into the sorted warp array.
	int32_t parent_warp_index;

	// Per-child-control binding information used when this grid is a hierarchical child.
	WarpGridControlBinding *control_point_bindings = nullptr;

	// Flat layout matching mesh vertices sequentially to avoid spatial quad tree lookups at runtime
	WarpGridVertexBinding *vertex_bindings = nullptr;
};

// ==========================================================
// 5. GLOBAL PIPELINE CONTROLLER
// Orchestrates the relationship between multiple meshes and their deformers.
// ==========================================================
struct DeformationPipelineContext
{
	// Execution Stack Layout (Limits nesting depth to 4 layers maximum per specification)
	uint32_t mesh_count;
	uint32_t warp_count;

	MeshVertexPool *meshes = nullptr;
	WarpGridPool *warps = nullptr;

	// Binding Table: Maps which mesh utilizes which warp grid deformer
	// An array of indices where mesh_deformer_map[i] yields the index of the controlling WarpGridPool
	int32_t *mesh_deformer_map = nullptr;
};