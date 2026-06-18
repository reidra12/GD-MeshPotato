#include "morph.h"
#include <algorithm>
#include <cassert>
#include <thread>
#include <vector>

// Implementation details are documented in the header.

void reset_mesh_to_base(MeshVertexPool *mesh)
{
	assert(mesh != nullptr);
	uint32_t vertex_count = mesh->vertex_count;
	for (uint32_t i = 0; i < vertex_count; ++i)
	{
		// Copy original coordinates to the working buffer
		mesh->curr_x[i] = mesh->base_x[i];
		mesh->curr_y[i] = mesh->base_y[i];
	}
}

// Implementation details are documented in the header.

void apply_morph_deltas(
		MeshVertexPool *mesh,
		const ParameterMatrixSolver *solver,
		const KeyframeDeltaPool *delta_pool)
{
	assert(mesh != nullptr);
	assert(solver != nullptr);
	assert(delta_pool != nullptr);
	assert(mesh->vertex_count == delta_pool->vertex_count);

	uint32_t vertex_count = mesh->vertex_count;
	uint32_t total_keyframes = solver->total_keyframes;
	const float *deltas_x = delta_pool->delta_x;
	const float *deltas_y = delta_pool->delta_y;
	float *dest_x = mesh->curr_x;
	float *dest_y = mesh->curr_y;

	// Iterate through every keyframe defined in the system
	for (uint32_t k = 0; k < total_keyframes; ++k)
	{
		float weight = solver->global_keyframe_weights[k];
		// Optimization: Skip keyframes that don't contribute to the current pose
		if (weight <= MORPH_WEIGHT_EPSILON)
			continue;

		// Calculate the starting pointer for this specific keyframe's delta data
		const float *keyframe_dx = deltas_x + (uint64_t)k * vertex_count;
		const float *keyframe_dy = deltas_y + (uint64_t)k * vertex_count;
		const float w = weight;

		// Manual Loop Unrolling (4 vertices at a time) to improve CPU instruction throughput
		uint32_t v = 0;
		for (; v + 3 < vertex_count; v += 4)
		{
			dest_x[v] += keyframe_dx[v] * w;
			dest_y[v] += keyframe_dy[v] * w;
			dest_x[v + 1] += keyframe_dx[v + 1] * w;
			dest_y[v + 1] += keyframe_dy[v + 1] * w;
			dest_x[v + 2] += keyframe_dx[v + 2] * w;
			dest_y[v + 2] += keyframe_dy[v + 2] * w;
			dest_x[v + 3] += keyframe_dx[v + 3] * w;
			dest_y[v + 3] += keyframe_dy[v + 3] * w;
		}
		// Handle remaining vertices if vertex_count is not a multiple of 4
		for (; v < vertex_count; ++v)
		{
			dest_x[v] += keyframe_dx[v] * w;
			dest_y[v] += keyframe_dy[v] * w;
		}
	}
}

// Implementation details are documented in the header.

void update_keyframe_delta_from_editor(
		KeyframeDeltaPool *delta_pool,
		const MeshVertexPool *mesh,
		const ParameterMatrixSolver *solver,
		uint32_t keyframe_index,
		uint32_t vertex_index,
		float editor_x,
		float editor_y)
{
	assert(delta_pool != nullptr);
	assert(mesh != nullptr);
	assert(solver != nullptr);
	assert(keyframe_index < solver->total_keyframes);
	assert(vertex_index < mesh->vertex_count);
	assert(mesh->vertex_count == delta_pool->vertex_count);

	// We can only edit a keyframe if it currently has influence (weight > 0)
	float weight = solver->global_keyframe_weights[keyframe_index];
	if (weight <= MORPH_WEIGHT_EPSILON)
	{
		return;
	}

	// Get the original untransformed position
	float base_x = mesh->base_x[vertex_index];
	float base_y = mesh->base_y[vertex_index];

	// Reverse the linear interpolation: Delta = (Target - Base) / Weight
	float new_delta_x = (editor_x - base_x) / weight;
	float new_delta_y = (editor_y - base_y) / weight;

	// Store the calculated delta back into the pool for the specific keyframe
	delta_pool->delta_x[keyframe_index * mesh->vertex_count + vertex_index] = new_delta_x;
	delta_pool->delta_y[keyframe_index * mesh->vertex_count + vertex_index] = new_delta_y;
}
