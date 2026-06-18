#include "gpu_output.h"
#include <new>

// ==========================================================
// PHASE 4: GPU OUTPUT SERIALIZATION & MARSHALLING IMPLEMENTATION
// ==========================================================

// Implementation details are documented in the header.

float *allocate_gpu_output_buffer(MeshVertexPool *mesh)
{
	// Validation: Ensure the mesh exists and has vertices to process
	if (!mesh || mesh->vertex_count == 0)
	{
		return nullptr;
	}

	// Calculate total size: 4 floats per vertex to store (X, Y) coordinates and (U, V) texture mapping
	uint32_t total_floats = mesh->vertex_count * 4;
	float *gpu_buffer = nullptr;

	try
	{
		mesh->gpu_output_storage.resize(total_floats);
	}
	catch (const std::bad_alloc &)
	{
		mesh->gpu_output_storage.clear();
		mesh->gpu_output = nullptr;
		return nullptr;
	}

	// Safety: Explicitly zero out the buffer to prevent garbage data in the initial frame
	for (uint32_t i = 0; i < total_floats; ++i)
		mesh->gpu_output_storage[i] = 0.0f;

	// Update the raw pointer reference used by the rest of the pipeline
	mesh->gpu_output = mesh->gpu_output_storage.data();
	return mesh->gpu_output;
}

// Implementation details are documented in the header.

void free_gpu_output_buffer(MeshVertexPool *mesh)
{
	if (!mesh)
		return;
	if (!mesh->gpu_output_storage.empty())
	{
		mesh->gpu_output_storage.clear();
		mesh->gpu_output_storage.shrink_to_fit();
	}
	mesh->gpu_output = nullptr;
}

// Implementation details are documented in the header.

void marshal_gpu_output(MeshVertexPool *mesh)
{
	// Validation: Check if the destination buffer is ready
	if (!mesh || !mesh->gpu_output || mesh->vertex_count == 0)
	{
		return;
	}

	// Ensure all source data arrays (coordinates and UVs) are allocated
	if (!mesh->curr_x || !mesh->curr_y || !mesh->texture_u || !mesh->texture_v)
	{
		return;
	}

	float *output = mesh->gpu_output;
	uint32_t vertex_count = mesh->vertex_count;

	// Interleaving: Pack data into [X, Y, U, V, X, Y, U, V, ...] pattern.
	// This layout is standard for Vertex Buffer Objects (VBOs) in OpenGL/Vulkan
	// because it improves cache locality during GPU vertex fetching.
	for (uint32_t i = 0; i < vertex_count; ++i)
	{
		uint32_t out_idx = i * 4;

		output[out_idx] = mesh->curr_x[i]; // X
		output[out_idx + 1] = mesh->curr_y[i]; // Y
		output[out_idx + 2] = mesh->texture_u[i]; // U
		output[out_idx + 3] = mesh->texture_v[i]; // V
	}
}
