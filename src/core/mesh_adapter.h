// Phase 6: Core Mesh Adapter
// A renderer-agnostic core helper that manages preallocated vertex and index buffers
// without depending on any specific graphics API.

#ifndef MESH_ADAPTER_H
#define MESH_ADAPTER_H

#include "core/topology/delaunay.h"
#include <cstddef>
#include <cstdint>

/** @brief Maximum vertex capacity per mesh to prevent excessive memory allocation. */
#define MESH_ADAPTER_MAX_VERTICES 7000

/**
 * @brief A CPU-side container for mesh data.
 * This structure holds the geometry and attribute data in a format that is easy
 * for the integration layer (like Godot or Unity) to read and upload to the GPU.
 */
struct MeshAdapter
{
	uint32_t capacity; ///< Maximum number of vertices this adapter can hold.
	uint32_t vertex_count; ///< Current number of active vertices in the buffers.
	float *vertex_data; ///< Pointer to position data: [X, Y, Z, X, Y, Z, ...]
	float *texcoord_data; ///< Pointer to UV data: [U, V, U, V, ...]
	unsigned char *color_data; ///< Pointer to RGBA color data: [R, G, B, A, ...]
	unsigned short *index_data; ///< Pointer to triangle indices (defines how vertices connect).
};

/**
 * @brief Allocates memory for the mesh buffers based on the requested capacity.
 * @return true if memory was successfully allocated.
 */
bool mesh_adapter_init(MeshAdapter *adapter, uint32_t capacity);

/** @brief Deallocates all CPU-side buffers and resets the adapter state. */
void mesh_adapter_free(MeshAdapter *adapter);

/**
 * @brief Unpacks interleaved data from the core engine's GPU buffer into the adapter's separate arrays.
 * It converts [X, Y, U, V] interleaved format into separate [X, Y, Z] and [U, V] buffers.
 */
bool mesh_adapter_update_vertices(MeshAdapter *adapter,
								  const float *gpu_output,
								  uint32_t vertex_count);

/**
 * @brief Performs a spatial query to find which vertex is closest to a mouse/touch position.
 * Useful for editor tools like vertex dragging or weight painting.
 */
int mesh_adapter_pick_vertex(const float *gpu_output, uint32_t vertex_count, const topology::Point2D &world_pos, float radius);

/** @brief Copies a raw array of RGBA colors into the adapter's color buffer. */
bool mesh_adapter_update_colors(MeshAdapter *adapter, const unsigned char *colors, uint32_t vertex_count);

/** @brief Defines the topology of the mesh by setting the triangle index list. */
bool mesh_adapter_set_indices(MeshAdapter *adapter, const unsigned short *indices, uint32_t index_count);

#endif // MESH_ADAPTER_H
