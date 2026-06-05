// Phase 6: Core Mesh Adapter
// A renderer-agnostic core helper that manages preallocated vertex and index buffers
// without depending on any specific graphics API.

#ifndef MESH_ADAPTER_H
#define MESH_ADAPTER_H

#include "core/topology/delaunay.h"
#include <cstdint>
#include <cstddef>

// Maximum vertex capacity per mesh (preallocated on startup)
#define MESH_ADAPTER_MAX_VERTICES 7000

struct MeshAdapter {
    uint32_t capacity;
    uint32_t vertex_count;
    float* vertex_data;           // [X, Y, Z] per vertex
    float* texcoord_data;         // [U, V] per vertex
    unsigned char* color_data;    // [R, G, B, A] per vertex
    unsigned short* index_data;   // Optional index buffer (triangle indices)
};

// Initialize a mesh adapter with fixed capacity.
// Allocates CPU buffers only; rendering is handled by the integration layer.
bool mesh_adapter_init(MeshAdapter* adapter, uint32_t capacity);

// Free mesh adapter resources.
void mesh_adapter_free(MeshAdapter* adapter);

// Update vertex positions from gpu_output buffer (interleaved [X,Y,U,V] layout).
// This is a pure CPU operation and does not require a graphics backend.
bool mesh_adapter_update_vertices(MeshAdapter* adapter, 
                                   const float* gpu_output, 
                                   uint32_t vertex_count);

// Pick a vertex from Phase 4 gpu_output using world-space distance-squared.
// Returns the closest vertex index inside `radius`, or -1 if none found.
int mesh_adapter_pick_vertex(const float* gpu_output, uint32_t vertex_count, const topology::Point2D& world_pos, float radius);

// Update vertex colors (RGBA per vertex).
bool mesh_adapter_update_colors(MeshAdapter* adapter, const unsigned char* colors, uint32_t vertex_count);

// Set triangle indices for indexed rendering. `index_count` is number of indices (must be multiple of 3).
bool mesh_adapter_set_indices(MeshAdapter* adapter, const unsigned short* indices, uint32_t index_count);

#endif // MESH_ADAPTER_H
