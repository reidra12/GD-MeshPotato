// Phase 6: Core Mesh Adapter Implementation
// This implementation keeps the adapter renderer-agnostic by managing CPU-side
// buffers only. Rendering is the responsibility of the integration layer.

#include "mesh_adapter.h"
#include <cstring>

bool mesh_adapter_init(MeshAdapter* adapter, uint32_t capacity) {
    if (!adapter || capacity == 0 || capacity > MESH_ADAPTER_MAX_VERTICES) {
        return false;
    }

    adapter->capacity = capacity;
    adapter->vertex_count = 0;
    adapter->vertex_data = new float[capacity * 3];      // [X, Y, Z] per vertex
    adapter->texcoord_data = new float[capacity * 2];    // [U, V] per vertex
    adapter->color_data = new unsigned char[capacity * 4]; // [R, G, B, A] per vertex
    adapter->index_data = nullptr;

    if (!adapter->vertex_data || !adapter->texcoord_data || !adapter->color_data) {
        mesh_adapter_free(adapter);
        return false;
    }

    std::memset(adapter->vertex_data, 0, capacity * 3 * sizeof(float));
    std::memset(adapter->texcoord_data, 0, capacity * 2 * sizeof(float));
    std::memset(adapter->color_data, 255, capacity * 4 * sizeof(unsigned char));

    return true;
}

void mesh_adapter_free(MeshAdapter* adapter) {
    if (!adapter) return;

    delete[] adapter->vertex_data;
    delete[] adapter->texcoord_data;
    delete[] adapter->color_data;
    delete[] adapter->index_data;

    adapter->vertex_data = nullptr;
    adapter->texcoord_data = nullptr;
    adapter->color_data = nullptr;
    adapter->index_data = nullptr;
    adapter->capacity = 0;
    adapter->vertex_count = 0;
}

bool mesh_adapter_update_vertices(MeshAdapter* adapter,
                                   const float* gpu_output,
                                   uint32_t vertex_count) {
    if (!adapter || !gpu_output || vertex_count == 0 || vertex_count > adapter->capacity) {
        return false;
    }

    for (uint32_t i = 0; i < vertex_count; ++i) {
        uint32_t out_idx = i * 4;
        uint32_t v_idx = i * 3;
        uint32_t t_idx = i * 2;

        adapter->vertex_data[v_idx + 0] = gpu_output[out_idx + 0];
        adapter->vertex_data[v_idx + 1] = gpu_output[out_idx + 1];
        adapter->vertex_data[v_idx + 2] = 0.0f;

        adapter->texcoord_data[t_idx + 0] = gpu_output[out_idx + 2];
        adapter->texcoord_data[t_idx + 1] = gpu_output[out_idx + 3];
    }

    adapter->vertex_count = vertex_count;
    return true;
}

int mesh_adapter_pick_vertex(const float* gpu_output, uint32_t vertex_count, const topology::Point2D& world_pos, float radius) {
    if (!gpu_output || vertex_count == 0 || radius <= 0.0f) {
        return -1;
    }

    int closest_index = -1;
    float closest_dist_sq = radius * radius;

    for (uint32_t i = 0; i < vertex_count; ++i) {
        uint32_t out_idx = i * 4;
        float dx = gpu_output[out_idx + 0] - world_pos.x;
        float dy = gpu_output[out_idx + 1] - world_pos.y;
        float dist_sq = dx * dx + dy * dy;

        if (dist_sq < closest_dist_sq) {
            closest_dist_sq = dist_sq;
            closest_index = static_cast<int>(i);
        }
    }

    return closest_index;
}

bool mesh_adapter_update_colors(MeshAdapter* adapter, const unsigned char* colors, uint32_t vertex_count) {
    if (!adapter || !colors || vertex_count == 0 || vertex_count > adapter->capacity) {
        return false;
    }

    std::memcpy(adapter->color_data, colors, vertex_count * 4 * sizeof(unsigned char));
    return true;
}

bool mesh_adapter_set_indices(MeshAdapter* adapter, const unsigned short* indices, uint32_t index_count) {
    if (!adapter || !indices || index_count == 0) {
        return false;
    }

    delete[] adapter->index_data;
    adapter->index_data = new unsigned short[index_count];
    if (!adapter->index_data) {
        return false;
    }

    std::memcpy(adapter->index_data, indices, index_count * sizeof(unsigned short));
    return true;
}
