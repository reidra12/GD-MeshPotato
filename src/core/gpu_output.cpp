#include "gpu_output.h"
#include <new>

// ==========================================================
// PHASE 4: GPU OUTPUT SERIALIZATION & MARSHALLING IMPLEMENTATION
// ==========================================================

float* allocate_gpu_output_buffer(MeshVertexPool* mesh) {
    if (!mesh || mesh->vertex_count == 0) {
        return nullptr;
    }
    
    // Allocate interleaved buffer: 4 floats per vertex (X, Y, U, V)
    uint32_t total_floats = mesh->vertex_count * 4;
    float* gpu_buffer = nullptr;
    
    try {
        mesh->gpu_output_storage.resize(total_floats);
    } catch (const std::bad_alloc&) {
        mesh->gpu_output_storage.clear();
        mesh->gpu_output = nullptr;
        return nullptr;
    }

    // Initialized to 0.0f by resize, but ensure explicit zeroing for safety
    for (uint32_t i = 0; i < total_floats; ++i) mesh->gpu_output_storage[i] = 0.0f;

    mesh->gpu_output = mesh->gpu_output_storage.data();
    return mesh->gpu_output;
}

void free_gpu_output_buffer(MeshVertexPool* mesh) {
    if (!mesh) return;
    if (!mesh->gpu_output_storage.empty()) {
        mesh->gpu_output_storage.clear();
        mesh->gpu_output_storage.shrink_to_fit();
    }
    mesh->gpu_output = nullptr;
}

void marshal_gpu_output(MeshVertexPool* mesh) {
    if (!mesh || !mesh->gpu_output || mesh->vertex_count == 0) {
        return;
    }
    
    // Ensure all required data is present
    if (!mesh->curr_x || !mesh->curr_y || !mesh->texture_u || !mesh->texture_v) {
        return;
    }
    
    float* output = mesh->gpu_output;
    uint32_t vertex_count = mesh->vertex_count;
    
    // Marshal data into interleaved format: [X, Y, U, V, X, Y, U, V, ...]
    // This is branchless and highly SIMD-friendly for vectorization
    for (uint32_t i = 0; i < vertex_count; ++i) {
        uint32_t out_idx = i * 4;
        
        output[out_idx]     = mesh->curr_x[i];       // X
        output[out_idx + 1] = mesh->curr_y[i];       // Y
        output[out_idx + 2] = mesh->texture_u[i];    // U
        output[out_idx + 3] = mesh->texture_v[i];    // V
    }
}
