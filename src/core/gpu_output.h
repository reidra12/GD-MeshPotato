#pragma once
#include "types.h"

// ==========================================================
// PHASE 4: GPU OUTPUT SERIALIZATION & MARSHALLING
// ==========================================================

/**
 * @brief Allocates an interleaved GPU output buffer in the standard VBO format.
 * 
 * Memory layout: [X0, Y0, U0, V0, X1, Y1, U1, V1, ...]
 * Each vertex occupies 4 consecutive floats (X, Y, U, V).
 * 
 * @param mesh Mesh pool to allocate output buffer for (sets gpu_output field)
 * @return Pointer to allocated buffer, or nullptr if allocation failed
 */
float* allocate_gpu_output_buffer(MeshVertexPool* mesh);

/**
 * @brief Deallocates the GPU output buffer previously allocated for a mesh.
 * 
 * @param mesh Mesh pool to deallocate buffer from
 */
void free_gpu_output_buffer(MeshVertexPool* mesh);

/**
 * @brief Marshalls deformed vertex data into interleaved GPU format.
 * 
 * Reads curr_x/curr_y (deformed positions) and texture_u/texture_v (texture coordinates)
 * from the mesh pool and writes them to the GPU output buffer in interleaved format.
 * 
 * Format per vertex: [X, Y, U, V]
 * Total size: vertex_count * 4 floats
 * 
 * @param mesh Mesh pool with curr_x, curr_y, texture_u, texture_v, and gpu_output
 */
void marshal_gpu_output(MeshVertexPool* mesh);
