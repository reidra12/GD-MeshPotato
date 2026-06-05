#pragma once
#include "../types.h"

// ==========================================================
// WARP GRID DEFORMER (Phase 3)
// ==========================================================

/**
 * @brief Menerapkan deformasi Warp Grid (Bilinear) pada Mesh.
 * Fungsi ini mengakumulasikan tarikan grid di atas hasil dari Morpher (Phase 2).
 */
void resolve_warp_grid_hierarchy(WarpGridPool* warps, uint32_t warp_count);

void evaluate_warp_grid_forward(MeshVertexPool* mesh, const WarpGridPool* warp);

// Propagate an editor-driven child control target back onto its parent controls.
// This computes the child's current sampled position from the parent, computes
// the delta to `target_x/target_y`, and distributes that delta to the parent
// control handles using the bilinear weights. Allocates parent's transformed
// buffers lazily if necessary.
void propagate_inverse_to_parent(WarpGridPool* warps, uint32_t warp_count, uint32_t src_warp_index, uint32_t child_control_index, float target_x, float target_y);

// Free any lazily-allocated transformed control buffers created by the resolver.
void free_warp_transformed_buffers(WarpGridPool* warps, uint32_t warp_count);

// Iteratively refine parent edits to make a given child control reach `target_x/target_y`.
// Runs up to `iterations` of single-step propagation + hierarchy resolve.
void inverse_solve_child_control(WarpGridPool* warps, uint32_t warp_count, uint32_t src_warp_index, uint32_t child_control_index, float target_x, float target_y, uint32_t iterations);