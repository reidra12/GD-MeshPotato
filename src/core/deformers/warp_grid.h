#pragma once
#include "../types.h"

// ==========================================================
// WARP GRID DEFORMER (Phase 3)
// ==========================================================

/**
 * @brief Menerapkan deformasi Warp Grid (Bilinear) pada Mesh.
 * Fungsi ini mengakumulasikan tarikan grid di atas hasil dari Morpher (Phase 2).
 */
void resolve_warp_grid_hierarchy(WarpGridPool *warps, uint32_t warp_count);

/**
 * Deforms a mesh using a specific warp grid.
 * Maps mesh vertices to grid coordinates and moves them based on the grid's deformation.
 */
void evaluate_warp_grid_forward(MeshVertexPool *mesh, const WarpGridPool *warp);

// Propagate an editor-driven child control target back onto its parent controls.
// This computes the child's current sampled position from the parent, computes
// the delta to `target_x/target_y`, and distributes that delta to the parent
// control handles using the bilinear weights. Allocates parent's transformed
// buffers lazily if necessary.
/**
 * Inverse Kinematics-like logic: If you move a child warp point, this function
 * calculates how the parent warp points must move to satisfy that change.
 * It propagates the "delta" (movement) up the hierarchy.
 */
void propagate_inverse_to_parent(WarpGridPool *warps, uint32_t warp_count, uint32_t src_warp_index, uint32_t child_control_index, float target_x, float target_y);

// Free any lazily-allocated transformed control buffers created by the resolver.
/**
 * Cleans up temporary memory used for grid transformations and resets pointers to base data.
 */
void free_warp_transformed_buffers(WarpGridPool *warps, uint32_t warp_count);

// Iteratively refine parent edits to make a given child control reach `target_x/target_y`.
// Runs up to `iterations` of single-step propagation + hierarchy resolve.
/**
 * Solves for a child control point's position by iteratively moving parents.
 * Useful for "pinning" a point in a complex hierarchy.
 */
void inverse_solve_child_control(WarpGridPool *warps, uint32_t warp_count, uint32_t src_warp_index, uint32_t child_control_index, float target_x, float target_y, uint32_t iterations);