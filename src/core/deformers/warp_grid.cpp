#include "warp_grid.h"
#include <cassert>
#include <vector>
#include <queue>
#include <new>
#include <iostream>

static inline void evaluate_bilinear_point(
    const float* control_x,
    const float* control_y,
    uint32_t idx00,
    uint32_t idx10,
    uint32_t idx01,
    uint32_t idx11,
    float u,
    float v,
    float& out_x,
    float& out_y
) {
    float top_x = control_x[idx00] + (control_x[idx10] - control_x[idx00]) * u;
    float bot_x = control_x[idx01] + (control_x[idx11] - control_x[idx01]) * u;
    out_x = top_x + (bot_x - top_x) * v;

    float top_y = control_y[idx00] + (control_y[idx10] - control_y[idx00]) * u;
    float bot_y = control_y[idx01] + (control_y[idx11] - control_y[idx01]) * u;
    out_y = top_y + (bot_y - top_y) * v;
}

static inline void compute_child_control_point(
    const WarpGridPool* parent,
    const WarpGridControlBinding& binding,
    float& out_x,
    float& out_y
) {
    assert(parent != nullptr);
    evaluate_bilinear_point(
        parent->control_x,
        parent->control_y,
        binding.control_indices[0],
        binding.control_indices[1],
        binding.control_indices[2],
        binding.control_indices[3],
        binding.u_weight,
        binding.v_weight,
        out_x,
        out_y
    );
}

void resolve_warp_grid_hierarchy(WarpGridPool* warps, uint32_t warp_count) {
    assert(warps != nullptr);

    // Build adjacency and indegree for a parent->children graph
    std::vector<uint32_t> indeg(warp_count, 0);
    std::vector<std::vector<uint32_t>> children(warp_count);

    for (uint32_t i = 0; i < warp_count; ++i) {
        int32_t p = warps[i].parent_warp_index;
        if (p >= 0 && static_cast<uint32_t>(p) < warp_count) {
            children[static_cast<uint32_t>(p)].push_back(i);
            indeg[i] = 1;
        }
    }

    // Kahn's algorithm for topological ordering
    std::queue<uint32_t> q;
    for (uint32_t i = 0; i < warp_count; ++i) if (indeg[i] == 0) q.push(i);

    std::vector<uint32_t> order; order.reserve(warp_count);
    while (!q.empty()) {
        uint32_t n = q.front(); q.pop();
        order.push_back(n);
        for (uint32_t c : children[n]) {
            indeg[c] = 0;
            q.push(c);
        }
    }

    // If we didn't produce a full order (cycle?), fall back to linear order
    if (order.size() != warp_count) {
        order.clear();
        order.resize(warp_count);
        for (uint32_t i = 0; i < warp_count; ++i) order[i] = i;
    }

    // Evaluate in topological order so parents are always resolved before children
    for (uint32_t idx : order) {
        WarpGridPool& warp = warps[idx];

        if (warp.parent_warp_index >= 0 && warp.control_point_bindings != nullptr) {
            const int32_t pidx = warp.parent_warp_index;
            assert(static_cast<uint32_t>(pidx) < warp_count);
            const WarpGridPool& parent = warps[pidx];

            // Ensure transformed buffers exist (use RAII storage)
            if (warp.transformed_control_x == nullptr) {
                try {
                    warp.transformed_control_storage_x.resize(warp.total_grid_points);
                    warp.transformed_control_x = warp.transformed_control_storage_x.data();
                } catch (const std::bad_alloc&) { warp.transformed_control_x = nullptr; warp.transformed_control_storage_x.clear(); }
            }
            if (warp.transformed_control_y == nullptr) {
                try {
                    warp.transformed_control_storage_y.resize(warp.total_grid_points);
                    warp.transformed_control_y = warp.transformed_control_storage_y.data();
                } catch (const std::bad_alloc&) { warp.transformed_control_y = nullptr; warp.transformed_control_storage_y.clear(); }
            }

            // If we still don't have buffers, skip (safe no-op)
            if (warp.transformed_control_x == nullptr || warp.transformed_control_y == nullptr) {
                continue;
            }

            for (uint32_t c = 0; c < warp.total_grid_points; ++c) {
                compute_child_control_point(&parent, warp.control_point_bindings[c], warp.transformed_control_x[c], warp.transformed_control_y[c]);
            }

            warp.control_x = warp.transformed_control_x;
            warp.control_y = warp.transformed_control_y;
        } else {
            // Prefer any previously computed transformed buffers (editor edits)
            if (warp.transformed_control_x != nullptr) warp.control_x = warp.transformed_control_x;
            else if (warp.control_x_base != nullptr) warp.control_x = warp.control_x_base;

            if (warp.transformed_control_y != nullptr) warp.control_y = warp.transformed_control_y;
            else if (warp.control_y_base != nullptr) warp.control_y = warp.control_y_base;
        }
    }
}

void evaluate_warp_grid_forward(MeshVertexPool* mesh, const WarpGridPool* warp) {
    assert(mesh != nullptr);
    assert(warp != nullptr);
    assert(warp->control_x != nullptr);
    assert(warp->control_y != nullptr);

    uint32_t vertex_count = mesh->vertex_count;
    for (uint32_t i = 0; i < vertex_count; ++i) {
        const WarpGridVertexBinding& binding = warp->vertex_bindings[i];

        float grid_x, grid_y;
        evaluate_bilinear_point(
            warp->control_x,
            warp->control_y,
            binding.control_indices[0],
            binding.control_indices[1],
            binding.control_indices[2],
            binding.control_indices[3],
            binding.u_weight,
            binding.v_weight,
            grid_x,
            grid_y
        );

        float morph_dx = mesh->curr_x[i] - mesh->base_x[i];
        float morph_dy = mesh->curr_y[i] - mesh->base_y[i];

        mesh->curr_x[i] = grid_x + morph_dx;
        mesh->curr_y[i] = grid_y + morph_dy;
    }
}

void propagate_inverse_to_parent(WarpGridPool* warps, uint32_t warp_count, uint32_t src_warp_index, uint32_t child_control_index, float target_x, float target_y) {
    if (warps == nullptr) return;
    if (src_warp_index >= warp_count) return;

    WarpGridPool& src = warps[src_warp_index];
    if (src.parent_warp_index < 0) return;
    uint32_t pidx = static_cast<uint32_t>(src.parent_warp_index);
    if (pidx >= warp_count) return;

    WarpGridPool& parent = warps[pidx];
    if (src.control_point_bindings == nullptr) return;
    if (child_control_index >= src.total_grid_points) return;

    const WarpGridControlBinding& binding = src.control_point_bindings[child_control_index];

    // Ensure parent transformed buffers exist and initialize from base if needed
    if (parent.transformed_control_x == nullptr) {
        parent.transformed_control_storage_x.resize(parent.total_grid_points);
        for (uint32_t i = 0; i < parent.total_grid_points; ++i) parent.transformed_control_storage_x[i] = parent.control_x_base ? parent.control_x_base[i] : 0.0f;
        parent.transformed_control_x = parent.transformed_control_storage_x.data();
    }
    if (parent.transformed_control_y == nullptr) {
        parent.transformed_control_storage_y.resize(parent.total_grid_points);
        for (uint32_t i = 0; i < parent.total_grid_points; ++i) parent.transformed_control_storage_y[i] = parent.control_y_base ? parent.control_y_base[i] : 0.0f;
        parent.transformed_control_y = parent.transformed_control_storage_y.data();
    }

    // Sample current child position from parent's active controls
    float cur_x, cur_y;
    evaluate_bilinear_point(
        parent.transformed_control_x,
        parent.transformed_control_y,
        binding.control_indices[0],
        binding.control_indices[1],
        binding.control_indices[2],
        binding.control_indices[3],
        binding.u_weight,
        binding.v_weight,
        cur_x,
        cur_y
    );

    float dx = target_x - cur_x;
    float dy = target_y - cur_y;
    if (dx == 0.0f && dy == 0.0f) return;

    // Distribute delta to parent's four control points by bilinear weights
    float u = binding.u_weight;
    float v = binding.v_weight;
    float w00 = (1.0f - u) * (1.0f - v);
    float w10 = u * (1.0f - v);
    float w01 = (1.0f - u) * v;
    float w11 = u * v;

    uint32_t idxs[4] = { binding.control_indices[0], binding.control_indices[1], binding.control_indices[2], binding.control_indices[3] };
    float wts[4] = { w00, w10, w01, w11 };

    // If the parent itself has a parent, recursively propagate the required delta upwards
    if (parent.parent_warp_index >= 0) {
        for (int k = 0; k < 4; ++k) {
            uint32_t pctrl = idxs[k];
            float ddx = wts[k] * dx;
            float ddy = wts[k] * dy;
            float cur_px = parent.control_x_base ? parent.control_x_base[pctrl] : 0.0f;
            float cur_py = parent.control_y_base ? parent.control_y_base[pctrl] : 0.0f;

            // Recursively ask the parent's parent to move this control to the desired value
            propagate_inverse_to_parent(warps, warp_count, pidx, pctrl, cur_px + ddx, cur_py + ddy);
        }
    } else {
        // Leaf parent (no higher parent) — apply deltas directly into parent's transformed buffers
        parent.transformed_control_x[idxs[0]] += wts[0] * dx;
        parent.transformed_control_y[idxs[0]] += wts[0] * dy;
        parent.transformed_control_x[idxs[1]] += wts[1] * dx;
        parent.transformed_control_y[idxs[1]] += wts[1] * dy;
        parent.transformed_control_x[idxs[2]] += wts[2] * dx;
        parent.transformed_control_y[idxs[2]] += wts[2] * dy;
        parent.transformed_control_x[idxs[3]] += wts[3] * dx;
        parent.transformed_control_y[idxs[3]] += wts[3] * dy;

        parent.control_x = parent.transformed_control_x;
        parent.control_y = parent.transformed_control_y;
    }
}

void free_warp_transformed_buffers(WarpGridPool* warps, uint32_t warp_count) {
    if (warps == nullptr) return;
    for (uint32_t i = 0; i < warp_count; ++i) {
        WarpGridPool& w = warps[i];
        if (!w.transformed_control_storage_x.empty()) {
            w.transformed_control_storage_x.clear();
            w.transformed_control_storage_x.shrink_to_fit();
        }
        if (!w.transformed_control_storage_y.empty()) {
            w.transformed_control_storage_y.clear();
            w.transformed_control_storage_y.shrink_to_fit();
        }
        w.transformed_control_x = nullptr;
        w.transformed_control_y = nullptr;
        // Make active controls fall back to base if present
        if (w.control_x_base) w.control_x = w.control_x_base; else w.control_x = nullptr;
        if (w.control_y_base) w.control_y = w.control_y_base; else w.control_y = nullptr;
    }
}

void inverse_solve_child_control(WarpGridPool* warps, uint32_t warp_count, uint32_t src_warp_index, uint32_t child_control_index, float target_x, float target_y, uint32_t iterations) {
    if (warps == nullptr) return;
    if (src_warp_index >= warp_count) return;

    for (uint32_t it = 0; it < iterations; ++it) {
        propagate_inverse_to_parent(warps, warp_count, src_warp_index, child_control_index, target_x, target_y);
        resolve_warp_grid_hierarchy(warps, warp_count);

        // Optionally, evaluate current child position by sampling its parent
        // We'll just continue iterations; caller can evaluate final result.
    }
}
