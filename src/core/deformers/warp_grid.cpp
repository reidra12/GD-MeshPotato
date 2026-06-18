#include "warp_grid.h"
#include <cassert>
#include <iostream>
#include <new>
#include <queue>
#include <vector>

namespace
{
static inline void evaluate_bilinear_point(
	const float *control_x,
	const float *control_y,
	uint32_t idx00,
	uint32_t idx10,
	uint32_t idx01,
	uint32_t idx11,
	float u,
	float v,
	float &out_x,
	float &out_y)
{
	float w00 = (1.0f - u) * (1.0f - v);
	float w10 = u * (1.0f - v);
	float w01 = (1.0f - u) * v;
	float w11 = u * v;

	out_x = control_x[idx00] * w00 + control_x[idx10] * w10 + control_x[idx01] * w01 + control_x[idx11] * w11;
	out_y = control_y[idx00] * w00 + control_y[idx10] * w10 + control_y[idx01] * w01 + control_y[idx11] * w11;
}

static inline void compute_child_control_point(
	const WarpGridPool *parent,
	const WarpGridControlBinding &binding,
	float &out_x,
	float &out_y)
{
	if (parent == nullptr || parent->control_x == nullptr || parent->control_y == nullptr)
	{
		out_x = 0.0f;
		out_y = 0.0f;
		return;
	}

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
		out_y);
}
} // namespace

// Implementation details are documented in the header.

void resolve_warp_grid_hierarchy(WarpGridPool *warps, uint32_t warp_count)
{
	assert(warps != nullptr);

	// 1. Build a dependency graph (adjacency list) to determine which warps depend on others
	std::vector<uint32_t> indeg(warp_count, 0);
	std::vector<std::vector<uint32_t>> children(warp_count);

	for (uint32_t i = 0; i < warp_count; ++i)
	{
		int32_t p = warps[i].parent_warp_index;
		if (p >= 0 && static_cast<uint32_t>(p) < warp_count)
		{
			children[static_cast<uint32_t>(p)].push_back(i);
			indeg[i] = 1;
		}
	}

	// 2. Kahn's algorithm: Sort warps so parents are processed before their children
	std::queue<uint32_t> q;
	for (uint32_t i = 0; i < warp_count; ++i)
		if (indeg[i] == 0)
			q.push(i);

	std::vector<uint32_t> order;
	order.reserve(warp_count);
	while (!q.empty())
	{
		uint32_t n = q.front();
		q.pop();
		order.push_back(n);
		for (uint32_t c : children[n])
		{
			indeg[c] = 0;
			q.push(c);
		}
	}

	// 3. Safety fallback: If there's a circular dependency, just use the default array order
	if (order.size() != warp_count)
	{
		order.clear();
		order.resize(warp_count);
		for (uint32_t i = 0; i < warp_count; ++i)
			order[i] = i;
	}

	// 4. Process each warp in the calculated order
	for (uint32_t idx : order)
	{
		WarpGridPool &warp = warps[idx];

		// If this warp has a parent, calculate its new control point positions based on the parent's current shape
		if (warp.parent_warp_index >= 0 && warp.control_point_bindings != nullptr)
		{
			const int32_t pidx = warp.parent_warp_index;
			assert(static_cast<uint32_t>(pidx) < warp_count);
			const WarpGridPool &parent = warps[pidx];

			// Allocate memory for the "transformed" (moved) control points if not already present
			if (warp.transformed_control_x == nullptr)
			{
				try
				{
					warp.transformed_control_storage_x.resize(warp.total_grid_points);
					warp.transformed_control_x = warp.transformed_control_storage_x.data();
				}
				catch (const std::bad_alloc &)
				{
					warp.transformed_control_x = nullptr;
					warp.transformed_control_storage_x.clear();
				}
			}
			if (warp.transformed_control_y == nullptr)
			{
				try
				{
					warp.transformed_control_storage_y.resize(warp.total_grid_points);
					warp.transformed_control_y = warp.transformed_control_storage_y.data();
				}
				catch (const std::bad_alloc &)
				{
					warp.transformed_control_y = nullptr;
					warp.transformed_control_storage_y.clear();
				}
			}

			// If we still don't have buffers, skip (safe no-op)
			if (warp.transformed_control_x == nullptr || warp.transformed_control_y == nullptr)
			{
				continue;
			}

			// Calculate every control point of this warp by sampling the parent grid
			for (uint32_t c = 0; c < warp.total_grid_points; ++c)
			{
				compute_child_control_point(&parent, warp.control_point_bindings[c], warp.transformed_control_x[c], warp.transformed_control_y[c]);
			}

			// Set the active pointers to the newly calculated positions
			warp.control_x = warp.transformed_control_x;
			warp.control_y = warp.transformed_control_y;
		}

		else
		{
			// If no parent, use transformed buffers if they exist (from manual edits),
			// otherwise fall back to the original base positions.
			if (warp.transformed_control_x != nullptr)
				warp.control_x = warp.transformed_control_x;
			else if (warp.control_x_base != nullptr)
				warp.control_x = warp.control_x_base;

			if (warp.transformed_control_y != nullptr)
				warp.control_y = warp.transformed_control_y;
			else if (warp.control_y_base != nullptr)
				warp.control_y = warp.control_y_base;
		}
	}
}

// Implementation details are documented in the header.

void evaluate_warp_grid_forward(MeshVertexPool *mesh, const WarpGridPool *warp)
{
	assert(mesh != nullptr);
	assert(warp != nullptr);
	assert(warp->control_x != nullptr);
	assert(warp->control_y != nullptr);

	uint32_t vertex_count = mesh->vertex_count;
	for (uint32_t i = 0; i < vertex_count; ++i)
	{
		// Get the binding that tells us which 4 grid points influence this vertex
		const WarpGridVertexBinding &binding = warp->vertex_bindings[i];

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
				grid_y);

		// Preserve any existing morphing (like shape keys) while applying the grid deformation
		float morph_dx = mesh->curr_x[i] - mesh->base_x[i];
		float morph_dy = mesh->curr_y[i] - mesh->base_y[i];

		// Update the final vertex position
		mesh->curr_x[i] = grid_x + morph_dx;
		mesh->curr_y[i] = grid_y + morph_dy;
	}
}

// Implementation details are documented in the header.

void propagate_inverse_to_parent(WarpGridPool *warps, uint32_t warp_count, uint32_t src_warp_index, uint32_t child_control_index, float target_x, float target_y)
{
	if (warps == nullptr)
		return;
	if (src_warp_index >= warp_count)
		return;

	WarpGridPool &src = warps[src_warp_index];
	if (src.parent_warp_index < 0)
		return;
	uint32_t pidx = static_cast<uint32_t>(src.parent_warp_index);
	if (pidx >= warp_count)
		return;

	WarpGridPool &parent = warps[pidx];
	if (src.control_point_bindings == nullptr)
		return;
	if (child_control_index >= src.total_grid_points)
		return;

	const WarpGridControlBinding &binding = src.control_point_bindings[child_control_index];

	// Ensure parent has buffers to store the new positions we are about to calculate
	if (parent.transformed_control_x == nullptr)
	{
		parent.transformed_control_storage_x.resize(parent.total_grid_points);
		for (uint32_t i = 0; i < parent.total_grid_points; ++i)
			parent.transformed_control_storage_x[i] = parent.control_x_base ? parent.control_x_base[i] : 0.0f;
		parent.transformed_control_x = parent.transformed_control_storage_x.data();
	}
	if (parent.transformed_control_y == nullptr)
	{
		parent.transformed_control_storage_y.resize(parent.total_grid_points);
		for (uint32_t i = 0; i < parent.total_grid_points; ++i)
			parent.transformed_control_storage_y[i] = parent.control_y_base ? parent.control_y_base[i] : 0.0f;
		parent.transformed_control_y = parent.transformed_control_storage_y.data();
	}

	// Find where the child point currently is according to the parent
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
			cur_y);

	// Calculate the difference between where it is and where we want it to be
	float dx = target_x - cur_x;
	float dy = target_y - cur_y;
	if (dx == 0.0f && dy == 0.0f)
		return;

	// Calculate weights: points closer to the child point get more of the movement
	float u = binding.u_weight;
	float v = binding.v_weight;
	float w00 = (1.0f - u) * (1.0f - v);
	float w10 = u * (1.0f - v);
	float w01 = (1.0f - u) * v;
	float w11 = u * v;

	uint32_t idxs[4] = { binding.control_indices[0], binding.control_indices[1], binding.control_indices[2], binding.control_indices[3] };
	float wts[4] = { w00, w10, w01, w11 };

	// If the parent is also a child of something else, keep going up the chain
	if (parent.parent_warp_index >= 0)
	{
		for (int k = 0; k < 4; ++k)
		{
			uint32_t pctrl = idxs[k];
			float ddx = wts[k] * dx;
			float ddy = wts[k] * dy;
			float cur_px = parent.control_x_base ? parent.control_x_base[pctrl] : 0.0f;
			float cur_py = parent.control_y_base ? parent.control_y_base[pctrl] : 0.0f;

			// Recursive call
			propagate_inverse_to_parent(warps, warp_count, pidx, pctrl, cur_px + ddx, cur_py + ddy);
		}
	}

	else
	{
		// Root parent: apply the movement directly to its control points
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

// Implementation details are documented in the header.

void free_warp_transformed_buffers(WarpGridPool *warps, uint32_t warp_count)
{
	if (warps == nullptr)
		return;
	for (uint32_t i = 0; i < warp_count; ++i)
	{
		WarpGridPool &w = warps[i];
		if (!w.transformed_control_storage_x.empty())
		{
			w.transformed_control_storage_x.clear();
			w.transformed_control_storage_x.shrink_to_fit();
		}
		if (!w.transformed_control_storage_y.empty())
		{
			w.transformed_control_storage_y.clear();
			w.transformed_control_storage_y.shrink_to_fit();
		}
		w.transformed_control_x = nullptr;
		w.transformed_control_y = nullptr;
		// Reset active pointers to the original, undeformed positions
		if (w.control_x_base)
			w.control_x = w.control_x_base;
		else
			w.control_x = nullptr;
		if (w.control_y_base)
			w.control_y = w.control_y_base;
		else
			w.control_y = nullptr;
	}
}

// Implementation details are documented in the header.

void inverse_solve_child_control(WarpGridPool *warps, uint32_t warp_count, uint32_t src_warp_index, uint32_t child_control_index, float target_x, float target_y, uint32_t iterations)
{
	if (warps == nullptr)
		return;
	if (src_warp_index >= warp_count)
		return;

	for (uint32_t it = 0; it < iterations; ++it)
	{
		// 1. Push the change up to the parents
		propagate_inverse_to_parent(warps, warp_count, src_warp_index, child_control_index, target_x, target_y);
		// 2. Re-calculate the whole hierarchy to see the new resulting positions
		resolve_warp_grid_hierarchy(warps, warp_count);
	}
}
