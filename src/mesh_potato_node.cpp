// Implementation details are documented in the header.

#include "mesh_potato_node.h"
#include "core/deformers/warp_grid.h"
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

namespace godot
{

void MeshPotatoNode::_bind_methods()
{
	// Expose Topology Generation: Allows Godot scripts to create a triangle mesh from a set of points
	ClassDB::bind_method(D_METHOD("generate_topology", "points"), &MeshPotatoNode::generate_topology);
	ClassDB::bind_method(D_METHOD("get_triangles"), &MeshPotatoNode::get_triangles);

	// Expose Deformation API: Methods to link a mesh and update its vertex positions via morphs
	ClassDB::bind_method(D_METHOD("set_render_mesh", "mesh"), &MeshPotatoNode::set_render_mesh);
	ClassDB::bind_method(D_METHOD("update_deformation"), &MeshPotatoNode::update_deformation);
	ClassDB::bind_method(D_METHOD("update_editor_vertex", "keyframe_idx", "vertex_idx", "editor_pos"), &MeshPotatoNode::update_editor_vertex);
	ClassDB::bind_method(D_METHOD("initialize_deformation_state"), &MeshPotatoNode::initialize_deformation_state);

	// Expose Warp Grid API: Methods to create and manipulate FFD (Free-Form Deformation) grids
	ClassDB::bind_method(D_METHOD("initialize_warp_grid", "columns", "rows", "cell_width", "cell_height", "offset"), &MeshPotatoNode::initialize_warp_grid);
	ClassDB::bind_method(D_METHOD("set_warp_control_point", "col", "row", "target_pos"), &MeshPotatoNode::set_warp_control_point);
	ClassDB::bind_method(D_METHOD("update_warp_deformation"), &MeshPotatoNode::update_warp_deformation);
}

MeshPotatoNode::MeshPotatoNode()
{
	// Initialize internal data with safe defaults.
	core_mesh.vertex_count = 0;
	core_mesh.base_x = nullptr;
	core_mesh.base_y = nullptr;
	core_mesh.curr_x = nullptr;
	core_mesh.curr_y = nullptr;
	core_mesh.texture_u = nullptr;
	core_mesh.texture_v = nullptr;
	core_mesh.gpu_output = nullptr;

	core_solver.total_parameters = 0;
	core_solver.total_keyframes = 0;
	core_solver.global_keyframe_coordinates = nullptr;
	core_solver.global_keyframe_weights = nullptr;
	core_solver.is_edit_mode = 0;
	core_solver.active_edit_keyframe = -1;

	core_deltas.total_keyframes = 0;
	core_deltas.vertex_count = 0;
	core_deltas.delta_x = nullptr;
	core_deltas.delta_y = nullptr;

	core_warps = nullptr;
	warp_count = 0;
	warp_columns = 0;
	warp_rows = 0;
	warp_cell_width = 0.0f;
	warp_cell_height = 0.0f;
	warp_offset = Vector2();
}

MeshPotatoNode::~MeshPotatoNode()
{
	// Release any allocated mesh and warp grid memory.
	delete[] core_mesh.base_x;
	delete[] core_mesh.base_y;
	delete[] core_mesh.curr_x;
	delete[] core_mesh.curr_y;
	delete[] core_solver.global_keyframe_coordinates;
	delete[] core_solver.global_keyframe_weights;
	delete[] core_deltas.delta_x;
	delete[] core_deltas.delta_y;

	if (core_warps != nullptr)
	{
		// Deep cleanup of the warp grid array and its internal buffers
		for (uint32_t w = 0; w < warp_count; ++w)
		{
			delete[] core_warps[w].control_x_base;
			delete[] core_warps[w].control_y_base;
			delete[] core_warps[w].control_x;
			delete[] core_warps[w].control_y;
			delete[] core_warps[w].vertex_bindings;
			free_warp_transformed_buffers(&core_warps[w], 1);
		}
		delete[] core_warps;
		core_warps = nullptr;
		warp_count = 0;
	}
}

bool MeshPotatoNode::generate_topology(const PackedVector2Array &p_points)
{
	// Validate input and run Delaunay triangulation.
	// Validation: Ensure we have enough points to form at least one triangle
	ERR_FAIL_COND_V_MSG(p_points.size() < 3, false, "MeshPotato: Need at least 3 points for a mesh.");

	core_points.clear();

	// Translation: Convert Godot's PackedVector2Array into the core engine's Point2D vector
	for (int i = 0; i < p_points.size(); i++)
	{
		Vector2 pt = p_points[i];
		core_points.push_back({ pt.x, pt.y });
	}

	// Execution: Run the Delaunay triangulation algorithm to generate the mesh indices
	std::string error_message;
	bool success = topology::triangulate_delaunay(core_points, core_triangles, error_message);

	if (!success)
	{
		UtilityFunctions::printerr(String("MeshPotato: Delaunay triangulation failed: ") + String(error_message.c_str()));
	}

	return success;
}

PackedInt32Array MeshPotatoNode::get_triangles() const
{
	// Convert generated triangles into a flat Godot array.
	// Conversion: Pack the core Triangle structs into a flat array for Godot's ArrayMesh
	PackedInt32Array result;

	// Each triangle has 3 vertex indices
	result.resize(core_triangles.size() * 3);

	for (size_t i = 0; i < core_triangles.size(); i++)
	{
		// Unroll the Triangle object using Godot's safe .set() method
		result.set(i * 3 + 0, core_triangles[i].p0);
		result.set(i * 3 + 1, core_triangles[i].p1);
		result.set(i * 3 + 2, core_triangles[i].p2);
	}

	return result;
}

void MeshPotatoNode::set_render_mesh(Ref<ArrayMesh> p_mesh)
{
	// Store the mesh resource used for deformation updates.
	// Store a reference to the Godot Mesh resource we will be deforming
	godot_mesh = p_mesh;
}

void MeshPotatoNode::update_deformation()
{
	// Push current vertex positions into the Godot mesh.
	// Synchronization: Push the calculated 'curr_x/y' positions back into the Godot Mesh resource
	if (!godot_mesh.is_valid() || core_mesh.vertex_count == 0)
	{
		return;
	}

	const int surface_index = 0;
	Array arrays = godot_mesh->surface_get_arrays(surface_index);
	PackedVector2Array vertices = arrays[Mesh::ARRAY_VERTEX];

	if (vertices.size() != int(core_mesh.vertex_count))
	{
		return;
	}

	// Update the vertex array with the new deformed positions
	for (int i = 0; i < vertices.size(); ++i)
	{
		vertices.set(i, Vector2(core_mesh.curr_x[i], core_mesh.curr_y[i]));
	}

	// Re-upload the modified vertex data to the Godot surface
	arrays[Mesh::ARRAY_VERTEX] = vertices;
	godot_mesh->surface_remove(surface_index);
	godot_mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
}

void MeshPotatoNode::update_editor_vertex(int keyframe_idx, int vertex_idx, Vector2 editor_pos)
{
	// Update a single vertex position for editor-driven deformation.
	// Editor Logic: Manually move a vertex and calculate the resulting delta for a specific keyframe
	if (core_mesh.vertex_count == 0 || keyframe_idx != 0)
	{
		return;
	}

	if (vertex_idx < 0 || vertex_idx >= int(core_mesh.vertex_count))
	{
		return;
	}

	if (core_deltas.delta_x == nullptr || core_deltas.delta_y == nullptr)
	{
		return;
	}

	// Calculate delta relative to the base (bind) pose
	core_deltas.delta_x[vertex_idx] = editor_pos.x - core_points[vertex_idx].x;
	core_deltas.delta_y[vertex_idx] = editor_pos.y - core_points[vertex_idx].y;
	core_mesh.curr_x[vertex_idx] = editor_pos.x;
	core_mesh.curr_y[vertex_idx] = editor_pos.y;
}

void MeshPotatoNode::initialize_deformation_state()
{
	// Allocate deformation buffers after topology generation.
	// Initialization: Allocate the Structure-of-Arrays (SoA) buffers for the mesh
	if (core_points.empty())
		return;

	// Set vertex count based on the generated topology
	core_mesh.vertex_count = core_points.size();

	// Allocate memory for base (bind) pose and current (transformed) pose
	core_mesh.base_x = new float[core_mesh.vertex_count];
	core_mesh.base_y = new float[core_mesh.vertex_count];
	core_mesh.curr_x = new float[core_mesh.vertex_count];
	core_mesh.curr_y = new float[core_mesh.vertex_count];

	for (size_t i = 0; i < core_points.size(); ++i)
	{
		core_mesh.base_x[i] = core_points[i].x;
		core_mesh.base_y[i] = core_points[i].y;
		core_mesh.curr_x[i] = core_points[i].x;
		core_mesh.curr_y[i] = core_points[i].y;
	}

	// Setup a default solver state with a single active keyframe (100% weight)
	core_solver.total_keyframes = 1;
	core_solver.active_edit_keyframe = 0;
	core_solver.global_keyframe_weights = new float[1];
	core_solver.global_keyframe_weights[0] = 1.0f;

	// Allocate memory for the vertex deltas (morph targets)
	core_deltas.total_keyframes = 1;
	core_deltas.vertex_count = core_mesh.vertex_count;
	core_deltas.delta_x = new float[core_deltas.vertex_count];
	core_deltas.delta_y = new float[core_deltas.vertex_count];
	for (uint32_t i = 0; i < core_deltas.vertex_count; ++i)
	{
		core_deltas.delta_x[i] = 0.0f;
		core_deltas.delta_y[i] = 0.0f;
	}
}

void MeshPotatoNode::initialize_warp_grid(int columns, int rows, float cell_width, float cell_height, Vector2 offset)
{
	// Create the warp grid used for mesh deformation.
	// Warp Setup: Create a grid of control points that will deform the mesh
	if (columns < 2 || rows < 2 || cell_width <= 0.0f || cell_height <= 0.0f)
	{
		return;
	}

	if (core_warps != nullptr)
	{
		// Free any previously allocated warp grid data before replacing it.
		for (uint32_t w = 0; w < warp_count; ++w)
		{
			delete[] core_warps[w].control_x_base;
			delete[] core_warps[w].control_y_base;
			delete[] core_warps[w].control_x;
			delete[] core_warps[w].control_y;
			delete[] core_warps[w].control_point_bindings;
			delete[] core_warps[w].vertex_bindings;
			free_warp_transformed_buffers(&core_warps[w], 1);
		}
		delete[] core_warps;
		core_warps = nullptr;
		warp_count = 0;
	}

	// Store grid metadata for later access
	warp_columns = columns;
	warp_rows = rows;
	warp_cell_width = cell_width;
	warp_cell_height = cell_height;
	warp_offset = offset;

	// Allocate the warp grid pool
	warp_count = 1;
	core_warps = new WarpGridPool[warp_count];

	WarpGridPool &grid = core_warps[0];
	grid.total_grid_points = columns * rows;
	grid.total_bound_vertices = 0;
	grid.parent_warp_index = -1;
	grid.control_point_bindings = nullptr;
	grid.vertex_bindings = nullptr;
	grid.transformed_control_x = nullptr;
	grid.transformed_control_y = nullptr;

	// Allocate raw memory for the control point handles (base and active)
	grid.control_x_base = new float[grid.total_grid_points];
	grid.control_y_base = new float[grid.total_grid_points];
	grid.control_x = grid.control_x_base;
	grid.control_y = grid.control_y_base;

	// Initialize control point positions in a regular grid pattern
	for (int r = 0; r < rows; ++r)
	{
		for (int c = 0; c < columns; ++c)
		{
			int idx = r * columns + c;
			float px = offset.x + (c * cell_width);
			float py = offset.y + (r * cell_height);

			grid.control_x_base[idx] = px;
			grid.control_y_base[idx] = py;
			grid.control_x[idx] = px;
			grid.control_y[idx] = py;
		}
	}

	// Binding: Calculate which grid cell each mesh vertex belongs to and its bilinear weights (u, v)
	if (core_mesh.vertex_count > 0 && core_mesh.base_x != nullptr && core_mesh.base_y != nullptr)
	{
		grid.total_bound_vertices = core_mesh.vertex_count;
		grid.vertex_bindings = new WarpGridVertexBinding[grid.total_bound_vertices];

		for (uint32_t i = 0; i < grid.total_bound_vertices; ++i)
		{
			float vx = core_mesh.base_x[i];
			float vy = core_mesh.base_y[i];

			// Find the grid cell (quad) containing the vertex
			int local_col = 0;
			int local_row = 0;
			if (columns > 1)
			{
				local_col = int((vx - offset.x) / cell_width);
				if (local_col < 0)
					local_col = 0;
				if (local_col >= columns - 1)
					local_col = columns - 2;
			}
			if (rows > 1)
			{
				local_row = int((vy - offset.y) / cell_height);
				if (local_row < 0)
					local_row = 0;
				if (local_row >= rows - 1)
					local_row = rows - 2;
			}

			// Map the 4 corner indices of the cell
			int idx00 = local_row * columns + local_col;
			int idx10 = idx00 + 1;
			int idx01 = idx00 + columns;
			int idx11 = idx01 + 1;

			// Calculate normalized (0-1) coordinates within the cell
			float cell_x = offset.x + local_col * cell_width;
			float cell_y = offset.y + local_row * cell_height;
			float u = (cell_width == 0.0f) ? 0.0f : (vx - cell_x) / cell_width;
			float v = (cell_height == 0.0f) ? 0.0f : (vy - cell_y) / cell_height;
			if (u < 0.0f)
				u = 0.0f;
			if (u > 1.0f)
				u = 1.0f;
			if (v < 0.0f)
				v = 0.0f;
			if (v > 1.0f)
				v = 1.0f;

			// Store the binding data for fast runtime evaluation
			grid.vertex_bindings[i].control_indices[0] = idx00;
			grid.vertex_bindings[i].control_indices[1] = idx10;
			grid.vertex_bindings[i].control_indices[2] = idx01;
			grid.vertex_bindings[i].control_indices[3] = idx11;
			grid.vertex_bindings[i].u_weight = u;
			grid.vertex_bindings[i].v_weight = v;
		}
	}
}

void MeshPotatoNode::set_warp_control_point(int col, int row, Vector2 target_pos)
{
	// Move one control point in the warp grid.
	// Interaction: Move a specific control point in the warp grid
	if (core_warps == nullptr || warp_count == 0)
		return;

	if (warp_columns < 2 || warp_rows < 2)
		return;

	if (col < 0 || col >= warp_columns || row < 0 || row >= warp_rows)
		return;

	int idx = row * warp_columns + col;

	if (static_cast<uint32_t>(idx) >= core_warps[0].total_grid_points)
	{
		return;
	}

	if (core_warps[0].control_x == nullptr || core_warps[0].control_y == nullptr)
	{
		return;
	}

	core_warps[0].control_x[idx] = target_pos.x;
	core_warps[0].control_y[idx] = target_pos.y;
}

void MeshPotatoNode::update_warp_deformation()
{
	// Apply warp deformation and refresh the mesh.
	// Pipeline: Execute the warp deformation and update the visual mesh
	if (!godot_mesh.is_valid() || core_mesh.vertex_count == 0 || core_warps == nullptr || warp_count == 0)
	{
		return;
	}

	WarpGridPool &grid = core_warps[0];
	if (grid.vertex_bindings == nullptr || grid.total_bound_vertices != core_mesh.vertex_count)
	{
		return;
	}

	if (grid.control_x == nullptr || grid.control_y == nullptr || grid.total_grid_points == 0)
	{
		return;
	}

	// Resolve any parent-child warp hierarchy first
	resolve_warp_grid_hierarchy(core_warps, warp_count);

	// Apply the warp to the mesh
	evaluate_warp_grid_forward(&core_mesh, &core_warps[0]);

	// Push the updated vertex positions into the Godot mesh
	update_deformation();
}

void MeshPotatoNode::set_warp_control_point(int col, int row, Vector2 target_pos)
{
	// Move one control point in the warp grid.
	// Interaction: Move a specific control point in the warp grid
	if (core_warps == nullptr || warp_count == 0)
		return;

	int columns = 2;
	int idx = row * columns + col;

	if (idx < 0 || static_cast<uint32_t>(idx) >= core_warps[0].total_grid_points)
	{
		return;
	}

	core_warps[0].control_x[idx] = target_pos.x;
	core_warps[0].control_y[idx] = target_pos.y;
}

void MeshPotatoNode::update_warp_deformation()
{
	// Apply warp deformation and refresh the mesh.
	// Pipeline: Execute the warp deformation and update the visual mesh
	if (!godot_mesh.is_valid() || core_mesh.vertex_count == 0 || core_warps == nullptr || warp_count == 0)
	{
		return;
	}

	if (core_warps[0].vertex_bindings == nullptr || core_warps[0].total_bound_vertices != core_mesh.vertex_count)
	{
		return;
	}

	// Resolve any parent-child warp hierarchy first
	resolve_warp_grid_hierarchy(core_warps, warp_count);

	// Apply the warp to the mesh
	evaluate_warp_grid_forward(&core_mesh, &core_warps[0]);

	// Push the updated vertex positions into the Godot mesh
	update_deformation();
}
} //namespace godot