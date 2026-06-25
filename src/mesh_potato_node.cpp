// Implementation details are documented in the header.

#include "mesh_potato_node.h"
#include <cstring>
#include "core/deformers/warp_grid.h"
#include "core/interpolator.h"
#include "core/morph.h"
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

namespace godot
{

static void cleanup_warp_grid(WarpGridPool &grid)
{
    // Break aliasing before cleanup so we never free the same storage twice.
    if (grid.transformed_control_x != nullptr &&
        (grid.transformed_control_x == grid.control_x ||
         grid.transformed_control_x == grid.control_x_base))
    {
        grid.transformed_control_x = nullptr;
    }

    if (grid.transformed_control_y != nullptr &&
        (grid.transformed_control_y == grid.control_y ||
         grid.transformed_control_y == grid.control_y_base))
    {
        grid.transformed_control_y = nullptr;
    }

    free_warp_transformed_buffers(&grid, 1);

    // Only delete the raw arrays that are owned by this warp grid.
    // The active pointers may alias the base arrays, so prevent double free.
    float *control_x_base = grid.control_x_base;
    float *control_y_base = grid.control_y_base;
    float *control_x = grid.control_x;
    float *control_y = grid.control_y;

    grid.control_x_base = nullptr;
    grid.control_y_base = nullptr;
    grid.control_x = nullptr;
    grid.control_y = nullptr;
    grid.transformed_control_x = nullptr;
    grid.transformed_control_y = nullptr;

    if (control_x_base != nullptr && control_x_base != control_x)
    {
        delete[] control_x_base;
    }

    if (control_y_base != nullptr && control_y_base != control_y)
    {
        delete[] control_y_base;
    }

    if (control_x != nullptr && control_x != control_x_base)
    {
        delete[] control_x;
    }

    if (control_y != nullptr && control_y != control_y_base)
    {
        delete[] control_y;
    }

    delete[] grid.control_point_bindings;
    grid.control_point_bindings = nullptr;

    delete[] grid.vertex_bindings;
    grid.vertex_bindings = nullptr;

    grid.transformed_control_storage_x.clear();
    grid.transformed_control_storage_y.clear();
    grid.total_grid_points = 0;
    grid.total_bound_vertices = 0;
}

void MeshPotatoNode::_bind_methods()
{
    // Expose Topology Generation
    ClassDB::bind_method(D_METHOD("generate_topology", "points"), &MeshPotatoNode::generate_topology);
    ClassDB::bind_method(D_METHOD("set_topology_points", "points"), &MeshPotatoNode::set_topology_points);
    ClassDB::bind_method(D_METHOD("insert_vertex", "index", "point"), &MeshPotatoNode::insert_vertex);
    ClassDB::bind_method(D_METHOD("remove_vertex", "index"), &MeshPotatoNode::remove_vertex);
    ClassDB::bind_method(D_METHOD("rebuild_topology"), &MeshPotatoNode::rebuild_topology);
    ClassDB::bind_method(D_METHOD("get_triangles"), &MeshPotatoNode::get_triangles);

    // Expose Deformation API
    ClassDB::bind_method(D_METHOD("set_render_mesh", "mesh"), &MeshPotatoNode::set_render_mesh);
    ClassDB::bind_method(D_METHOD("update_deformation"), &MeshPotatoNode::update_deformation);
    ClassDB::bind_method(D_METHOD("update_editor_vertex", "keyframe_idx", "vertex_idx", "editor_pos"), &MeshPotatoNode::update_editor_vertex);
    ClassDB::bind_method(D_METHOD("initialize_deformation_state"), &MeshPotatoNode::initialize_deformation_state);
    ClassDB::bind_method(D_METHOD("initialize_morph_state"), &MeshPotatoNode::initialize_morph_state);
    ClassDB::bind_method(D_METHOD("update_morph_deformation", "input_value"), &MeshPotatoNode::update_morph_deformation);
    ClassDB::bind_method(D_METHOD("set_keyframe_vertex_delta", "keyframe_idx", "vertex_idx", "delta"), &MeshPotatoNode::set_keyframe_vertex_delta);
    ClassDB::bind_method(D_METHOD("get_keyframe_vertex_delta", "keyframe_idx", "vertex_idx"), &MeshPotatoNode::get_keyframe_vertex_delta);

    // Expose Bone Rig API
    ClassDB::bind_method(D_METHOD("initialize_bone_rig"), &MeshPotatoNode::initialize_bone_rig);
    ClassDB::bind_method(D_METHOD("add_bone", "parent_bone_index", "position", "rotation", "scale"), &MeshPotatoNode::add_bone);
    ClassDB::bind_method(D_METHOD("set_bone_transform", "bone_idx", "position", "rotation", "scale"), &MeshPotatoNode::set_bone_transform);
    ClassDB::bind_method(D_METHOD("set_vertex_bone_weight", "vertex_idx", "bone_idx", "weight"), &MeshPotatoNode::set_vertex_bone_weight);
    ClassDB::bind_method(D_METHOD("clear_bone_weights", "vertex_idx"), &MeshPotatoNode::clear_bone_weights);
    ClassDB::bind_method(D_METHOD("apply_bone_skinning"), &MeshPotatoNode::apply_bone_skinning);

    // Expose Warp Grid API
    ClassDB::bind_method(D_METHOD("initialize_warp_grid", "columns", "rows", "cell_width", "cell_height", "offset"), &MeshPotatoNode::initialize_warp_grid);
    ClassDB::bind_method(D_METHOD("set_warp_control_point", "col", "row", "target_pos"), &MeshPotatoNode::set_warp_control_point);
    ClassDB::bind_method(D_METHOD("select_vertex", "index"), &MeshPotatoNode::select_vertex);
    ClassDB::bind_method(D_METHOD("move_vertex", "index", "target_pos"), &MeshPotatoNode::move_vertex);
    ClassDB::bind_method(D_METHOD("select_warp_handle", "col", "row"), &MeshPotatoNode::select_warp_handle);
    ClassDB::bind_method(D_METHOD("move_warp_handle", "col", "row", "target_pos"), &MeshPotatoNode::move_warp_handle);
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
    selected_vertex_index = -1;
    selected_warp_col = -1;
    selected_warp_row = -1;
}
MeshPotatoNode::~MeshPotatoNode()
{
    delete[] core_mesh.base_x;
    core_mesh.base_x = nullptr;

    delete[] core_mesh.base_y;
    core_mesh.base_y = nullptr;

    delete[] core_mesh.curr_x;
    core_mesh.curr_x = nullptr;

    delete[] core_mesh.curr_y;
    core_mesh.curr_y = nullptr;

    delete[] core_solver.global_keyframe_weights;
    core_solver.global_keyframe_weights = nullptr;

    delete[] core_deltas.delta_x;
    core_deltas.delta_x = nullptr;

    delete[] core_deltas.delta_y;
    core_deltas.delta_y = nullptr;
    if (core_warps != nullptr)
    {
        for (uint32_t w = 0; w < warp_count; ++w)
        {
            cleanup_warp_grid(core_warps[w]);
        }
    
        delete[] core_warps;
        core_warps = nullptr;
        warp_count = 0;
    }
}

bool MeshPotatoNode::generate_topology(const PackedVector2Array &p_points)
{
    ERR_FAIL_COND_V_MSG(p_points.size() < 3, false, "MeshPotato: Need at least 3 points for a mesh.");

    core_points.clear();
    for (int i = 0; i < p_points.size(); i++)
    {
        Vector2 pt = p_points[i];
        core_points.push_back({ pt.x, pt.y });
    }

    std::string error_message;
    bool success = topology::triangulate_delaunay(core_points, core_triangles, error_message);

    if (!success)
    {
        UtilityFunctions::printerr(String("MeshPotato: Delaunay triangulation failed: ") + String(error_message.c_str()));
    }

    return success;
}

bool MeshPotatoNode::set_topology_points(const PackedVector2Array &p_points)
{
    bool success = generate_topology(p_points);
    if (!success)
    {
        return false;
    }

    initialize_deformation_state();
    rebuild_render_mesh();
    rebind_warp_grid_vertices();
    update_deformation();

    selected_vertex_index = -1;
    selected_warp_col = -1;
    selected_warp_row = -1;
    return true;
}

bool MeshPotatoNode::insert_vertex(int index, Vector2 point)
{
    if (core_points.empty())
    {
        PackedVector2Array points;
        points.append(point + Vector2(-20.0f, -20.0f));
        points.append(point + Vector2(20.0f, -20.0f));
        points.append(point + Vector2(0.0f, 25.0f));
        return set_topology_points(points);
    }

    int insert_index = index;
    if (insert_index < 0 || insert_index > int(core_points.size()))
    {
        insert_index = int(core_points.size());
    }

    core_points.insert(core_points.begin() + insert_index, {point.x, point.y});
    PackedVector2Array points;
    points.resize(int(core_points.size()));
    for (size_t i = 0; i < core_points.size(); ++i)
    {
        points.set(int(i), Vector2(core_points[i].x, core_points[i].y));
    }

    return set_topology_points(points);
}

bool MeshPotatoNode::remove_vertex(int index)
{
    if (index < 0 || index >= int(core_points.size()) || int(core_points.size()) <= 3)
    {
        return false;
    }

    core_points.erase(core_points.begin() + index);
    PackedVector2Array points;
    points.resize(int(core_points.size()));
    for (size_t i = 0; i < core_points.size(); ++i)
    {
        points.set(int(i), Vector2(core_points[i].x, core_points[i].y));
    }

    return set_topology_points(points);
}

void MeshPotatoNode::rebuild_topology()
{
    if (core_points.empty())
    {
        return;
    }

    PackedVector2Array points;
    points.resize(int(core_points.size()));
    for (size_t i = 0; i < core_points.size(); ++i)
    {
        points.set(int(i), Vector2(core_points[i].x, core_points[i].y));
    }

    set_topology_points(points);
}

void MeshPotatoNode::rebuild_render_mesh()
{
    if (!godot_mesh.is_valid())
    {
        return;
    }

    Array arrays;
    arrays.resize(Mesh::ARRAY_MAX);

    PackedVector2Array vertices;
    vertices.resize(int(core_points.size()));
    for (size_t i = 0; i < core_points.size(); ++i)
    {
        float x = (core_mesh.vertex_count > 0 && core_mesh.curr_x != nullptr && i < core_mesh.vertex_count)
            ? core_mesh.curr_x[i]
            : core_points[i].x;
        float y = (core_mesh.vertex_count > 0 && core_mesh.curr_y != nullptr && i < core_mesh.vertex_count)
            ? core_mesh.curr_y[i]
            : core_points[i].y;
        vertices.set(int(i), Vector2(x, y));
    }

    PackedInt32Array indices = get_triangles();
    PackedVector2Array uvs;
    uvs.resize(int(core_points.size()));
    for (size_t i = 0; i < core_points.size(); ++i)
    {
        const float u = core_points.empty() ? 0.0f : (core_points[i].x / 200.0f);
        const float v = core_points.empty() ? 0.0f : (core_points[i].y / 200.0f);
        uvs.set(int(i), Vector2(u, v));
    }

    arrays[Mesh::ARRAY_VERTEX] = vertices;
    arrays[Mesh::ARRAY_INDEX] = indices;
    arrays[Mesh::ARRAY_TEX_UV] = uvs;

    if (godot_mesh->get_surface_count() > 0)
    {
        godot_mesh->surface_remove(0);
    }

    godot_mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
}

void MeshPotatoNode::rebind_warp_grid_vertices()
{
    if (core_warps == nullptr || warp_count == 0)
    {
        return;
    }

    if (warp_columns < 2 || warp_rows < 2 || warp_cell_width <= 0.0f || warp_cell_height <= 0.0f)
    {
        return;
    }

    WarpGridPool &grid = core_warps[0];
    delete[] grid.vertex_bindings;
    grid.vertex_bindings = nullptr;
    grid.total_bound_vertices = 0;

    if (core_mesh.vertex_count == 0 || core_mesh.base_x == nullptr || core_mesh.base_y == nullptr)
    {
        return;
    }

    grid.total_bound_vertices = core_mesh.vertex_count;
    grid.vertex_bindings = new WarpGridVertexBinding[grid.total_bound_vertices]();

    for (uint32_t i = 0; i < grid.total_bound_vertices; ++i)
    {
        float vx = core_mesh.base_x[i];
        float vy = core_mesh.base_y[i];

        int local_col = 0;
        int local_row = 0;
        if (warp_columns > 1)
        {
            local_col = int((vx - warp_offset.x) / warp_cell_width);
            if (local_col < 0) local_col = 0;
            if (local_col >= warp_columns - 1) local_col = warp_columns - 2;
        }
        if (warp_rows > 1)
        {
            local_row = int((vy - warp_offset.y) / warp_cell_height);
            if (local_row < 0) local_row = 0;
            if (local_row >= warp_rows - 1) local_row = warp_rows - 2;
        }

        int idx00 = local_row * warp_columns + local_col;
        int idx10 = idx00 + 1;
        int idx01 = idx00 + warp_columns;
        int idx11 = idx01 + 1;

        float cell_x = warp_offset.x + local_col * warp_cell_width;
        float cell_y = warp_offset.y + local_row * warp_cell_height;
        float u = (warp_cell_width == 0.0f) ? 0.0f : (vx - cell_x) / warp_cell_width;
        float v = (warp_cell_height == 0.0f) ? 0.0f : (vy - cell_y) / warp_cell_height;
        if (u < 0.0f) u = 0.0f;
        if (u > 1.0f) u = 1.0f;
        if (v < 0.0f) v = 0.0f;
        if (v > 1.0f) v = 1.0f;

        grid.vertex_bindings[i].control_indices[0] = idx00;
        grid.vertex_bindings[i].control_indices[1] = idx10;
        grid.vertex_bindings[i].control_indices[2] = idx01;
        grid.vertex_bindings[i].control_indices[3] = idx11;
        grid.vertex_bindings[i].u_weight = u;
        grid.vertex_bindings[i].v_weight = v;
    }
}

PackedInt32Array MeshPotatoNode::get_triangles() const
{
    PackedInt32Array result;
    result.resize(core_triangles.size() * 3);

    for (size_t i = 0; i < core_triangles.size(); i++)
    {
        result.set(i * 3 + 0, core_triangles[i].p0);
        result.set(i * 3 + 1, core_triangles[i].p1);
        result.set(i * 3 + 2, core_triangles[i].p2);
    }

    return result;
}

void MeshPotatoNode::set_render_mesh(Ref<ArrayMesh> p_mesh)
{
    godot_mesh = p_mesh;
}

void MeshPotatoNode::update_deformation()
{
	// Push calculated vertex positions back into the Godot mesh.
	// Safety: Verify mesh validity and vertex count consistency
	if (!godot_mesh.is_valid() || core_mesh.vertex_count == 0)
	{
		return;
	}

	// Retrieve current mesh surface arrays
	if (godot_mesh->get_surface_count() == 0)
	{
		return;
	}

	const int surface_index = 0;
	Array arrays = godot_mesh->surface_get_arrays(surface_index);
	PackedVector2Array godot_vertices = arrays[Mesh::ARRAY_VERTEX];

	// Validate vertex array size matches deformation data
	if (godot_vertices.size() != int(core_mesh.vertex_count))
	{
		UtilityFunctions::printerr(String("MeshPotato: Vertex mismatch. Mesh has ") +
								  String::num(godot_vertices.size()) +
								  String(" but deformer has ") +
								  String::num(core_mesh.vertex_count));
		return;
	}

	// Validate deformation buffers exist
	if (core_mesh.curr_x == nullptr || core_mesh.curr_y == nullptr)
	{
		return;
	}

	// Update vertex array with deformed positions
	for (uint32_t i = 0; i < core_mesh.vertex_count; ++i)
	{
		godot_vertices.set(i, Vector2(core_mesh.curr_x[i], core_mesh.curr_y[i]));
	}

	// Re-upload modified vertex data to the mesh surface
	arrays[Mesh::ARRAY_VERTEX] = godot_vertices;
	godot_mesh->surface_remove(surface_index);
	godot_mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
}

void MeshPotatoNode::update_editor_vertex(int keyframe_idx, int vertex_idx, Vector2 editor_pos)
{
    if (core_mesh.vertex_count == 0 || keyframe_idx != 0) return;
    if (vertex_idx < 0 || vertex_idx >= int(core_mesh.vertex_count)) return;
    if (core_deltas.delta_x == nullptr || core_deltas.delta_y == nullptr) return;

    core_deltas.delta_x[vertex_idx] = editor_pos.x - core_points[vertex_idx].x;
    core_deltas.delta_y[vertex_idx] = editor_pos.y - core_points[vertex_idx].y;
    core_mesh.curr_x[vertex_idx] = editor_pos.x;
    core_mesh.curr_y[vertex_idx] = editor_pos.y;
}

void MeshPotatoNode::initialize_deformation_state()
{
	if (core_points.empty()) return;

	// Clean up old allocations before reallocating
	delete[] core_mesh.base_x;
    core_mesh.base_x = nullptr;

    delete[] core_mesh.base_y;
    core_mesh.base_y = nullptr;

    delete[] core_mesh.curr_x;
    core_mesh.curr_x = nullptr;

    delete[] core_mesh.curr_y;
    core_mesh.curr_y = nullptr;

    delete[] core_solver.global_keyframe_weights;
    core_solver.global_keyframe_weights = nullptr;

    delete[] core_deltas.delta_x;
    core_deltas.delta_x = nullptr;

    delete[] core_deltas.delta_y;

    core_deltas.delta_y = nullptr;
	core_mesh.vertex_count = core_points.size();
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

    core_solver.total_keyframes = 1;
    core_solver.active_edit_keyframe = 0;
    core_solver.global_keyframe_weights = new float[1];
    core_solver.global_keyframe_weights[0] = 1.0f;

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

void MeshPotatoNode::initialize_morph_state()
{
    if (core_mesh.vertex_count == 0)
    {
        return;
    }

    core_solver.total_parameters = 1;
    core_solver.total_keyframes = 1;
    core_solver.active_edit_keyframe = 0;
    core_solver.global_keyframe_coordinates = new float[1];
    core_solver.global_keyframe_coordinates[0] = 0.0f;
    core_solver.global_keyframe_weights = new float[1];
    core_solver.global_keyframe_weights[0] = 1.0f;

    core_deltas.total_keyframes = 1;
    core_deltas.vertex_count = core_mesh.vertex_count;
    delete[] core_deltas.delta_x;
    delete[] core_deltas.delta_y;
    core_deltas.delta_x = new float[core_deltas.vertex_count];
    core_deltas.delta_y = new float[core_deltas.vertex_count];
    for (uint32_t i = 0; i < core_deltas.vertex_count; ++i)
    {
        core_deltas.delta_x[i] = 0.0f;
        core_deltas.delta_y[i] = 0.0f;
    }
}

void MeshPotatoNode::update_morph_deformation(float input_value)
{
    if (core_mesh.vertex_count == 0 || core_solver.global_keyframe_weights == nullptr || core_deltas.delta_x == nullptr || core_deltas.delta_y == nullptr)
    {
        return;
    }

    ParameterConfig config{};
    config.min_value = 0.0f;
    config.max_value = 1.0f;
    config.keyframe_count = 1;
    config.secondary_keyframe_count = 0;
    config.global_weight_offset = 0;
    config.coordinate_values_offset = 0;
    config.coordinate_values_offset_y = 0;
    config.input_values_offset = 0;
    config.parameter_dim = 1;

    float values[1] = { input_value };
    solve_1d_parameters(&core_solver, &config, values);
    reset_mesh_to_base(&core_mesh);
    apply_morph_deltas(&core_mesh, &core_solver, &core_deltas);
    update_deformation();
}

void MeshPotatoNode::set_keyframe_vertex_delta(int keyframe_idx, int vertex_idx, Vector2 delta)
{
    if (core_deltas.delta_x == nullptr || core_deltas.delta_y == nullptr || keyframe_idx != 0 || vertex_idx < 0 || vertex_idx >= int(core_mesh.vertex_count))
    {
        return;
    }

    const uint32_t offset = static_cast<uint32_t>(vertex_idx);
    core_deltas.delta_x[offset] = delta.x;
    core_deltas.delta_y[offset] = delta.y;
    update_morph_deformation(0.0f);
}

Vector2 MeshPotatoNode::get_keyframe_vertex_delta(int keyframe_idx, int vertex_idx) const
{
    if (core_deltas.delta_x == nullptr || core_deltas.delta_y == nullptr || keyframe_idx != 0 || vertex_idx < 0 || vertex_idx >= int(core_mesh.vertex_count))
    {
        return Vector2();
    }

    return Vector2(core_deltas.delta_x[vertex_idx], core_deltas.delta_y[vertex_idx]);
}

void MeshPotatoNode::initialize_bone_rig()
{
    bone_transforms.clear();
    vertex_bone_weights.clear();
    bone_rig_enabled = false;

    if (core_points.empty())
    {
        return;
    }

    bone_transforms.push_back({ -1, 0.0f, 0.0f, 0.0f, 1.0f });
    vertex_bone_weights.resize(core_points.size(), std::vector<BoneWeight>(1));
    for (size_t i = 0; i < vertex_bone_weights.size(); ++i)
    {
        vertex_bone_weights[i][0] = { 0, 1.0f };
    }
    bone_rig_enabled = true;
}

int MeshPotatoNode::add_bone(int parent_bone_index, Vector2 position, float rotation, float scale)
{
    const int parent_index = parent_bone_index < 0 ? -1 : parent_bone_index;
    bone_transforms.push_back({ parent_index, position.x, position.y, rotation, scale });
    return int(bone_transforms.size() - 1);
}

void MeshPotatoNode::set_bone_transform(int bone_idx, Vector2 position, float rotation, float scale)
{
    if (bone_idx < 0 || bone_idx >= int(bone_transforms.size()))
    {
        return;
    }

    bone_transforms[bone_idx].position_x = position.x;
    bone_transforms[bone_idx].position_y = position.y;
    bone_transforms[bone_idx].rotation = rotation;
    bone_transforms[bone_idx].scale = scale;
    apply_bone_skinning();
}

void MeshPotatoNode::set_vertex_bone_weight(int vertex_idx, int bone_idx, float weight)
{
    if (vertex_idx < 0 || vertex_idx >= int(vertex_bone_weights.size()) || bone_idx < 0 || bone_idx >= int(bone_transforms.size()))
    {
        return;
    }

    vertex_bone_weights[vertex_idx].clear();
    vertex_bone_weights[vertex_idx].push_back({ bone_idx, weight });
    apply_bone_skinning();
}

void MeshPotatoNode::clear_bone_weights(int vertex_idx)
{
    if (vertex_idx < 0 || vertex_idx >= int(vertex_bone_weights.size()))
    {
        return;
    }

    vertex_bone_weights[vertex_idx].clear();
    vertex_bone_weights[vertex_idx].push_back({ 0, 1.0f });
    apply_bone_skinning();
}

void MeshPotatoNode::apply_bone_skinning()
{
    if (!bone_rig_enabled || core_mesh.vertex_count == 0 || core_mesh.base_x == nullptr || core_mesh.base_y == nullptr || core_mesh.curr_x == nullptr || core_mesh.curr_y == nullptr)
    {
        return;
    }

    for (uint32_t i = 0; i < core_mesh.vertex_count; ++i)
    {
        Vector2 result = Vector2(core_mesh.base_x[i], core_mesh.base_y[i]);
        float total_weight = 0.0f;
        for (const BoneWeight &weight : vertex_bone_weights[i])
        {
            if (weight.bone_index < 0 || weight.bone_index >= int(bone_transforms.size()))
            {
                continue;
            }

            const BoneTransform &bone = bone_transforms[weight.bone_index];
            const float cos_a = std::cos(bone.rotation);
            const float sin_a = std::sin(bone.rotation);
            Vector2 local = Vector2(result.x - bone.position_x, result.y - bone.position_y);
            Vector2 rotated = Vector2(local.x * cos_a - local.y * sin_a, local.x * sin_a + local.y * cos_a);
            Vector2 scaled = Vector2(rotated.x * bone.scale, rotated.y * bone.scale);
            result += scaled * weight.weight;
            total_weight += weight.weight;
        }

        if (total_weight > 0.0f)
        {
            result = Vector2(core_mesh.base_x[i], core_mesh.base_y[i]) + (result - Vector2(core_mesh.base_x[i], core_mesh.base_y[i])) * (1.0f / total_weight);
        }

        core_mesh.curr_x[i] = result.x;
        core_mesh.curr_y[i] = result.y;
    }

    update_deformation();
}

void MeshPotatoNode::initialize_warp_grid(int columns, int rows, float cell_width, float cell_height, Vector2 offset)
{
    if (columns < 2 || rows < 2 || cell_width <= 0.0f || cell_height <= 0.0f) return;

    if (core_warps != nullptr)
    {
        for (uint32_t w = 0; w < warp_count; ++w)
        {
            cleanup_warp_grid(core_warps[w]);
        }

        delete[] core_warps;
        core_warps = nullptr;
        warp_count = 0;
    }

    warp_columns = columns;
    warp_rows = rows;
    warp_cell_width = cell_width;
    warp_cell_height = cell_height;
    warp_offset = offset;

    warp_count = 1;
    core_warps = new WarpGridPool[warp_count]();

    WarpGridPool &grid = core_warps[0];
    
    grid.total_grid_points = columns * rows;
    grid.total_bound_vertices = 0;
    grid.parent_warp_index = -1;

    grid.control_x_base = new float[grid.total_grid_points];
    grid.control_y_base = new float[grid.total_grid_points];
    grid.control_x = new float[grid.total_grid_points];
    grid.control_y = new float[grid.total_grid_points];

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

    rebind_warp_grid_vertices();
}

void MeshPotatoNode::set_warp_control_point(int col, int row, Vector2 target_pos)
{
	// Move one control point in the warp grid.
	if (core_warps == nullptr || warp_count == 0)
		return;

	if (warp_columns < 2 || warp_rows < 2)
		return;

	if (col < 0 || col >= warp_columns || row < 0 || row >= warp_rows)
		return;

	int idx = row * warp_columns + col;

	if (static_cast<uint32_t>(idx) >= core_warps[0].total_grid_points)
		return;

	if (core_warps[0].control_x == nullptr || core_warps[0].control_y == nullptr)
		return;

	core_warps[0].control_x[idx] = target_pos.x;
	core_warps[0].control_y[idx] = target_pos.y;
	core_warps[0].control_x_base[idx] = target_pos.x;
	core_warps[0].control_y_base[idx] = target_pos.y;
}

void MeshPotatoNode::select_vertex(int index)
{
    selected_vertex_index = index;
    selected_warp_col = -1;
    selected_warp_row = -1;
}

void MeshPotatoNode::move_vertex(int index, Vector2 target_pos)
{
    if (core_mesh.vertex_count == 0 || index < 0 || index >= int(core_mesh.vertex_count))
        return;

    update_editor_vertex(0, index, target_pos);
    update_deformation();
}

void MeshPotatoNode::select_warp_handle(int col, int row)
{
    selected_vertex_index = -1;
    selected_warp_col = col;
    selected_warp_row = row;
}

void MeshPotatoNode::move_warp_handle(int col, int row, Vector2 target_pos)
{
    if (core_warps == nullptr || warp_count == 0)
        return;

    set_warp_control_point(col, row, target_pos);
    update_warp_deformation();
}

void MeshPotatoNode::update_warp_deformation()
{
	// Apply warp deformation and refresh the mesh.
	// Pipeline: Execute the warp deformation and update the visual mesh
	if (!godot_mesh.is_valid() || core_mesh.vertex_count == 0)
	{
		return;
	}
	// FALLBACK: If warp grid is not initialized, still update mesh from current positions
	if (core_warps == nullptr || warp_count == 0)
	{
		UtilityFunctions::print_verbose(String("MeshPotato: Warp grid not initialized, updating mesh from current deformation state"));
		update_deformation();
		return;
	}
	WarpGridPool &grid = core_warps[0];
	// FALLBACK: If vertex bindings are missing, rebind them before evaluating the warp.
	if (grid.vertex_bindings == nullptr || grid.total_bound_vertices != core_mesh.vertex_count)
	{
		UtilityFunctions::print_verbose(String("MeshPotato: Warp vertex bindings missing or mismatched. Rebinding before evaluation."));
		rebind_warp_grid_vertices();
		if (grid.vertex_bindings == nullptr || grid.total_bound_vertices != core_mesh.vertex_count)
		{
			update_deformation();
			return;
		}
	}
	if (grid.control_x == nullptr || grid.control_y == nullptr || grid.total_grid_points == 0)
	{
		UtilityFunctions::printerr(String("MeshPotato: Warp control points corrupted."));
		return;
	}
	// Resolve any parent-child warp hierarchy first
	resolve_warp_grid_hierarchy(core_warps, warp_count);
	// Apply the warp to the mesh
	evaluate_warp_grid_forward(&core_mesh, &core_warps[0]);
	// Push the updated vertex positions into the Godot mesh
	update_deformation();
}
} // namespace godot