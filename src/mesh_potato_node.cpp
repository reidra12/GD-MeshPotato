#include "mesh_potato_node.h"
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>
#include "core/deformers/warp_grid.h"

namespace godot {

    void MeshPotatoNode::_bind_methods() {
        // Expose Bind Topology
        ClassDB::bind_method(D_METHOD("generate_topology", "points"), &MeshPotatoNode::generate_topology);
        ClassDB::bind_method(D_METHOD("get_triangles"), &MeshPotatoNode::get_triangles);

        //Expose Deformation
        ClassDB::bind_method(D_METHOD("set_render_mesh", "mesh"), &MeshPotatoNode::set_render_mesh);
        ClassDB::bind_method(D_METHOD("update_deformation"), &MeshPotatoNode::update_deformation);
        ClassDB::bind_method(D_METHOD("update_editor_vertex", "keyframe_idx", "vertex_idx", "editor_pos"), &MeshPotatoNode::update_editor_vertex);
        ClassDB::bind_method(D_METHOD("initialize_deformation_state"), &MeshPotatoNode::initialize_deformation_state);

        //expose wrap grid
        ClassDB::bind_method(D_METHOD("initialize_warp_grid", "columns", "rows", "cell_width", "cell_height", "offset"), &MeshPotatoNode::initialize_warp_grid);
        ClassDB::bind_method(D_METHOD("set_warp_control_point", "col", "row", "target_pos"), &MeshPotatoNode::set_warp_control_point);
        ClassDB::bind_method(D_METHOD("update_warp_deformation"), &MeshPotatoNode::update_warp_deformation);
    }
    

    MeshPotatoNode::MeshPotatoNode() {
        // initialize core structs to zero safely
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

        core_wraps = nullptr;
        warp_count = 0;
    }
    MeshPotatoNode::~MeshPotatoNode() {
        delete[] core_mesh.base_x;
        delete[] core_mesh.base_y;
        delete[] core_mesh.curr_x;
        delete[] core_mesh.curr_y;
        delete[] core_solver.global_keyframe_weights;
        delete[] core_deltas.delta_x;
        delete[] core_deltas.delta_y;

        if (core_wraps != nullptr) {
            for (uint32_t w = 0; w < warp_count; ++w) {
                delete[] core_wraps[w].control_x_base;
                delete[] core_wraps[w].control_y_base;
                delete[] core_wraps[w].control_x;
                delete[] core_wraps[w].control_y;
                delete[] core_wraps[w].vertex_bindings;
                free_warp_transformed_buffers(&core_wraps[w], 1);
            }
            delete[] core_wraps;
            core_wraps = nullptr;
            warp_count = 0;
        }
    }

    bool MeshPotatoNode::generate_topology(const PackedVector2Array& p_points) {
        // 1. Godot Error Handling (Prints a nice red error in the editor instead of crashing)
        ERR_FAIL_COND_V_MSG(p_points.size() < 3, false, "MeshPotato: Need at least 3 points for a mesh.");

        core_points.clear();
        
        // 2. TRANSLATION: Convert Godot's Vector2 into your topology::Point2D
        for (int i = 0; i < p_points.size(); i++) {
            Vector2 pt = p_points[i];
            core_points.push_back({pt.x, pt.y});
        }

        // 3. EXECUTION: Run your pure, Raylib-free C++ math!
        std::string error_message;
    bool success = topology::triangulate_delaunay(core_points, core_triangles, error_message);
        
        if (!success) {
            UtilityFunctions::printerr(String("MeshPotato: Delaunay triangulation failed: ") + String(error_message.c_str()));
        }
        
        return success;
    }

    PackedInt32Array MeshPotatoNode::get_triangles() const {
        PackedInt32Array result;
        
        // 1 Triangle = 3 Indices. So our flat Godot array needs to be 3x the size.
        result.resize(core_triangles.size() * 3);
        
        for (size_t i = 0; i < core_triangles.size(); i++) {
            // Unroll the Triangle object using Godot's safe .set() method
            result.set(i * 3 + 0, core_triangles[i].p0); 
            result.set(i * 3 + 1, core_triangles[i].p1);
            result.set(i * 3 + 2, core_triangles[i].p2);
        }
        
        return result;
    }

    void MeshPotatoNode::set_render_mesh(Ref<ArrayMesh> p_mesh) {
        godot_mesh = p_mesh;
    }

    void MeshPotatoNode::update_deformation() {
        if (!godot_mesh.is_valid() || core_mesh.vertex_count == 0) {
            return;
        }

        const int surface_index = 0;
        Array arrays = godot_mesh->surface_get_arrays(surface_index);
        PackedVector2Array vertices = arrays[Mesh::ARRAY_VERTEX];

        if (vertices.size() != int(core_mesh.vertex_count)) {
            return;
        }

        for (int i = 0; i < vertices.size(); ++i) {
            vertices.set(i, Vector2(core_mesh.curr_x[i], core_mesh.curr_y[i]));
        }

        arrays[Mesh::ARRAY_VERTEX] = vertices;
        godot_mesh->surface_remove(surface_index);
        godot_mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
    }

    void MeshPotatoNode::update_editor_vertex(int keyframe_idx, int vertex_idx, Vector2 editor_pos) {
        if (core_mesh.vertex_count == 0 || keyframe_idx != 0) {
            return;
        }

        if (vertex_idx < 0 || vertex_idx >= int(core_mesh.vertex_count)) {
            return;
        }

        if (core_deltas.delta_x == nullptr || core_deltas.delta_y == nullptr) {
            return;
        }

        core_deltas.delta_x[vertex_idx] = editor_pos.x - core_points[vertex_idx].x;
        core_deltas.delta_y[vertex_idx] = editor_pos.y - core_points[vertex_idx].y;
        core_mesh.curr_x[vertex_idx] = editor_pos.x;
        core_mesh.curr_y[vertex_idx] = editor_pos.y;
    }

    void MeshPotatoNode::initialize_deformation_state(){
        if (core_points.empty()) return;

        //set vertex count
        core_mesh.vertex_count = core_points.size();

        //allocate SoA memory
        core_mesh.base_x = new float[core_mesh.vertex_count];
        core_mesh.base_y = new float[core_mesh.vertex_count];
        core_mesh.curr_x = new float[core_mesh.vertex_count];
        core_mesh.curr_y = new float[core_mesh.vertex_count];

        for (size_t i = 0; i < core_points.size(); ++i){
            core_mesh.base_x[i] = core_points[i].x;
            core_mesh.base_y[i] = core_points[i].y;
            core_mesh.curr_x[i] = core_points[i].x;
            core_mesh.curr_y[i] = core_points[i].y;
        }

        //setup dummy keyframe
        core_solver.active_edit_keyframe = 1;
        core_solver.global_keyframe_weights = new float[1];
        core_solver.global_keyframe_weights[0] = 1.0f;

        core_deltas.vertex_count = core_mesh.vertex_count;
        core_deltas.delta_x = new float[core_deltas.vertex_count];
        core_deltas.delta_y = new float[core_deltas.vertex_count];

    }

    void MeshPotatoNode::initialize_warp_grid(int columns, int rows, float cell_width, float cell_height, Vector2 offset) {
    if (core_wraps != nullptr) {
        // Free any previously allocated warp grid data before replacing it.
        for (uint32_t w = 0; w < warp_count; ++w) {
            delete[] core_wraps[w].control_x_base;
            delete[] core_wraps[w].control_y_base;
            delete[] core_wraps[w].control_x;
            delete[] core_wraps[w].control_y;
            delete[] core_wraps[w].vertex_bindings;
            free_warp_transformed_buffers(&core_wraps[w], 1);
        }
        delete[] core_wraps;
        core_wraps = nullptr;
        warp_count = 0;
    }

    warp_count = 1;
    core_wraps = new WarpGridPool[warp_count];
    
    WarpGridPool& grid = core_wraps[0];
    grid.total_grid_points = columns * rows;
    grid.total_bound_vertices = 0;
    grid.parent_warp_index = -1;
    grid.control_point_bindings = nullptr;
    grid.vertex_bindings = nullptr;
    grid.transformed_control_x = nullptr;
    grid.transformed_control_y = nullptr;

    // Allocate raw memory for the handles
    grid.control_x_base = new float[grid.total_grid_points];
    grid.control_y_base = new float[grid.total_grid_points];
    grid.control_x = new float[grid.total_grid_points];
    grid.control_y = new float[grid.total_grid_points];

    // Initialize positions
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < columns; ++c) {
            int idx = r * columns + c;
            float px = offset.x + (c * cell_width);
            float py = offset.y + (r * cell_height);
            
            grid.control_x_base[idx] = px;
            grid.control_y_base[idx] = py;
            grid.control_x[idx] = px;
            grid.control_y[idx] = py;
        }
    }

    // If deformation state is already initialized, bind mesh vertices into the grid.
    if (core_mesh.vertex_count > 0) {
        grid.total_bound_vertices = core_mesh.vertex_count;
        grid.vertex_bindings = new WarpGridVertexBinding[grid.total_bound_vertices];

        for (uint32_t i = 0; i < grid.total_bound_vertices; ++i) {
            float vx = core_mesh.base_x[i];
            float vy = core_mesh.base_y[i];

            int local_col = 0;
            int local_row = 0;
            if (columns > 1) {
                local_col = int((vx - offset.x) / cell_width);
                if (local_col < 0) local_col = 0;
                if (local_col >= columns - 1) local_col = columns - 2;
            }
            if (rows > 1) {
                local_row = int((vy - offset.y) / cell_height);
                if (local_row < 0) local_row = 0;
                if (local_row >= rows - 1) local_row = rows - 2;
            }

            int idx00 = local_row * columns + local_col;
            int idx10 = idx00 + 1;
            int idx01 = idx00 + columns;
            int idx11 = idx01 + 1;

            float cell_x = offset.x + local_col * cell_width;
            float cell_y = offset.y + local_row * cell_height;
            float u = (cell_width == 0.0f) ? 0.0f : (vx - cell_x) / cell_width;
            float v = (cell_height == 0.0f) ? 0.0f : (vy - cell_y) / cell_height;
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
    }

    void MeshPotatoNode::set_warp_control_point(int col, int row, Vector2 target_pos) {
    if (core_wraps == nullptr || warp_count == 0) return;
    
    int columns = 2;
    int idx = row * columns + col;

    if (idx < 0 || static_cast<uint32_t>(idx) >= core_wraps[0].total_grid_points) {
        return;
    }
    
    core_wraps[0].control_x[idx] = target_pos.x;
    core_wraps[0].control_y[idx] = target_pos.y;
    }

    void MeshPotatoNode::update_warp_deformation() {
    if (!godot_mesh.is_valid() || core_mesh.vertex_count == 0 || core_wraps == nullptr || warp_count == 0) {
        return;
    }

    if (core_wraps[0].vertex_bindings == nullptr || core_wraps[0].total_bound_vertices != core_mesh.vertex_count) {
        return;
    }

    // Resolve any parent-child warp hierarchy first
    resolve_warp_grid_hierarchy(core_wraps, warp_count);

    // Apply the warp to the mesh
    evaluate_warp_grid_forward(&core_mesh, &core_wraps[0]);

    // Push the updated vertex positions into the Godot mesh
    update_deformation();
    }
}//namespace godot