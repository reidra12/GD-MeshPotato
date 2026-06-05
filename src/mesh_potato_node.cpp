#include "mesh_potato_node.h"
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

namespace godot {

    void MeshPotatoNode::_bind_methods() {
        // Expose our functions to GDScript
        ClassDB::bind_method(D_METHOD("generate_topology", "points"), &MeshPotatoNode::generate_topology);
        ClassDB::bind_method(D_METHOD("get_triangles"), &MeshPotatoNode::get_triangles);
    }

    MeshPotatoNode::MeshPotatoNode() {}
    MeshPotatoNode::~MeshPotatoNode() {}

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
        bool success = topology::triangulate_delaunay(core_points, core_triangles);
        
        if (!success) {
            UtilityFunctions::printerr("MeshPotato: Delaunay triangulation failed.");
        }
        
        return success;
    }

    PackedInt32Array MeshPotatoNode::get_triangles() const {
        PackedInt32Array result;
        
        // 1 Triangle = 3 Indices. So our flat Godot array needs to be 3x the size.
        result.resize(core_triangles.size() * 3);
        
        for (size_t i = 0; i < core_triangles.size(); i++) {
            // Unroll the Triangle object into the flat array
            // NOTE: Change .v0, .v1, .v2 to whatever variables your Triangle struct uses 
            // (e.g., it might be .a, .b, .c or .p1, .p2, .p3 depending on your delaunay.h)
            
            result[i * 3 + 0] = core_triangles[i].p0; 
            result[i * 3 + 1] = core_triangles[i].p1;
            result[i * 3 + 2] = core_triangles[i].p2;
        }
        
        return result;
    }

} // namespace godot