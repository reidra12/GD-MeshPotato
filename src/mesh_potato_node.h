#pragma once

// 1. Include Godot's Types
#include <godot_cpp/classes/node2d.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>

// 2. Include your stripped, pure C++ math core
#include "core/topology/delaunay.h"
namespace godot {

    class MeshPotatoNode : public Node2D {
        GDCLASS(MeshPotatoNode, Node2D)

    private:
        // We hold your raw C++ data types directly inside the Godot Node
        std::vector<topology::Point2D> core_points;
        std::vector<topology::Triangle> core_triangles;


    protected:
        // This tells Godot which functions to expose to GDScript
        static void _bind_methods();

    public:
        MeshPotatoNode();
        ~MeshPotatoNode();

        // The functions we will call from Godot's UI
        bool generate_topology(const PackedVector2Array& p_points);
        PackedInt32Array get_triangles() const;
    };

} // namespace godot