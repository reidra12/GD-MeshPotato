#pragma once

// 1. Include Godot's Types
#include <godot_cpp/classes/node2d.hpp>
#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>


// 2. Include your stripped, pure C++ math core
#include "core/topology/delaunay.h"
#include "core/morph.h"
#include "core/deformers/warp_grid.h"
#include "core/types.h"


namespace godot {

    class MeshPotatoNode : public Node2D {
        GDCLASS(MeshPotatoNode, Node2D)

    private:
        // We hold your raw C++ data types directly inside the Godot Node
        // topolkogy data and static mesh
        std::vector<topology::Point2D> core_points;
        std::vector<topology::Triangle> core_triangles;

        //deformation
        MeshVertexPool core_mesh;
        ParameterMatrixSolver core_solver;
        KeyframeDeltaPool core_deltas;

        //gridpool that contains points information
        WarpGridPool* core_wraps= nullptr;
        uint32_t warp_count= 0;

        // render cache
        PackedVector2Array godot_vertices;
        Ref<ArrayMesh> godot_mesh;



    protected:
        // This tells Godot which functions to expose to GDScript
        static void _bind_methods();

    public:
        MeshPotatoNode();
        ~MeshPotatoNode();

        // The functions we will call from Godot's UI
        bool generate_topology(const PackedVector2Array& p_points);
        PackedInt32Array get_triangles() const;

        void set_render_mesh(Ref<ArrayMesh> p_mesh);

        void update_deformation();
        void update_editor_vertex(int keyframe_idx, int vertex_idx, Vector2 editor_pos);
        void initialize_deformation_state();
        //warp grid exposure
        void initialize_warp_grid(int columns, int rows, float cell_width, float cell_height, Vector2 offset);
        //control point
        void set_warp_control_point(int col, int row, Vector2 target_pos);
        void update_warp_deformation();

    };

} // namespace godot