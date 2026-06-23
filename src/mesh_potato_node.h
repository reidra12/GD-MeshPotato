#pragma once

// 1. Include Godot's Types
#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/node2d.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>

// 2. Include your stripped, pure C++ math core
#include "core/deformers/warp_grid.h"
#include "core/morph.h"
#include "core/topology/delaunay.h"
#include "core/types.h"

namespace godot
{

class MeshPotatoNode : public Node2D
{
	GDCLASS(MeshPotatoNode, Node2D)

private:
	// We hold your raw C++ data types directly inside the Godot Node
	// topology data and static mesh
	std::vector<topology::Point2D> core_points;
	std::vector<topology::Triangle> core_triangles;

	//deformation
	MeshVertexPool core_mesh;
	ParameterMatrixSolver core_solver;
	KeyframeDeltaPool core_deltas;

	//gridpool that contains points information
	WarpGridPool *core_warps = nullptr;
	uint32_t warp_count = 0;
	int warp_columns = 0;
	int warp_rows = 0;
	float warp_cell_width = 0.0f;
	float warp_cell_height = 0.0f;
	Vector2 warp_offset = Vector2();

	// render cache
	PackedVector2Array godot_vertices;
	Ref<ArrayMesh> godot_mesh;

	// simple edit state for runtime interaction
	int selected_vertex_index = -1;
	int selected_warp_col = -1;
	int selected_warp_row = -1;

protected:
	// This tells Godot which functions to expose to GDScript
	static void _bind_methods();

public:
	/** Initialize internal data and set all pointers to safe defaults. */
	MeshPotatoNode();

	/** Clean up allocated deformation and warp grid resources. */
	~MeshPotatoNode();

	/** Generate a triangle mesh from a list of 2D points using Delaunay triangulation. */
	bool generate_topology(const PackedVector2Array &p_points);

	/** Retrieve generated triangle indices as a flat array of vertex indices. */
	PackedInt32Array get_triangles() const;

	/** Assign the Godot ArrayMesh resource to receive deformation updates. */
	void set_render_mesh(Ref<ArrayMesh> p_mesh);

	/** Push calculated vertex positions back into the Godot mesh surface. */
	void update_deformation();

	/** Update a single editor vertex position for the active keyframe. */
	void update_editor_vertex(int keyframe_idx, int vertex_idx, Vector2 editor_pos);

	/** Allocate and initialize the deformation engine buffers after topology generation. */
	void initialize_deformation_state();

	/** Create a warp grid over the mesh with the given dimensions and offset. */
	void initialize_warp_grid(int columns, int rows, float cell_width, float cell_height, Vector2 offset);

	/** Move one warp grid control point to the target position. */
	void set_warp_control_point(int col, int row, Vector2 target_pos);

	/** Select a mesh vertex for editing. */
	void select_vertex(int index);

	/** Move an existing mesh vertex to the target position. */
	void move_vertex(int index, Vector2 target_pos);

	/** Select a warp-grid handle for editing. */
	void select_warp_handle(int col, int row);

	/** Move a warp-grid handle to the target position. */
	void move_warp_handle(int col, int row, Vector2 target_pos);

	/** Evaluate warp deformation and update the visual mesh accordingly. */
	void update_warp_deformation();
};

} // namespace godot