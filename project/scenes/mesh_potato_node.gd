extends MeshPotatoNode

@onready var mesh_instance = $MeshInstance2D
var topology_points = PackedVector2Array()
var triangle_indices = PackedInt32Array()
var test_vertex_index = 1 # The vertex we will wiggle
var texture = preload("res://c++.png")
func _ready():
	# 1. Provide some dummy points (A square with a point in the middle)
# Expand the square to match the 480x480 image size
	topology_points = PackedVector2Array([
		Vector2(0, 0), Vector2(480, 0), 
		Vector2(240, 240), # NEW Center point (Index 2)
		Vector2(0, 480), Vector2(480, 480) 
	])
	
	var uvs = PackedVector2Array()
	var tex_size = Vector2(480, 480)
	
	for point in topology_points:
		uvs.append(Vector2(point.x/tex_size.x, point.y/tex_size.y))
	
	# 2. Run Phase 0 (C++ Delaunay Triangulation)
	generate_topology(topology_points)

	# 3. Build the Godot ArrayMesh visually
	var arr_mesh = ArrayMesh.new()
	var arrays = []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = topology_points
	arrays[Mesh.ARRAY_TEX_UV] = uvs
	arrays[Mesh.ARRAY_INDEX] = get_triangles()
	# Ensure you are filling the UV array!
	
	arr_mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	mesh_instance.mesh = arr_mesh

	triangle_indices = get_triangles()

	var mat = CanvasItemMaterial.new()
	mesh_instance.material = mat
	
	mesh_instance.texture = texture

# 4. Run Phase 1 (Initialize C++ Memory & Link to Rendering)
	initialize_deformation_state()
	set_render_mesh(arr_mesh)
	
	# --- NEW: INITIALIZE THE WARP GRID ---
	# Create a 2x2 control grid over our 480x480 image
	# Columns, Rows, Cell Width, Cell Height, Offset
	initialize_warp_grid(2, 2, 480.0, 480.0, Vector2(0, 0))
	
	# Force the node to redraw the 2D wireframe overlay
	queue_redraw()


func _draw():
	if topology_points.is_empty() or triangle_indices.is_empty():
		return

	var edge_color = Color(1, 0, 0, 1)
	var point_color = Color(1, 1, 0, 1)

	for i in range(0, triangle_indices.size(), 3):
		var a = triangle_indices[i]
		var b = triangle_indices[i + 1]
		var c = triangle_indices[i + 2]
		if a >= 0 and b >= 0 and c >= 0 and a < topology_points.size() and b < topology_points.size() and c < topology_points.size():
			draw_line(topology_points[a], topology_points[b], edge_color, 2.0)
			draw_line(topology_points[b], topology_points[c], edge_color, 2.0)
			draw_line(topology_points[c], topology_points[a], edge_color, 2.0)

	for point in topology_points:
		draw_circle(point, 4.0, point_color)
	



func _process(_delta):
	if topology_points.is_empty():
		return

	# Calculate a wave motion using the system time
	var time = Time.get_ticks_msec() / 1000.0
	var wave_x = sin(time * 5.0) * 100.0 
	var wave_y = cos(time * 5.0) * 100.0
	
	# --- NEW WARP GRID DEFORMATION LOOP ---
	# 1. Target the bottom-right corner of our 2x2 grid (Col 1, Row 1)
	# The base position of that corner is (480, 480)
	var target_pos = Vector2(480, 480) + Vector2(wave_x, wave_y)
	
	# 2. Update the control point in C++ memory
	set_warp_control_point(1, 1, target_pos)
	
	# 3. Run the bilinear interpolation math and push to GPU
	update_warp_deformation()

	# 4. Refresh the overlay wireframe to match current vertex positions
	if mesh_instance.mesh and mesh_instance.mesh.get_surface_count() > 0:
		var arrays = mesh_instance.mesh.surface_get_arrays(0)
		var updated_vertices = arrays[Mesh.ARRAY_VERTEX]
		if updated_vertices is PackedVector2Array and updated_vertices.size() == topology_points.size():
			topology_points = updated_vertices

	queue_redraw()
