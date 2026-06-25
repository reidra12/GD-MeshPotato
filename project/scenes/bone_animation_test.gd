extends MeshPotatoNode

var mesh_instance: MeshInstance2D
var texture = preload("res://c++.png")
var points: PackedVector2Array = PackedVector2Array([
	Vector2(80, 80),
	Vector2(220, 80),
	Vector2(220, 220),
	Vector2(120, 260),
	Vector2(60, 200)
])
var bone_id: int = -1
var time_passed: float = 0.0

func _ready():
	mesh_instance = get_node_or_null("MeshInstance2D")
	if mesh_instance == null:
		push_error("MeshInstance2D not found in bone animation test scene")
		return

	mesh_instance.texture = texture
	var mesh = ArrayMesh.new()
	mesh_instance.mesh = mesh
	set_render_mesh(mesh)

	set_topology_points(points)
	initialize_bone_rig()
	bone_id = add_bone(-1, Vector2(150, 150), 0.0, 1.0)
	set_bone_transform(bone_id, Vector2(150, 150), 0.0, 1.0)
	for i in range(points.size()):
		set_vertex_bone_weight(i, bone_id, 1.0)

	queue_redraw()

func _process(delta):
	time_passed += delta
	if bone_id != -1:
		var bone_pos = Vector2(150 + sin(time_passed * 1.6) * 70.0, 150 + cos(time_passed * 1.2) * 35.0)
		set_bone_transform(bone_id, bone_pos, sin(time_passed * 1.2) * 0.35, 1.0)
		apply_bone_skinning()
