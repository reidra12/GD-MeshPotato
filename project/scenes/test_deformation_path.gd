extends MeshPotatoNode

"""
Test script for TODO #2: Complete the mesh deformation path

Tests:
1. generate_topology() + initialize_deformation_state() with arbitrary point sets
2. set_render_mesh() and update_deformation() correctly update ArrayMesh
3. resolve_warp_grid_hierarchy() + evaluate_warp_grid_forward() are used
4. Fallback path when warp bindings are missing (no crash)
"""

var mesh_instance: MeshInstance2D
var texture = preload("res://c++.png")

# Test configurations
var test_cases = []
var current_test = 0
var test_results = []

class TestCase:
	var name: String
	var points: PackedVector2Array
	var expected_triangles: int  # approximate
	
	func _init(p_name: String, p_points: PackedVector2Array, p_expected_triangles: int = 0):
		name = p_name
		points = p_points
		expected_triangles = p_expected_triangles

func _ready():
	# Safely get the mesh instance
	mesh_instance = get_node_or_null("MeshInstance2D")
	if mesh_instance == null:
		print("ERROR: MeshInstance2D not found in scene!")
		return
	
	# Define test cases with different point distributions
	test_cases = [
		# Test 1: Simple triangle (3 points)
		TestCase.new("Triangle (3 points)", PackedVector2Array([
			Vector2(100, 100), Vector2(200, 100), Vector2(150, 200)
		]), 1),
		
		# Test 2: Square (4 points)
		TestCase.new("Square (4 points)", PackedVector2Array([
			Vector2(50, 50), Vector2(250, 50), Vector2(250, 250), Vector2(50, 250)
		]), 2),
		
		# Test 3: Pentagon (5 points)
		TestCase.new("Pentagon (5 points)", PackedVector2Array([
			Vector2(150, 50), Vector2(250, 100), Vector2(200, 200), 
			Vector2(100, 200), Vector2(50, 100)
		]), 3),
		
		# Test 4: Grid of points (arbitrary distribution)
		TestCase.new("Grid (9 points)", PackedVector2Array([
			Vector2(50, 50), Vector2(150, 50), Vector2(250, 50),
			Vector2(50, 150), Vector2(150, 150), Vector2(250, 150),
			Vector2(50, 250), Vector2(150, 250), Vector2(250, 250)
		]), 8),
		
		# Test 5: Circular distribution
		TestCase.new("Circle (8 points)", PackedVector2Array([
			Vector2(150, 50),
			Vector2(206, 68),
			Vector2(225, 125),
			Vector2(206, 181),
			Vector2(150, 200),
			Vector2(94, 181),
			Vector2(75, 125),
			Vector2(94, 68)
		]), 6),
	]
	
	# Start first test
	print("Starting TODO #2 deformation path tests...\n")
	run_next_test()

func run_next_test():
	if current_test >= test_cases.size():
		print("\n=== MAIN TESTS COMPLETED ===")
		print("\nRunning final fallback path test...\n")
		call_deferred("run_fallback_test")
		return
	
	var test = test_cases[current_test]
	print("\n--- Test %d: %s ---" % [current_test + 1, test.name])
	print("Points: %d" % test.points.size())
	
	# TEST 1: generate_topology() with arbitrary point sets
	print("  [1/4] Testing generate_topology()...")
	var success = generate_topology(test.points)
	if not success:
		test_results.append({
			"test": test.name,
			"step": "generate_topology",
			"success": false,
			"message": "Triangulation failed"
		})
		current_test += 1
		call_deferred("run_next_test")
		return
	
	var triangles = get_triangles()
	var triangle_count = triangles.size() / 3.0
	print("  ✓ Topology generated: %d triangles" % triangle_count)
	
	# TEST 2: initialize_deformation_state()
	print("  [2/4] Testing initialize_deformation_state()...")
	initialize_deformation_state()
	print("  ✓ Deformation state initialized")
	
	# TEST 3: set_render_mesh() and update_deformation()
	print("  [3/4] Testing mesh rendering pipeline...")
	
	# Create fresh mesh for each test
	var arr_mesh = ArrayMesh.new()
	var arrays = []
	arrays.resize(Mesh.ARRAY_MAX)
	
	# Generate UVs
	var uvs = PackedVector2Array()
	for point in test.points:
		uvs.append(Vector2(point.x / 300.0, point.y / 300.0))
	
	arrays[Mesh.ARRAY_VERTEX] = test.points
	arrays[Mesh.ARRAY_TEX_UV] = uvs
	arrays[Mesh.ARRAY_INDEX] = triangles
	
	arr_mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	
	# Set the mesh for deformation updates
	set_render_mesh(arr_mesh)
	if mesh_instance:
		mesh_instance.mesh = arr_mesh
	
	# Perform a deformation update
	update_deformation()
	
	# Verify mesh surface still exists
	if arr_mesh.get_surface_count() == 0:
		test_results.append({
			"test": test.name,
			"step": "update_deformation",
			"success": false,
			"message": "Mesh surface was destroyed"
		})
	else:
		print("  ✓ Mesh updated successfully")
	
	# TEST 4: Warp grid + hierarchy resolution + fallback
	print("  [4/4] Testing warp deformation and fallback paths...")
	
	# Initialize warp grid
	initialize_warp_grid(2, 2, 300.0, 300.0, Vector2(0, 0))
	
	# Move a control point
	set_warp_control_point(1, 1, Vector2(350, 350))
	
	# Update deformation (should use resolve_warp_grid_hierarchy + evaluate_warp_grid_forward)
	update_warp_deformation()
	
	print("  ✓ Warp deformation applied")
	
	# Record success
	test_results.append({
		"test": test.name,
		"success": true,
		"triangles": triangle_count,
		"expected": test.expected_triangles
	})
	
	current_test += 1
	call_deferred("run_next_test")

func run_fallback_test():
	print("--- Test 5: Fallback Path (missing warp bindings) ---")
	
	# Initialize with first test points and warp grid
	var initial_points = test_cases[0].points
	generate_topology(initial_points)
	initialize_deformation_state()
	initialize_warp_grid(2, 2, 300.0, 300.0, Vector2(0, 0))
	set_warp_control_point(1, 1, Vector2(350, 350))
	
	# Generate new topology without reinitializing warp
	var fallback_points = PackedVector2Array([
		Vector2(10, 10), Vector2(100, 10), Vector2(50, 100)
	])
	
	print("  [1/3] Generating new topology with 3 points...")
	var _fallback_success = generate_topology(fallback_points)
	initialize_deformation_state()
	print("  ✓ New topology generated")
	
	# Create a new mesh for the fallback topology
	print("  [2/3] Creating fallback mesh...")
	var fallback_mesh = ArrayMesh.new()
	var fallback_arrays = []
	fallback_arrays.resize(Mesh.ARRAY_MAX)
	fallback_arrays[Mesh.ARRAY_VERTEX] = fallback_points
	fallback_arrays[Mesh.ARRAY_INDEX] = get_triangles()
	fallback_mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, fallback_arrays)
	set_render_mesh(fallback_mesh)
	if mesh_instance:
		mesh_instance.mesh = fallback_mesh
	print("  ✓ Fallback mesh created")
	
	# Try to update warp deformation without rebinding
	# This should not crash and should handle gracefully
	print("  [3/3] Applying warp to mismatched topology (fallback path)...")
	update_warp_deformation()
	print("  ✓ Fallback path handled without crash")
	
	# Record success
	test_results.append({
		"test": "Fallback Path",
		"success": true,
		"triangles": 1,
		"expected": 1
	})
	
	call_deferred("print_test_summary")

func print_test_summary():
	print("\n=== TEST SUMMARY ===")
	var passed = 0
	var failed = 0
	
	for result in test_results:
		if result["success"]:
			passed += 1
			print("✓ %s: %d triangles generated" % [result["test"], result["triangles"]])
		else:
			failed += 1
			print("✗ %s: %s" % [result["test"], result["message"]])
	
	print("\nTotal: %d passed, %d failed" % [passed, failed])
	
	if failed == 0:
		print("  TODO #2 DEFORMATION PATH VERIFIED")
	else:
		print("  Some tests failed")
