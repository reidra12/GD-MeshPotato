#pragma once

#include "core/topology/delaunay.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <vector>

namespace rigging
{

// ============================================================================
// 1. Core Interface (Equivalent to inochi2d.core.math.deform.IDeformable)
// ============================================================================
/**
 * @brief Interface for objects that can be deformed.
 * Provides access to original (base) points and current (deformed) points.
 */
class IDeformable
{
public:
	virtual ~IDeformable() = default; // Virtual destructor for safe inheritance
	virtual const std::vector<topology::Point2D> &getBasePoints() const = 0; // Get original coordinates
	virtual std::vector<topology::Point2D> &getDeformPoints() = 0; // Get current coordinates
	virtual void resetDeformation() = 0; // Revert to original state
};

// ============================================================================
// 2. Rigged Part (Pure CPU implementation)
// ============================================================================
/**
 * @brief Manages the actual mesh data (vertices, texture coordinates, indices).
 * It transforms logical points into a format suitable for GPU rendering.
 */
class RiggedPart : public IDeformable
{
private:
	std::vector<topology::Point2D> base_points; // Original point data
	std::vector<topology::Point2D> deform_points; // Current point data after deformation
	std::vector<topology::Triangle> triangles; // Connectivity information
	std::vector<float> vertices; // Flattened vertex buffer (x, y, z)
	std::vector<float> texcoords; // UV mapping buffer
	std::vector<unsigned short> indices; // Index buffer for drawing
	int img_width; // Width of the source texture
	int img_height; // Height of the source texture

	// Converts Point2D data into flattened float arrays and centers the mesh
	void rebuild_mesh_buffers()
	{
		const size_t vertex_count = base_points.size();
		vertices.resize(vertex_count * 3);
		texcoords.resize(vertex_count * 2);

		for (size_t i = 0; i < vertex_count; ++i)
		{
			// Center the mesh by subtracting half dimensions
			vertices[i * 3 + 0] = deform_points[i].x - (img_width / 2.0f);
			vertices[i * 3 + 1] = deform_points[i].y - (img_height / 2.0f);
			vertices[i * 3 + 2] = 0.0f;

			// Normalize texture coordinates to [0, 1] range
			texcoords[i * 2 + 0] = base_points[i].x / static_cast<float>(img_width);
			texcoords[i * 2 + 1] = base_points[i].y / static_cast<float>(img_height);
		}
	}

public:
	// Constructor: Initializes points and builds initial buffers
	RiggedPart(const std::vector<topology::Point2D> &pts, const std::vector<topology::Triangle> &tris, int width, int height) : base_points(pts), deform_points(pts), triangles(tris), img_width(width), img_height(height)
	{
		assert(img_width > 0 && img_height > 0);
		rebuild_mesh_buffers();
		// Convert triangle topology to a flat index list
		indices.resize(triangles.size() * 3);
		for (size_t i = 0; i < triangles.size(); ++i)
		{
			indices[i * 3 + 0] = static_cast<unsigned short>(triangles[i].p2);
			indices[i * 3 + 1] = static_cast<unsigned short>(triangles[i].p1);
			indices[i * 3 + 2] = static_cast<unsigned short>(triangles[i].p0);
		}
	}

	~RiggedPart() override = default;

	// IDeformable implementation
	const std::vector<topology::Point2D> &getBasePoints() const override { return base_points; }
	std::vector<topology::Point2D> &getDeformPoints() override { return deform_points; }

	// Resets the mesh to its original shape
	void resetDeformation() override
	{
		deform_points = base_points;
		rebuild_mesh_buffers();
	}

	// Refreshes the vertex buffers after points have been moved
	void applyGPUUpdate()
	{
		rebuild_mesh_buffers();
	}

	void draw() const
	{
		// Rendering is handled by the integration layer. This is intentionally empty.
	}

	// Data accessors for the rendering engine
	const float *get_vertices() const { return vertices.empty() ? nullptr : vertices.data(); }
	const float *get_texcoords() const { return texcoords.empty() ? nullptr : texcoords.data(); }
	const unsigned short *get_indices() const { return indices.empty() ? nullptr : indices.data(); }
	size_t get_vertex_count() const { return base_points.size(); }
	size_t get_index_count() const { return indices.size(); }
};

// ============================================================================
// 3. Lattice Deformer (Equivalent to inochi2d.nodes.deformer.latticedeformer)
// ============================================================================
/**
 * @brief Deforms a mesh using a grid of control points.
 * Moving a grid point influences nearby mesh vertices via bilinear interpolation.
 */
class LatticeDeformer
{
public:
	// A single handle in the deformation grid
	struct ControlPoint
	{
		topology::Point2D base_pos; // Original grid position
		topology::Point2D deform_pos; // Current grid position
	};

private:
	int cols; // Number of horizontal grid points
	int rows; // Number of vertical grid points
	std::vector<ControlPoint> control_points; // The grid handles
	IDeformable *target = nullptr; // The mesh being deformed

	// Stores how a specific mesh vertex relates to the grid
	struct VertexBinding
	{
		int cell_col; // The grid cell column index
		int cell_row; // The grid cell row index
		float u; // Horizontal local coordinate within the cell (0-1)
		float v; // Vertical local coordinate within the cell (0-1)
	};

	std::vector<VertexBinding> bindings;

public:
	LatticeDeformer(int columns, int rows) : cols(columns), rows(rows) {}

	// Calculates the relationship between the mesh and the grid
	void bind(IDeformable *deformable)
	{
		target = deformable;
		const auto &base_pts = target->getBasePoints();
		assert(!base_pts.empty());

		// 1. Calculate the bounding box of the mesh
		float min_x = base_pts[0].x;
		float max_x = base_pts[0].x;
		float min_y = base_pts[0].y;
		float max_y = base_pts[0].y;

		for (const auto &p : base_pts)
		{
			min_x = std::min(min_x, p.x);
			max_x = std::max(max_x, p.x);
			min_y = std::min(min_y, p.y);
			max_y = std::max(max_y, p.y);
		}

		// 2. Add padding so the grid completely encloses the mesh
		float pad = 20.0f;
		min_x -= pad;
		max_x += pad;
		min_y -= pad;
		max_y += pad;

		// 3. Initialize the grid points in a uniform rectangle
		control_points.resize(cols * rows);
		for (int r = 0; r < rows; ++r)
		{
			for (int c = 0; c < cols; ++c)
			{
				float u = static_cast<float>(c) / static_cast<float>(cols - 1);
				float v = static_cast<float>(r) / static_cast<float>(rows - 1);
				control_points[r * cols + c] = { { min_x + u * (max_x - min_x), min_y + v * (max_y - min_y) }, { min_x + u * (max_x - min_x), min_y + v * (max_y - min_y) } };
			}
		}

		// 4. For every mesh vertex, find which grid cell it falls into and its relative position (u, v)
		bindings.resize(base_pts.size());
		for (size_t i = 0; i < base_pts.size(); ++i)
		{
			float norm_x = (base_pts[i].x - min_x) / (max_x - min_x);
			float norm_y = (base_pts[i].y - min_y) / (max_y - min_y);
			float f_c = norm_x * static_cast<float>(cols - 1);
			float f_r = norm_y * static_cast<float>(rows - 1);
			int cell_c = clamp_to_range(static_cast<int>(f_c), 0, cols - 2);
			int cell_r = clamp_to_range(static_cast<int>(f_r), 0, rows - 2);
			bindings[i] = { cell_c, cell_r, f_c - cell_c, f_r - cell_r };
		}
	}

	static int clamp_to_range(int value, int lo, int hi)
	{
		if (value < lo)
			return lo;
		if (value > hi)
			return hi;
		return value;
	}

	// Updates the mesh vertex positions based on the current state of the grid handles
	void apply()
	{
		if (!target)
			return;
		auto &pts = target->getDeformPoints();

		for (size_t i = 0; i < pts.size(); ++i)
		{
			const auto &b = bindings[i];
			// Get the 4 corners of the cell containing this vertex
			const auto &p00 = control_points[b.cell_row * cols + b.cell_col].deform_pos;
			const auto &p10 = control_points[b.cell_row * cols + b.cell_col + 1].deform_pos;
			const auto &p01 = control_points[(b.cell_row + 1) * cols + b.cell_col].deform_pos;
			const auto &p11 = control_points[(b.cell_row + 1) * cols + b.cell_col + 1].deform_pos;

			float inv_u = 1.0f - b.u;
			float inv_v = 1.0f - b.v;

			// Bilinear interpolation formula
			pts[i].x = inv_u * inv_v * p00.x + b.u * inv_v * p10.x + inv_u * b.v * p01.x + b.u * b.v * p11.x;
			pts[i].y = inv_u * inv_v * p00.y + b.u * inv_v * p10.y + inv_u * b.v * p01.y + b.u * b.v * p11.y;
		}
	}

	std::vector<ControlPoint> &getControlPoints() { return control_points; }
	int getCols() const { return cols; }
	int getRows() const { return rows; }
};

// ============================================================================
// 4. Parameter Binding (Equivalent to inochi2d.param.binding)
// ============================================================================
/**
 * @brief Manages animation states (keyframes) for a deformer.
 * Interpolates between saved grid states based on an input value.
 */
class ParameterBinding
{
private:
	// Represents the state of the grid at a specific parameter value
	struct Keyframe
	{
		float value; // The parameter value (e.g., 0.0 to 1.0)
		std::vector<topology::Point2D> point_positions; // Positions of all grid points
		bool operator<(const Keyframe &other) const { return value < other.value; }
	};

	std::vector<Keyframe> keyframes;
	LatticeDeformer *target_deformer; // The deformer being controlled

public:
	ParameterBinding(LatticeDeformer *deformer) : target_deformer(deformer) {}

	// Captures the current grid state and associates it with a parameter value
	void saveKeyframe(float param_value)
	{
		std::vector<topology::Point2D> current_positions;
		for (const auto &cp : target_deformer->getControlPoints())
		{
			current_positions.push_back(cp.deform_pos);
		}

		// If keyframe at this value exists, update it
		for (auto &kf : keyframes)
		{
			if (std::fabs(kf.value - param_value) < 0.001f)
			{
				kf.point_positions = current_positions;
				return;
			}
		}

		// Otherwise, add new keyframe and keep the list sorted
		keyframes.push_back({ param_value, current_positions });
		std::sort(keyframes.begin(), keyframes.end());
	}

	// Interpolates the grid points based on the provided parameter value
	void apply(float param_value)
	{
		if (keyframes.empty())
			return;
		auto &pts = target_deformer->getControlPoints();

		const Keyframe *left = &keyframes.front();
		const Keyframe *right = &keyframes.back();

		// Handle values outside the keyframe range (clamping)
		if (param_value <= left->value)
		{
			right = left;
		}
		else if (param_value >= right->value)
		{
			left = right;
		}
		else
		{
			// Find the two keyframes to interpolate between
			for (size_t i = 0; i + 1 < keyframes.size(); ++i)
			{
				if (param_value >= keyframes[i].value && param_value <= keyframes[i + 1].value)
				{
					left = &keyframes[i];
					right = &keyframes[i + 1];
					break;
				}
			}
		}

		if (left == right)
		{
			for (size_t i = 0; i < pts.size(); ++i)
			// Exact match or clamped
			{
				pts[i].deform_pos = left->point_positions[i];
			}
		}
		else
		// Linear interpolation between two keyframes
		{
			float t = (param_value - left->value) / (right->value - left->value);
			for (size_t i = 0; i < pts.size(); ++i)
			{
				pts[i].deform_pos.x = left->point_positions[i].x + t * (right->point_positions[i].x - left->point_positions[i].x);
				pts[i].deform_pos.y = left->point_positions[i].y + t * (right->point_positions[i].y - left->point_positions[i].y);
			}
		}
	}
};

} // namespace rigging
