/** @file delaunay.h - Header defining 2D mesh generation and contour processing utilities. */
#pragma once

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace topology
{

// ============================================================================
// Data Structures for Delaunay Triangulation
// ============================================================================

/** @brief A simple 2D point structure with basic geometric operations. */
struct Point2D
{
	float x, y; // Cartesian coordinates

	/** @brief Default constructor initializing point to (0,0). */
	Point2D() : x(0.0f), y(0.0f) {}
	/** @brief Constructor initializing point with specific coordinates. */
	Point2D(float px, float py) : x(px), y(py) {}

	/** @brief Equality operator using a small epsilon to handle floating point precision. */
	bool operator==(const Point2D &other) const
	{
		return std::fabs(x - other.x) < 1e-6f && std::fabs(y - other.y) < 1e-6f;
	}

	/** @brief Calculates the Euclidean distance between this point and another. */
	float distance_to(const Point2D &other) const
	{
		float dx = x - other.x;
		float dy = y - other.y;
		return std::sqrt(dx * dx + dy * dy);
	}
};

/** @brief Represents a triangle by storing indices into a vertex (Point2D) array. */
struct Triangle
{
	uint32_t p0, p1, p2; // Indices of the three vertices

	/** @brief Default constructor. */
	Triangle() : p0(0), p1(0), p2(0) {}
	/** @brief Constructor initializing triangle with specific vertex indices. */
	Triangle(uint32_t a, uint32_t b, uint32_t c) : p0(a), p1(b), p2(c) {}
};

// ============================================================================
// Delaunay Triangulation API
// ============================================================================

/**
 * @brief Generate a Delaunay triangulation from a set of 2D points.
 * This creates a mesh where no point is inside the circumcircle of any triangle.
 *
 * @param points Input points (minimum 3 points required)
 * @param triangles Output triangles (indices into points array)
 * @param error_message String to store descriptive error if triangulation fails
 * @return true if triangulation succeeded, false if input invalid
 */
bool triangulate_delaunay(const std::vector<Point2D> &points, std::vector<Triangle> &triangles, std::string &error_message);

/**
 * @brief Generate a constrained Delaunay triangulation that respects edge constraints.
 * Useful for creating meshes from layer contours where specific edges must exist.
 *
 * @param points Input points
 * @param edge_constraints List of edge pairs (p_i, p_j) that must exist in the triangulation
 * @param triangles Output triangles
 * @return true if triangulation succeeded
 */
bool triangulate_constrained_delaunay(
		const std::vector<Point2D> &points,
		const std::vector<std::pair<uint32_t, uint32_t>> &edge_constraints,
		std::vector<Triangle> &triangles);

/**
 * @brief Trace the contour of a binary image region and return ordered boundary points.
 * Used to automatically extract mesh vertices from layer alpha channels.
 *
 * @param image_data Pointer to raw image RGBA data (4 bytes per pixel)
 * @param width Image width in pixels
 * @param height Image height in pixels
 * @param threshold Alpha threshold (0-255) for determining boundary
 * @param contour_points Output points tracing the boundary (in order)
 * @return true if contour found, false if image has no non-transparent pixels
 */
bool trace_image_contour(
		const uint8_t *image_data,
		int width,
		int height,
		uint8_t threshold,
		std::vector<Point2D> &contour_points);

/**
 * @brief Simplify a contour by removing collinear points and applying Douglas-Peucker reduction.
 * Reduces vertex count while maintaining shape fidelity.
 *
 * @param contour Input points
 * @param epsilon Distance tolerance; higher values result in more simplification
 * @param simplified Output simplified points
 */
void simplify_contour(
		const std::vector<Point2D> &contour,
		float epsilon,
		std::vector<Point2D> &simplified);

/**
 * @brief Generate an automatic mesh from a layer's alpha channel.
 * 1. Traces the contour
 * 2. Simplifies the contour
 * 3. Adds interior points for density control
 * 4. Runs Delaunay triangulation and clips to the boundary
 *
 * @param image_data RGBA image data
 * @param width Image width
 * @param height Image height
 * @param threshold Alpha threshold
 * @param contour_epsilon Simplification tolerance
 * @param interior_spacing Desired spacing between interior points (0 = none)
 * @param points Output point list (includes boundary + interior)
 * @param triangles Output triangle list
 * @return true if mesh generation succeeded
 */
bool generate_mesh_from_image(
		const uint8_t *image_data,
		int width,
		int height,
		uint8_t threshold,
		float contour_epsilon,
		float interior_spacing,
		std::vector<Point2D> &points,
		std::vector<Triangle> &triangles);

} // namespace topology
