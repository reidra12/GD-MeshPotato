#include "delaunay.h"
#include <algorithm>
#include <vector>
#include <cmath>
#include <limits>
#include <string>

namespace topology {

// ============================================================================
// Helper: Geometric Utilities
// ============================================================================

struct Circle {
    float center_x, center_y, radius_sq;
};

static Circle compute_circumcircle(const Point2D& p0, const Point2D& p1, const Point2D& p2) {
    float ax = p1.x - p0.x, ay = p1.y - p0.y;
    float bx = p2.x - p0.x, by = p2.y - p0.y;
    
    float d = 2.0f * (ax * by - ay * bx);
    if (std::fabs(d) < 1e-10f) {
        return {0.0f, 0.0f, std::numeric_limits<float>::max()};
    }
    
    float aa = ax * ax + ay * ay;
    float bb = bx * bx + by * by;
    float ux = (aa * by - bb * ay) / d;
    float uy = (bb * ax - aa * bx) / d;
    
    return {p0.x + ux, p0.y + uy, ux * ux + uy * uy};
}

static bool point_in_circumcircle(const Circle& circ, const Point2D& p) {
    float dx = p.x - circ.center_x;
    float dy = p.y - circ.center_y;
    return (dx * dx + dy * dy) < circ.radius_sq - 1e-5f; 
}

// Point-in-polygon test (Ray-Casting algorithm)
static bool is_point_in_polygon(const Point2D& pt, const std::vector<Point2D>& poly) {
    bool inside = false;
    for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        if ((poly[i].y > pt.y) != (poly[j].y > pt.y) &&
            pt.x < (poly[j].x - poly[i].x) * (pt.y - poly[i].y) / (poly[j].y - poly[i].y) + poly[i].x) {
            inside = !inside;
        }
    }
    return inside;
}

// Perpendicular distance from point to line segment
static float point_line_distance(const Point2D& p, const Point2D& a, const Point2D& b) {
    float num = std::abs((b.y - a.y) * p.x - (b.x - a.x) * p.y + b.x * a.y - b.y * a.x);
    float den = std::sqrt((b.y - a.y) * (b.y - a.y) + (b.x - a.x) * (b.x - a.x));
    if (den == 0.0f) return std::sqrt((p.x - a.x) * (p.x - a.x) + (p.y - a.y) * (p.y - a.y));
    return num / den;
}

// ============================================================================
// Main Algorithm: Bowyer-Watson Delaunay Triangulation
// ============================================================================

bool triangulate_delaunay(const std::vector<Point2D>& points, std::vector<Triangle>& triangles, std::string& error_message) {
    triangles.clear();
    error_message.clear();
    if (points.size() < 3) {
        error_message = "invalid input: need at least 3 points";
        return false;
    }
    
    float min_x = points[0].x, max_x = points[0].x;
    float min_y = points[0].y, max_y = points[0].y;
    for (const auto& p : points) {
        min_x = std::min(min_x, p.x); max_x = std::max(max_x, p.x);
        min_y = std::min(min_y, p.y); max_y = std::max(max_y, p.y);
    }
    
    float dx = max_x - min_x, dy = max_y - min_y;
    float delta_max = std::max(dx, dy);
    float mid_x = (min_x + max_x) / 2.0f, mid_y = (min_y + max_y) / 2.0f;
    
    std::vector<Point2D> all_points = points;
    uint32_t p_a = (uint32_t)all_points.size();
    
    all_points.push_back(Point2D(mid_x - 20.0f * delta_max, mid_y - delta_max));
    all_points.push_back(Point2D(mid_x, mid_y + 20.0f * delta_max));
    all_points.push_back(Point2D(mid_x + 20.0f * delta_max, mid_y - delta_max));
    
    std::vector<Triangle> mesh;
    mesh.push_back(Triangle(p_a, p_a + 1, p_a + 2));
    
    // CHANGE 5: Removed std::set. Replaced with vector-based Edge bag.
    struct Edge { uint32_t v0, v1; bool is_bad; };
    
    for (uint32_t i = 0; i < (uint32_t)points.size(); ++i) {
        std::vector<Triangle> bad_triangles;
        for (const auto& tri : mesh) {
            Circle circ = compute_circumcircle(all_points[tri.p0], all_points[tri.p1], all_points[tri.p2]);
            if (point_in_circumcircle(circ, all_points[i])) bad_triangles.push_back(tri);
        }
        if (bad_triangles.empty()) {
            error_message = "point " + std::to_string(i) + " (" + std::to_string(points[i].x) + ", " + std::to_string(points[i].y) + ") did not fall inside any existing circumcircle";
            return false;
        }
        
        std::vector<Edge> polygon;
        for (const auto& bad : bad_triangles) {
            uint32_t edges[3][2] = {{bad.p0, bad.p1}, {bad.p1, bad.p2}, {bad.p2, bad.p0}};
            for (int e = 0; e < 3; ++e) {
                uint32_t v0 = edges[e][0], v1 = edges[e][1];
                bool is_duplicate = false;
                for (auto& edge : polygon) {
                    if ((edge.v0 == v0 && edge.v1 == v1) || (edge.v0 == v1 && edge.v1 == v0)) {
                        edge.is_bad = true; // Mark both copies for deletion
                        is_duplicate = true;
                        break;
                    }
                }
                if (!is_duplicate) polygon.push_back({v0, v1, false});
            }
        }
        
        mesh.erase(std::remove_if(mesh.begin(), mesh.end(),
            [&bad_triangles](const Triangle& t) {
                return std::find_if(bad_triangles.begin(), bad_triangles.end(),
                    [&t](const Triangle& b) { return t.p0 == b.p0 && t.p1 == b.p1 && t.p2 == b.p2; }) != bad_triangles.end();
            }), mesh.end());
        
        for (const auto& edge : polygon) {
            if (!edge.is_bad) mesh.push_back(Triangle(edge.v0, edge.v1, i));
        }
    }
    
    for (const auto& tri : mesh) {
        if (tri.p0 < points.size() && tri.p1 < points.size() && tri.p2 < points.size()) {
            triangles.push_back(tri);
        }
    }
    if (triangles.empty()) {
        error_message = "triangulation completed but produced no valid triangles";
        return false;
    }
    return true;
}

// ============================================================================
// NEW: Connected Boundary Trace (Moore Neighborhood)
// ============================================================================

bool trace_image_contour(const uint8_t* image_data, int width, int height, uint8_t threshold, std::vector<Point2D>& contour_points) {
    contour_points.clear();
    
    auto is_opaque = [&](int x, int y) {
        if (x < 0 || x >= width || y < 0 || y >= height) return false;
        return image_data[(y * width + x) * 4 + 3] > threshold;
    };

    // Find the starting point (top-leftmost opaque pixel)
    int start_x = -1, start_y = -1;
    for (int y = 0; y < height && start_y == -1; ++y) {
        for (int x = 0; x < width; ++x) {
            if (is_opaque(x, y)) {
                start_x = x; start_y = y; break;
            }
        }
    }
    if (start_x == -1) return false;

    // CHANGE 1: True connected boundary trace using Moore-Neighbor algorithm
    int dirs[8][2] = {{1,0}, {1,1}, {0,1}, {-1,1}, {-1,0}, {-1,-1}, {0,-1}, {1,-1}};
    int cur_x = start_x, cur_y = start_y;
    int backtracker_dir = 4; // We came from the left (empty space)

    do {
        contour_points.push_back({(float)cur_x, (float)cur_y});
        int next_dir = (backtracker_dir + 2) % 8; // Start checking 90deg clockwise
        bool found = false;
        
        for (int i = 0; i < 8; ++i) {
            int d = (next_dir + i) % 8;
            int nx = cur_x + dirs[d][0];
            int ny = cur_y + dirs[d][1];
            
            if (is_opaque(nx, ny)) {
                cur_x = nx;
                cur_y = ny;
                backtracker_dir = (d + 4) % 8; // Opposite direction for backtracking
                found = true;
                break;
            }
        }
        
        if (!found) break; // Isolated 1-pixel image edge case
    } while (cur_x != start_x || cur_y != start_y);

    return contour_points.size() >= 3;
}

// ============================================================================
// Contour Simplification (Douglas-Peucker) & Auto-Mesh Generation
// ============================================================================

static void douglas_peucker_recursive(const std::vector<Point2D>& pts, float epsilon, std::vector<Point2D>& out) {
    if (pts.size() < 3) {
        out = pts;
        return;
    }
    float max_dist = 0.0f;
    size_t index = 0;
    for (size_t i = 1; i < pts.size() - 1; ++i) {
        float d = point_line_distance(pts[i], pts.front(), pts.back());
        if (d > max_dist) {
            max_dist = d;
            index = i;
        }
    }
    
    if (max_dist > epsilon) {
        std::vector<Point2D> left(pts.begin(), pts.begin() + index + 1);
        std::vector<Point2D> right(pts.begin() + index, pts.end());
        std::vector<Point2D> left_out, right_out;
        douglas_peucker_recursive(left, epsilon, left_out);
        douglas_peucker_recursive(right, epsilon, right_out);
        
        out.assign(left_out.begin(), left_out.end() - 1);
        out.insert(out.end(), right_out.begin(), right_out.end());
    } else {
        out.push_back(pts.front());
        out.push_back(pts.back());
    }
}

// CHANGE 2: Proper Douglas-Peucker simplification
void simplify_contour(const std::vector<Point2D>& contour, float epsilon, std::vector<Point2D>& simplified) {
    simplified.clear();
    if (contour.size() < 3) return;
    
    // Because it's a closed loop, DP needs to be split at the furthest points to work correctly
    float max_dist = 0;
    size_t furthest_idx = 0;
    for (size_t i = 1; i < contour.size(); ++i) {
        float dx = contour[i].x - contour[0].x;
        float dy = contour[i].y - contour[0].y;
        float dist = dx*dx + dy*dy;
        if (dist > max_dist) {
            max_dist = dist;
            furthest_idx = i;
        }
    }
    
    std::vector<Point2D> chain1(contour.begin(), contour.begin() + furthest_idx + 1);
    std::vector<Point2D> chain2(contour.begin() + furthest_idx, contour.end());
    chain2.push_back(contour.front()); // Close the loop
    
    std::vector<Point2D> out1, out2;
    douglas_peucker_recursive(chain1, epsilon, out1);
    douglas_peucker_recursive(chain2, epsilon, out2);
    
    simplified = out1;
    simplified.pop_back(); 
    simplified.insert(simplified.end(), out2.begin(), out2.end() - 1);
}

bool generate_mesh_from_image(const uint8_t* image_data, int width, int height, uint8_t threshold, float contour_epsilon, float interior_spacing, std::vector<Point2D>& points, std::vector<Triangle>& triangles) {
    points.clear(); triangles.clear();
    
    std::vector<Point2D> raw_contour;
    if (!trace_image_contour(image_data, width, height, threshold, raw_contour)) return false;
    
    std::vector<Point2D> simplified_contour;
    simplify_contour(raw_contour, contour_epsilon, simplified_contour);
    if (simplified_contour.size() < 3) return false;
    
    points = simplified_contour;
    
    // CHANGE 3: Add interior grid points (Filtered by Point-in-Polygon)
    if (interior_spacing > 0.0f) {
        float min_x = points[0].x, max_x = points[0].x, min_y = points[0].y, max_y = points[0].y;
        for (const auto& p : points) {
            min_x = std::min(min_x, p.x); max_x = std::max(max_x, p.x);
            min_y = std::min(min_y, p.y); max_y = std::max(max_y, p.y);
        }
        
        for (float x = min_x + interior_spacing; x < max_x; x += interior_spacing) {
            for (float y = min_y + interior_spacing; y < max_y; y += interior_spacing) {
                Point2D test_point(x, y);
                
                if (is_point_in_polygon(test_point, simplified_contour)) {
                    // Randomize interior points slightly to avoid grid-aligned Delaunay artifacts
                    test_point.x += ((rand() % 100) / 100.0f) * (interior_spacing * 0.2f);
                    test_point.y += ((rand() % 100) / 100.0f) * (interior_spacing * 0.2f);
                    points.push_back(test_point);
                }
            }
        }
    }
    
    {
        std::string inner_error;
        if (!triangulate_delaunay(points, triangles, inner_error)) {
            return false;
        }
    }

    // CHANGE 4: Boundary clipping (Discard triangles outside the traced contour)
    std::vector<Triangle> clipped_triangles;
    for (const auto& tri : triangles) {
        Point2D centroid;
        centroid.x = (points[tri.p0].x + points[tri.p1].x + points[tri.p2].x) / 3.0f;
        centroid.y = (points[tri.p0].y + points[tri.p1].y + points[tri.p2].y) / 3.0f;
        
        if (is_point_in_polygon(centroid, simplified_contour)) {
            clipped_triangles.push_back(tri);
        }
    }
    triangles = std::move(clipped_triangles);
    
    return true;
}

} // namespace topology