#include "plane_detection.h"

#include <random>

// Convert pixel coordinates to world coordinates given a depth value
point_3d pixel_to_world_with_depth(float px, float py, float depth, float fx, float fy, float cx,
                                   float cy) {
    // Create point in camera coordinates
    float cam_x = (px - cx) / fx * depth;
    float cam_y = (py - cy) / fy * depth;
    float cam_z = depth;

    // Transform to world coordinates
    // Camera coordinates: x right, y down, z forward
    // World coordinates: x forward, y left, z up
    // Transformation: world_x = cam_z, world_y = -cam_x, world_z = -cam_y
    point_3d world_point;
    world_point.x = cam_z;
    world_point.y = -cam_x;
    world_point.z = -cam_y;
    return world_point;
}

// Estimate ground plane from depth image using RANSAC
std::vector<float> estimate_plane_ransac(const float* depth_image, int width, int height, float fx,
                                         float fy, float cx, float cy, int num_iterations,
                                         float inlier_threshold) {
    std::vector<float> best_plane(4, 0.0f);
    int max_inliers = 0;

#if defined(SIMULATION_MODE) && !defined(STUDIO_SIM_CAMERA)
    std::vector<point_3d> test_depths;
    test_depths.reserve((width / 4) * (height / 4));
    for (int y = 0; y < height; y += 4) {
        for (int x = 0; x < width; x += 4) {
            float depth = depth_image[y * width + x];
            if (!(depth > 0.1f && depth < 6.0f))
                continue;
            test_depths.push_back(pixel_to_world_with_depth(x, y, depth, fx, fy, cx, cy));
        }
    }
    if (test_depths.size() < 3) {
        return best_plane;
    }

    std::mt19937 gen(0x5EED1234u);
    std::uniform_int_distribution<size_t> distrib(0, test_depths.size() - 1);
    for (int i = 0; i < num_iterations; ++i) {
        const point_3d& p1 = test_depths[distrib(gen)];
        const point_3d& p2 = test_depths[distrib(gen)];
        const point_3d& p3 = test_depths[distrib(gen)];

        point_3d v1 = {p2.x - p1.x, p2.y - p1.y, p2.z - p1.z};
        point_3d v2 = {p3.x - p1.x, p3.y - p1.y, p3.z - p1.z};

        float a = v1.y * v2.z - v1.z * v2.y;
        float b = v1.z * v2.x - v1.x * v2.z;
        float c = v1.x * v2.y - v1.y * v2.x;

        float norm = std::sqrt(a * a + b * b + c * c);
        if (norm < 1e-6)
            continue;
        norm = 1.0f / norm;

        a *= norm;
        b *= norm;
        c *= norm;
        float d = -(a * p1.x + b * p1.y + c * p1.z);
        if (std::abs(c) < 0.75f || std::abs(d) < 0.3f || std::abs(d) > 1.5f)
            continue;

        int current_inliers = 0;
        for (const auto& p : test_depths) {
            float distance = std::abs(a * p.x + b * p.y + c * p.z + d);
            if (distance < inlier_threshold) {
                current_inliers++;
            }
        }

        if (current_inliers > max_inliers) {
            max_inliers = current_inliers;
            best_plane[0] = a;
            best_plane[1] = b;
            best_plane[2] = c;
            best_plane[3] = d;
        }
    }

    if (max_inliers >= 10 && std::abs(best_plane[2]) > 0.75f) {
        for (int iteration = 0; iteration < 2; ++iteration) {
            double system[3][4]{};
            int count = 0;
            for (const auto& p : test_depths) {
                const float distance = std::abs(best_plane[0] * p.x + best_plane[1] * p.y +
                                                best_plane[2] * p.z + best_plane[3]);
                if (distance >= inlier_threshold) {
                    continue;
                }
                const double row[3] = {p.x, p.y, 1.0};
                for (int i = 0; i < 3; ++i) {
                    for (int j = 0; j < 3; ++j) {
                        system[i][j] += row[i] * row[j];
                    }
                    system[i][3] += row[i] * p.z;
                }
                ++count;
            }
            if (count < 10) {
                break;
            }

            bool valid = true;
            for (int i = 0; i < 3; ++i) {
                int pivot = i;
                for (int row = i + 1; row < 3; ++row) {
                    if (std::abs(system[row][i]) > std::abs(system[pivot][i])) {
                        pivot = row;
                    }
                }
                if (std::abs(system[pivot][i]) < 1e-10) {
                    valid = false;
                    break;
                }
                if (pivot != i) {
                    for (int col = i; col < 4; ++col) {
                        const double tmp = system[i][col];
                        system[i][col] = system[pivot][col];
                        system[pivot][col] = tmp;
                    }
                }
                for (int row = i + 1; row < 3; ++row) {
                    const double factor = system[row][i] / system[i][i];
                    for (int col = i; col < 4; ++col) {
                        system[row][col] -= factor * system[i][col];
                    }
                }
            }
            if (!valid) {
                break;
            }
            for (int i = 2; i >= 0; --i) {
                for (int j = i + 1; j < 3; ++j) {
                    system[i][3] -= system[i][j] * system[j][3];
                }
                system[i][3] /= system[i][i];
            }

            const float norm = std::sqrt(system[0][3] * system[0][3] +
                                         system[1][3] * system[1][3] + 1.0);
            best_plane[0] = -system[0][3] / norm;
            best_plane[1] = -system[1][3] / norm;
            best_plane[2] = 1.0 / norm;
            best_plane[3] = -system[2][3] / norm;
        }
    }
#else
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> distrib(0, width * height - 1);
    std::vector<point_3d> test_depths;
    test_depths.reserve((width / 5) * (height / 5));
    for (int y = 0; y < height; y += 5) {
        for (int x = 0; x < width; x += 5) {
            float depth = depth_image[y * width + x];
            if (!(depth > 0.1f && depth < 6.0f))
                continue;
            test_depths.push_back(pixel_to_world_with_depth(x, y, depth, fx, fy, cx, cy));
        }
    }

    for (int i = 0; i < num_iterations; ++i) {
        // 1. Sample 3 random points
        point_3d points[3];
        bool found_valid_points = true;
        for (int j = 0; j < 3; ++j) {
            int px, py;
            float depth;
            int attempts = 0;
            int rand_idx;
            do {
                rand_idx = distrib(gen);
                depth = depth_image[rand_idx];
                attempts++;
            } while (!(depth > 0.1f && depth < 6.0f) && attempts < 100);

            if (attempts >= 100) {
                found_valid_points = false;
                break;
            }
            px = rand_idx % width;
            py = rand_idx / width;
            points[j] = pixel_to_world_with_depth(px, py, depth, fx, fy, cx, cy);
        }
        if (!found_valid_points)
            continue;

        // 2. Calculate plane equation from the 3 points
        point_3d p1 = points[0];
        point_3d p2 = points[1];
        point_3d p3 = points[2];

        point_3d v1 = {p2.x - p1.x, p2.y - p1.y, p2.z - p1.z};
        point_3d v2 = {p3.x - p1.x, p3.y - p1.y, p3.z - p1.z};

        float a = v1.y * v2.z - v1.z * v2.y;
        float b = v1.z * v2.x - v1.x * v2.z;
        float c = v1.x * v2.y - v1.y * v2.x;

        float norm = std::sqrt(a * a + b * b + c * c);
        if (norm < 1e-6)
            continue;
        norm = 1.0f / norm;

        a *= norm;
        b *= norm;
        c *= norm;
        float d = -(a * p1.x + b * p1.y + c * p1.z);

        int current_inliers = 0;
        for (const auto& p : test_depths) {
            float distance = std::abs(a * p.x + b * p.y + c * p.z + d);
            if (distance < inlier_threshold) {
                current_inliers++;
            }
        }

        if (current_inliers > max_inliers) {
            max_inliers = current_inliers;
            best_plane[0] = a;
            best_plane[1] = b;
            best_plane[2] = c;
            best_plane[3] = d;
        }
    }
#endif

    // To ensure the plane normal is pointing "up" in world coordinates (positive
    // Z), we check the z component of the normal vector in world space. The plane
    // normal in the equation ax+by+cz+d=0 is (a,b,c).
    if (best_plane[2] < 0) {
        best_plane[0] *= -1;
        best_plane[1] *= -1;
        best_plane[2] *= -1;
        best_plane[3] *= -1;
    }

    return best_plane;
}
