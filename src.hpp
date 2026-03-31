#ifndef SRC_HPP
#define SRC_HPP

#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>

class Controller {
public:
    Vec pos_cur;   // Current position
    Vec v_cur;     // Current velocity
    Vec pos_tar;   // Target position
    double r;      // Radius
    double v_max;  // Maximum velocity
    int id;        // Robot ID
    Monitor* monitor;

    // Time interval constant
    static constexpr double TIME_INTERVAL = 0.1;
    static constexpr double EPSILON = 1e-9;
    static constexpr double SAFETY_FACTOR = 1.05;  // 5% safety margin

    // Constructor - match the framework's expected signature
    Controller(const Vec& _pos_tar, double _v_max, double _r, int _id, Monitor* _monitor)
        : pos_tar(_pos_tar), v_max(_v_max), r(_r), id(_id), monitor(_monitor) {
    }

    // Setter methods expected by framework
    void set_v_cur(const Vec& v) {
        v_cur = v;
    }

    void set_pos_cur(const Vec& p) {
        pos_cur = p;
    }

    // Main function to implement
    Vec get_v_next() {
        int n_robots = monitor->get_robot_number();
        Vec to_target = pos_tar - pos_cur;
        double dist_to_target = to_target.norm();

        // If at target, stop
        if (dist_to_target < r * 0.5) {
            return Vec(0, 0);
        }

        // Desired velocity towards target
        Vec v_desired = to_target.normalize() * v_max;

        // If close to target, slow down
        if (dist_to_target < v_max * TIME_INTERVAL * 2.0) {
            double speed = dist_to_target / TIME_INTERVAL * 0.8;
            v_desired = to_target.normalize() * std::min(speed, v_max);
        }

        // Find best velocity avoiding collisions
        Vec best_v = find_safe_velocity(v_desired, n_robots);

        return best_v;
    }

private:
    // Find a safe velocity that avoids collisions
    Vec find_safe_velocity(const Vec& v_desired, int n_robots) {
        // First check if desired velocity is safe
        if (is_velocity_safe(v_desired, n_robots)) {
            return v_desired;
        }

        // Try sampling velocities in a cone around desired direction
        Vec target_dir = v_desired.normalize();
        double desired_speed = std::min(v_desired.norm(), v_max);

        // Try different speeds and angles
        const int angle_samples = 12;
        const int speed_samples = 5;

        Vec best_v = Vec(0, 0);
        double best_score = -1e9;

        for (int speed_idx = speed_samples; speed_idx >= 1; speed_idx--) {
            double speed = desired_speed * speed_idx / speed_samples;

            for (int angle_idx = 0; angle_idx < angle_samples; angle_idx++) {
                double angle = (angle_idx * 2.0 * M_PI) / angle_samples;
                Vec test_v = target_dir.rotate(angle) * speed;

                if (test_v.norm() > v_max) continue;

                if (is_velocity_safe(test_v, n_robots)) {
                    // Score based on alignment with desired velocity and speed
                    double score = test_v.dot(v_desired) + test_v.norm() * 0.1;

                    if (score > best_score) {
                        best_score = score;
                        best_v = test_v;
                    }
                }
            }

            // If found safe velocity at this speed, use it
            if (best_score > -1e8) break;
        }

        // If no safe velocity found, try to stop or slow down
        if (best_score < -1e8) {
            // Try zero velocity
            if (is_velocity_safe(Vec(0, 0), n_robots)) {
                return Vec(0, 0);
            }

            // Try small random perturbation
            Vec perturb = v_desired.normalize() * (v_max * 0.2);
            Vec perturb_rot = perturb.rotate(M_PI / 3.0);
            if (is_velocity_safe(perturb_rot, n_robots)) {
                return perturb_rot;
            }

            // Last resort: return small velocity
            return v_desired * 0.1;
        }

        return best_v;
    }

    // Check if a velocity is safe (no collisions)
    bool is_velocity_safe(const Vec& v, int n_robots) {
        for (int other_id = 0; other_id < n_robots; other_id++) {
            if (other_id == id) continue;

            Vec other_pos = monitor->get_pos_cur(other_id);
            Vec other_v = monitor->get_v_cur(other_id);
            double other_r = monitor->get_r(other_id);

            if (will_collide(pos_cur, v, r, other_pos, other_v, other_r)) {
                return false;
            }
        }
        return true;
    }

    // Check collision between two moving circles
    bool will_collide(const Vec& p1, const Vec& v1, double r1,
                     const Vec& p2, const Vec& v2, double r2) {
        Vec rel_pos = p2 - p1;
        Vec rel_v = v2 - v1;

        double min_dist = (r1 + r2) * SAFETY_FACTOR;
        double curr_dist = rel_pos.norm();

        // Already colliding
        if (curr_dist < min_dist) {
            return true;
        }

        // Check if they get closer
        if (rel_v.dot(rel_pos) >= 0) {
            // Moving apart or parallel, safe
            return false;
        }

        // Find closest approach during TIME_INTERVAL
        // d(t) = |rel_pos + rel_v * t|
        // minimize d^2(t) = (rel_pos + rel_v*t)^2

        double a = rel_v.dot(rel_v);
        if (a < EPSILON) {
            // No relative velocity
            return curr_dist < min_dist;
        }

        double b = 2.0 * rel_pos.dot(rel_v);
        double c = rel_pos.dot(rel_pos);

        // Time of closest approach
        double t_closest = -b / (2.0 * a);
        t_closest = std::max(0.0, std::min(TIME_INTERVAL, t_closest));

        // Distance at closest approach
        Vec pos_at_t = rel_pos + rel_v * t_closest;
        double dist_at_t = pos_at_t.norm();

        // Also check at end of interval
        Vec pos_at_end = rel_pos + rel_v * TIME_INTERVAL;
        double dist_at_end = pos_at_end.norm();

        double min_distance = std::min(dist_at_t, dist_at_end);

        return min_distance < min_dist;
    }
};

#endif // SRC_HPP
