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

    static constexpr double TIME_INTERVAL = 0.1;
    static constexpr double EPSILON = 1e-9;
    static constexpr double SAFETY_MARGIN = 1.01;  // 1% safety margin

    Controller(const Vec& _pos_tar, double _v_max, double _r, int _id, Monitor* _monitor)
        : pos_tar(_pos_tar), v_max(_v_max), r(_r), id(_id), monitor(_monitor) {
    }

    void set_v_cur(const Vec& v) {
        v_cur = v;
    }

    void set_pos_cur(const Vec& p) {
        pos_cur = p;
    }

    Vec get_v_next() {
        int n_robots = monitor->get_robot_number();
        Vec to_target = pos_tar - pos_cur;
        double dist_to_target = to_target.norm();

        // If at target, stop
        if (dist_to_target < r * 0.3) {
            return Vec(0, 0);
        }

        // Desired velocity
        Vec v_desired = to_target.normalize() * v_max;

        // Slow down near target
        if (dist_to_target < v_max * TIME_INTERVAL * 1.5) {
            double speed = dist_to_target / (TIME_INTERVAL * 1.2);
            v_desired = to_target.normalize() * std::min(speed, v_max);
        }

        // Check collisions and adjust
        Vec v_result = v_desired;

        for (int other_id = 0; other_id < n_robots; other_id++) {
            if (other_id == id) continue;

            Vec other_pos = monitor->get_pos_cur(other_id);
            Vec other_v = monitor->get_v_cur(other_id);
            double other_r = monitor->get_r(other_id);

            if (will_collide(pos_cur, v_result, r, other_pos, other_v, other_r)) {
                // Collision detected, resolve it
                v_result = resolve_collision(v_result, other_id, other_pos, other_v, other_r, to_target);
            }
        }

        // Ensure within speed limit
        if (v_result.norm() > v_max) {
            v_result = v_result.normalize() * v_max;
        }

        return v_result;
    }

private:
    bool will_collide(const Vec& p1, const Vec& v1, double r1,
                     const Vec& p2, const Vec& v2, double r2) {
        Vec rel_pos = p2 - p1;
        Vec rel_v = v2 - v1;

        double min_sep = (r1 + r2) * SAFETY_MARGIN;
        double curr_dist = rel_pos.norm();

        // Already too close
        if (curr_dist < min_sep) {
            return true;
        }

        // Moving apart
        if (rel_v.dot(rel_pos) >= 0) {
            return false;
        }

        // Check minimum distance during interval
        double a = rel_v.dot(rel_v);
        if (a < EPSILON) {
            return false;
        }

        double b = 2.0 * rel_pos.dot(rel_v);
        double c = rel_pos.dot(rel_pos) - min_sep * min_sep;

        // Discriminant
        double disc = b * b - 4.0 * a * c;
        if (disc < 0) {
            return false;  // No collision
        }

        // Time of first collision
        double t = (-b - std::sqrt(disc)) / (2.0 * a);

        return (t >= 0 && t <= TIME_INTERVAL);
    }

    Vec resolve_collision(const Vec& my_v, int other_id, const Vec& other_pos,
                         const Vec& other_v, double other_r, const Vec& to_target) {
        Vec rel_pos = other_pos - pos_cur;
        double dist = rel_pos.norm();

        // Priority: lower ID has priority
        bool i_have_priority = (id < other_id);

        // If I have priority, try to maintain course but avoid collision
        if (i_have_priority) {
            // Try reducing speed
            Vec v_slow = my_v * 0.7;
            if (!will_collide(pos_cur, v_slow, r, other_pos, other_v, other_r)) {
                return v_slow;
            }

            // Try perpendicular avoidance
            Vec perp = Vec(-rel_pos.y, rel_pos.x).normalize();
            Vec v_perp = my_v * 0.8 + perp * (v_max * 0.3);
            if (v_perp.norm() <= v_max && !will_collide(pos_cur, v_perp, r, other_pos, other_v, other_r)) {
                return v_perp;
            }

            // Try the other perpendicular direction
            v_perp = my_v * 0.8 - perp * (v_max * 0.3);
            if (v_perp.norm() <= v_max && !will_collide(pos_cur, v_perp, r, other_pos, other_v, other_r)) {
                return v_perp;
            }

            // Slow down more
            return my_v * 0.5;
        } else {
            // I don't have priority, yield more

            // Try stopping
            if (!will_collide(pos_cur, Vec(0, 0), r, other_pos, other_v, other_r)) {
                return Vec(0, 0);
            }

            // Try moving perpendicular
            Vec perp = Vec(-rel_pos.y, rel_pos.x).normalize();

            // Choose perpendicular direction closer to target
            Vec v_perp1 = perp * v_max * 0.6;
            Vec v_perp2 = perp * (-v_max * 0.6);

            Vec test_v;
            if (v_perp1.dot(to_target) > v_perp2.dot(to_target)) {
                test_v = v_perp1;
            } else {
                test_v = v_perp2;
            }

            if (!will_collide(pos_cur, test_v, r, other_pos, other_v, other_r)) {
                return test_v;
            }

            // Try moving away from the other robot
            Vec away = rel_pos.normalize() * (-v_max * 0.5);
            if (!will_collide(pos_cur, away, r, other_pos, other_v, other_r)) {
                return away;
            }

            // Last resort: very slow movement towards target
            return my_v * 0.3;
        }
    }
};

#endif // SRC_HPP
