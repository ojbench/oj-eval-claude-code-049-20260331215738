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
    static constexpr double EPSILON = 1e-6;
    static constexpr double SAFETY_MARGIN = 1.02;  // 2% safety margin for collisions

    // Constructor - match the framework's expected signature
    Controller(const Vec& _pos_tar, const Vec& _v_max, double _r, int _id, Monitor* _monitor)
        : pos_tar(_pos_tar), v_max(_v_max.x), r(_r), id(_id), monitor(_monitor) {
        // Note: v_max is passed as Vec but we use only x component (seems to be framework's design)
    }

    // Setter methods expected by framework
    void set_v_cur(const Vec& v) {
        v_cur = v;
    }

    void set_pos_cur(const Vec& p) {
        pos_cur = p;
    }

    // This is the function to implement
    Vec get_v_next() {
        // Get basic info
        int n_robots = monitor->get_robot_number();
        Vec to_target = pos_tar - pos_cur;
        double dist_to_target = to_target.norm();

        // If already at target (within radius), stop
        if (dist_to_target < EPSILON) {
            return Vec(0, 0);
        }

        // Desired velocity: go straight to target at max speed
        Vec v_desired = to_target.normalize() * v_max;

        // If we can reach target in this step, slow down to arrive exactly
        double time_to_target = dist_to_target / v_max;
        if (time_to_target < TIME_INTERVAL) {
            v_desired = to_target / TIME_INTERVAL;
        }

        // Check for potential collisions with other robots
        Vec v_adjusted = v_desired;
        bool collision_risk = false;

        for (int other_id = 0; other_id < n_robots; other_id++) {
            if (other_id == id) continue;

            Vec other_pos = monitor->get_pos_cur(other_id);
            Vec other_v = monitor->get_v_cur(other_id);
            double other_r = monitor->get_r(other_id);

            // Predict collision during next time interval
            if (will_collide(pos_cur, v_adjusted, r,
                           other_pos, other_v, other_r,
                           TIME_INTERVAL)) {
                collision_risk = true;

                // Try collision avoidance strategy
                Vec avoidance = avoid_collision(pos_cur, v_adjusted, r,
                                              other_pos, other_v, other_r,
                                              to_target);

                // Check if avoidance velocity is safe with all robots
                bool avoidance_safe = true;
                for (int check_id = 0; check_id < n_robots; check_id++) {
                    if (check_id == id) continue;

                    Vec check_pos = monitor->get_pos_cur(check_id);
                    Vec check_v = monitor->get_v_cur(check_id);
                    double check_r = monitor->get_r(check_id);

                    if (will_collide(pos_cur, avoidance, r,
                                   check_pos, check_v, check_r,
                                   TIME_INTERVAL)) {
                        avoidance_safe = false;
                        break;
                    }
                }

                if (avoidance_safe && avoidance.norm() <= v_max) {
                    v_adjusted = avoidance;
                } else {
                    // If avoidance doesn't work, try stopping or slowing down
                    // Lower priority robots (higher ID) should yield
                    if (id > other_id) {
                        // Yield: reduce speed significantly
                        v_adjusted = v_adjusted * 0.5;
                    } else {
                        // Try slowing down
                        v_adjusted = v_adjusted * 0.8;
                    }
                }
            }
        }

        // Ensure velocity doesn't exceed max
        if (v_adjusted.norm() > v_max) {
            v_adjusted = v_adjusted.normalize() * v_max;
        }

        return v_adjusted;
    }

private:
    // Check if two robots will collide during time interval dt
    bool will_collide(const Vec& pos1, const Vec& v1, double r1,
                     const Vec& pos2, const Vec& v2, double r2,
                     double dt) {
        // Relative position and velocity
        Vec rel_pos = pos2 - pos1;
        Vec rel_v = v2 - v1;

        double min_dist = r1 + r2;
        min_dist *= SAFETY_MARGIN;  // Add safety margin

        // Check initial distance
        double initial_dist = rel_pos.norm();
        if (initial_dist < min_dist) {
            return true;
        }

        // Check collision during motion
        // Position at time t: pos(t) = pos + v * t
        // Distance^2 at time t: d^2(t) = |rel_pos + rel_v * t|^2
        // d^2(t) = a*t^2 + b*t + c
        double rel_v_norm = rel_v.norm();
        double a = rel_v_norm * rel_v_norm;
        double b = 2.0 * rel_pos.dot(rel_v);
        double c = initial_dist * initial_dist;

        // If relative velocity is nearly zero, just check current distance
        if (a < EPSILON) {
            return c < min_dist * min_dist;
        }

        // Find minimum distance during [0, dt]
        double t_min = -b / (2.0 * a);
        t_min = std::max(0.0, std::min(dt, t_min));

        // Check distance at critical points
        double d2_0 = c;
        double d2_dt = a * dt * dt + b * dt + c;
        double d2_min = a * t_min * t_min + b * t_min + c;

        double min_d2 = std::min({d2_0, d2_dt, d2_min});

        return min_d2 < min_dist * min_dist;
    }

    // Compute avoidance velocity
    Vec avoid_collision(const Vec& my_pos, const Vec& my_v, double my_r,
                       const Vec& other_pos, const Vec& other_v, double other_r,
                       const Vec& to_target) {
        Vec rel_pos = other_pos - my_pos;
        Vec rel_v = other_v - my_v;

        // Try perpendicular avoidance
        Vec perpendicular = Vec(-rel_pos.y, rel_pos.x).normalize();

        // Choose direction that's more aligned with target
        Vec avoid1 = perpendicular * v_max;
        Vec avoid2 = perpendicular * (-v_max);

        double dot1 = avoid1.dot(to_target);
        double dot2 = avoid2.dot(to_target);

        Vec avoidance = (dot1 > dot2) ? avoid1 : avoid2;

        // Mix with target direction
        Vec mixed = (to_target.normalize() * v_max + avoidance) * 0.5;

        if (mixed.norm() > v_max) {
            mixed = mixed.normalize() * v_max;
        }

        return mixed;
    }
};

#endif // SRC_HPP
