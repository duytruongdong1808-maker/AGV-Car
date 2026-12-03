#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "mecanum/mecanum.h"

// Onboard last-resort stop for remote (ROS/dashboard) motion. The LiDAR step
// converts each revolution into nearby base-frame points; the control step
// checks the commanded direction against them every cycle, independent of
// Wi-Fi and ROS. Nav2's collision monitor remains the primary avoidance.
namespace proximity {

struct Geometry {
    float lidar_x_m = 0.0f;      // LiDAR axis in base_footprint
    float lidar_y_m = 0.0f;
    float half_length_m = 0.0f;  // rectangular footprint, conveyor included
    float half_width_m = 0.0f;
    float lidar_yaw_rad = 0.0f;
    float self_padding_m = 0.02f;  // returns this close to the body are the body
    float stop_min_m = 0.40f;      // minimum clearance ahead of the footprint edge
    float stop_base_m = 0.30f;
    float reaction_s = 0.6f;
    float side_margin_m = 0.03f;    // corridor widening on each side
    float keep_radius_m = 1.0f;     // farther points cannot matter at 0.35 m/s
};

// This is additional clearance only, never an enable switch for the guard.
class ExtraBuffer {
public:
    static constexpr uint8_t kMaxCm = 20;

    bool configure(bool enabled, uint8_t centimeters) {
        if (centimeters > kMaxCm) return false;
        enabled_ = enabled;
        centimeters_ = centimeters;
        return true;
    }

    void observe_triangle(bool live, bool pressed, bool can_change = true) {
        if (live && pressed && released_ && can_change) enabled_ = !enabled_;
        released_ = live && !pressed;
    }

    bool enabled() const { return enabled_; }
    uint8_t centimeters() const { return centimeters_; }
    float meters() const { return enabled_ ? centimeters_ * 0.01f : 0.0f; }

private:
    bool enabled_ = false;
    bool released_ = false;
    uint8_t centimeters_ = 10;
};

struct Scan {
    static constexpr size_t kMaxPoints = 360;
    uint32_t at_us = 0;
    uint32_t seq = 0;  // 0 = no scan yet
    uint16_t count = 0;
    uint16_t observed_rays = 0;
    float x[kMaxPoints] = {};
    float y[kMaxPoints] = {};
};

// Slot i is i degrees counter-clockwise in lidar_link, as published on /scan.
// A zero range is unknown. Returns the number of kept points.
inline uint16_t build(const uint16_t* ranges_mm, size_t slots, uint32_t at_us,
                      uint32_t seq, const Geometry& g, Scan& out) {
    constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
    out.at_us = at_us;
    out.seq = seq;
    out.count = 0;
    out.observed_rays = 0;
    const float body_x = g.half_length_m + g.self_padding_m;
    const float body_y = g.half_width_m + g.self_padding_m;
    for (size_t i = 0; i < slots && out.count < Scan::kMaxPoints; ++i) {
        if (ranges_mm[i] == 0) continue;
        const float r = ranges_mm[i] * 0.001f;
        const float a = static_cast<float>(i) * kDegToRad + g.lidar_yaw_rad;
        const float x = g.lidar_x_m + r * std::cos(a);
        const float y = g.lidar_y_m + r * std::sin(a);
        if (std::fabs(x) <= body_x && std::fabs(y) <= body_y) continue;  // self
        ++out.observed_rays;
        if (std::hypot(x, y) > g.keep_radius_m + g.half_length_m) continue;
        out.x[out.count] = x;
        out.y[out.count] = y;
        ++out.count;
    }
    return out.count;
}

inline float stop_distance(float speed_mps, const Geometry& g,
                           float extra_m = 0.0f) {
    const float margin = std::clamp(extra_m, 0.0f, ExtraBuffer::kMaxCm * 0.01f);
    return std::max(g.stop_min_m, g.stop_base_m + speed_mps * g.reaction_s) + margin;
}

// True when moving as commanded would enter an obstacle within the stop
// distance. Motion away from an obstacle is never blocked.
inline bool blocks(const Scan& scan, const TwistCmd& cmd, const Geometry& g,
                   float extra_m = 0.0f) {
    const float speed = std::hypot(cmd.vx, cmd.vy);
    const bool translating = speed > 0.005f;
    const bool rotating = std::fabs(cmd.wz) > 0.02f;
    if (!translating && !rotating) return false;
    const float clearance = stop_distance(speed, g, extra_m);
    const float ux = translating ? cmd.vx / speed : 0.0f;
    const float uy = translating ? cmd.vy / speed : 0.0f;
    // Rectangle extent along and across the travel direction.
    const float along_extent = g.half_length_m * std::fabs(ux) + g.half_width_m * std::fabs(uy);
    const float across_extent = g.half_length_m * std::fabs(uy) + g.half_width_m * std::fabs(ux);
    // Circle swept by the corners when turning.
    const float sweep = std::hypot(g.half_length_m, g.half_width_m) + g.side_margin_m +
                        std::clamp(extra_m, 0.0f, ExtraBuffer::kMaxCm * 0.01f);
    for (uint16_t i = 0; i < scan.count; ++i) {
        const float px = scan.x[i];
        const float py = scan.y[i];
        if (translating) {
            const float along = px * ux + py * uy;
            const float across = std::fabs(px * uy - py * ux);
            if (along > 0.0f && along - along_extent < clearance &&
                across < across_extent + g.side_margin_m) {
                return true;
            }
        }
        if (rotating && std::hypot(px, py) < sweep) return true;
    }
    return false;
}

}  // namespace proximity
