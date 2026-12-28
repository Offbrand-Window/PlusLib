#pragma once
#include "lemlib/distance.hpp"
#include "lemlib/pose.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace lemlib::detail {
// Beam geometry is shared by the EKF, direct resets and the particle likelihood.
struct Beam {
        float ox, oy, ux, uy;
        bool alongX;
        float normal, wall;

        Beam(const Pose& p, const WallSensor& sensor, const WallConfig& cfg) {
            const float s = std::sin(p.theta), c = std::cos(p.theta);
            ox = sensor.forward * s + sensor.right * c;
            oy = sensor.forward * c - sensor.right * s;
            const float yaw = p.theta + sensor.yawDeg * 0.01745329252f;
            ux = std::sin(yaw);
            uy = std::cos(yaw);
            alongX = std::abs(ux) > std::abs(uy);
            normal = alongX ? ux : uy;
            wall = alongX ? (normal > 0 ? cfg.maxX : cfg.minX) : (normal > 0 ? cfg.maxY : cfg.minY);
        }

        float range(float cx, float cy, const WallConfig& cfg) const {
            const float x = cx + ox, y = cy + oy;
            if (x <= cfg.minX || x >= cfg.maxX || y <= cfg.minY || y >= cfg.maxY) return -1;
            const float predicted = (wall - (alongX ? x : y)) / normal;
            const float hit = alongX ? y + predicted * uy : x + predicted * ux;
            if (hit <= (alongX ? cfg.minY : cfg.minX) + cfg.cornerMargin ||
                hit >= (alongX ? cfg.maxY : cfg.maxX) - cfg.cornerMargin)
                return -1;
            return predicted;
        }
};

// Local Monte Carlo search at rest, conditioned on the independently known heading.
// The cloud is a member of the global filter, never allocated on the tracking stack.
class Relocalizer {
        static constexpr int side = 16, count = side * side;

        struct Particle {
                float x, y;
        };

        std::array<Particle, count> cloud {}, next {};
        std::array<float, count> weights {};
        std::uint32_t seed = 93761;
        float minX, maxX, minY, maxY;
        float movement = 0, rotation = 0;
        unsigned consistent = 0;

        float uniform() {
            seed = 1664525u * seed + 1013904223u;
            return float(seed >> 8) / 16777216.f;
        }
    public:
        Relocalization status {};

        void stop() { status = {}; }

        void begin(const Pose& center, float radius) {
            stop();
            minX = center.x - radius;
            maxX = center.x + radius;
            minY = center.y - radius;
            maxY = center.y + radius;
            movement = rotation = 0;
            consistent = 0;
            for (int i = 0; i < count; ++i)
                cloud[i] = {minX + (i % side + uniform()) * 2 * radius / side,
                            minY + (i / side + uniform()) * 2 * radius / side};
            status.active = true;
        }

        void checkMotion(const Pose& p, const Pose& before) {
            if (!status.active) return;
            movement += std::hypot(p.x - before.x, p.y - before.y);
            rotation += std::abs(p.theta - before.theta);
            if (movement > 0.25f || rotation > 0.017453293f) stop();
        }

        void measure(const Pose& prior, const WallConfig& cfg, const std::array<float, 4>& ranges, std::uint32_t now) {
            if (!status.active) return;
            status.ready = false;
            status.sampleMs = now;
            weights.fill(1);
            unsigned axes = 0;
            for (unsigned j = 0; j < 4; ++j) {
                if (!(ranges[j] > 0)) continue;
                const auto& sensor = cfg.sensors[j];
                Beam beam(prior, sensor, cfg);
                if (std::abs(beam.normal) < std::cos(cfg.maxAngleDeg * 0.01745329252f)) continue;
                axes |= beam.alongX ? 1 : 2;
                for (int i = 0; i < count; ++i) {
                    const float dist = beam.range(cloud[i].x, cloud[i].y, cfg);
                    const float z = (dist - ranges[j]) / sensor.sigma;
                    weights[i] *= dist > 0 ? std::exp(-0.5f * z * z) : 0;
                }
            }
            float total = 0, x = 0, y = 0;
            for (int i = 0; i < count; ++i) {
                total += weights[i];
                x += weights[i] * cloud[i].x;
                y += weights[i] * cloud[i].y;
            }
            if (axes != 3 || !(total > 0.0001f)) {
                consistent = 0;
                return;
            }
            x /= total;
            y /= total;
            float variance = 0;
            for (int i = 0; i < count; ++i) {
                const float dx = x - cloud[i].x, dy = y - cloud[i].y;
                variance += weights[i] * (dx * dx + dy * dy);
            }
            const float spread = std::sqrt(variance / total);
            const bool stable = spread <= 1.5f && std::hypot(x - status.x, y - status.y) < 0.65f;
            consistent = stable ? consistent + 1 : 0;
            status.x = x;
            status.y = y;
            status.spread = spread;
            // Do not commit a cloud pinned to the edge of the requested search region.
            status.ready = consistent >= 3 && x > minX + 1 && x < maxX - 1 && y > minY + 1 && y < maxY - 1;
            // Systematic importance resampling with bounded roughening at rest.
            const float stride = total / count, start = uniform() * stride;
            int index = 0;
            float cumulative = weights[0];
            for (int i = 0; i < count; ++i) {
                while (index + 1 < count && cumulative < start + i * stride) cumulative += weights[++index];
                next[i] = {std::clamp(cloud[index].x + (uniform() - 0.5f) * 0.9f, minX, maxX),
                           std::clamp(cloud[index].y + (uniform() - 0.5f) * 0.9f, minY, maxY)};
            }
            cloud = next;
        }
};
} // namespace lemlib::detail
