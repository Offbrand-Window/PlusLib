#pragma once

#include <algorithm>
#include <cmath>
#include "lemlib/distance.hpp"
#include "lemlib/pose.hpp"
#include "pros/distance.h"
#include "relocalization.hpp"

namespace lemlib::detail {
// Pose lives in odometry. Its covariance is in field inches and clockwise radians.
class WallFilter {
        using Vector = std::array<double, 3>;
        using Matrix = std::array<Vector, 3>;
        static constexpr double rad = 0.017453292519943295;

        static constexpr double square(double x) { return x * x; }

        WallConfig cfg;
        Matrix p {};
        std::uint32_t lastSample = 0;
        bool sampleNow = true;

        // Apply A P A^T, preserving symmetry even over long runs.
        static Matrix transform(const Matrix& a, const Matrix& covariance) {
            Matrix ap {}, result {};
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    for (int k = 0; k < 3; ++k) ap[i][j] += a[i][k] * covariance[k][j];
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j <= i; ++j) {
                    for (int k = 0; k < 3; ++k) result[i][j] += ap[i][k] * a[j][k];
                    result[j][i] = result[i][j];
                }
            return result;
        }

        void predict(double dx, double dy, double turn) {
            // For the existing midpoint integration d(dx,dy)/d(theta) = (dy,-dx).
            const Matrix f {{{1, 0, dy}, {0, 1, -dx}, {0, 0, 1}}};
            p = transform(f, p);
            const double travel = std::hypot(dx, dy);
            // A small time floor at 100 Hz lets fresh observations correct drift after a stop.
            const double q = square(cfg.positionNoise) * (travel + 0.01);
            p[0][0] += q;
            p[1][1] += q;
            p[2][2] += square(cfg.turnNoiseDeg * rad) * (std::abs(turn) / rad + 0.01);
        }

        bool correct(Pose& pose, const WallSensor& sensor, float range) {
            if (!(range > 0)) return false;
            const Beam beam(pose, sensor, cfg);
            const double ox = beam.ox, oy = beam.oy, ux = beam.ux, uy = beam.uy, u = beam.normal;
            const bool alongX = beam.alongX;
            if (std::abs(u) < std::cos(cfg.maxAngleDeg * rad)) return false;
            const double expected = beam.range(pose.x, pose.y, cfg);
            if (!(expected > 0)) return false;
            const double residual = range - expected;
            const double correction = -u * residual;
            if (std::abs(correction) > cfg.maxError) return false;
            if (cfg.mode == WallMode::Reset) {
                (alongX ? pose.x : pose.y) += correction;
                return true;
            }

            // h = (wall - center - offset)/u. Both offset and beam rotate with the robot.
            const double dOffset = alongX ? oy : -ox;
            const double du = alongX ? uy : -ux;
            Vector h {0, 0, -(dOffset + expected * du) / u};
            h[alongX ? 0 : 1] = -1 / u;
            const double r = square(sensor.sigma);
            Vector gain {};
            double innovation = r;
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) gain[i] += p[i][j] * h[j];
                innovation += h[i] * gain[i];
            }
            if (!(innovation > 0) || !std::isfinite(innovation) || square(residual) > 9 * innovation) return false;
            for (auto& k : gain) k /= innovation;

            // Joseph covariance update retains positive semidefiniteness.
            Matrix a {};
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) a[i][j] = (i == j) - gain[i] * h[j];
            p = transform(a, p);
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) p[i][j] += r * gain[i] * gain[j];
            pose.x += gain[0] * residual;
            pose.y += gain[1] * residual;
            pose.theta += gain[2] * residual;
            return true;
        }
    public:
        WallStats stats {};
        Relocalizer search;

        bool fresh(std::uint32_t now) const {
            return search.status.ready && now - search.status.sampleMs <= std::min<std::uint32_t>(cfg.periodMs, 250);
        }

        bool enable(const WallConfig& config) {
            const auto positive = [](float v) { return std::isfinite(v) && v > 0; };
            if (!positive(config.maxX - config.minX) || !positive(config.maxY - config.minY) ||
                !(config.cornerMargin >= 0 &&
                  2 * config.cornerMargin < std::min(config.maxX - config.minX, config.maxY - config.minY)) ||
                config.minMm < 20 || config.maxMm > 2000 || config.minMm >= config.maxMm || config.minConfidence < 0 ||
                config.minConfidence > 63 || config.periodMs < 10 ||
                !(config.maxAngleDeg > 0 && config.maxAngleDeg < 45) || !positive(config.maxError) ||
                !positive(config.initialPositionSigma) || !positive(config.initialHeadingSigmaDeg) ||
                !positive(config.positionNoise) || !positive(config.turnNoiseDeg))
                return false;
            std::array<bool, 22> used {};
            bool any = false;
            for (const auto& sensor : config.sensors) {
                if (!sensor.port) continue;
                if (sensor.port > 21 || used[sensor.port] || !positive(sensor.sigma) || !std::isfinite(sensor.right) ||
                    !std::isfinite(sensor.forward) || !std::isfinite(sensor.yawDeg))
                    return false;
                any = used[sensor.port] = true;
            }
            if (!any) return false;
            cfg = config;
            stats = {.enabled = true};
            reset();
            return true;
        }

        WallStats snapshot() const {
            auto value = stats;
            if (!stats.enabled) value.activeMask = 0;
            for (unsigned i = 0; i < cfg.sensors.size(); ++i)
                if (!cfg.sensors[i].port) value.activeMask &= ~(1u << i);
            if (stats.enabled && cfg.mode == WallMode::ExtendedKalman) {
                value.sigmaX = std::sqrt(p[0][0]);
                value.sigmaY = std::sqrt(p[1][1]);
                value.sigmaHeading = std::sqrt(p[2][2]) / rad;
            }
            return value;
        }

        void reset() {
            search.stop();
            p = {};
            p[0][0] = p[1][1] = square(cfg.initialPositionSigma);
            p[2][2] = square(cfg.initialHeadingSigmaDeg * rad);
            sampleNow = true;
        }

        void update(Pose& pose, const Pose& previous, std::uint32_t now) {
            if (!stats.enabled || !std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta))
                return;
            search.checkMotion(pose, previous);
            if (cfg.mode == WallMode::ExtendedKalman)
                predict(pose.x - previous.x, pose.y - previous.y, pose.theta - previous.theta);
            if (!sampleNow && now - lastSample < cfg.periodMs) return;
            lastSample = now;
            sampleNow = false;
            std::array<float, 4> ranges {};
            for (unsigned i = 0; i < cfg.sensors.size(); ++i) {
                const auto& sensor = cfg.sensors[i];
                if (!sensor.port || !(stats.activeMask & (1u << i))) continue;
                const auto mm = pros::c::distance_get(sensor.port);
                if (mm < cfg.minMm || mm > cfg.maxMm) continue;
                if (mm > 200 && cfg.minConfidence) {
                    const auto quality = pros::c::distance_get_confidence(sensor.port);
                    if (quality < cfg.minConfidence || quality > 63) continue;
                }
                ranges[i] = mm / 25.4f;
            }
            search.measure(pose, cfg, ranges, now);
            for (unsigned i = 0; i < cfg.sensors.size(); ++i) {
                const auto& sensor = cfg.sensors[i];
                if (!sensor.port || !(stats.activeMask & (1u << i))) continue;
                if (correct(pose, sensor, ranges[i])) ++stats.accepted[i];
                else ++stats.rejected[i];
            }
        }
};
} // namespace lemlib::detail
