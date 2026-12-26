// Internal geometry for PlusLib coordinate pursuit. Units: inches; angles: compass radians.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace pluslib_detail {
struct XY {
        float x, y;
};

struct ArcNode {
        XY p;
        float s, totalTurn;
};

inline float distance(XY a, XY b) { return std::hypot(a.x - b.x, a.y - b.y); }

inline bool finite(XY p) { return std::isfinite(p.x) && std::isfinite(p.y); }

// Ordered projections: advance only to a neighboring segment, never globally snap to a
// different branch at a crossing. Each successful advance amortizes across the whole run.
class Route {
    public:
        std::vector<ArcNode> nodes;
        std::size_t segment = 0;
        float s = 0;

        bool append(XY p) {
            if (!finite(p)) return false;
            if (nodes.empty()) {
                nodes.push_back({p, 0, 0});
                return true;
            }
            const float length = distance(p, nodes.back().p);
            if (length <= 1e-4f) return true;
            const float next = nodes.back().s + length;
            if (!std::isfinite(next) || next <= nodes.back().s) return false;
            // Store prefix sums so selecting a target stays O(log n) even on dense splines.
            auto& b = nodes.back();
            if (nodes.size() > 1) {
                const auto a = nodes[nodes.size() - 2].p;
                const float ax = b.p.x - a.x, ay = b.p.y - a.y;
                const float bx = p.x - b.p.x, by = p.y - b.p.y;
                const float turn = std::atan2(ax * by - ay * bx, ax * bx + ay * by);
                if (!std::isfinite(turn)) return false;
                b.totalTurn += std::fabs(turn);
            }
            nodes.push_back({p, next, b.totalTurn});
            return true;
        }

        float length() const { return nodes.back().s; }

        float project(std::size_t i, XY p) const {
            const auto &a = nodes[i], &b = nodes[i + 1];
            const float length = distance(a.p, b.p);
            return std::clamp((p.x - a.p.x) * ((b.p.x - a.p.x) / length) + (p.y - a.p.y) * ((b.p.y - a.p.y) / length),
                              0.f, length) /
                   length;
        }

        XY mix(std::size_t i, float t) const {
            const auto a = nodes[i].p, b = nodes[i + 1].p;
            return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
        }

        void advance(XY p, float lookahead) {
            advanceWithLookahead(p, [lookahead](std::size_t) { return lookahead; });
        }

        // A single odometry sample can traverse several short segments. Use the
        // current segment's gate after each transition, not the old leg's gate.
        template <typename LookaheadAt> void advanceWithLookahead(XY p, LookaheadAt lookaheadAt) {
            while (segment + 1 < nodes.size()) {
                const auto &a = nodes[segment], &b = nodes[segment + 1];
                const float t = project(segment, p);
                s = std::max(s, a.s + (b.s - a.s) * t);
                if (segment + 2 >= nodes.size()) break;
                const float tNext = project(segment + 1, p);
                // The proximity gate bounds corner cutting. Strict inequality prevents an
                // overlapping return leg from winning on a tie before reaching the cusp.
                if (t >= 1.f || (t > 0.99f && distance(b.p, p) < 0.025f) ||
                    (distance(b.p, p) <= lookaheadAt(segment) && tNext > 0.f &&
                     distance(mix(segment + 1, tNext), p) + 1e-4f < distance(mix(segment, t), p))) {
                    s = std::max(s, b.s);
                    ++segment;
                } else break;
            }
        }

        // Arc-length lookahead (not waypoint index): sparse and dense samplings of a
        // straight line produce the same carrot. Do not look through a hairpin or tiny loop.
        XY carrot(float lookahead) const {
            float want = std::min(s + lookahead, length());
            const auto first = nodes.begin() + segment + 1;
            const auto cap = std::upper_bound(first, nodes.end(), nodes[segment].totalTurn + 1.75f,
                                              [](float turn, const ArcNode& a) { return turn < a.totalTurn; });
            if (cap != nodes.end()) want = std::min(want, cap->s);
            const auto end =
                std::lower_bound(first, nodes.end(), want, [](const ArcNode& a, float at) { return a.s < at; });
            if (end == nodes.end()) return nodes.back().p;
            const auto i = static_cast<std::size_t>(end - nodes.begin() - 1);
            return mix(i, std::clamp((want - nodes[i].s) / (end->s - nodes[i].s), 0.f, 1.f));
        }
};

// Positive curvature is clockwise for LemLib's 0 = +Y, 90 = +X heading convention.
inline float curvature(XY p, float heading, XY target) {
    const float dx = target.x - p.x, dy = target.y - p.y, d2 = dx * dx + dy * dy;
    return d2 < 1e-8f ? 0.f : 2.f * (std::cos(heading) * dx - std::sin(heading) * dy) / d2;
}
} // namespace pluslib_detail
