#pragma once

#include <vector>
#include <limits>
#include <cmath>
#include <algorithm>
#include "ispdData.h"
#include "GridGraph2D.h"

namespace GlobalRouter {

/*
 * MonotonicRouter — Technique 3, Stage 1
 *
 * Routes a two-pin net using monotone DP: the path may only move
 * in the direction of the target, never away from it.
 *
 *   dx_sign = sign(tx - sx),  dy_sign = sign(ty - sy)
 *   All intermediate steps:   ix in [0, |dx|],  iy in [0, |dy|]
 *
 * This covers ALL monotone routes: L-shapes, Z-shapes (exactly two
 * turns), and any staircase combination.  It does NOT cover paths
 * that need to detour around an obstacle — that is MazeRouter's job.
 *
 * Algorithm:
 *   DP on a (ny × nx) local grid.  dp[iy][ix] = min cost to reach
 *   the cell (sx + ix*dx_sign, sy + iy*dy_sign).
 *   Transitions: move right (+ix) or move up (+iy).
 *
 *   Edge cost uses GridGraph2D::horEdgeCost / verEdgeCost, which
 *   implement the full PathFinder formula (Technique 1).
 *
 * Performance:
 *   O((|Δx|+1)·(|Δy|+1)) — no priority queue, fully cache-friendly.
 *   Internal dp/par vectors are reused via resize() to avoid
 *   repeated heap allocation across thousands of net calls.
 *
 * Usage:
 *   MonotonicRouter mr;
 *   bool ok = mr.route(tp, graph, hWeight, pWeight, path);
 *   if (ok && !pathHasOverflow(path, graph)) acceptPath(path);
 */
class MonotonicRouter {
public:
    MonotonicRouter() = default;

    // ----------------------------------------------------------------
    // route — find the minimum-cost monotone path
    //
    // Returns true  and fills `path` if a monotone path exists.
    // Returns false if source == target (trivially routed, path empty).
    //
    // `path` has the same semantics as TwoPin::path:
    //   each RPoint is the DESTINATION of a unit step, starting from
    //   tp.from. The hori flag indicates the direction of that step.
    // ----------------------------------------------------------------
    bool route(const ISPDParser::TwoPin& tp,
               GridGraph2D&              graph,
               double                    hWeight,
               double                    pWeight,
               std::vector<ISPDParser::RPoint>& path) {

        const int sx = tp.from.x, sy = tp.from.y;
        const int tx = tp.to.x,   ty = tp.to.y;

        if (sx == tx && sy == ty) {
            path.clear();
            return true;   // trivially done — same tile
        }

        // Local grid dimensions (include both endpoints)
        const int nx = std::abs(tx - sx) + 1;  // number of x-positions
        const int ny = std::abs(ty - sy) + 1;  // number of y-positions

        // Direction sign: +1 if target is right/up, -1 if left/down
        const int dx = (tx >= sx) ? 1 : -1;
        const int dy = (ty >= sy) ? 1 : -1;
        const int demand = tp.parNet->minimumWidth + 1;

        // ---- Resize working buffers (no realloc if already large enough) ---
        const int cells = nx * ny;
        dpBuf_.assign(cells, inf());
        parBuf_.assign(cells, 0);

        dpBuf_[0] = 0.0;

        // ---- Forward DP -------------------------------------------------
        for (int iy = 0; iy < ny; ++iy) {
            for (int ix = 0; ix < nx; ++ix) {
                const int pos = iy * nx + ix;
                if (dpBuf_[pos] >= inf()) continue;

                // Global grid coords for this cell
                const int gx = sx + ix * dx;
                const int gy = sy + iy * dy;

                // --- Transition: move in x-direction (horizontal edge) ---
                if (ix + 1 < nx) {
                    // Edge key: the lower-x endpoint of the horizontal segment
                    // If dx=+1: edge is (gx, gy) -> (gx+1, gy),  key = (gx, gy)
                    // If dx=-1: edge is (gx-1, gy) -> (gx, gy),  key = (gx-1, gy)
                    const int ex = (dx > 0) ? gx : gx - 1;
                    const double c = dpBuf_[pos] + graph.horEdgeCost(ex, gy, hWeight, pWeight, demand);
                    const int npos = iy * nx + (ix + 1);
                    if (c < dpBuf_[npos]) {
                        dpBuf_[npos] = c;
                        parBuf_[npos] = 'H';
                    }
                }

                // --- Transition: move in y-direction (vertical edge) ---
                if (iy + 1 < ny) {
                    // Edge key: the lower-y endpoint of the vertical segment
                    // If dy=+1: edge is (gx, gy) -> (gx, gy+1),  key = (gx, gy)
                    // If dy=-1: edge is (gx, gy-1) -> (gx, gy),  key = (gx, gy-1)
                    const int ey = (dy > 0) ? gy : gy - 1;
                    const double c = dpBuf_[pos] + graph.verEdgeCost(gx, ey, hWeight, pWeight, demand);
                    const int npos = (iy + 1) * nx + ix;
                    if (c < dpBuf_[npos]) {
                        dpBuf_[npos] = c;
                        parBuf_[npos] = 'V';
                    }
                }
            }
        }

        // Check reachability
        const int endPos = (ny - 1) * nx + (nx - 1);
        if (dpBuf_[endPos] >= inf()) return false;

        // ---- Traceback --------------------------------------------------
        // Walk backwards from (nx-1, ny-1) to (0, 0) collecting steps.
        // Each step records where we *arrived* (in global coords).
        std::vector<ISPDParser::RPoint> rev;
        rev.reserve(static_cast<size_t>(nx + ny - 2));

        int ix = nx - 1, iy = ny - 1;
        while (ix != 0 || iy != 0) {
            const char dir = parBuf_[iy * nx + ix];
            const int gx   = sx + ix * dx;
            const int gy   = sy + iy * dy;

            if (dir == 'H') {
                int prev_gx = sx + (ix - 1) * dx; // 走這步之前的 X
                rev.emplace_back(std::min(gx, prev_gx), gy, 0, true);
                --ix;
            } else if (dir == 'V') {
                int prev_gy = sy + (iy - 1) * dy; // 走這步之前的 Y
                rev.emplace_back(gx, std::min(gy, prev_gy), 0, false);
                --iy;
            } else {
                return false;
            }
        }

        std::reverse(rev.begin(), rev.end());
        path.swap(rev);
        return true;
    }

private:
    // Reusable working buffers — persist across calls to avoid repeated alloc
    std::vector<double> dpBuf_;
    std::vector<char>   parBuf_;

    static double inf() { return std::numeric_limits<double>::max() / 2.0; }
};

} // namespace GlobalRouter
