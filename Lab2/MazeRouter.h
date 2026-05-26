#pragma once

#include <vector>
#include <queue>
#include <algorithm>
#include <cmath>
#include <limits>
#include "ispdData.h"
#include "GridGraph2D.h"

namespace GlobalRouter {

/*
 * BLMR MazeRouter — Technique 2 + Technique 3 Stage 2
 *
 * Implements Dijkstra with an A* (Manhattan) heuristic, but the search
 * space is STRICTLY bounded to BBox(src, dst) + margin on each side.
 * Nodes outside this expanded box are never pushed to the priority queue.
 *
 * Performance design:
 *
 *  1. Pre-allocated dist[], visited[], parent[] arrays (numX * numY).
 *     Never reallocated after construction.
 *
 *  2. Generation-stamp trick for O(1) logical reset.
 *     Instead of memset-ing the whole grid (O(numX*numY)) or even the
 *     BBox subregion (O(margin²)) on each call, each cell stores the
 *     "generation" when it was last written.  A cell is considered
 *     unvisited/infinity if its stamp != currentGen_.
 *     This makes reset completely free — just increment currentGen_.
 *     Only cells actually pushed to the PQ are ever touched.
 *
 *  3. Strict BLMR bound enforced in the neighbour expansion loop.
 *     No node outside [bx0..bx1] × [by0..by1] is ever pushed.
 *
 *  4. Edge costs delegate to GridGraph2D::horEdgeCost / verEdgeCost,
 *     which implement the full PathFinder formula (Technique 1):
 *       Cost = BASE + h*history + p*exp(min(overflow,20))
 *
 *  5. A* heuristic: Manhattan(node, target) * BASE_COST_SCALED.
 *     The heuristic is admissible because BASE_COST=1.0 per edge and
 *     we scale by 1000 to match integer arithmetic.
 *     This keeps the PQ small and convergence fast.
 *
 * Path format: same as TwoPin::path — each RPoint is the destination
 * of a unit step from tp.from, with hori flag set correctly.
 */
class MazeRouter {
public:
    using OwnedEdgeFn = bool (*)(void* ctx,
                                 int x,
                                 int y,
                                 bool hori,
                                 int netId,
                                 int numX);

    // Configurable BLMR margins.  Adaptive routing starts local, then expands
    // only when the tighter BBox cannot find a legal path.
    static constexpr int DEFAULT_MARGIN = 25;
    static constexpr int ADAPTIVE_INITIAL_MARGIN = 5;
    static constexpr int ADAPTIVE_MARGIN_STEP = 10;
    static constexpr int ADAPTIVE_MAX_MARGIN = 50;

    // ----------------------------------------------------------------
    // Construction
    // ----------------------------------------------------------------
    MazeRouter(int numX, int numY)
        : numX_(numX), numY_(numY), total_(numX * numY),
          currentGen_(1) {
        dist_    = new long long[total_];
        visited_ = new int[total_];   // stores generation stamp, not bool
        parent_  = new int[total_];
        steps_   = new int[total_];

        // All zeros → every cell has stamp 0 < currentGen_=1 → "unvisited"
        std::fill(dist_,    dist_    + total_, kInf_);
        std::fill(visited_, visited_ + total_, 0);
        std::fill(parent_,  parent_  + total_, -1);
        std::fill(steps_,   steps_   + total_, 0);
    }

    ~MazeRouter() {
        delete[] dist_;
        delete[] visited_;
        delete[] parent_;
        delete[] steps_;
    }

    MazeRouter(const MazeRouter&)            = delete;
    MazeRouter& operator=(const MazeRouter&) = delete;

    // ----------------------------------------------------------------
    // findPath — bounded A* Dijkstra (BLMR)
    //
    // Parameters:
    //   source, target : two-pin endpoints in 2D grid coordinates
    //   graph          : congestion map (owns edge cost formula)
    //   path           : output; filled with RPoints from src to dst
    //   minWidth       : kept for API compatibility (cost is in graph)
    //   hWeight        : PathFinder history weight (from RRREngine)
    //   pWeight        : PathFinder present-penalty weight
    //   margin         : BBox expansion in grid tiles (default 15)
    //
    // Returns true if a path was found inside the bounded region.
    // ----------------------------------------------------------------
    bool findPath(ISPDParser::Point source,
                  ISPDParser::Point target,
                  GridGraph2D&      graph,
                  std::vector<ISPDParser::RPoint>& path,
                  int    minWidth,
                  double hWeight = 1.0,
                  double pWeight = 1.0,
                  int    margin  = DEFAULT_MARGIN,
                  int    maxLength = -1,
                  bool   madeOfCost = false,
                  int    ownerNetId = -1,
                  void*  ownerCtx = nullptr,
                  OwnedEdgeFn ownedEdgeFn = nullptr) {

        // Trivial case
        if (source.x == target.x && source.y == target.y) {
            path.clear();
            return true;
        }

        const int manhST = std::abs(source.x - target.x)
                         + std::abs(source.y - target.y);
        if (maxLength >= 0 && maxLength < manhST) return false;

        // ---- Step 1: compute BLMR bounding box -----------------------
        const int bx0 = std::max(0,        std::min(source.x, target.x) - margin);
        const int bx1 = std::min(numX_ - 1, std::max(source.x, target.x) + margin);
        const int by0 = std::max(0,        std::min(source.y, target.y) - margin);
        const int by1 = std::min(numY_ - 1, std::max(source.y, target.y) + margin);

        // ---- Step 2: O(1) logical reset via generation stamp ---------
        // We use TWO stamps per call:
        //   currentGen_ - 1 = "seen but not settled" (dist valid, may improve)
        //   currentGen_     = "settled / finalised"  (optimal dist found)
        // So we bump by 2 each call to avoid collision with the prior call.
        if (currentGen_ >= kMaxGen_ - 1) {
            std::fill(visited_, visited_ + total_, 0);
            currentGen_ = 2;
        } else {
            currentGen_ += 2;
        }

        // ---- Step 3: priority queue setup ----------------------------
        // PQ stores (f_score, flat_index).  f = g + h.
        using PQItem = std::pair<long long, int>;
        std::priority_queue<PQItem,
                            std::vector<PQItem>,
                            std::greater<PQItem>> pq;

        const int srcIdx = source.y * numX_ + source.x;
        const int tgtIdx = target.y * numX_ + target.x;

        // Initialise source
        dist_[srcIdx]    = 0;
        visited_[srcIdx] = currentGen_ - 1; // stamped but NOT settled
        parent_[srcIdx]  = -1;
        steps_[srcIdx]   = 0;
        pq.push({heur(source.x, source.y, target.x, target.y), srcIdx});

        // Neighbour offsets: right, left, up, down
        static constexpr int DX[4] = { 1, -1,  0,  0 };
        static constexpr int DY[4] = { 0,  0,  1, -1 };

        bool found = false;

        // ---- Step 4: Dijkstra / A* loop ------------------------------
        while (!pq.empty()) {
            const long long fCur = pq.top().first;
            const int       idx  = pq.top().second;
            pq.pop();
            (void)fCur;

            // "Settled" check: we mark a node settled by setting its
            // stamp to currentGen_ (= "this generation, finalised").
            if (visited_[idx] == currentGen_) continue; // already settled
            visited_[idx] = currentGen_;                // mark settled now

            if (idx == tgtIdx) { found = true; break; }

            const int cx = idx % numX_;
            const int cy = idx / numX_;

            for (int d = 0; d < 4; ++d) {
                const int nx = cx + DX[d];
                const int ny = cy + DY[d];

                // ---- BLMR hard bound — strict enforcement ----
                if (nx < bx0 || nx > bx1 || ny < by0 || ny > by1) continue;

                const int nIdx = ny * numX_ + nx;

                // If already settled this generation, skip
                if (visited_[nIdx] == currentGen_) continue;

                const int newSteps = steps_[idx] + 1;
                if (maxLength >= 0) {
                    const int remaining = std::abs(nx - target.x)
                                        + std::abs(ny - target.y);
                    if (newSteps + remaining > maxLength) continue;
                }

                // Edge cost (PathFinder formula via GridGraph2D)
                const double rawCost = edgeCostBetween(cx, cy, nx, ny,
                                                       graph, hWeight, pWeight,
                                                       minWidth, madeOfCost,
                                                       ownerNetId, ownerCtx,
                                                       ownedEdgeFn);
                const long long newG = dist_[idx]
                                     + static_cast<long long>(rawCost * 1000.0);

                // First touch this generation OR better path found
                const bool firstTouch = (visited_[nIdx] != currentGen_ - 1);
                if (firstTouch || newG < dist_[nIdx]) {
                    dist_[nIdx]    = newG;
                    parent_[nIdx]  = idx;
                    steps_[nIdx]   = newSteps;
                    // Mark as "seen but not settled" (currentGen_-1)
                    if (firstTouch) visited_[nIdx] = currentGen_ - 1;
                    const long long fScore = newG + heur(nx, ny, target.x, target.y);
                    pq.push({fScore, nIdx});
                }
            }
        }

        if (!found) return false;
        return reconstructPath(source, target, path);
    }

    // ----------------------------------------------------------------
    // findPathAdaptive — retry BLMR with gradually expanding margins.
    //
    // This keeps common short/local reroutes cheap (margin=5) while still
    // allowing difficult nets to detour farther out when needed.  The
    // reconstructed path format is exactly the same as findPath().
    // ----------------------------------------------------------------
    bool findPathAdaptive(ISPDParser::Point source,
                          ISPDParser::Point target,
                          GridGraph2D&      graph,
                          std::vector<ISPDParser::RPoint>& path,
                          int    minWidth,
                          double hWeight = 1.0,
                          double pWeight = 1.0,
                          int    initialMargin = ADAPTIVE_INITIAL_MARGIN,
                          int    marginStep = ADAPTIVE_MARGIN_STEP,
                          int    maxMargin = ADAPTIVE_MAX_MARGIN,
                          int    maxLength = -1,
                          bool   madeOfCost = false,
                          int    ownerNetId = -1,
                          void*  ownerCtx = nullptr,
                          OwnedEdgeFn ownedEdgeFn = nullptr) {
        if (initialMargin < 0) initialMargin = 0;
        if (marginStep <= 0) marginStep = ADAPTIVE_MARGIN_STEP;
        if (maxMargin < initialMargin) maxMargin = initialMargin;

        std::vector<ISPDParser::RPoint> candidate;
        std::vector<ISPDParser::RPoint> bestPath;
        long long bestScore = kInf_;

        for (int margin = initialMargin; margin <= maxMargin; margin += marginStep) {
            candidate.clear();
            if (findPath(source, target, graph, candidate, minWidth,
                         hWeight, pWeight, margin, maxLength, madeOfCost,
                         ownerNetId, ownerCtx, ownedEdgeFn)) {
                long long score = pathOverflowScore(candidate, graph, minWidth,
                                                    ownerNetId, ownerCtx,
                                                    ownedEdgeFn, numX_);
                if (score < bestScore) {
                    bestScore = score;
                    bestPath = candidate;
                    if (score == static_cast<long long>(candidate.size())) break;
                }
            }
        }

        // Ensure the exact max is tried when the step sequence skips it.
        if ((maxMargin - initialMargin) % marginStep != 0) {
            candidate.clear();
            if (findPath(source, target, graph, candidate, minWidth,
                         hWeight, pWeight, maxMargin, maxLength, madeOfCost,
                         ownerNetId, ownerCtx, ownedEdgeFn)) {
                long long score = pathOverflowScore(candidate, graph, minWidth,
                                                    ownerNetId, ownerCtx,
                                                    ownedEdgeFn, numX_);
                if (score < bestScore) {
                    bestScore = score;
                    bestPath = candidate;
                }
            }
        }

        if (bestPath.empty()) {
            path.clear();
            return false;
        }

        path.swap(bestPath);
        return true;
    }

private:
    const int numX_, numY_, total_;

    long long* dist_;
    int*       visited_;  // generation stamp: currentGen_ = settled,
                          //                   currentGen_-1 = seen-not-settled,
                          //                   anything else = untouched
    int*       parent_;
    int*       steps_;

    int currentGen_;
    static constexpr int       kMaxGen_ = std::numeric_limits<int>::max() - 1;
    static constexpr long long kInf_    = std::numeric_limits<long long>::max() / 2;

    // ----------------------------------------------------------------
    // A* heuristic: admissible lower bound = Manhattan * base_cost.
    // BASE_COST = 1.0, scaled by 1000 to match integer dist_ units.
    // ----------------------------------------------------------------
    static inline long long heur(int x, int y, int tx, int ty) {
        return static_cast<long long>(std::abs(x - tx) + std::abs(y - ty))
               * 1000LL;
    }

    // ----------------------------------------------------------------
    // Edge cost dispatcher — selects the correct GridGraph2D getter.
    //
    // GridGraph2D convention (lower-left origin):
    //   horEdgeCost(x, y) represents the edge (x,y)→(x+1,y)
    //   verEdgeCost(x, y) represents the edge (x,y)→(x,y+1)
    //
    // So:
    //   moving right  (tx=cx+1): key = (cx, cy)
    //   moving left   (tx=cx-1): key = (cx-1, cy)  i.e. (tx, cy)
    //   moving up     (ty=cy+1): key = (cx, cy)
    //   moving down   (ty=cy-1): key = (cx, cy-1)  i.e. (cx, ty)
    // ----------------------------------------------------------------
    static inline double edgeCostBetween(int cx, int cy, int nx, int ny,
                                         GridGraph2D& graph,
                                         double hWeight, double pWeight,
                                         int demand,
                                         bool madeOfCost,
                                         int ownerNetId,
                                         void* ownerCtx,
                                         OwnedEdgeFn ownedEdgeFn) {
        int ex = (nx != cx) ? std::min(cx, nx) : cx;
        int ey = (nx != cx) ? cy : std::min(cy, ny);
        bool hori = (nx != cx);
        int effectiveDemand = demand;
        if (ownerNetId >= 0 && ownedEdgeFn &&
            ownedEdgeFn(ownerCtx, ex, ey, hori, ownerNetId, graph.getNumX())) {
            effectiveDemand = 0;
        }

        if (madeOfCost) {
            int used = hori ? graph.getHorDemand(ex, ey)
                            : graph.getVerDemand(ex, ey);
            int cap = hori ? graph.getHorCapacity(ex, ey)
                           : graph.getVerCapacity(ex, ey);
            return GridGraph2D::BASE_COST +
                   pWeight * ((used + effectiveDemand > cap) ? 1.0 : 0.0);
        }

        return hori ? graph.horEdgeCost(ex, ey, hWeight, pWeight, effectiveDemand)
                    : graph.verEdgeCost(ex, ey, hWeight, pWeight, effectiveDemand);
    }

    static inline long long pathOverflowScore(const std::vector<ISPDParser::RPoint>& path,
                                              const GridGraph2D& graph,
                                              int demand,
                                              int ownerNetId,
                                              void* ownerCtx,
                                              OwnedEdgeFn ownedEdgeFn,
                                              int numX) {
        long long totalOverflow = 0;
        int maxOverflow = 0;

        for (const ISPDParser::RPoint& rp : path) {
            int effectiveDemand = demand;
            if (ownerNetId >= 0 && ownedEdgeFn &&
                ownedEdgeFn(ownerCtx, rp.x, rp.y, rp.hori, ownerNetId, numX)) {
                effectiveDemand = 0;
            }
            int before;
            int after;
            if (rp.hori) {
                int used = graph.getHorDemand(rp.x, rp.y);
                int cap = graph.getHorCapacity(rp.x, rp.y);
                before = used - cap;
                after = used + effectiveDemand - cap;
            } else {
                int used = graph.getVerDemand(rp.x, rp.y);
                int cap = graph.getVerCapacity(rp.x, rp.y);
                before = used - cap;
                after = used + effectiveDemand - cap;
            }
            int delta = std::max(0, after) - std::max(0, before);
            if (delta > 0) {
                totalOverflow += delta;
                if (delta > maxOverflow) maxOverflow = delta;
            }
        }

        return totalOverflow * 1000000000LL
             + static_cast<long long>(maxOverflow) * 1000000LL
             + static_cast<long long>(path.size());
    }

    // ----------------------------------------------------------------
    // Reconstruct path by walking parent[] pointers from target to source.
    // ----------------------------------------------------------------
    bool reconstructPath(ISPDParser::Point source,
                         ISPDParser::Point target,
                         std::vector<ISPDParser::RPoint>& path) {
        path.clear();

        // Collect flat indices from target back to source
        std::vector<int> chain;
        chain.reserve(std::abs(source.x - target.x)
                    + std::abs(source.y - target.y) + 4);

        int idx = target.y * numX_ + target.x;
        const int srcIdx = source.y * numX_ + source.x;
        while (idx != srcIdx && idx != -1) {
            chain.push_back(idx);
            idx = parent_[idx];
        }
        if (idx == -1 && srcIdx != target.y * numX_ + target.x) return false;
        std::reverse(chain.begin(), chain.end());

        // Convert to RPoints (source is implicit in TwoPin::from)
        path.reserve(chain.size());
        int prevIdx = srcIdx;
        for (int curIdx : chain) {
            const int cx = curIdx % numX_;
            const int cy = curIdx / numX_;
            const int px = prevIdx % numX_;
            const int py = prevIdx / numX_;
            const bool isHori = (cy == py);
            
            // 【關鍵修正】必須取起點與終點的最小值，這才是 COLA 認可的 Edge 座標
            int minX = std::min(cx, px);
            int minY = std::min(cy, py);
            
            path.emplace_back(minX, minY, 0, isHori);
            prevIdx = curIdx;
        }

        return true;
    }
};

} // namespace GlobalRouter
