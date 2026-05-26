#pragma once

#include <vector>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <algorithm>
#include "ispdData.h"

namespace GlobalRouter {

/*
 * 2D routing congestion map.
 *
 * Memory layout (all 1D, row-major):  index = y * numX + x
 *
 * Each grid cell (x,y) represents two edges:
 *   - Horizontal edge: (x,y) -> (x+1, y)
 *   - Vertical   edge: (x,y) -> (x,   y+1)
 *
 * Cost Model (PathFinder / NCTU-GR 2.0):
 *   edgeCost = BASE_COST
 *            + h * historyCost[e]          // accumulated congestion memory
 *            + p * presentPenalty(e)       // exponential present congestion
 *
 *   presentPenalty(e):
 *     let util = demand / capacity
 *     if util <= 1.0  -> 0  (no penalty below capacity)
 *     else            -> exp(overflow)  where overflow = demand - capacity
 *
 * historyCost[e] is incremented every RRR iteration for every edge that is
 * still overflowed at the END of that iteration. It NEVER resets to zero.
 */
class GridGraph2D {
public:
    // ------------------------------------------------------------------
    // Cost function parameters
    // ------------------------------------------------------------------
    static constexpr double BASE_COST = 1.0;   // unit wire cost per edge

    // ------------------------------------------------------------------
    // Construction / destruction
    // ------------------------------------------------------------------
    GridGraph2D()
        : numX(0), numY(0), numLayers(0), size(0),
          horCapacity(nullptr), verCapacity(nullptr),
          horDemand(nullptr),   verDemand(nullptr),
          horHistory(nullptr),  verHistory(nullptr) {}

    ~GridGraph2D() { cleanup(); }

    // Non-copyable (owns raw arrays)
    GridGraph2D(const GridGraph2D&)            = delete;
    GridGraph2D& operator=(const GridGraph2D&) = delete;

    // ------------------------------------------------------------------
    // Initialization
    // ------------------------------------------------------------------
    void initialize(const ISPDParser::ispdData& data) {
        numX      = data.numXGrid;
        numY      = data.numYGrid;
        numLayers = data.numLayer;
        size      = numX * numY;

        if (horCapacity) cleanup();

        horCapacity = new int[size];
        verCapacity = new int[size];
        horDemand   = new int[size];
        verDemand   = new int[size];
        horHistory  = new float[size];   // float saves bandwidth vs double
        verHistory  = new float[size];

        std::memset(horCapacity, 0, size * sizeof(int));
        std::memset(verCapacity, 0, size * sizeof(int));
        std::memset(horDemand,   0, size * sizeof(int));
        std::memset(verDemand,   0, size * sizeof(int));
        std::memset(horHistory,  0, size * sizeof(float));
        std::memset(verHistory,  0, size * sizeof(float));

        // Aggregate per-layer capacities into 2D sums
        for (int layer = 0; layer < numLayers; ++layer) {
            int hc = data.horizontalCapacity[layer];
            int vc = data.verticalCapacity[layer];
            for (int i = 0; i < size; ++i) {
                horCapacity[i] += hc;
                verCapacity[i] += vc;
            }
        }
    }

    // Apply per-edge capacity overrides from the benchmark file
    void applyCapacityAdjustments(const ISPDParser::ispdData& data) {
        for (const auto* adj : data.capacityAdjs) {
            int x1 = std::get<0>(adj->grid1);
            int y1 = std::get<1>(adj->grid1);
            int z1 = std::get<2>(adj->grid1) - 1;
            int x2 = std::get<0>(adj->grid2);
            int y2 = std::get<1>(adj->grid2);
            int z2 = std::get<2>(adj->grid2) - 1;
            if (z1 != z2 || z1 < 0 || z1 >= numLayers) continue;

            int reducedCap = adj->reducedCapacityLevel;

            if (x1 == x2 && std::abs(y1 - y2) == 1) {
                // Vertical edge
                int idx = std::min(y1, y2) * numX + x1;
                verCapacity[idx] += reducedCap - data.verticalCapacity[z1];
                if (verCapacity[idx] < 0) verCapacity[idx] = 0;
            } else if (y1 == y2 && std::abs(x1 - x2) == 1) {
                // Horizontal edge
                int idx = y1 * numX + std::min(x1, x2);
                horCapacity[idx] += reducedCap - data.horizontalCapacity[z1];
                if (horCapacity[idx] < 0) horCapacity[idx] = 0;
            }
        }
    }

    // ------------------------------------------------------------------
    // Demand (capacity usage) — called by routers when adding/removing nets
    // ------------------------------------------------------------------
    inline int  getHorDemand(int x, int y) const { return horDemand[y * numX + x]; }
    inline int  getVerDemand(int x, int y) const { return verDemand[y * numX + x]; }

    inline void setHorDemand(int x, int y, int v) { horDemand[y * numX + x] = v; }
    inline void setVerDemand(int x, int y, int v) { verDemand[y * numX + x] = v; }

    inline void addHorDemand(int x, int y, int delta) { horDemand[y * numX + x] += delta; }
    inline void addVerDemand(int x, int y, int delta) { verDemand[y * numX + x] += delta; }

    // ------------------------------------------------------------------
    // Capacity
    // ------------------------------------------------------------------
    inline int getHorCapacity(int x, int y) const { return horCapacity[y * numX + x]; }
    inline int getVerCapacity(int x, int y) const { return verCapacity[y * numX + x]; }

    // ------------------------------------------------------------------
    // Overflow query  (> 0 means congested)
    // ------------------------------------------------------------------
    inline int getHorOverflow(int x, int y) const {
        int ov = horDemand[y * numX + x] - horCapacity[y * numX + x];
        return ov > 0 ? ov : 0;
    }
    inline int getVerOverflow(int x, int y) const {
        int ov = verDemand[y * numX + x] - verCapacity[y * numX + x];
        return ov > 0 ? ov : 0;
    }

    // ------------------------------------------------------------------
    // History cost — accumulated across RRR iterations, NEVER reset
    // ------------------------------------------------------------------
    inline float getHorHistory(int x, int y) const { return horHistory[y * numX + x]; }
    inline float getVerHistory(int x, int y) const { return verHistory[y * numX + x]; }

    /*
     * Call once at the END of each RRR iteration.
     * For every edge that is still overflowed: history += overflow_amount.
     * This steers future iterations away from persistently congested edges.
     */
    void updateHistoryCosts() {
        for (int i = 0; i < size; ++i) {
            int horOv = horDemand[i] - horCapacity[i];
            if (horOv > 0) horHistory[i] += static_cast<float>(horOv);

            int verOv = verDemand[i] - verCapacity[i];
            if (verOv > 0) verHistory[i] += static_cast<float>(verOv);
        }
    }

    // ------------------------------------------------------------------
    // PathFinder cost function (Technique 1 core)
    //
    // Parameters
    //   hWeight  : weight on history cost   (increases each RRR iteration)
    //   pWeight  : weight on present penalty (increases each RRR iteration)
    //   extraDemand : demand the new net would add (used for look-ahead)
    //
    // Present penalty:
    //   If the edge is already over capacity, the penalty grows exponentially
    //   with the overflow amount. This forces the router to strongly avoid
    //   congested regions. Cap the exponent at 20 to avoid fp overflow.
    // ------------------------------------------------------------------
    inline double horEdgeCost(int x, int y,
                              double hWeight, double pWeight,
                              int extraDemand = 0) const {
        int idx = y * numX + x;
        int cap  = horCapacity[idx];
        int used = horDemand[idx];
        return computeCost(cap, used, horHistory[idx], hWeight, pWeight, extraDemand);
    }

    inline double verEdgeCost(int x, int y,
                              double hWeight, double pWeight,
                              int extraDemand = 0) const {
        int idx = y * numX + x;
        int cap  = verCapacity[idx];
        int used = verDemand[idx];
        return computeCost(cap, used, verHistory[idx], hWeight, pWeight, extraDemand);
    }

    // ------------------------------------------------------------------
    // Global congestion statistics (for RRR termination / progress report)
    // ------------------------------------------------------------------
    struct CongestionStats {
        long long totalOverflow;  // sum of all edge overflows
        int       maxOverflow;    // worst single edge
        int       numCongestedH;  // # horizontal edges over capacity
        int       numCongestedV;  // # vertical   edges over capacity
    };

    CongestionStats computeStats() const {
        CongestionStats s{0, 0, 0, 0};
        for (int i = 0; i < size; ++i) {
            int horOv = horDemand[i] - horCapacity[i];
            if (horOv > 0) {
                s.totalOverflow += horOv;
                s.numCongestedH++;
                if (horOv > s.maxOverflow) s.maxOverflow = horOv;
            }
            int verOv = verDemand[i] - verCapacity[i];
            if (verOv > 0) {
                s.totalOverflow += verOv;
                s.numCongestedV++;
                if (verOv > s.maxOverflow) s.maxOverflow = verOv;
            }
        }
        return s;
    }

    // ------------------------------------------------------------------
    // Accessors for grid dimensions
    // ------------------------------------------------------------------
    int getNumX()      const { return numX; }
    int getNumY()      const { return numY; }
    int getNumLayers() const { return numLayers; }
    int getSize()      const { return size; }

    // Raw array pointers (bulk operations, e.g. demand propagation)
    int*   getHorCapacityArray() { return horCapacity; }
    int*   getVerCapacityArray() { return verCapacity; }
    int*   getHorDemandArray()   { return horDemand; }
    int*   getVerDemandArray()   { return verDemand; }
    float* getHorHistoryArray()  { return horHistory; }
    float* getVerHistoryArray()  { return verHistory; }

private:
    int numX, numY, numLayers, size;

    // Capacity and current demand (integers — exact, cache-friendly)
    int*   horCapacity;
    int*   verCapacity;
    int*   horDemand;
    int*   verDemand;

    // History cost (float — sufficient precision, half the memory of double)
    float* horHistory;
    float* verHistory;

    // ------------------------------------------------------------------
    // Core cost formula (shared by horEdgeCost / verEdgeCost)
    //
    // PathFinder-style cost:
    //   cost = BASE_COST
    //        + hWeight * history
    //        + pWeight * presentPenalty(usage_ratio, overflow)
    //
    // presentPenalty:
    //   ratio = (used + extraDemand) / cap
    //   if ratio < 1.0:  penalty = ratio / (1 - ratio + 0.1)
    //                    (smoothly rising as edge fills up)
    //   if overflow > 0: penalty += exp(min(overflow, 8))
    //                    (hard exponential for truly congested edges)
    //
    // The smoothing near capacity is critical: it steers nets away
    // from nearly-full edges BEFORE they overflow, preventing the
    // overflow spike seen with a pure threshold approach.
    // ------------------------------------------------------------------
    static inline double computeCost(int cap, int used, float history,
                                     double hWeight, double pWeight,
                                     int extraDemand) {
        double cost = BASE_COST + hWeight * static_cast<double>(history);

        if (cap <= 0) {
            // No capacity — treat as fully blocked
            cost += pWeight * 1000.0;
            return cost;
        }

        double totalUsed = static_cast<double>(used + extraDemand);
        double ratio = totalUsed / static_cast<double>(cap);

        // Smooth utilisation penalty: rises as edge approaches capacity
        if (ratio > 0.0) {
            double denom = 1.0 - ratio + 0.1;  // +0.1 avoids division by zero
            if (denom < 0.01) denom = 0.01;
            cost += pWeight * (ratio / denom);
        }

        // Hard exponential penalty for actual overflow
        int overflow = static_cast<int>(totalUsed) - cap;
        if (overflow > 0) {
            double exponent = static_cast<double>(overflow);
            if (exponent > 8.0) exponent = 8.0;    // cap at e^8 ≈ 2981
            cost += pWeight * std::exp(exponent);
        }

        return cost;
    }

    void cleanup() {
        delete[] horCapacity; horCapacity = nullptr;
        delete[] verCapacity; verCapacity = nullptr;
        delete[] horDemand;   horDemand   = nullptr;
        delete[] verDemand;   verDemand   = nullptr;
        delete[] horHistory;  horHistory  = nullptr;
        delete[] verHistory;  verHistory  = nullptr;
    }
};

} // namespace GlobalRouter
