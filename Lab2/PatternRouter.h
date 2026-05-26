#pragma once

#include <vector>
#include <algorithm>
#include <limits>
#include "ispdData.h"
#include "GridGraph2D.h"

namespace GlobalRouter {

/*
 * L-shaped Pattern Routing for initial route establishment.
 * Routes each two-pin net with simple L-shaped paths: horizontal first, then vertical.
 * Builds initial congestion map from routing demands.
 */
class PatternRouter {

public:
    PatternRouter() {}

    // Route all two-pin nets using L-shaped pattern
    void routeAllNets(ISPDParser::ispdData &data, GridGraph2D &graph) {
        totalWirelength = 0;
        totalDemand = 0;
        initializeGuide(data, graph);

        for (auto *net : data.nets) {
            if (net->pin2D.size() <= 1 || net->pin3D.size() > 1000) continue;
            for (auto &twopin : net->twopin) {
                addBBoxGuide(twopin, graph, -1);
                routeTwoPin(twopin, graph);
            }
        }
    }

    long long getTotalWirelength() const { return totalWirelength; }
    long long getTotalDemand() const { return totalDemand; }

private:
    long long totalWirelength;
    long long totalDemand;
    int guideX = 0;
    int guideY = 0;
    std::vector<int> horGuide;
    std::vector<int> verGuide;

    void initializeGuide(ISPDParser::ispdData &data, const GridGraph2D &graph) {
        guideX = graph.getNumX();
        guideY = graph.getNumY();
        horGuide.assign(guideX * guideY, 0);
        verGuide.assign(guideX * guideY, 0);

        for (auto *net : data.nets) {
            if (net->pin2D.size() <= 1 || net->pin3D.size() > 1000) continue;
            for (auto &twopin : net->twopin) {
                addBBoxGuide(twopin, graph, +1);
            }
        }
    }

    void addBBoxGuide(const ISPDParser::TwoPin &twopin,
                      const GridGraph2D &graph,
                      int delta) {
        int x0 = std::min(twopin.from.x, twopin.to.x);
        int x1 = std::max(twopin.from.x, twopin.to.x);
        int y0 = std::min(twopin.from.y, twopin.to.y);
        int y1 = std::max(twopin.from.y, twopin.to.y);

        if (x0 == x1 && y0 == y1) return;

        for (int x = x0; x < x1; ++x) {
            if (x >= 0 && x < graph.getNumX() - 1) {
                if (y0 >= 0 && y0 < graph.getNumY()) horGuide[y0 * guideX + x] += delta;
                if (y1 != y0 && y1 >= 0 && y1 < graph.getNumY()) horGuide[y1 * guideX + x] += delta;
            }
        }
        for (int y = y0; y < y1; ++y) {
            if (y >= 0 && y < graph.getNumY() - 1) {
                if (x0 >= 0 && x0 < graph.getNumX()) verGuide[y * guideX + x0] += delta;
                if (x1 != x0 && x1 >= 0 && x1 < graph.getNumX()) verGuide[y * guideX + x1] += delta;
            }
        }
    }

    // Route a single two-pin net with L-shaped pattern
    void routeTwoPin(ISPDParser::TwoPin &twopin, GridGraph2D &graph) {
        const auto &from = twopin.from;
        const auto &to = twopin.to;

        twopin.path.clear();

        int fromX = from.x, fromY = from.y;
        int toX = to.x, toY = to.y;
        int minWidth = twopin.parNet->minimumWidth + 1;

        // Store route vertices, not per-edge keys.  main.cpp emits segments by
        // walking from twopin.from through each vertex in twopin.path.
        int area = (std::abs(toX - fromX) + 1) * (std::abs(toY - fromY) + 1);
        if (area <= 10000 && routeMonotonicDP(twopin, graph, minWidth)) {
            twopin.wlen = std::abs(toX - fromX) + std::abs(toY - fromY);
            totalWirelength += twopin.wlen;
            twopin.overflow = (twopin.parNet->minimumWidth > 0);
            return;
        }

        bool horizontalFirst = estimateHFirstCost(fromX, fromY, toX, toY, minWidth, graph) <=
                               estimateVFirstCost(fromX, fromY, toX, toY, minWidth, graph);

        if (fromX == toX && fromY == toY) {
            twopin.path.emplace_back(fromX, fromY, 0, true);
        } else if (horizontalFirst) {
            addHorizontalSegment(fromX, toX, fromY, minWidth, graph);
            if (fromX != toX) {
                twopin.path.emplace_back(toX, fromY, 0, true);
            }
            addVerticalSegment(fromY, toY, toX, minWidth, graph);
            if (fromY != toY) {
                twopin.path.emplace_back(toX, toY, 0, false);
            }
        } else {
            addVerticalSegment(fromY, toY, fromX, minWidth, graph);
            if (fromY != toY) {
                twopin.path.emplace_back(fromX, toY, 0, false);
            }
            addHorizontalSegment(fromX, toX, toY, minWidth, graph);
            if (fromX != toX) {
                twopin.path.emplace_back(toX, toY, 0, true);
            }
        }

        twopin.wlen = std::abs(toX - fromX) + std::abs(toY - fromY);
        totalWirelength += twopin.wlen;
        twopin.overflow = (twopin.parNet->minimumWidth > 0);  // Mark for potential rerouting
    }

    long long estimateHFirstCost(int fromX, int fromY, int toX, int toY,
                                 int minWidth, const GridGraph2D &graph) const {
        return estimateHorizontalCost(fromX, toX, fromY, minWidth, graph) +
               estimateVerticalCost(fromY, toY, toX, minWidth, graph);
    }

    long long estimateVFirstCost(int fromX, int fromY, int toX, int toY,
                                 int minWidth, const GridGraph2D &graph) const {
        return estimateVerticalCost(fromY, toY, fromX, minWidth, graph) +
               estimateHorizontalCost(fromX, toX, toY, minWidth, graph);
    }

    long long estimateHorizontalCost(int x1, int x2, int y, int minWidth,
                                     const GridGraph2D &graph) const {
        long long cost = 0;
        int startX = std::min(x1, x2);
        int endX = std::max(x1, x2);
        for (int x = startX; x < endX; ++x) {
            int overflow = graph.getHorDemand(x, y) + minWidth - graph.getHorCapacity(x, y);
            cost += 1 + std::max(0, overflow) + guidePenalty(x, y, true);
        }
        return cost;
    }

    long long estimateVerticalCost(int y1, int y2, int x, int minWidth,
                                   const GridGraph2D &graph) const {
        long long cost = 0;
        int startY = std::min(y1, y2);
        int endY = std::max(y1, y2);
        for (int y = startY; y < endY; ++y) {
            int overflow = graph.getVerDemand(x, y) + minWidth - graph.getVerCapacity(x, y);
            cost += 1 + std::max(0, overflow) + guidePenalty(x, y, false);
        }
        return cost;
    }

    void addHorizontalSegment(int x1, int x2, int y, int minWidth, GridGraph2D &graph) {
        int startX = std::min(x1, x2);
        int endX = std::max(x1, x2);
        for (int x = startX; x < endX; ++x) {
            graph.addHorDemand(x, y, minWidth);
            totalDemand += minWidth;
        }
    }

    void addVerticalSegment(int y1, int y2, int x, int minWidth, GridGraph2D &graph) {
        int startY = std::min(y1, y2);
        int endY = std::max(y1, y2);
        for (int y = startY; y < endY; ++y) {
            graph.addVerDemand(x, y, minWidth);
            totalDemand += minWidth;
        }
    }

    bool routeMonotonicDP(ISPDParser::TwoPin &twopin, GridGraph2D &graph, int demand) {
        int sx = twopin.from.x;
        int sy = twopin.from.y;
        int tx = twopin.to.x;
        int ty = twopin.to.y;
        int dx = (tx >= sx) ? 1 : -1;
        int dy = (ty >= sy) ? 1 : -1;
        int nx = std::abs(tx - sx) + 1;
        int ny = std::abs(ty - sy) + 1;
        const long long INF = std::numeric_limits<long long>::max() / 4;

        std::vector<long long> dp(nx * ny, INF);
        std::vector<char> parent(nx * ny, 0);
        dp[0] = 0;

        for (int iy = 0; iy < ny; ++iy) {
            for (int ix = 0; ix < nx; ++ix) {
                int pos = iy * nx + ix;
                if (dp[pos] >= INF) continue;
                int x = sx + ix * dx;
                int y = sy + iy * dy;

                if (ix + 1 < nx) {
                    int ex = std::min(x, x + dx);
                    long long nd = dp[pos] + edgeCost(ex, y, true, demand, graph);
                    int npos = iy * nx + ix + 1;
                    if (nd < dp[npos]) {
                        dp[npos] = nd;
                        parent[npos] = 'H';
                    }
                }
                if (iy + 1 < ny) {
                    int ey = std::min(y, y + dy);
                    long long nd = dp[pos] + edgeCost(x, ey, false, demand, graph);
                    int npos = (iy + 1) * nx + ix;
                    if (nd < dp[npos]) {
                        dp[npos] = nd;
                        parent[npos] = 'V';
                    }
                }
            }
        }

        if (dp[nx * ny - 1] >= INF) return false;

        std::vector<ISPDParser::RPoint> rev;
        int ix = nx - 1;
        int iy = ny - 1;
        while (ix != 0 || iy != 0) {
            int x = sx + ix * dx;
            int y = sy + iy * dy;
            char p = parent[iy * nx + ix];
            if (p == 'H') {
                rev.emplace_back(x, y, 0, true);
                --ix;
            } else if (p == 'V') {
                rev.emplace_back(x, y, 0, false);
                --iy;
            } else {
                return false;
            }
        }

        std::reverse(rev.begin(), rev.end());
        twopin.path = rev;

        int cx = sx;
        int cy = sy;
        for (const auto &rp : twopin.path) {
            if (cx != rp.x) {
                int ex = std::min(cx, rp.x);
                graph.addHorDemand(ex, cy, demand);
                totalDemand += demand;
            } else if (cy != rp.y) {
                int ey = std::min(cy, rp.y);
                graph.addVerDemand(cx, ey, demand);
                totalDemand += demand;
            }
            cx = rp.x;
            cy = rp.y;
        }
        return true;
    }

    long long edgeCost(int x, int y, bool hori, int demand, const GridGraph2D &graph) const {
        int cap = hori ? graph.getHorCapacity(x, y) : graph.getVerCapacity(x, y);
        int used = hori ? graph.getHorDemand(x, y) : graph.getVerDemand(x, y);
        int overflow = std::max(0, used + demand - cap);
        long long fill = cap > 0 ? (1000LL * used) / cap : 1000000LL;
        return 1 + fill + guidePenalty(x, y, hori)
             + static_cast<long long>(overflow) * 1000000LL;
    }

    long long guidePenalty(int x, int y, bool hori) const {
        if (x < 0 || y < 0 || x >= guideX || y >= guideY) return 0;
        int g = hori ? horGuide[y * guideX + x] : verGuide[y * guideX + x];
        if (g <= 0) return 0;
        return 0LL;
    }
};

} // namespace GlobalRouter
