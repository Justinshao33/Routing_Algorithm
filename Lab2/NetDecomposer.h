#pragma once

#include <vector>
#include <algorithm>
#include <queue>
#include <cmath>
#include <set>
#include <limits>
#include "ispdData.h"
#include "GridGraph2D.h"
#include "FluteRST.h"

namespace GlobalRouter {

/*
 * Decomposes multi-pin nets into two-pin nets using Rectilinear Steiner Tree (RST).
 * Simple MST-based approach: suitable for competitive global routing.
 * For efficiency, uses nearest-neighbor heuristic instead of full Steiner tree.
 */
class NetDecomposer {

public:
    NetDecomposer() {}

    // Decompose all nets into two-pin subnets
    void decomposeAllNets(ISPDParser::ispdData &data,
                          const GridGraph2D *graph = nullptr) {
        for (auto *net : data.nets) {
            if (net->pin2D.size() <= 1 || net->pin3D.size() > 1000) continue;
            net->twopin.clear();
            // Skip nets with >1000 pins (don't route them)
            if (net->pin3D.size() > 1000) {
                // Leave twopin empty - net will appear in output with no routes
                continue;
            }
            
            if (net->pin2D.size() <= 2) {
                // Already 2-pin or less
                if (net->pin2D.size() == 2) {
                    ISPDParser::TwoPin twopin;
                    twopin.from = net->pin2D[0];
                    twopin.to = net->pin2D[1];
                    twopin.parNet = net;
                    twopin.reroute = true;
                    net->twopin.push_back(twopin);
                }
                // Single-pin nets get no twopin (routed with 0 wirelength)
            } else {
                decomposeNet(net, graph);
            }
        }
    }

private:
    enum class TrunkMode { Vertical, Horizontal };

    struct CandidateTree {
        std::vector<std::pair<ISPDParser::Point, ISPDParser::Point>> edges;
        long long hpwl = 0;
        double congestionCost = 0.0;
    };

    void addTwoPin(ISPDParser::Net *net,
                   const ISPDParser::Point &from,
                   const ISPDParser::Point &to) {
        if (from.x == to.x && from.y == to.y) return;
        ISPDParser::TwoPin twopin;
        twopin.from = from;
        twopin.to = to;
        twopin.parNet = net;
        twopin.reroute = true;
        net->twopin.push_back(twopin);
    }

    // FLUTE-style rectilinear Steiner approximation:
    // build both median vertical and median horizontal trunk trees, estimate
    // their congestion, and keep the better topology.  This gives multi-pin
    // nets explicit shared trunks instead of unrelated MST subnets.
    void decomposeNet(ISPDParser::Net *net, const GridGraph2D *graph) {
        const auto &pins = net->pin2D;
        size_t n = pins.size();
        if (n < 2) return;
        if (!graph && n == 3) {
            decomposeThreePinSteiner(net);
            return;
        }
        if (!graph && n == 4) {
            decomposeSmallHananSteiner(net, 2);
            return;
        }
        // True FLUTE LUT integration is available through
        // decomposeWithFluteEvaluated(), but in this two-pin based router it
        // is only profitable for carefully selected nets.  The adaptec1 hot
        // spots got worse when FLUTE was applied broadly to 5-9 pin nets, so
        // the default high-quality flow keeps the proven Hanan/MST topology
        // and leaves FLUTE as an opt-in candidate generator for future
        // congestion-aware topology rebuild.
        if (graph) {
            decomposeCongestionAwareMST(net, graph);
            return;
        }
        decomposeMST(net);
    }

    bool decomposeWithFlute(ISPDParser::Net *net) {
        std::vector<std::pair<ISPDParser::Point, ISPDParser::Point>> edges;
        if (!FluteRST::build(net->pin2D, edges)) return false;
        for (const auto &e : edges) {
            addTwoPin(net, e.first, e.second);
        }
        return !net->twopin.empty();
    }

    bool decomposeWithFluteEvaluated(ISPDParser::Net *net) {
        std::vector<std::pair<ISPDParser::Point, ISPDParser::Point>> edges;
        if (!FluteRST::build(net->pin2D, edges)) return false;

        const size_t n = net->pin2D.size();
        long long fluteWL = edgeListWL(edges);
        long long mstWL = estimateMSTWL(net->pin2D);

        // In this router each FLUTE branch becomes an independently routed
        // two-pin segment.  Dense Steiner branch sets can hurt congestion even
        // when nominal WL is lower, so only keep FLUTE when it gives a clear
        // WL win without inflating the segment count too much.
        if (edges.size() > n - 1 || fluteWL * 100 > mstWL * 88) {
            return false;
        }

        for (const auto &e : edges) {
            addTwoPin(net, e.first, e.second);
        }
        return !net->twopin.empty();
    }

    long long edgeListWL(const std::vector<std::pair<ISPDParser::Point, ISPDParser::Point>> &edges) const {
        long long wl = 0;
        for (const auto &e : edges) {
            wl += static_cast<long long>(std::abs(e.first.x - e.second.x)
                                      + std::abs(e.first.y - e.second.y));
        }
        return wl;
    }

    long long estimateMSTWL(const std::vector<ISPDParser::Point> &pins) const {
        const int n = static_cast<int>(pins.size());
        if (n < 2) return 0;
        std::vector<bool> inTree(n, false);
        std::vector<int> minD(n, std::numeric_limits<int>::max());
        minD[0] = 0;

        long long wl = 0;
        for (int iter = 0; iter < n; ++iter) {
            int u = -1;
            int best = std::numeric_limits<int>::max();
            for (int i = 0; i < n; ++i) {
                if (!inTree[i] && minD[i] < best) {
                    best = minD[i];
                    u = i;
                }
            }
            if (u < 0) break;
            inTree[u] = true;
            wl += best;
            for (int v = 0; v < n; ++v) {
                if (inTree[v]) continue;
                int d = static_cast<int>(manhattan(pins[u], pins[v]));
                if (d < minD[v]) minD[v] = d;
            }
        }
        return wl;
    }

    void decomposeThreePinSteiner(ISPDParser::Net *net) {
        const auto &pins = net->pin2D;
        int xs[3] = {pins[0].x, pins[1].x, pins[2].x};
        int ys[3] = {pins[0].y, pins[1].y, pins[2].y};
        std::sort(xs, xs + 3);
        std::sort(ys, ys + 3);

        ISPDParser::Point steiner(xs[1], ys[1]);
        int added = 0;
        for (const auto &p : pins) {
            if (p.x == steiner.x && p.y == steiner.y) continue;
            addTwoPin(net, steiner, p);
            ++added;
        }

        if (added == 0) {
            decomposeMST(net);
        }
    }

    void decomposeSmallHananSteiner(ISPDParser::Net *net, int maxSteiners) {
        const auto &pins = net->pin2D;

        std::vector<ISPDParser::Point> candidates;
        std::vector<int> xs, ys;
        xs.reserve(pins.size());
        ys.reserve(pins.size());
        for (const auto &p : pins) {
            xs.push_back(p.x);
            ys.push_back(p.y);
        }
        std::sort(xs.begin(), xs.end());
        std::sort(ys.begin(), ys.end());
        xs.erase(std::unique(xs.begin(), xs.end()), xs.end());
        ys.erase(std::unique(ys.begin(), ys.end()), ys.end());

        for (int x : xs) {
            for (int y : ys) {
                bool isPin = false;
                for (const auto &p : pins) {
                    if (p.x == x && p.y == y) {
                        isPin = true;
                        break;
                    }
                }
                if (!isPin) candidates.emplace_back(x, y);
            }
        }

        std::vector<std::pair<ISPDParser::Point, ISPDParser::Point>> bestEdges;
        long long bestWL = std::numeric_limits<long long>::max();

        evaluateHananSubset(pins, {}, bestWL, bestEdges);
        for (size_t i = 0; i < candidates.size(); ++i) {
            evaluateHananSubset(pins, {candidates[i]}, bestWL, bestEdges);
            if (maxSteiners < 2) continue;
            for (size_t j = i + 1; j < candidates.size(); ++j) {
                evaluateHananSubset(pins, {candidates[i], candidates[j]}, bestWL, bestEdges);
            }
        }

        if (bestEdges.empty()) {
            decomposeMST(net);
            return;
        }
        for (const auto &e : bestEdges) {
            addTwoPin(net, e.first, e.second);
        }
    }

    void evaluateHananSubset(
        const std::vector<ISPDParser::Point> &pins,
        const std::vector<ISPDParser::Point> &steiners,
        long long &bestWL,
        std::vector<std::pair<ISPDParser::Point, ISPDParser::Point>> &bestEdges) const {

        std::vector<ISPDParser::Point> pts = pins;
        pts.insert(pts.end(), steiners.begin(), steiners.end());
        const int n = static_cast<int>(pts.size());
        if (n < 2) return;

        std::vector<bool> inTree(n, false);
        std::vector<int> parent(n, -1);
        std::vector<int> minD(n, std::numeric_limits<int>::max());
        minD[0] = 0;

        for (int iter = 0; iter < n; ++iter) {
            int u = -1;
            int best = std::numeric_limits<int>::max();
            for (int i = 0; i < n; ++i) {
                if (!inTree[i] && minD[i] < best) {
                    best = minD[i];
                    u = i;
                }
            }
            if (u < 0) break;
            inTree[u] = true;
            for (int v = 0; v < n; ++v) {
                if (inTree[v]) continue;
                int d = static_cast<int>(manhattan(pts[u], pts[v]));
                if (d < minD[v]) {
                    minD[v] = d;
                    parent[v] = u;
                }
            }
        }

        std::vector<std::pair<int, int>> edges;
        for (int i = 1; i < n; ++i) {
            if (parent[i] >= 0) edges.push_back({i, parent[i]});
        }

        bool changed = true;
        while (changed) {
            changed = false;
            std::vector<int> degree(n, 0);
            for (const auto &e : edges) {
                degree[e.first]++;
                degree[e.second]++;
            }
            for (int i = static_cast<int>(pins.size()); i < n; ++i) {
                if (degree[i] == 1) {
                    edges.erase(std::remove_if(edges.begin(), edges.end(),
                        [i](const std::pair<int, int> &e) {
                            return e.first == i || e.second == i;
                        }), edges.end());
                    changed = true;
                }
            }
        }

        long long wl = 0;
        std::vector<std::pair<ISPDParser::Point, ISPDParser::Point>> outEdges;
        outEdges.reserve(edges.size());
        for (const auto &e : edges) {
            wl += static_cast<long long>(manhattan(pts[e.first], pts[e.second]));
            outEdges.push_back({pts[e.first], pts[e.second]});
        }
        if (outEdges.empty()) return;
        if (wl < bestWL) {
            bestWL = wl;
            bestEdges.swap(outEdges);
        }
    }

    void decomposeCongestionAwareMST(ISPDParser::Net *net,
                                     const GridGraph2D *graph) {
        const auto &pins = net->pin2D;
        size_t n = pins.size();
        if (n < 2) return;
        if (!graph) {
            decomposeMST(net);
            return;
        }

        std::vector<bool> inTree(n, false);
        std::vector<int> parent(n, -1);
        std::vector<double> minCost(n, 1e100);
        minCost[0] = 0.0;

        for (size_t i = 0; i < n; ++i) {
            int nearest = -1;
            double best = 1e100;
            for (size_t j = 0; j < n; ++j) {
                if (!inTree[j] && minCost[j] < best) {
                    best = minCost[j];
                    nearest = static_cast<int>(j);
                }
            }
            if (nearest < 0) break;
            inTree[nearest] = true;

            for (size_t j = 0; j < n; ++j) {
                if (inTree[j]) continue;
                double c = pinPairCongestionCost(pins[nearest], pins[j], graph);
                if (c < minCost[j]) {
                    minCost[j] = c;
                    parent[j] = nearest;
                }
            }
        }

        for (size_t i = 1; i < n; ++i) {
            if (parent[i] != -1) {
                addTwoPin(net, pins[parent[i]], pins[i]);
            }
        }
    }

    double pinPairCongestionCost(const ISPDParser::Point &a,
                                 const ISPDParser::Point &b,
                                 const GridGraph2D *graph) const {
        if (!graph) return manhattan(a, b);

        ISPDParser::Point bend1(b.x, a.y);
        ISPDParser::Point bend2(a.x, b.y);
        double hv = segmentCongestionCost(a, bend1, graph)
                  + segmentCongestionCost(bend1, b, graph);
        double vh = segmentCongestionCost(a, bend2, graph)
                  + segmentCongestionCost(bend2, b, graph);
        double base = static_cast<double>(manhattan(a, b));
        return std::min(hv, vh) + 0.001 * base;
    }

    bool betterTree(const CandidateTree &a, const CandidateTree &b) const {
        if (std::abs(a.congestionCost - b.congestionCost) > 1e-9) {
            return a.congestionCost < b.congestionCost;
        }
        return a.hpwl < b.hpwl;
    }

    CandidateTree buildMedianTrunkTree(const std::vector<ISPDParser::Point> &pins,
                                       const GridGraph2D *graph,
                                       TrunkMode mode) const {
        CandidateTree tree;
        std::vector<int> xs, ys;
        xs.reserve(pins.size());
        ys.reserve(pins.size());
        for (const auto &p : pins) {
            xs.push_back(p.x);
            ys.push_back(p.y);
        }
        std::sort(xs.begin(), xs.end());
        std::sort(ys.begin(), ys.end());

        const int medianX = xs[xs.size() / 2];
        const int medianY = ys[ys.size() / 2];

        std::set<std::pair<int, int>> trunkNodes;
        std::set<std::pair<int, int>> pinNodes;
        for (const auto &p : pins) {
            pinNodes.insert({p.x, p.y});
            if (mode == TrunkMode::Vertical) {
                trunkNodes.insert({medianX, p.y});
            } else {
                trunkNodes.insert({p.x, medianY});
            }
        }

        std::vector<ISPDParser::Point> ordered;
        ordered.reserve(trunkNodes.size());
        for (const auto &node : trunkNodes) {
            ordered.emplace_back(node.first, node.second);
        }
        if (mode == TrunkMode::Vertical) {
            std::sort(ordered.begin(), ordered.end(),
                [](const ISPDParser::Point &a, const ISPDParser::Point &b) {
                    if (a.y != b.y) return a.y < b.y;
                    return a.x < b.x;
                });
        } else {
            std::sort(ordered.begin(), ordered.end(),
                [](const ISPDParser::Point &a, const ISPDParser::Point &b) {
                    if (a.x != b.x) return a.x < b.x;
                    return a.y < b.y;
                });
        }

        for (size_t i = 1; i < ordered.size(); ++i) {
            addCandidateEdge(tree, ordered[i - 1], ordered[i], graph);
        }

        std::set<std::pair<int, int>> usedSpokes;
        for (const auto &p : pins) {
            ISPDParser::Point proj = (mode == TrunkMode::Vertical)
                ? ISPDParser::Point(medianX, p.y)
                : ISPDParser::Point(p.x, medianY);

            if (p.x == proj.x && p.y == proj.y) continue;

            std::pair<int, int> a{p.x, p.y};
            std::pair<int, int> b{proj.x, proj.y};
            if (b < a) std::swap(a, b);
            if (usedSpokes.insert({a.first * 1000000 + a.second,
                                   b.first * 1000000 + b.second}).second) {
                addCandidateEdge(tree, p, proj, graph);
            }
        }

        return tree;
    }

    void addCandidateEdge(CandidateTree &tree,
                          const ISPDParser::Point &from,
                          const ISPDParser::Point &to,
                          const GridGraph2D *graph) const {
        if (from.x == to.x && from.y == to.y) return;
        tree.edges.push_back({from, to});
        tree.hpwl += static_cast<long long>(std::abs(from.x - to.x)
                                          + std::abs(from.y - to.y));
        tree.congestionCost += segmentCongestionCost(from, to, graph);
    }

    double segmentCongestionCost(const ISPDParser::Point &from,
                                 const ISPDParser::Point &to,
                                 const GridGraph2D *graph) const {
        if (!graph) {
            return static_cast<double>(std::abs(from.x - to.x)
                                     + std::abs(from.y - to.y));
        }

        double cost = 0.0;
        if (from.y == to.y) {
            int y = from.y;
            int x0 = std::min(from.x, to.x);
            int x1 = std::max(from.x, to.x);
            for (int x = x0; x < x1; ++x) {
                int cap = graph->getHorCapacity(x, y);
                int ov = graph->getHorOverflow(x, y);
                cost += 1.0 + 1000.0 * ov + (cap <= 0 ? 100000.0 : 1.0 / cap);
            }
        } else if (from.x == to.x) {
            int x = from.x;
            int y0 = std::min(from.y, to.y);
            int y1 = std::max(from.y, to.y);
            for (int y = y0; y < y1; ++y) {
                int cap = graph->getVerCapacity(x, y);
                int ov = graph->getVerOverflow(x, y);
                cost += 1.0 + 1000.0 * ov + (cap <= 0 ? 100000.0 : 1.0 / cap);
            }
        } else {
            cost += segmentCongestionCost(from, ISPDParser::Point(to.x, from.y), graph);
            cost += segmentCongestionCost(ISPDParser::Point(to.x, from.y), to, graph);
        }
        return cost;
    }

    // Simple MST-based decomposition (Prim's algorithm)
    void decomposeMST(ISPDParser::Net *net) {
        const auto &pins = net->pin2D;
        size_t n = pins.size();
        if (n < 2) return;

        std::vector<bool> inTree(n, false);
        std::vector<int> parent(n, -1);
        std::vector<double> minDist(n, 1e18);

        // Start from pin 0.  Do not mark it as already selected here; the
        // Prim loop below must get a chance to relax distances from it.
        minDist[0] = 0;

        for (size_t i = 0; i < n; ++i) {
            // Find nearest pin not in tree
            int nearest = -1;
            double minD = 1e18;
            for (size_t j = 0; j < n; ++j) {
                if (!inTree[j] && minDist[j] < minD) {
                    minD = minDist[j];
                    nearest = j;
                }
            }

            if (nearest == -1) break;

            inTree[nearest] = true;

            // Update distances from newly added pin
            for (size_t j = 0; j < n; ++j) {
                if (!inTree[j]) {
                    double dist = manhattan(pins[nearest], pins[j]);
                    if (dist < minDist[j]) {
                        minDist[j] = dist;
                        parent[j] = nearest;
                    }
                }
            }
        }

        // Build two-pin nets from MST edges
        for (size_t i = 1; i < n; ++i) {
            if (parent[i] != -1) {
                addTwoPin(net, pins[parent[i]], pins[i]);
            }
        }
    }

    // Rectilinear distance (L1 distance)
    inline double manhattan(const ISPDParser::Point &a, const ISPDParser::Point &b) const {
        return std::abs(a.x - b.x) + std::abs(a.y - b.y);
    }
};

} // namespace GlobalRouter
