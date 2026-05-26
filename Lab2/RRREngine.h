#pragma once

#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>
#include <iostream>
#include <set>
#include <tuple>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <cstdint>
#include "ispdData.h"
#include "GridGraph2D.h"
#include "MonotonicRouter.h"
#include "MazeRouter.h"
#include "FluteRST.h"

namespace GlobalRouter {

/*
 * Rip-up and Reroute (RRR) Engine — NCTU-GR 2.0 style.
 *
 * Techniques implemented here:
 *   T1  – PathFinder cost via GridGraph2D::horEdgeCost / verEdgeCost
 *   T3  – Hybrid pipeline: Monotonic -> BLMR Maze (L-shape done in Phase 3)
 *   T4  – Net ordering by BBox area (short nets first)
 *         Selective rip-up: only nets touching an overflowed edge
 *
 * Cost-weight schedule (PathFinder negotiation):
 *   hWeight grows linearly each iteration  -> "remember" history
 *   pWeight grows linearly each iteration  -> "avoid" present congestion
 */
class RRREngine {
public:
    static constexpr size_t TREE_AWARE_MAX_PINS = 1000;
    static constexpr size_t TOPOLOGY_REBUILD_MAX_PINS = 80;
    static constexpr bool ENABLE_FLUTE_TOPOLOGY_CANDIDATE = false;

    // ----------------------------------------------------------------
    // Construction
    // ----------------------------------------------------------------
    RRREngine()
        : mazeRouter(nullptr),
          hWeight(1.0), pWeight(1.0),
          hIncrement(0.5), pIncrement(1.0),
          currentIteration(0),
          netOwnershipEnabled(false),
          msGen(1) {}

    ~RRREngine() { delete mazeRouter; }

    // Non-copyable
    RRREngine(const RRREngine&)            = delete;
    RRREngine& operator=(const RRREngine&) = delete;

    void initialize(GridGraph2D& graph) {
        if (mazeRouter) { delete mazeRouter; mazeRouter = nullptr; }
        mazeRouter = new MazeRouter(graph.getNumX(), graph.getNumY());
    }

    // ----------------------------------------------------------------
    // Main RRR loop
    // ----------------------------------------------------------------
    void runRRR(ISPDParser::ispdData& data, GridGraph2D& graph,
                int maxIterations = 10) {
        hWeight = 0.5;
        pWeight = 0.5;

        long long prevTOF = std::numeric_limits<long long>::max();
        long long bestTOF = std::numeric_limits<long long>::max();
        int staleIters = 0;

        for (int iter = 0; iter < maxIterations; ++iter) {
            currentIteration = iter;
            GridGraph2D::CongestionStats stats = graph.computeStats();

            std::cout << "[RRR iter " << iter
                      << "] TOF=" << stats.totalOverflow
                      << " MOF=" << stats.maxOverflow
                      << " congH=" << stats.numCongestedH
                      << " congV=" << stats.numCongestedV
                      << " h=" << hWeight << " p=" << pWeight
                      << "\n";

            if (stats.totalOverflow == 0) break;
            if (stats.totalOverflow + 500 < bestTOF) {
                bestTOF = stats.totalOverflow;
                staleIters = 0;
            } else if (iter > 40) {
                staleIters++;
                if (staleIters >= 18) {
                    std::cout << "[RRR] stop: overflow plateau, best TOF="
                              << bestTOF << "\n";
                    break;
                }
            }

            // --- Technique 4a: selective rip-up ----------------------
            std::vector<ISPDParser::TwoPin*> ripList = selectiveRipUp(data, graph);

            // --- Technique 4b: route constrained subnets first --------
            sortByBBoxArea(ripList);


            // --- Re-route each ripped net (Technique 3 pipeline) -----
            for (ISPDParser::TwoPin* tp : ripList) {
                rerouteOne(*tp, graph);
            }

            // --- Technique 1: accumulate history costs ----------------
            graph.updateHistoryCosts();

            // --- Advance cost weights (PathFinder negotiation) --------
            hWeight += hIncrement;
            pWeight += pIncrement;

            prevTOF = stats.totalOverflow;
        }

        refineWirelength(data, graph);
    }

    // Convenience: get stats without running RRR
    GridGraph2D::CongestionStats getCongestionStats(const GridGraph2D& graph) const {
        return graph.computeStats();
    }

    void enableNetOwnershipAccounting(ISPDParser::ispdData& data,
                                      GridGraph2D& graph) {
        netOwnershipEnabled = true;
        edgeOwnerUse.clear();
        edgeOwnerUse.reserve(4000000);

        std::fill(graph.getHorDemandArray(),
                  graph.getHorDemandArray() + graph.getSize(), 0);
        std::fill(graph.getVerDemandArray(),
                  graph.getVerDemandArray() + graph.getSize(), 0);

        for (ISPDParser::Net* net : data.nets) {
            for (ISPDParser::TwoPin& tp : net->twopin) {
                if (!tp.path.empty()) addPathDemand(tp, graph);
            }
        }

        GridGraph2D::CongestionStats s = graph.computeStats();
        std::cout << "[NTHU ownership] unique net-edge demand TOF="
                  << s.totalOverflow << " MOF=" << s.maxOverflow
                  << " owners=" << edgeOwnerUse.size() << "\n";
    }

    void runConservativeOverflowRepair(ISPDParser::ispdData& data,
                                       GridGraph2D& graph,
                                       int maxPasses = 5,
                                       long long targetOverflow = 1000) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats stats = graph.computeStats();
            std::cout << "[Conservative repair " << pass
                      << "] TOF=" << stats.totalOverflow
                      << " MOF=" << stats.maxOverflow << "\n";
            if (stats.totalOverflow <= targetOverflow) break;

            std::vector<ISPDParser::TwoPin*> candidates;
            for (ISPDParser::Net* net : data.nets) {
                for (ISPDParser::TwoPin& tp : net->twopin) {
                    if (!tp.path.empty() && pathTouchesOverflow(tp, graph)) {
                        candidates.push_back(&tp);
                    }
                }
            }

            std::stable_sort(candidates.begin(), candidates.end(),
                [this, &graph](const ISPDParser::TwoPin* a,
                               const ISPDParser::TwoPin* b) {
                    int oa = overflowEdgeCount(*a, graph);
                    int ob = overflowEdgeCount(*b, graph);
                    if (oa != ob) return oa > ob;
                    return a->path.size() < b->path.size();
                });

            bool improved = false;
            for (ISPDParser::TwoPin* tp : candidates) {
                if (!pathTouchesOverflow(*tp, graph)) continue;

                GridGraph2D::CongestionStats before = graph.computeStats();
                std::vector<ISPDParser::RPoint> oldPath = tp->path;
                int oldLen = static_cast<int>(oldPath.size());

                removePathDemand(*tp, graph);
                std::vector<ISPDParser::RPoint> newPath;
                bool ok = findPathAdaptiveForTwoPin(*tp, graph, newPath,
                                                    0.0, 20.0,
                                                    0, 5, 25,
                                                    oldLen + 20);

                if (ok && !newPath.empty()) {
                    tp->path = newPath;
                    addPathDemand(*tp, graph);
                    GridGraph2D::CongestionStats after = graph.computeStats();
                    if (after.totalOverflow < before.totalOverflow ||
                        (after.totalOverflow == before.totalOverflow &&
                         after.maxOverflow < before.maxOverflow)) {
                        improved = true;
                        if (after.totalOverflow <= targetOverflow) return;
                        continue;
                    }
                    removePathDemand(*tp, graph);
                }

                tp->path = oldPath;
                addPathDemand(*tp, graph);
            }

            if (!improved) break;
        }
    }

    void runHotspotRangeRepair(ISPDParser::ispdData& data,
                               GridGraph2D& graph,
                               int maxPasses = 6,
                               int maxHotEdges = 2048,
                               int maxCandidates = 8000) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats stats = graph.computeStats();
            std::cout << "[Hotspot repair " << pass
                      << "] TOF=" << stats.totalOverflow
                      << " MOF=" << stats.maxOverflow << "\n";
            if (stats.totalOverflow == 0) break;

            std::vector<HotEdge> hotEdges;
            collectHotEdges(graph, hotEdges);
            if (hotEdges.empty()) break;
            if (static_cast<int>(hotEdges.size()) > maxHotEdges) {
                hotEdges.resize(maxHotEdges);
            }

            std::set<ISPDParser::TwoPin*> seen;
            std::vector<ISPDParser::TwoPin*> candidates;
            candidates.reserve(maxCandidates * 2);
            collectHotspotCandidates(data, hotEdges, seen, candidates);
            if (candidates.empty()) break;

            sortPostCandidates(candidates, graph);
            if (static_cast<int>(candidates.size()) > maxCandidates) {
                candidates.resize(maxCandidates);
            }

            bool improved = false;
            int accepted = 0;
            const double passPresentWeight = 160.0 + 35.0 * pass;
            const int passMaxMargin = 120 + 15 * pass;
            const int passExtraLength = 200 + 80 * pass;
            for (ISPDParser::TwoPin* tp : candidates) {
                if (!pathTouchesOverflow(*tp, graph)) continue;

                std::vector<ISPDParser::RPoint> oldPath = tp->path;
                int oldLen = static_cast<int>(oldPath.size());
                long long beforeLocal = localOverflowSum(oldPath, oldPath, graph);

                removePathDemand(*tp, graph);
                std::vector<ISPDParser::RPoint> newPath;
                ISPDParser::Point oldFrom = tp->from;
                ISPDParser::Point oldTo = tp->to;
                bool ok = findTreeAwareBridge(*tp, graph, newPath,
                                              passPresentWeight,
                                              passMaxMargin,
                                              oldLen + passExtraLength);
                bool treeAware = ok;
                if (!ok) {
                    tp->from = oldFrom;
                    tp->to = oldTo;
                    ok = findPathAdaptiveForTwoPin(*tp, graph, newPath,
                                                   0.0, passPresentWeight,
                                                   5, 10, passMaxMargin,
                                                   oldLen + passExtraLength);
                }
                if (ok && !newPath.empty()) {
                    tp->path = newPath;
                    addPathDemand(*tp, graph);
                    long long afterLocal = localOverflowSum(oldPath, newPath, graph);
                    bool connected = (tp->parNet->pin2D.size() <= 2) ||
                                     netPinsConnected(*tp->parNet, graph);
                    if (connected &&
                        (afterLocal < beforeLocal ||
                         (afterLocal == beforeLocal &&
                          localMaxOverflow(oldPath, newPath, graph) < pathMaxOverflowFromEdges(oldPath, graph)))) {
                        improved = true;
                        ++accepted;
                        continue;
                    }
                    removePathDemand(*tp, graph);
                }

                tp->from = oldFrom;
                tp->to = oldTo;
                tp->path = oldPath;
                addPathDemand(*tp, graph);
            }

            std::cout << "[Hotspot repair " << pass
                      << "] candidates=" << candidates.size()
                      << " accepted=" << accepted << "\n";
            if (!improved) break;
        }
    }

    void runIntervalRangeRouter(ISPDParser::ispdData& data,
                                GridGraph2D& graph,
                                int maxPasses = 8,
                                int intervalCount = 10,
                                int maxRangesPerInterval = 384,
                                int maxCandidatesPerInterval = 6000) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats stats = graph.computeStats();
            std::cout << "[Interval range " << pass
                      << "] TOF=" << stats.totalOverflow
                      << " MOF=" << stats.maxOverflow << "\n";
            if (stats.totalOverflow == 0 || stats.maxOverflow <= 0) break;

            std::vector<std::vector<HotEdge>> intervals;
            collectOverflowIntervals(graph, intervalCount, intervals);
            std::vector<std::vector<ISPDParser::TwoPin*>> endpointCells;
            buildEndpointCells(data, graph, endpointCells);

            bool passImproved = false;
            const int activeBuckets = std::min(4, static_cast<int>(intervals.size()));
            for (int bucket = 0; bucket < activeBuckets; ++bucket) {
                std::vector<HotEdge>& hot = intervals[bucket];
                if (hot.empty()) continue;
                if (static_cast<int>(hot.size()) > maxRangesPerInterval) {
                    hot.resize(maxRangesPerInterval);
                }

                std::vector<Rect> ranges;
                buildExpandedRanges(hot, graph, pass, bucket, ranges);

                std::vector<ISPDParser::TwoPin*> candidates;
                candidates.reserve(maxCandidatesPerInterval * 2);
                collectEndpointRangeCandidates(graph, ranges, endpointCells, candidates);
                if (candidates.empty()) continue;

                sortRangeCandidates(candidates, graph);
                if (static_cast<int>(candidates.size()) > maxCandidatesPerInterval) {
                    candidates.resize(maxCandidatesPerInterval);
                }

                int accepted = 0;
                for (ISPDParser::TwoPin* tp : candidates) {
                    if (!pathTouchesOverflow(*tp, graph)) continue;
                    if (rerouteWithLocalDelta(*tp, graph, 220.0, 5, 10, 150, 300)) {
                        ++accepted;
                        passImproved = true;
                    }
                }

                if (accepted > 0) {
                    std::cout << "[Interval range " << pass
                              << "] bucket=" << bucket
                              << " ranges=" << ranges.size()
                              << " candidates=" << candidates.size()
                              << " accepted=" << accepted << "\n";
                }
            }

            graph.updateHistoryCosts();
            if (!passImproved) break;
        }
    }

    void runMaintainedIntervalRouter(ISPDParser::ispdData& data,
                                     GridGraph2D& graph,
                                     int maxPasses = 4,
                                     int intervalCount = 10,
                                     int maxRangesPerInterval = 384,
                                     int maxCandidatesPerInterval = 4000,
                                     int reallocNets = 3000) {
        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats before = graph.computeStats();
            std::cout << "[Maintained interval " << pass
                      << "] TOF=" << before.totalOverflow
                      << " MOF=" << before.maxOverflow << "\n";
            if (before.totalOverflow == 0) break;

            runIntervalRangeRouter(data, graph, 1,
                                   intervalCount,
                                   maxRangesPerInterval,
                                   maxCandidatesPerInterval);
            if (reallocNets > 0) {
                runDirtyTreeReallocation(data, graph, reallocNets);
            }

            GridGraph2D::CongestionStats after = graph.computeStats();
            if (!betterStats(after, before)) break;
        }
    }

    void runNthuBoxSweepRepair(ISPDParser::ispdData& data,
                               GridGraph2D& graph,
                               int maxPasses = 1,
                               int maxCandidates = 3000) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats stats = graph.computeStats();
            std::cout << "[NTHU box sweep " << pass
                      << "] TOF=" << stats.totalOverflow
                      << " MOF=" << stats.maxOverflow << "\n";
            if (stats.totalOverflow == 0) break;

            std::vector<ISPDParser::TwoPin*> candidates;
            candidates.reserve(maxCandidates * 2);
            for (ISPDParser::Net* net : data.nets) {
                for (ISPDParser::TwoPin& tp : net->twopin) {
                    if (!tp.path.empty() && pathTouchesOverflow(tp, graph)) {
                        int box = std::abs(tp.from.x - tp.to.x)
                                + std::abs(tp.from.y - tp.to.y);
                        if (box > 1) candidates.push_back(&tp);
                    }
                }
            }
            if (candidates.empty()) break;

            std::stable_sort(candidates.begin(), candidates.end(),
                [this, &graph](const ISPDParser::TwoPin* a,
                               const ISPDParser::TwoPin* b) {
                    int ba = std::abs(a->from.x - a->to.x)
                           + std::abs(a->from.y - a->to.y);
                    int bb = std::abs(b->from.x - b->to.x)
                           + std::abs(b->from.y - b->to.y);
                    if (ba != bb) return ba > bb;
                    long long oa = pathOverflowSum(*a, graph);
                    long long ob = pathOverflowSum(*b, graph);
                    if (oa != ob) return oa > ob;
                    return a->path.size() > b->path.size();
                });
            if (static_cast<int>(candidates.size()) > maxCandidates) {
                candidates.resize(maxCandidates);
            }

            int accepted = 0;
            const double presentWeight = 260.0 + 80.0 * pass;
            const int maxMargin = 120 + 20 * pass;
            const int extraLength = 360 + 120 * pass;
            for (ISPDParser::TwoPin* tp : candidates) {
                if (!pathTouchesOverflow(*tp, graph)) continue;
                if (rerouteWithLocalDelta(*tp, graph,
                                          presentWeight,
                                          5, 10,
                                          maxMargin,
                                          extraLength)) {
                    ++accepted;
                }
            }

            GridGraph2D::CongestionStats after = graph.computeStats();
            std::cout << "[NTHU box sweep " << pass
                      << "] candidates=" << candidates.size()
                      << " accepted=" << accepted
                      << " TOF=" << after.totalOverflow
                      << " MOF=" << after.maxOverflow << "\n";
            if (accepted == 0) break;
            graph.updateHistoryCosts();
        }
    }

    void runDirtyTreeBridgeRepair(ISPDParser::ispdData& data,
                                  GridGraph2D& graph,
                                  int maxPasses = 1,
                                  int maxNets = 800) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats start = graph.computeStats();
            std::cout << "[Dirty tree bridge " << pass
                      << "] TOF=" << start.totalOverflow
                      << " MOF=" << start.maxOverflow << "\n";
            if (start.totalOverflow == 0) break;

            std::vector<ISPDParser::Net*> nets;
            collectTopologyCandidates(data, graph, nets);
            if (nets.empty()) break;
            if (static_cast<int>(nets.size()) > maxNets) nets.resize(maxNets);

            int accepted = 0;
            const double presentWeight = 320.0 + 120.0 * pass;
            const int maxMargin = 160 + 30 * pass;
            const int extraLength = 520 + 180 * pass;

            for (ISPDParser::Net* net : nets) {
                if (!net || net->pin2D.size() < 3 ||
                    net->pin2D.size() > TREE_AWARE_MAX_PINS ||
                    net->twopin.empty()) {
                    continue;
                }

                std::vector<int> order;
                order.reserve(net->twopin.size());
                for (size_t i = 0; i < net->twopin.size(); ++i) {
                    if (!net->twopin[i].path.empty() &&
                        pathTouchesOverflow(net->twopin[i], graph)) {
                        order.push_back(static_cast<int>(i));
                    }
                }
                if (order.empty()) continue;

                std::stable_sort(order.begin(), order.end(),
                    [this, &graph, net](int a, int b) {
                        long long oa = pathOverflowSum(net->twopin[a], graph);
                        long long ob = pathOverflowSum(net->twopin[b], graph);
                        if (oa != ob) return oa > ob;
                        return net->twopin[a].path.size() > net->twopin[b].path.size();
                    });
                if (order.size() > 3) order.resize(3);

                GridGraph2D::CongestionStats before = graph.computeStats();
                std::vector<ISPDParser::TwoPin> oldTwopins = net->twopin;
                bool netAccepted = false;

                for (int idx : order) {
                    net->twopin = oldTwopins;
                    removeNetDemand(*net, graph);

                    if (idx < 0 || idx >= static_cast<int>(net->twopin.size())) {
                        addNetDemand(*net, graph);
                        continue;
                    }

                    ISPDParser::TwoPin& tp = net->twopin[idx];
                    int oldLen = static_cast<int>(tp.path.size());
                    std::vector<ISPDParser::RPoint> bridge;
                    bool ok = findTreeAwareBridge(tp, graph, bridge,
                                                  presentWeight,
                                                  maxMargin,
                                                  oldLen + extraLength);
                    if (ok && !bridge.empty()) {
                        tp.path = bridge;
                        std::vector<ISPDParser::TwoPin> rebuilt;
                        ok = rebuildNetTwopinsFromCurrentTree(*net, graph, rebuilt);
                        if (ok && !rebuilt.empty()) {
                            net->twopin = rebuilt;
                            addNetDemand(*net, graph);
                            GridGraph2D::CongestionStats after = graph.computeStats();
                            if (betterStats(after, before)) {
                                ++accepted;
                                netAccepted = true;
                                break;
                            }
                            removeNetDemand(*net, graph);
                        }
                    }

                    net->twopin = oldTwopins;
                    addNetDemand(*net, graph);
                }

                if (!netAccepted) {
                    net->twopin = oldTwopins;
                }
            }

            GridGraph2D::CongestionStats afterPass = graph.computeStats();
            std::cout << "[Dirty tree bridge " << pass
                      << "] candidates=" << nets.size()
                      << " accepted=" << accepted
                      << " TOF=" << afterPass.totalOverflow
                      << " MOF=" << afterPass.maxOverflow << "\n";
            if (accepted == 0 || !betterStats(afterPass, start)) break;
            graph.updateHistoryCosts();
        }
    }

    void runDirtyTreeReallocation(ISPDParser::ispdData& data,
                                  GridGraph2D& graph,
                                  int maxNets = 5000) {
        GridGraph2D::CongestionStats start = graph.computeStats();
        std::cout << "[Dirty tree realloc] TOF=" << start.totalOverflow
                  << " MOF=" << start.maxOverflow << "\n";
        if (start.totalOverflow == 0) return;

        std::vector<ISPDParser::Net*> candidates;
        collectTopologyCandidates(data, graph, candidates);
        if (static_cast<int>(candidates.size()) > maxNets) {
            candidates.resize(maxNets);
        }

        int accepted = 0;
        long long oldEdges = 0;
        long long newEdges = 0;
        for (ISPDParser::Net* net : candidates) {
            if (!net || net->pin2D.size() < 3 || net->twopin.empty()) continue;

            std::vector<ISPDParser::TwoPin> oldTwopins = net->twopin;
            for (const ISPDParser::TwoPin& tp : oldTwopins) {
                oldEdges += static_cast<long long>(tp.path.size());
            }

            removeNetDemand(*net, graph);
            std::vector<ISPDParser::TwoPin> rebuilt;
            bool ok = rebuildNetTwopinsFromCurrentTree(*net, graph, rebuilt);
            if (ok && !rebuilt.empty()) {
                net->twopin = rebuilt;
                addNetDemand(*net, graph);
                GridGraph2D::CongestionStats after = graph.computeStats();
                if (after.totalOverflow <= start.totalOverflow &&
                    after.maxOverflow <= start.maxOverflow &&
                    netPinsConnected(*net, graph)) {
                    ++accepted;
                    for (const ISPDParser::TwoPin& tp : net->twopin) {
                        newEdges += static_cast<long long>(tp.path.size());
                    }
                    continue;
                }
                removeNetDemand(*net, graph);
            }

            net->twopin = oldTwopins;
            addNetDemand(*net, graph);
            for (const ISPDParser::TwoPin& tp : net->twopin) {
                newEdges += static_cast<long long>(tp.path.size());
            }
        }

        GridGraph2D::CongestionStats afterPass = graph.computeStats();
        std::cout << "[Dirty tree realloc] candidates=" << candidates.size()
                  << " accepted=" << accepted
                  << " edges=" << oldEdges << "->" << newEdges
                  << " TOF=" << afterPass.totalOverflow
                  << " MOF=" << afterPass.maxOverflow << "\n";
        if (accepted > 0) graph.updateHistoryCosts();
    }

    void runBatchHotspotRepair(ISPDParser::ispdData& data,
                               GridGraph2D& graph,
                               int maxPasses = 4,
                               int maxHotEdges = 1024,
                               int batchSize = 1200) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats before = graph.computeStats();
            std::cout << "[Batch hotspot " << pass
                      << "] TOF=" << before.totalOverflow
                      << " MOF=" << before.maxOverflow << "\n";
            if (before.totalOverflow == 0) break;

            std::vector<HotEdge> hotEdges;
            collectHotEdges(graph, hotEdges);
            if (hotEdges.empty()) break;
            if (static_cast<int>(hotEdges.size()) > maxHotEdges) {
                hotEdges.resize(maxHotEdges);
            }

            std::set<ISPDParser::TwoPin*> seen;
            std::vector<ISPDParser::TwoPin*> candidates;
            collectHotspotCandidates(data, hotEdges, seen, candidates);
            if (candidates.empty()) break;
            sortRangeCandidates(candidates, graph);
            if (static_cast<int>(candidates.size()) > batchSize) {
                candidates.resize(batchSize);
            }

            struct SavedPath {
                ISPDParser::TwoPin* tp;
                std::vector<ISPDParser::RPoint> path;
            };
            std::vector<SavedPath> saved;
            saved.reserve(candidates.size());

            for (ISPDParser::TwoPin* tp : candidates) {
                if (!pathTouchesOverflow(*tp, graph)) continue;
                saved.push_back({tp, tp->path});
                removePathDemand(*tp, graph);
                tp->path.clear();
            }
            if (saved.empty()) break;

            int routed = 0;
            for (SavedPath& item : saved) {
                ISPDParser::TwoPin& tp = *item.tp;
                std::vector<ISPDParser::RPoint> newPath;
                const int oldLen = static_cast<int>(item.path.size());
                bool ok = monoRouter.route(tp, graph, 0.0, 260.0, newPath);
                if (!ok || newPath.empty()) {
                    newPath.clear();
                    ok = findPathAdaptiveForTwoPin(tp, graph, newPath,
                                                   0.0, 320.0,
                                                   5, 15, 180,
                                                   oldLen + 500);
                }

                if (ok && !newPath.empty()) {
                    tp.path = newPath;
                    addPathDemand(tp, graph);
                    ++routed;
                } else {
                    tp.path = item.path;
                    addPathDemand(tp, graph);
                }
            }

            GridGraph2D::CongestionStats after = graph.computeStats();
            if (after.totalOverflow < before.totalOverflow ||
                (after.totalOverflow == before.totalOverflow &&
                 after.maxOverflow < before.maxOverflow)) {
                std::cout << "[Batch hotspot " << pass
                          << "] candidates=" << candidates.size()
                          << " ripped=" << saved.size()
                          << " routed=" << routed
                          << " accepted TOF=" << after.totalOverflow
                          << " MOF=" << after.maxOverflow << "\n";
                graph.updateHistoryCosts();
                continue;
            }

            for (SavedPath& item : saved) {
                if (!item.tp->path.empty()) removePathDemand(*item.tp, graph);
                item.tp->path = item.path;
                addPathDemand(*item.tp, graph);
            }
            std::cout << "[Batch hotspot " << pass
                      << "] rejected routed=" << routed << "\n";
            break;
        }
    }

    void runGroupedHotspotRepair(ISPDParser::ispdData& data,
                                 GridGraph2D& graph,
                                 int maxPasses = 2,
                                 int maxHotEdges = 128,
                                 int maxGroupSize = 32) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats passBase = graph.computeStats();
            std::cout << "[Grouped hotspot " << pass
                      << "] TOF=" << passBase.totalOverflow
                      << " MOF=" << passBase.maxOverflow << "\n";
            if (passBase.totalOverflow == 0) break;

            std::vector<HotEdge> hotEdges;
            collectHotEdges(graph, hotEdges);
            if (hotEdges.empty()) break;
            if (static_cast<int>(hotEdges.size()) > maxHotEdges) {
                hotEdges.resize(maxHotEdges);
            }

            bool passImproved = false;
            int accepted = 0;
            int tried = 0;
            for (const HotEdge& hot : hotEdges) {
                if (currentOverflow(hot, graph) <= 0) continue;

                GridGraph2D::CongestionStats before = graph.computeStats();
                std::vector<ISPDParser::TwoPin*> group;
                collectSingleHotEdgeCandidates(data, hot, graph, group);
                if (group.empty()) continue;
                if (static_cast<int>(group.size()) > maxGroupSize) {
                    group.resize(maxGroupSize);
                }

                struct SavedPath {
                    ISPDParser::TwoPin* tp;
                    std::vector<ISPDParser::RPoint> path;
                };
                std::vector<SavedPath> saved;
                saved.reserve(group.size());
                for (ISPDParser::TwoPin* tp : group) {
                    if (tp->path.empty()) continue;
                    saved.push_back({tp, tp->path});
                    removePathDemand(*tp, graph);
                    tp->path.clear();
                }
                if (saved.empty()) continue;

                ++tried;
                std::stable_sort(saved.begin(), saved.end(),
                    [](const SavedPath& a, const SavedPath& b) {
                        long long aa = bboxArea(*a.tp);
                        long long bb = bboxArea(*b.tp);
                        if (aa != bb) return aa < bb;
                        return a.path.size() < b.path.size();
                    });

                bool routedAll = true;
                for (SavedPath& item : saved) {
                    if (!routeOneForGroup(*item.tp, graph,
                                          static_cast<int>(item.path.size()),
                                          420.0, 520.0, 700)) {
                        routedAll = false;
                        break;
                    }
                }

                GridGraph2D::CongestionStats after = graph.computeStats();
                if (routedAll && betterStats(after, before)) {
                    ++accepted;
                    passImproved = true;
                    continue;
                }

                for (SavedPath& item : saved) {
                    if (!item.tp->path.empty()) removePathDemand(*item.tp, graph);
                    item.tp->path = item.path;
                    addPathDemand(*item.tp, graph);
                }
            }

            GridGraph2D::CongestionStats afterPass = graph.computeStats();
            std::cout << "[Grouped hotspot " << pass
                      << "] tried=" << tried
                      << " accepted=" << accepted
                      << " TOF=" << afterPass.totalOverflow
                      << " MOF=" << afterPass.maxOverflow << "\n";
            if (!passImproved) break;
            graph.updateHistoryCosts();
        }
    }

    void runClusterHotspotRepair(ISPDParser::ispdData& data,
                                 GridGraph2D& graph,
                                 int maxPasses = 2,
                                 int maxClusters = 64,
                                 int maxGroupSize = 120) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats passBase = graph.computeStats();
            std::cout << "[Cluster hotspot " << pass
                      << "] TOF=" << passBase.totalOverflow
                      << " MOF=" << passBase.maxOverflow << "\n";
            if (passBase.totalOverflow == 0) break;

            std::vector<HotEdge> hotEdges;
            collectHotEdges(graph, hotEdges);
            if (hotEdges.empty()) break;
            if (static_cast<int>(hotEdges.size()) > maxClusters) {
                hotEdges.resize(maxClusters);
            }

            int tried = 0;
            int accepted = 0;
            bool passImproved = false;
            for (const HotEdge& seed : hotEdges) {
                if (currentOverflow(seed, graph) <= 0) continue;

                Rect cluster = makeHotCluster(seed, graph, pass);
                std::vector<ISPDParser::TwoPin*> group;
                collectClusterCandidates(data, cluster, graph, group);
                if (group.empty()) continue;
                if (static_cast<int>(group.size()) > maxGroupSize) {
                    group.resize(maxGroupSize);
                }

                if (rerouteCandidateGroup(group, graph, 760.0, 900)) {
                    ++accepted;
                    passImproved = true;
                }
                ++tried;
            }

            GridGraph2D::CongestionStats afterPass = graph.computeStats();
            std::cout << "[Cluster hotspot " << pass
                      << "] tried=" << tried
                      << " accepted=" << accepted
                      << " TOF=" << afterPass.totalOverflow
                      << " MOF=" << afterPass.maxOverflow << "\n";
            if (!passImproved) break;
            graph.updateHistoryCosts();
        }
    }

    void runOverflowFreePostRepair(ISPDParser::ispdData& data,
                                   GridGraph2D& graph,
                                   int maxCandidates = 1200) {
        if (!mazeRouter) return;

        GridGraph2D::CongestionStats start = graph.computeStats();
        std::cout << "[Overflow-free post] TOF=" << start.totalOverflow
                  << " MOF=" << start.maxOverflow << "\n";
        if (start.totalOverflow == 0) return;

        std::vector<ISPDParser::TwoPin*> candidates;
        candidates.reserve(maxCandidates * 2);
        for (ISPDParser::Net* net : data.nets) {
            for (ISPDParser::TwoPin& tp : net->twopin) {
                if (!tp.path.empty() && pathTouchesOverflow(tp, graph)) {
                    candidates.push_back(&tp);
                }
            }
        }
        sortRangeCandidates(candidates, graph);
        if (static_cast<int>(candidates.size()) > maxCandidates) {
            candidates.resize(maxCandidates);
        }

        int accepted = 0;
        for (ISPDParser::TwoPin* tp : candidates) {
            if (!pathTouchesOverflow(*tp, graph)) continue;

            GridGraph2D::CongestionStats before = graph.computeStats();
            std::vector<ISPDParser::RPoint> oldPath = tp->path;
            const int oldLen = static_cast<int>(oldPath.size());
            removePathDemand(*tp, graph);

            std::vector<ISPDParser::RPoint> newPath;
            bool ok = findPathAdaptiveForTwoPin(*tp, graph, newPath,
                                                0.0, 1200.0,
                                                12, 18, 210,
                                                oldLen + 1000);
            if (ok && !newPath.empty() &&
                pathOverflowScore(newPath, graph, routeDemand(*tp)) ==
                    static_cast<long long>(newPath.size())) {
                tp->path = newPath;
                addPathDemand(*tp, graph);
                GridGraph2D::CongestionStats after = graph.computeStats();
                if (betterStats(after, before)) {
                    ++accepted;
                    continue;
                }
                removePathDemand(*tp, graph);
            }

            tp->path = oldPath;
            addPathDemand(*tp, graph);
        }

        GridGraph2D::CongestionStats afterPost = graph.computeStats();
        std::cout << "[Overflow-free post] candidates=" << candidates.size()
                  << " accepted=" << accepted
                  << " TOF=" << afterPost.totalOverflow
                  << " MOF=" << afterPost.maxOverflow << "\n";
        if (accepted > 0) graph.updateHistoryCosts();
    }

    void runResidualOverflowRepair(ISPDParser::ispdData& data,
                                   GridGraph2D& graph,
                                   int maxPasses = 2,
                                   int maxHotEdges = 384,
                                   int maxCandidates = 1800) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats start = graph.computeStats();
            std::cout << "[Residual repair " << pass
                      << "] TOF=" << start.totalOverflow
                      << " MOF=" << start.maxOverflow << "\n";
            if (start.totalOverflow == 0) break;

            std::vector<HotEdge> hotEdges;
            collectHotEdges(graph, hotEdges);
            if (hotEdges.empty()) break;
            if (static_cast<int>(hotEdges.size()) > maxHotEdges) {
                hotEdges.resize(maxHotEdges);
            }

            std::set<ISPDParser::TwoPin*> seen;
            std::vector<ISPDParser::TwoPin*> candidates;
            candidates.reserve(maxCandidates * 2);
            collectHotspotCandidates(data, hotEdges, seen, candidates);
            if (candidates.empty()) break;

            sortPostCandidates(candidates, graph);
            if (static_cast<int>(candidates.size()) > maxCandidates) {
                candidates.resize(maxCandidates);
            }

            int accepted = 0;
            const double presentWeight = 420.0 + 180.0 * pass;
            const int maxMargin = 180 + 40 * pass;
            const int extraLength = 700 + 350 * pass;

            for (ISPDParser::TwoPin* tp : candidates) {
                if (!pathTouchesOverflow(*tp, graph)) continue;

                GridGraph2D::CongestionStats before = graph.computeStats();
                std::vector<ISPDParser::RPoint> oldPath = tp->path;
                ISPDParser::Point oldFrom = tp->from;
                ISPDParser::Point oldTo = tp->to;
                const int oldLen = static_cast<int>(oldPath.size());
                if (oldLen == 0) continue;

                removePathDemand(*tp, graph);
                std::vector<ISPDParser::RPoint> newPath;
                bool ok = findTreeAwareBridge(*tp, graph, newPath,
                                              presentWeight,
                                              maxMargin,
                                              oldLen + extraLength);
                if (!ok) {
                    tp->from = oldFrom;
                    tp->to = oldTo;
                    ok = findPathAdaptiveForTwoPin(*tp, graph, newPath,
                                                   0.0, presentWeight,
                                                   10, 20, maxMargin,
                                                   oldLen + extraLength);
                }

                if (ok && !newPath.empty()) {
                    tp->path = newPath;
                    addPathDemand(*tp, graph);
                    bool connected = (tp->parNet->pin2D.size() <= 2) ||
                                     netPinsConnected(*tp->parNet, graph);
                    GridGraph2D::CongestionStats after = graph.computeStats();
                    if (connected && betterStats(after, before)) {
                        ++accepted;
                        continue;
                    }
                    removePathDemand(*tp, graph);
                }

                tp->from = oldFrom;
                tp->to = oldTo;
                tp->path = oldPath;
                addPathDemand(*tp, graph);
            }

            GridGraph2D::CongestionStats afterPass = graph.computeStats();
            std::cout << "[Residual repair " << pass
                      << "] candidates=" << candidates.size()
                      << " accepted=" << accepted
                      << " TOF=" << afterPass.totalOverflow
                      << " MOF=" << afterPass.maxOverflow << "\n";
            if (accepted == 0 || !betterStats(afterPass, start)) break;
            graph.updateHistoryCosts();
        }
    }

    void runFocusedHotEdgeRepair(ISPDParser::ispdData& data,
                                 GridGraph2D& graph,
                                 int maxPasses = 1,
                                 int maxHotEdges = 128,
                                 int maxCandidatesPerEdge = 10) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats start = graph.computeStats();
            std::cout << "[Focused hot-edge " << pass
                      << "] TOF=" << start.totalOverflow
                      << " MOF=" << start.maxOverflow << "\n";
            if (start.totalOverflow == 0) break;

            std::vector<HotEdge> hotEdges;
            collectHotEdges(graph, hotEdges);
            if (hotEdges.empty()) break;
            if (static_cast<int>(hotEdges.size()) > maxHotEdges) {
                hotEdges.resize(maxHotEdges);
            }

            int tried = 0;
            int accepted = 0;
            for (const HotEdge& hot : hotEdges) {
                int hotBefore = currentOverflow(hot, graph);
                if (hotBefore <= 0) continue;

                std::vector<ISPDParser::TwoPin*> candidates;
                collectSingleHotEdgeCandidates(data, hot, graph, candidates);
                if (candidates.empty()) continue;
                if (static_cast<int>(candidates.size()) > maxCandidatesPerEdge) {
                    candidates.resize(maxCandidatesPerEdge);
                }

                for (ISPDParser::TwoPin* tp : candidates) {
                    if (!tp || tp->path.empty() || !pathUsesHotEdge(*tp, hot)) continue;

                    ++tried;
                    GridGraph2D::CongestionStats before = graph.computeStats();
                    hotBefore = currentOverflow(hot, graph);
                    if (hotBefore <= 0) break;

                    std::vector<ISPDParser::RPoint> oldPath = tp->path;
                    ISPDParser::Point oldFrom = tp->from;
                    ISPDParser::Point oldTo = tp->to;
                    int oldLen = static_cast<int>(oldPath.size());
                    removePathDemand(*tp, graph);

                    auto acceptFocusedPath = [&](std::vector<ISPDParser::RPoint>& candidate) -> bool {
                        if (candidate.empty()) return false;
                        tp->path = candidate;
                        addPathDemand(*tp, graph);
                        GridGraph2D::CongestionStats after = graph.computeStats();
                        int hotAfter = currentOverflow(hot, graph);
                        bool connected = (!tp->parNet || tp->parNet->pin2D.size() <= 2) ||
                                         netPinsConnected(*tp->parNet, graph);
                        if (hotAfter < hotBefore &&
                            connected &&
                            after.totalOverflow <= before.totalOverflow &&
                            after.maxOverflow <= before.maxOverflow) {
                            return true;
                        }
                        removePathDemand(*tp, graph);
                        tp->path.clear();
                        return false;
                    };

                    std::vector<ISPDParser::RPoint> newPath;
                    bool acceptedPath = false;
                    if (tp->parNet && tp->parNet->pin2D.size() > 2) {
                        bool ok = findTreeAwareBridge(*tp, graph, newPath,
                                                      980.0 + 180.0 * pass,
                                                      240 + 30 * pass,
                                                      oldLen + 1100 + 250 * pass);
                        if (ok && acceptFocusedPath(newPath)) {
                            acceptedPath = true;
                            ++accepted;
                            break;
                        }
                        tp->from = oldFrom;
                        tp->to = oldTo;
                        newPath.clear();
                    }

                    if (!acceptedPath) {
                        bool ok = findPathAdaptiveForTwoPin(*tp, graph, newPath,
                                                            0.0, 980.0 + 180.0 * pass,
                                                            15, 20, 240 + 30 * pass,
                                                            oldLen + 1100 + 250 * pass);
                        if (ok && acceptFocusedPath(newPath)) {
                            ++accepted;
                            break;
                        }
                    }

                    tp->from = oldFrom;
                    tp->to = oldTo;
                    tp->path = oldPath;
                    addPathDemand(*tp, graph);
                }
            }

            GridGraph2D::CongestionStats afterPass = graph.computeStats();
            std::cout << "[Focused hot-edge " << pass
                      << "] tried=" << tried
                      << " accepted=" << accepted
                      << " TOF=" << afterPass.totalOverflow
                      << " MOF=" << afterPass.maxOverflow << "\n";
            if (accepted == 0 || !betterStats(afterPass, start)) break;
            graph.updateHistoryCosts();
        }
    }

    void runMadeOfPostProcessing(ISPDParser::ispdData& data,
                                 GridGraph2D& graph,
                                 int maxPasses = 2,
                                 int maxCandidates = 2200) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats start = graph.computeStats();
            std::cout << "[MADEOF post " << pass
                      << "] TOF=" << start.totalOverflow
                      << " MOF=" << start.maxOverflow << "\n";
            if (start.totalOverflow == 0) break;

            std::vector<ISPDParser::TwoPin*> candidates;
            candidates.reserve(maxCandidates * 2);
            for (ISPDParser::Net* net : data.nets) {
                for (ISPDParser::TwoPin& tp : net->twopin) {
                    if (!tp.path.empty() && pathTouchesOverflow(tp, graph)) {
                        candidates.push_back(&tp);
                    }
                }
            }
            if (candidates.empty()) break;

            std::stable_sort(candidates.begin(), candidates.end(),
                [this, &graph](const ISPDParser::TwoPin* a,
                               const ISPDParser::TwoPin* b) {
                    long long oa = pathOverflowSum(*a, graph);
                    long long ob = pathOverflowSum(*b, graph);
                    if (oa != ob) return oa > ob;
                    long long ba = bboxArea(*a);
                    long long bb = bboxArea(*b);
                    if (ba != bb) return ba > bb;
                    return a->path.size() > b->path.size();
                });
            if (static_cast<int>(candidates.size()) > maxCandidates) {
                candidates.resize(maxCandidates);
            }

            int accepted = 0;
            const int maxMargin = 90 + 35 * pass;
            const int extraLength = 500 + 250 * pass;
            const double fullPenalty = 850.0 + 250.0 * pass;

            for (ISPDParser::TwoPin* tp : candidates) {
                if (!tp || tp->path.empty() || !pathTouchesOverflow(*tp, graph)) continue;

                GridGraph2D::CongestionStats before = graph.computeStats();
                std::vector<ISPDParser::RPoint> oldPath = tp->path;
                const int oldLen = static_cast<int>(oldPath.size());

                removePathDemand(*tp, graph);
                std::vector<ISPDParser::RPoint> newPath;
                bool ok = findPathAdaptiveForTwoPin(*tp, graph, newPath,
                                                    0.0, fullPenalty,
                                                    10, 15, maxMargin,
                                                    oldLen + extraLength,
                                                    true);
                if (ok && !newPath.empty()) {
                    tp->path = newPath;
                    addPathDemand(*tp, graph);
                    GridGraph2D::CongestionStats after = graph.computeStats();
                    if (betterStats(after, before)) {
                        ++accepted;
                        continue;
                    }
                    removePathDemand(*tp, graph);
                }

                tp->path = oldPath;
                addPathDemand(*tp, graph);
            }

            GridGraph2D::CongestionStats afterPass = graph.computeStats();
            std::cout << "[MADEOF post " << pass
                      << "] candidates=" << candidates.size()
                      << " accepted=" << accepted
                      << " TOF=" << afterPass.totalOverflow
                      << " MOF=" << afterPass.maxOverflow << "\n";
            if (accepted == 0 || !betterStats(afterPass, start)) break;
            graph.updateHistoryCosts();
        }
    }

    void runNthuP3PostProcessing(ISPDParser::ispdData& data,
                                 GridGraph2D& graph,
                                 int maxPasses = 3,
                                 int maxCandidates = 3600,
                                 int reallocNets = 0) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats start = graph.computeStats();
            std::cout << "[NTHU P3 post " << pass
                      << "] TOF=" << start.totalOverflow
                      << " MOF=" << start.maxOverflow << "\n";
            if (start.totalOverflow == 0) break;

            std::vector<ISPDParser::TwoPin*> candidates;
            candidates.reserve(maxCandidates * 2);
            collectP3OverflowCandidates(data, graph, candidates);
            if (candidates.empty()) break;
            if (static_cast<int>(candidates.size()) > maxCandidates) {
                candidates.resize(maxCandidates);
            }

            int accepted = 0;
            int fitAccepted = 0;
            const double madeOfPenalty = 950.0 + 220.0 * pass;
            const double normalPenalty = 760.0 + 180.0 * pass;
            const int maxMargin = 10 + 15 * (pass + 1);
            const int extraLength = 500 + 250 * pass;

            for (ISPDParser::TwoPin* tp : candidates) {
                if (!tp || tp->path.empty() || !pathTouchesOverflow(*tp, graph)) continue;

                GridGraph2D::CongestionStats before = graph.computeStats();
                std::vector<ISPDParser::RPoint> oldPath = tp->path;
                const int oldLen = static_cast<int>(oldPath.size());
                removePathDemand(*tp, graph);

                auto tryCandidate = [&](std::vector<ISPDParser::RPoint>& cand,
                                        bool preferFit) -> bool {
                    if (cand.empty()) return false;
                    tp->path = cand;
                    addPathDemand(*tp, graph);
                    GridGraph2D::CongestionStats after = graph.computeStats();

                    bool connected = (!tp->parNet || tp->parNet->pin2D.size() <= 2) ||
                                     netPinsConnected(*tp->parNet, graph);
                    bool noNewOverflow = pathAddsNoOverflow(*tp, cand, graph);
                    bool ok = connected &&
                              ((preferFit && noNewOverflow &&
                                after.totalOverflow <= before.totalOverflow &&
                                after.maxOverflow <= before.maxOverflow) ||
                               betterStats(after, before));
                    if (ok) {
                        if (noNewOverflow) ++fitAccepted;
                        return true;
                    }

                    removePathDemand(*tp, graph);
                    tp->path.clear();
                    return false;
                };

                bool done = false;
                std::vector<ISPDParser::RPoint> newPath;
                if (monoRouter.route(*tp, graph, 0.0, madeOfPenalty, newPath)) {
                    done = tryCandidate(newPath, true);
                }
                if (!done) {
                    newPath.clear();
                    bool ok = findPathAdaptiveForTwoPin(*tp, graph, newPath,
                                                        0.0, madeOfPenalty,
                                                        10, 15, maxMargin,
                                                        oldLen + extraLength,
                                                        true);
                    if (ok) done = tryCandidate(newPath, true);
                }
                if (!done) {
                    newPath.clear();
                    bool ok = findPathAdaptiveForTwoPin(*tp, graph, newPath,
                                                        0.0, normalPenalty,
                                                        10, 15, maxMargin + 40,
                                                        oldLen + extraLength + 250);
                    if (ok) done = tryCandidate(newPath, false);
                }

                if (done) {
                    ++accepted;
                } else {
                    tp->path = oldPath;
                    addPathDemand(*tp, graph);
                }
            }

            if (accepted > 0 && reallocNets > 0) {
                runDirtyTreeReallocation(data, graph, reallocNets);
            }

            GridGraph2D::CongestionStats afterPass = graph.computeStats();
            std::cout << "[NTHU P3 post " << pass
                      << "] candidates=" << candidates.size()
                      << " accepted=" << accepted
                      << " fit=" << fitAccepted
                      << " TOF=" << afterPass.totalOverflow
                      << " MOF=" << afterPass.maxOverflow << "\n";
            if (accepted == 0 || !betterStats(afterPass, start)) break;
            graph.updateHistoryCosts();
        }
    }

    void runTopologyRebuildRepair(ISPDParser::ispdData& data,
                                  GridGraph2D& graph,
                                  int maxPasses = 3,
                                  int maxNets = 600) {
        if (!mazeRouter) return;

        for (int pass = 0; pass < maxPasses; ++pass) {
            GridGraph2D::CongestionStats base = graph.computeStats();
            std::cout << "[Topology rebuild " << pass
                      << "] TOF=" << base.totalOverflow
                      << " MOF=" << base.maxOverflow << "\n";
            if (base.totalOverflow == 0) break;

            std::vector<ISPDParser::Net*> candidates;
            collectTopologyCandidates(data, graph, candidates);
            if (candidates.empty()) break;
            if (static_cast<int>(candidates.size()) > maxNets) {
                candidates.resize(maxNets);
            }

            bool improved = false;
            int accepted = 0;
            for (ISPDParser::Net* net : candidates) {
                if (net->pin2D.size() < 3 ||
                    net->pin2D.size() > TOPOLOGY_REBUILD_MAX_PINS) continue;

                GridGraph2D::CongestionStats before = graph.computeStats();
                std::vector<ISPDParser::TwoPin> oldTwopins = net->twopin;
                removeNetDemand(*net, graph);

                std::vector<std::vector<ISPDParser::TwoPin>> variants;
                buildTopologyVariants(*net, graph, variants);

                GridGraph2D::CongestionStats bestStats = before;
                std::vector<ISPDParser::TwoPin> bestTwopins;
                bool hasBest = false;

                for (std::vector<ISPDParser::TwoPin>& variant : variants) {
                    if (variant.empty()) continue;
                    net->twopin = variant;
                    bool routedAll = routeNetTwopins(*net, graph, 320.0, 260);
                    if (routedAll) {
                        reallocateCurrentRoutedTree(*net, graph);
                        GridGraph2D::CongestionStats after = graph.computeStats();
                        if (betterStats(after, bestStats)) {
                            bestStats = after;
                            bestTwopins = net->twopin;
                            hasBest = true;
                        }
                    }
                    removeNetDemand(*net, graph);
                    net->twopin.clear();
                }

                if (hasBest) {
                    net->twopin = bestTwopins;
                    addNetDemand(*net, graph);
                    improved = true;
                    ++accepted;
                } else {
                    net->twopin = oldTwopins;
                    addNetDemand(*net, graph);
                }
            }

            GridGraph2D::CongestionStats afterPass = graph.computeStats();
            std::cout << "[Topology rebuild " << pass
                      << "] candidates=" << candidates.size()
                      << " accepted=" << accepted
                      << " TOF=" << afterPass.totalOverflow
                      << " MOF=" << afterPass.maxOverflow << "\n";
            if (!improved) break;
            graph.updateHistoryCosts();
        }
    }

    // ----------------------------------------------------------------
    // Technique 4a — Selective Rip-up
    //
    // For each routed two-pin net:
    //   - Check whether the net's current path passes through ANY edge
    //     that is currently over capacity (using pathTouchesOverflow).
    //   - Only if it does: remove its demand contribution and mark it
    //     for rerouting.
    //   - Nets on uncongested paths are NOT touched.
    //
    // Returns a list of two-pin pointers that need to be rerouted.
    // ----------------------------------------------------------------
    std::vector<ISPDParser::TwoPin*>
    selectiveRipUp(ISPDParser::ispdData& data, GridGraph2D& graph) {
        std::vector<ISPDParser::TwoPin*> ripList;

        for (ISPDParser::Net* net : data.nets) {
            for (ISPDParser::TwoPin& tp : net->twopin) {
                if (tp.path.empty()) {
                    // Unrouted: needs routing but no demand to remove
                    tp.reroute = true;
                    ripList.push_back(&tp);
                    continue;
                }

                if (pathTouchesOverflow(tp, graph)) {
                    // This net contributes to (or is stuck in) congestion:
                    // remove its demand so the edge is freed, then mark for reroute.
                    removePathDemand(tp, graph);
                    tp.reroute = true;
                    ripList.push_back(&tp);
                } else {
                    // Safely routed — leave alone.
                    tp.reroute = false;
                }
            }
        }

        return ripList;
    }

    // ----------------------------------------------------------------
    // Technique 4b — Sort two-pin list by BBox area (ascending)
    //
    // Shorter nets (small BBox) are routed first because:
    //  - They have fewer detour options → route them while the grid is
    //    less congested so they claim the best nearby edges.
    //  - Longer nets are more flexible and can tolerate going around.
    //
    // Uses stable_sort so nets with the same area maintain insertion order,
    // keeping the result deterministic across runs.
    // ----------------------------------------------------------------
    static void sortByBBoxArea(std::vector<ISPDParser::TwoPin*>& list) {
        std::stable_sort(list.begin(), list.end(),
            [](const ISPDParser::TwoPin* a, const ISPDParser::TwoPin* b) {
                return bboxArea(*a) < bboxArea(*b);
            });
    }

    void sortByRRRScore(std::vector<ISPDParser::TwoPin*>& list,
                        const GridGraph2D& graph) const {
        std::stable_sort(list.begin(), list.end(),
            [this, &graph](const ISPDParser::TwoPin* a,
                           const ISPDParser::TwoPin* b) {
                long long sa = 30LL * overflowEdgeCount(*a, graph)
                             + static_cast<long long>(a->path.size());
                long long sb = 30LL * overflowEdgeCount(*b, graph)
                             + static_cast<long long>(b->path.size());
                if (sa != sb) return sa > sb;
                return bboxArea(*a) > bboxArea(*b);
            });
    }

    // ----------------------------------------------------------------
    // Setters for weight schedule (allow external tuning)
    // ----------------------------------------------------------------
    void setWeightSchedule(double hInc, double pInc) {
        hIncrement = hInc;
        pIncrement = pInc;
    }

private:
    struct HotEdge {
        int x;
        int y;
        bool hori;
        int overflow;
    };

    struct Rect {
        int x0;
        int y0;
        int x1;
        int y1;
    };

    MazeRouter*     mazeRouter;
    MonotonicRouter monoRouter;   // stateful buffer reuse across calls

    // PathFinder weight parameters
    double hWeight;     // history cost multiplier (current iteration)
    double pWeight;     // present penalty multiplier (current iteration)
    double hIncrement;  // added to hWeight each iteration
    double pIncrement;  // added to pWeight each iteration
    int    currentIteration;
    bool   netOwnershipEnabled;
    std::unordered_map<std::uint64_t, int> edgeOwnerUse;

    std::vector<long long> msDist;
    std::vector<int>       msParent;
    std::vector<int>       msSeen;
    std::vector<int>       msSink;
    std::vector<int>       msSteps;
    int                    msGen;

    // ----------------------------------------------------------------
    // BBox area helper — the sort key for Technique 4b
    // ----------------------------------------------------------------
    static inline long long bboxArea(const ISPDParser::TwoPin& tp) {
        long long dx = std::abs(tp.from.x - tp.to.x) + 1;
        long long dy = std::abs(tp.from.y - tp.to.y) + 1;
        return dx * dy;
    }

    static inline int pointId(const ISPDParser::Point& p, int numX) {
        return p.y * numX + p.x;
    }

    static inline ISPDParser::Point idPoint(int id, int numX) {
        return ISPDParser::Point(id % numX, id / numX);
    }

    static inline int edgeOtherVertex(const ISPDParser::RPoint& e,
                                      int u,
                                      int numX) {
        int a = e.y * numX + e.x;
        int b = e.hori ? a + 1 : a + numX;
        return (u == a) ? b : a;
    }

    static inline std::uint64_t ownershipKey(const ISPDParser::RPoint& rp,
                                             int numX,
                                             int netId) {
        std::uint64_t edgeId = (static_cast<std::uint64_t>(rp.y) *
                                static_cast<std::uint64_t>(numX) +
                                static_cast<std::uint64_t>(rp.x)) * 2ULL +
                               (rp.hori ? 0ULL : 1ULL);
        return (edgeId << 32) ^ static_cast<std::uint32_t>(netId);
    }

    bool sameNetOwnsEdge(int x,
                         int y,
                         bool hori,
                         int netId,
                         int numX) const {
        if (!netOwnershipEnabled || netId < 0) return false;
        ISPDParser::RPoint rp(x, y, 0, hori);
        return edgeOwnerUse.find(ownershipKey(rp, numX, netId)) != edgeOwnerUse.end();
    }

    static bool sameNetOwnsEdgeThunk(void* ctx,
                                     int x,
                                     int y,
                                     bool hori,
                                     int netId,
                                     int numX) {
        RRREngine* self = static_cast<RRREngine*>(ctx);
        return self && self->sameNetOwnsEdge(x, y, hori, netId, numX);
    }

    bool findPathAdaptiveForTwoPin(const ISPDParser::TwoPin& tp,
                                   GridGraph2D& graph,
                                   std::vector<ISPDParser::RPoint>& path,
                                   double historyWeight,
                                   double presentWeight,
                                   int initialMargin,
                                   int marginStep,
                                   int maxMargin,
                                   int maxLength,
                                   bool madeOfCost = false,
                                   bool ownerAwareCost = false) {
        const int netId = (ownerAwareCost && tp.parNet) ? tp.parNet->id : -1;
        return mazeRouter->findPathAdaptive(tp.from, tp.to, graph, path,
                                            routeDemand(tp),
                                            historyWeight, presentWeight,
                                            initialMargin, marginStep, maxMargin,
                                            maxLength, madeOfCost,
                                            netId,
                                            ownerAwareCost ? this : nullptr,
                                            ownerAwareCost ? &RRREngine::sameNetOwnsEdgeThunk : nullptr);
    }

    // ----------------------------------------------------------------
    // pathTouchesOverflow
    //
    // Walk the stored path of a two-pin net. For each unit edge on the
    // path, query the CURRENT overflow. Return true as soon as we find
    // any overflowed edge (early exit for performance).
    //
    // This is the key decision function for selective rip-up:
    //   true  -> net is a victim/cause of congestion -> rip it up
    //   false -> net lives in a clear area            -> leave it alone
    // ----------------------------------------------------------------
    bool pathTouchesOverflow(const ISPDParser::TwoPin& tp,
                             const GridGraph2D& graph) const {
        for (const ISPDParser::RPoint& rp : tp.path) {
            if (rp.hori) {
                if (graph.getHorOverflow(rp.x, rp.y) > 0) return true;
            } else {
                if (graph.getVerOverflow(rp.x, rp.y) > 0) return true;
            }
        }
        return false;
    }

    void collectHotEdges(const GridGraph2D& graph,
                         std::vector<HotEdge>& hotEdges) const {
        hotEdges.clear();
        for (int y = 0; y < graph.getNumY(); ++y) {
            for (int x = 0; x < graph.getNumX() - 1; ++x) {
                int ov = graph.getHorOverflow(x, y);
                if (ov > 0) hotEdges.push_back({x, y, true, ov});
            }
        }
        for (int y = 0; y < graph.getNumY() - 1; ++y) {
            for (int x = 0; x < graph.getNumX(); ++x) {
                int ov = graph.getVerOverflow(x, y);
                if (ov > 0) hotEdges.push_back({x, y, false, ov});
            }
        }
        std::stable_sort(hotEdges.begin(), hotEdges.end(),
            [](const HotEdge& a, const HotEdge& b) {
                return a.overflow > b.overflow;
            });
    }

    void collectHotspotCandidates(ISPDParser::ispdData& data,
                                  const std::vector<HotEdge>& hotEdges,
                                  std::set<ISPDParser::TwoPin*>& seen,
                                  std::vector<ISPDParser::TwoPin*>& candidates) const {
        std::set<std::tuple<int, int, bool>> hotSet;
        for (const HotEdge& hot : hotEdges) {
            hotSet.insert(std::make_tuple(hot.x, hot.y, hot.hori));
        }

        for (ISPDParser::Net* net : data.nets) {
            for (ISPDParser::TwoPin& tp : net->twopin) {
                if (seen.count(&tp)) continue;
                for (const ISPDParser::RPoint& rp : tp.path) {
                    if (hotSet.count(std::make_tuple(rp.x, rp.y, rp.hori))) {
                        seen.insert(&tp);
                        candidates.push_back(&tp);
                        break;
                    }
                }
            }
        }
    }

    int currentOverflow(const HotEdge& hot, const GridGraph2D& graph) const {
        return hot.hori ? graph.getHorOverflow(hot.x, hot.y)
                        : graph.getVerOverflow(hot.x, hot.y);
    }

    bool pathUsesHotEdge(const ISPDParser::TwoPin& tp,
                         const HotEdge& hot) const {
        for (const ISPDParser::RPoint& rp : tp.path) {
            if (rp.x == hot.x && rp.y == hot.y && rp.hori == hot.hori) {
                return true;
            }
        }
        return false;
    }

    void collectSingleHotEdgeCandidates(ISPDParser::ispdData& data,
                                        const HotEdge& hot,
                                        const GridGraph2D& graph,
                                        std::vector<ISPDParser::TwoPin*>& candidates) const {
        candidates.clear();
        for (ISPDParser::Net* net : data.nets) {
            for (ISPDParser::TwoPin& tp : net->twopin) {
                if (!tp.path.empty() && pathUsesHotEdge(tp, hot)) {
                    candidates.push_back(&tp);
                }
            }
        }
        std::stable_sort(candidates.begin(), candidates.end(),
            [this, &graph](const ISPDParser::TwoPin* a,
                           const ISPDParser::TwoPin* b) {
                long long sa = pathOverflowSum(*a, graph);
                long long sb = pathOverflowSum(*b, graph);
                if (sa != sb) return sa > sb;
                int ma = pathMaxOverflow(*a, graph);
                int mb = pathMaxOverflow(*b, graph);
                if (ma != mb) return ma > mb;
                return bboxArea(*a) < bboxArea(*b);
            });
    }

    bool routeOneForGroup(ISPDParser::TwoPin& tp,
                          GridGraph2D& graph,
                          int oldLen,
                          double monoPresent,
                          double mazePresent,
                          int extraLength) {
        std::vector<ISPDParser::RPoint> path;
        bool ok = monoRouter.route(tp, graph, 0.0, monoPresent, path);
        if (!ok || path.empty()) {
            path.clear();
            ok = findPathAdaptiveForTwoPin(tp, graph, path,
                                           0.0, mazePresent,
                                           8, 16, 180,
                                           oldLen + extraLength);
        }
        if (!ok || path.empty()) return false;
        tp.path = path;
        addPathDemand(tp, graph);
        return true;
    }

    Rect makeHotCluster(const HotEdge& seed,
                        const GridGraph2D& graph,
                        int pass) const {
        int radius = 7 + pass * 3 + std::min(16, seed.overflow);
        Rect r;
        r.x0 = std::max(0, seed.x - radius);
        r.y0 = std::max(0, seed.y - radius);
        r.x1 = std::min(graph.getNumX() - 1, seed.x + radius + (seed.hori ? 1 : 0));
        r.y1 = std::min(graph.getNumY() - 1, seed.y + radius + (seed.hori ? 0 : 1));
        return r;
    }

    bool pathIntersectsRect(const ISPDParser::TwoPin& tp,
                            const Rect& r) const {
        for (const ISPDParser::RPoint& rp : tp.path) {
            if (rp.x >= r.x0 && rp.x <= r.x1 &&
                rp.y >= r.y0 && rp.y <= r.y1) {
                return true;
            }
        }
        return false;
    }

    void collectClusterCandidates(ISPDParser::ispdData& data,
                                  const Rect& cluster,
                                  const GridGraph2D& graph,
                                  std::vector<ISPDParser::TwoPin*>& candidates) const {
        candidates.clear();
        for (ISPDParser::Net* net : data.nets) {
            for (ISPDParser::TwoPin& tp : net->twopin) {
                if (!tp.path.empty() &&
                    pathTouchesOverflow(tp, graph) &&
                    pathIntersectsRect(tp, cluster)) {
                    candidates.push_back(&tp);
                }
            }
        }
        sortRangeCandidates(candidates, graph);
    }

    bool rerouteCandidateGroup(std::vector<ISPDParser::TwoPin*>& group,
                               GridGraph2D& graph,
                               double presentWeight,
                               int extraLength) {
        GridGraph2D::CongestionStats before = graph.computeStats();

        struct SavedPath {
            ISPDParser::TwoPin* tp;
            std::vector<ISPDParser::RPoint> path;
        };
        std::vector<SavedPath> saved;
        saved.reserve(group.size());
        for (ISPDParser::TwoPin* tp : group) {
            if (tp->path.empty()) continue;
            saved.push_back({tp, tp->path});
            removePathDemand(*tp, graph);
            tp->path.clear();
        }
        if (saved.empty()) return false;

        std::stable_sort(saved.begin(), saved.end(),
            [](const SavedPath& a, const SavedPath& b) {
                long long aa = bboxArea(*a.tp);
                long long bb = bboxArea(*b.tp);
                if (aa != bb) return aa < bb;
                return a.path.size() < b.path.size();
            });

        bool routedAll = true;
        for (SavedPath& item : saved) {
            if (!routeOneForGroup(*item.tp, graph,
                                  static_cast<int>(item.path.size()),
                                  presentWeight * 0.8,
                                  presentWeight,
                                  extraLength)) {
                routedAll = false;
                break;
            }
        }

        GridGraph2D::CongestionStats after = graph.computeStats();
        if (routedAll && betterStats(after, before)) {
            return true;
        }

        for (SavedPath& item : saved) {
            if (!item.tp->path.empty()) removePathDemand(*item.tp, graph);
            item.tp->path = item.path;
            addPathDemand(*item.tp, graph);
        }
        return false;
    }

    void collectOverflowIntervals(const GridGraph2D& graph,
                                  int intervalCount,
                                  std::vector<std::vector<HotEdge>>& intervals) const {
        intervals.clear();
        if (intervalCount <= 0) intervalCount = 1;

        std::vector<HotEdge> hotEdges;
        collectHotEdges(graph, hotEdges);
        if (hotEdges.empty()) return;

        int maxOv = hotEdges.front().overflow;
        intervals.resize(intervalCount);
        for (const HotEdge& e : hotEdges) {
            int bucket = (maxOv - e.overflow) * intervalCount / maxOv;
            if (bucket < 0) bucket = 0;
            if (bucket >= intervalCount) bucket = intervalCount - 1;
            intervals[bucket].push_back(e);
        }
    }

    void buildExpandedRanges(const std::vector<HotEdge>& hotEdges,
                             const GridGraph2D& graph,
                             int pass,
                             int bucket,
                             std::vector<Rect>& ranges) const {
        ranges.clear();
        ranges.reserve(hotEdges.size());

        const int base = 3 + pass / 2 + bucket;
        for (const HotEdge& e : hotEdges) {
            int radius = base + std::min(18, e.overflow);
            Rect r;
            r.x0 = std::max(0, e.x - radius);
            r.y0 = std::max(0, e.y - radius);
            r.x1 = std::min(graph.getNumX() - 1, e.x + radius + (e.hori ? 1 : 0));
            r.y1 = std::min(graph.getNumY() - 1, e.y + radius + (e.hori ? 0 : 1));
            ranges.push_back(r);
        }
    }

    void markRanges(const std::vector<Rect>& ranges,
                    const GridGraph2D& graph,
                    std::vector<unsigned char>& horMark,
                    std::vector<unsigned char>& verMark) const {
        for (const Rect& r : ranges) {
            for (int y = r.y0; y <= r.y1; ++y) {
                for (int x = r.x0; x < r.x1 && x < graph.getNumX() - 1; ++x) {
                    horMark[y * graph.getNumX() + x] = 1;
                }
            }
            for (int y = r.y0; y < r.y1 && y < graph.getNumY() - 1; ++y) {
                for (int x = r.x0; x <= r.x1; ++x) {
                    verMark[y * graph.getNumX() + x] = 1;
                }
            }
        }
    }

    void collectMarkedCandidates(ISPDParser::ispdData& data,
                                 const GridGraph2D& graph,
                                 const std::vector<unsigned char>& horMark,
                                 const std::vector<unsigned char>& verMark,
                                 std::vector<ISPDParser::TwoPin*>& candidates) const {
        std::set<ISPDParser::TwoPin*> seen;
        for (ISPDParser::Net* net : data.nets) {
            for (ISPDParser::TwoPin& tp : net->twopin) {
                if (seen.count(&tp)) continue;
                for (const ISPDParser::RPoint& rp : tp.path) {
                    int idx = rp.y * graph.getNumX() + rp.x;
                    if ((rp.hori && horMark[idx]) || (!rp.hori && verMark[idx])) {
                        seen.insert(&tp);
                        candidates.push_back(&tp);
                        break;
                    }
                }
            }
        }
    }

    void buildEndpointCells(ISPDParser::ispdData& data,
                            const GridGraph2D& graph,
                            std::vector<std::vector<ISPDParser::TwoPin*>>& cells) const {
        cells.clear();
        cells.resize(graph.getSize());
        for (ISPDParser::Net* net : data.nets) {
            for (ISPDParser::TwoPin& tp : net->twopin) {
                if (tp.path.empty()) continue;
                int a = tp.from.y * graph.getNumX() + tp.from.x;
                int b = tp.to.y * graph.getNumX() + tp.to.x;
                if (a >= 0 && a < graph.getSize()) cells[a].push_back(&tp);
                if (b != a && b >= 0 && b < graph.getSize()) cells[b].push_back(&tp);
            }
        }
    }

    void collectEndpointRangeCandidates(const GridGraph2D& graph,
                                        const std::vector<Rect>& ranges,
                                        const std::vector<std::vector<ISPDParser::TwoPin*>>& cells,
                                        std::vector<ISPDParser::TwoPin*>& candidates) const {
        std::set<ISPDParser::TwoPin*> seen;
        for (const Rect& r : ranges) {
            for (int y = r.y0; y <= r.y1; ++y) {
                int base = y * graph.getNumX();
                for (int x = r.x0; x <= r.x1; ++x) {
                    int idx = base + x;
                    for (ISPDParser::TwoPin* tp : cells[idx]) {
                        if (seen.insert(tp).second) candidates.push_back(tp);
                    }
                }
            }
        }
    }

    void sortRangeCandidates(std::vector<ISPDParser::TwoPin*>& candidates,
                             const GridGraph2D& graph) const {
        sortPostCandidates(candidates, graph);
    }

    void sortPostCandidates(std::vector<ISPDParser::TwoPin*>& candidates,
                            const GridGraph2D& graph) const {
        std::stable_sort(candidates.begin(), candidates.end(),
            [this, &graph](const ISPDParser::TwoPin* a,
                           const ISPDParser::TwoPin* b) {
                long long sa = pathOverflowSum(*a, graph);
                long long sb = pathOverflowSum(*b, graph);
                if (sa != sb) return sa > sb;
                int ma = pathMaxOverflow(*a, graph);
                int mb = pathMaxOverflow(*b, graph);
                if (ma != mb) return ma > mb;
                int oa = overflowEdgeCount(*a, graph);
                int ob = overflowEdgeCount(*b, graph);
                if (oa != ob) return oa > ob;
                int la = boundedLength(*a);
                int lb = boundedLength(*b);
                if (la != lb) return la > lb;
                long long ba = bboxArea(*a);
                long long bb = bboxArea(*b);
                if (ba != bb) return ba > bb;
                return a->path.size() > b->path.size();
            });
    }

    void collectP3OverflowCandidates(ISPDParser::ispdData& data,
                                     const GridGraph2D& graph,
                                     std::vector<ISPDParser::TwoPin*>& candidates) const {
        candidates.clear();
        for (ISPDParser::Net* net : data.nets) {
            for (ISPDParser::TwoPin& tp : net->twopin) {
                if (!tp.path.empty() && pathTouchesOverflow(tp, graph)) {
                    candidates.push_back(&tp);
                }
            }
        }

        std::stable_sort(candidates.begin(), candidates.end(),
            [this, &graph](const ISPDParser::TwoPin* a,
                           const ISPDParser::TwoPin* b) {
                long long oa = pathOverflowSum(*a, graph);
                long long ob = pathOverflowSum(*b, graph);
                if (oa != ob) return oa > ob;
                int ba = std::abs(a->from.x - a->to.x)
                       + std::abs(a->from.y - a->to.y);
                int bb = std::abs(b->from.x - b->to.x)
                       + std::abs(b->from.y - b->to.y);
                if (ba != bb) return ba > bb;
                int ma = pathMaxOverflow(*a, graph);
                int mb = pathMaxOverflow(*b, graph);
                if (ma != mb) return ma > mb;
                return a->path.size() > b->path.size();
            });
    }

    void collectTopologyCandidates(ISPDParser::ispdData& data,
                                   const GridGraph2D& graph,
                                   std::vector<ISPDParser::Net*>& candidates) const {
        std::vector<std::pair<long long, ISPDParser::Net*>> scored;
        for (ISPDParser::Net* net : data.nets) {
            if (net->pin2D.size() < 3 ||
                net->pin2D.size() > TOPOLOGY_REBUILD_MAX_PINS ||
                net->pin3D.size() > 1000 || net->twopin.empty()) {
                continue;
            }
            long long score = 0;
            int touching = 0;
            for (const ISPDParser::TwoPin& tp : net->twopin) {
                long long s = pathOverflowSum(tp, graph);
                if (s > 0) {
                    score += s;
                    ++touching;
                }
            }
            if (score > 0) {
                score = score * 1000 + touching;
                scored.push_back({score, net});
            }
        }

        std::stable_sort(scored.begin(), scored.end(),
            [](const std::pair<long long, ISPDParser::Net*>& a,
               const std::pair<long long, ISPDParser::Net*>& b) {
                return a.first > b.first;
            });

        candidates.clear();
        candidates.reserve(scored.size());
        for (const auto& item : scored) candidates.push_back(item.second);
    }

    bool betterStats(const GridGraph2D::CongestionStats& a,
                     const GridGraph2D::CongestionStats& b) const {
        if (a.totalOverflow != b.totalOverflow) return a.totalOverflow < b.totalOverflow;
        return a.maxOverflow < b.maxOverflow;
    }

    void buildTopologyVariants(ISPDParser::Net& net,
                               const GridGraph2D& graph,
                               std::vector<std::vector<ISPDParser::TwoPin>>& variants) const {
        variants.clear();
        variants.reserve(6);

        std::vector<ISPDParser::TwoPin> cong;
        buildCongestionMST(net, graph, cong);
        if (!cong.empty()) variants.push_back(cong);

        if (ENABLE_FLUTE_TOPOLOGY_CANDIDATE) {
            std::vector<ISPDParser::TwoPin> flute;
            buildFluteTopology(net, flute);
            if (!flute.empty()) variants.push_back(flute);
        }

        std::vector<ISPDParser::TwoPin> vertical;
        buildMedianTrunkTopology(net, true, vertical);
        if (!vertical.empty()) variants.push_back(vertical);

        std::vector<ISPDParser::TwoPin> horizontal;
        buildMedianTrunkTopology(net, false, horizontal);
        if (!horizontal.empty()) variants.push_back(horizontal);

        std::vector<ISPDParser::TwoPin> congVertical;
        buildCongestionTrunkTopology(net, graph, true, congVertical);
        if (!congVertical.empty()) variants.push_back(congVertical);

        std::vector<ISPDParser::TwoPin> congHorizontal;
        buildCongestionTrunkTopology(net, graph, false, congHorizontal);
        if (!congHorizontal.empty()) variants.push_back(congHorizontal);
    }

    void appendTopologyEdge(ISPDParser::Net& net,
                            const ISPDParser::Point& a,
                            const ISPDParser::Point& b,
                            std::vector<ISPDParser::TwoPin>& out) const {
        if (a.x == b.x && a.y == b.y) return;
        ISPDParser::TwoPin tp;
        tp.from = a;
        tp.to = b;
        tp.parNet = &net;
        tp.reroute = true;
        out.push_back(tp);
    }

    void buildFluteTopology(ISPDParser::Net& net,
                            std::vector<ISPDParser::TwoPin>& out) const {
        out.clear();
        const size_t pinCount = net.pin2D.size();
        if (pinCount < 3 || pinCount > 80) return;

        std::vector<std::pair<ISPDParser::Point, ISPDParser::Point>> edges;
        if (!FluteRST::build(net.pin2D, edges)) return;
        if (edges.empty() || edges.size() > pinCount * 2) return;

        out.reserve(edges.size());
        for (const auto& e : edges) {
            appendTopologyEdge(net, e.first, e.second, out);
        }
    }

    void buildMedianTrunkTopology(ISPDParser::Net& net,
                                  bool vertical,
                                  std::vector<ISPDParser::TwoPin>& out) const {
        std::vector<ISPDParser::Point> pins = net.pin2D;
        std::sort(pins.begin(), pins.end(),
            [](const ISPDParser::Point& a, const ISPDParser::Point& b) {
                if (a.x != b.x) return a.x < b.x;
                return a.y < b.y;
            });
        pins.erase(std::unique(pins.begin(), pins.end(),
            [](const ISPDParser::Point& a, const ISPDParser::Point& b) {
                return a.x == b.x && a.y == b.y;
            }), pins.end());
        if (pins.size() < 3) return;

        std::vector<int> xs, ys;
        xs.reserve(pins.size());
        ys.reserve(pins.size());
        for (const auto& p : pins) {
            xs.push_back(p.x);
            ys.push_back(p.y);
        }
        std::sort(xs.begin(), xs.end());
        std::sort(ys.begin(), ys.end());
        const int mx = xs[xs.size() / 2];
        const int my = ys[ys.size() / 2];

        std::vector<ISPDParser::Point> trunk;
        trunk.reserve(pins.size());
        for (const auto& p : pins) {
            trunk.emplace_back(vertical ? mx : p.x, vertical ? p.y : my);
        }
        std::sort(trunk.begin(), trunk.end(),
            [vertical](const ISPDParser::Point& a, const ISPDParser::Point& b) {
                if (vertical) {
                    if (a.y != b.y) return a.y < b.y;
                    return a.x < b.x;
                }
                if (a.x != b.x) return a.x < b.x;
                return a.y < b.y;
            });
        trunk.erase(std::unique(trunk.begin(), trunk.end(),
            [](const ISPDParser::Point& a, const ISPDParser::Point& b) {
                return a.x == b.x && a.y == b.y;
            }), trunk.end());

        out.clear();
        out.reserve(pins.size() * 2);
        for (size_t i = 1; i < trunk.size(); ++i) {
            appendTopologyEdge(net, trunk[i - 1], trunk[i], out);
        }
        for (const auto& p : pins) {
            ISPDParser::Point proj(vertical ? mx : p.x, vertical ? p.y : my);
            appendTopologyEdge(net, p, proj, out);
        }
    }

    void buildCongestionTrunkTopology(ISPDParser::Net& net,
                                      const GridGraph2D& graph,
                                      bool vertical,
                                      std::vector<ISPDParser::TwoPin>& out) const {
        std::vector<ISPDParser::Point> pins = net.pin2D;
        std::sort(pins.begin(), pins.end(),
            [](const ISPDParser::Point& a, const ISPDParser::Point& b) {
                if (a.x != b.x) return a.x < b.x;
                return a.y < b.y;
            });
        pins.erase(std::unique(pins.begin(), pins.end(),
            [](const ISPDParser::Point& a, const ISPDParser::Point& b) {
                return a.x == b.x && a.y == b.y;
            }), pins.end());
        if (pins.size() < 3) return;

        std::vector<int> coords;
        coords.reserve(pins.size() + 5);
        int lo = std::numeric_limits<int>::max();
        int hi = std::numeric_limits<int>::min();
        for (const auto& p : pins) {
            int c = vertical ? p.x : p.y;
            coords.push_back(c);
            lo = std::min(lo, c);
            hi = std::max(hi, c);
        }
        coords.push_back((lo + hi) / 2);
        coords.push_back((2 * lo + hi) / 3);
        coords.push_back((lo + 2 * hi) / 3);
        coords.push_back(lo);
        coords.push_back(hi);
        std::sort(coords.begin(), coords.end());
        coords.erase(std::unique(coords.begin(), coords.end()), coords.end());

        int bestCoord = coords.front();
        double bestCost = std::numeric_limits<double>::infinity();
        for (int c : coords) {
            double cost = trunkTopologyCost(pins, graph, vertical, c);
            if (cost < bestCost) {
                bestCost = cost;
                bestCoord = c;
            }
        }

        buildFixedTrunkTopology(net, pins, vertical, bestCoord, out);
    }

    double trunkTopologyCost(const std::vector<ISPDParser::Point>& pins,
                             const GridGraph2D& graph,
                             bool vertical,
                             int coord) const {
        int lo = std::numeric_limits<int>::max();
        int hi = std::numeric_limits<int>::min();
        double cost = 0.0;
        for (const auto& p : pins) {
            int sweep = vertical ? p.y : p.x;
            lo = std::min(lo, sweep);
            hi = std::max(hi, sweep);
            ISPDParser::Point proj(vertical ? coord : p.x,
                                   vertical ? p.y : coord);
            cost += segmentCost(p, proj, graph);
            cost += 0.02 * static_cast<double>(std::abs(vertical ? p.x - coord
                                                                 : p.y - coord));
        }
        ISPDParser::Point a(vertical ? coord : lo, vertical ? lo : coord);
        ISPDParser::Point b(vertical ? coord : hi, vertical ? hi : coord);
        cost += segmentCost(a, b, graph);
        return cost;
    }

    void buildFixedTrunkTopology(ISPDParser::Net& net,
                                 const std::vector<ISPDParser::Point>& pins,
                                 bool vertical,
                                 int coord,
                                 std::vector<ISPDParser::TwoPin>& out) const {
        std::vector<ISPDParser::Point> trunk;
        trunk.reserve(pins.size());
        for (const auto& p : pins) {
            trunk.emplace_back(vertical ? coord : p.x, vertical ? p.y : coord);
        }
        std::sort(trunk.begin(), trunk.end(),
            [vertical](const ISPDParser::Point& a, const ISPDParser::Point& b) {
                if (vertical) {
                    if (a.y != b.y) return a.y < b.y;
                    return a.x < b.x;
                }
                if (a.x != b.x) return a.x < b.x;
                return a.y < b.y;
            });
        trunk.erase(std::unique(trunk.begin(), trunk.end(),
            [](const ISPDParser::Point& a, const ISPDParser::Point& b) {
                return a.x == b.x && a.y == b.y;
            }), trunk.end());

        out.clear();
        out.reserve(pins.size() * 2);
        for (size_t i = 1; i < trunk.size(); ++i) {
            appendTopologyEdge(net, trunk[i - 1], trunk[i], out);
        }
        for (const auto& p : pins) {
            ISPDParser::Point proj(vertical ? coord : p.x, vertical ? p.y : coord);
            appendTopologyEdge(net, p, proj, out);
        }
    }

    void buildCongestionMST(ISPDParser::Net& net,
                            const GridGraph2D& graph,
                            std::vector<ISPDParser::TwoPin>& out) const {
        std::vector<ISPDParser::Point> pins = net.pin2D;
        std::sort(pins.begin(), pins.end(),
            [](const ISPDParser::Point& a, const ISPDParser::Point& b) {
                if (a.x != b.x) return a.x < b.x;
                return a.y < b.y;
            });
        pins.erase(std::unique(pins.begin(), pins.end(),
            [](const ISPDParser::Point& a, const ISPDParser::Point& b) {
                return a.x == b.x && a.y == b.y;
            }), pins.end());

        const int n = static_cast<int>(pins.size());
        if (n < 2) return;

        std::vector<bool> inTree(n, false);
        std::vector<int> parent(n, -1);
        std::vector<double> best(n, 1e100);
        best[0] = 0.0;

        for (int iter = 0; iter < n; ++iter) {
            int u = -1;
            double bv = 1e100;
            for (int i = 0; i < n; ++i) {
                if (!inTree[i] && best[i] < bv) {
                    bv = best[i];
                    u = i;
                }
            }
            if (u < 0) break;
            inTree[u] = true;

            for (int v = 0; v < n; ++v) {
                if (inTree[v]) continue;
                double c = congestionPairCost(pins[u], pins[v], graph);
                if (c < best[v]) {
                    best[v] = c;
                    parent[v] = u;
                }
            }
        }

        out.clear();
        out.reserve(n - 1);
        for (int i = 1; i < n; ++i) {
            if (parent[i] < 0) continue;
            ISPDParser::TwoPin tp;
            tp.from = pins[parent[i]];
            tp.to = pins[i];
            tp.parNet = &net;
            tp.reroute = true;
            out.push_back(tp);
        }
    }

    double congestionPairCost(const ISPDParser::Point& a,
                              const ISPDParser::Point& b,
                              const GridGraph2D& graph) const {
        double hv = segmentCost(a, ISPDParser::Point(b.x, a.y), graph)
                  + segmentCost(ISPDParser::Point(b.x, a.y), b, graph);
        double vh = segmentCost(a, ISPDParser::Point(a.x, b.y), graph)
                  + segmentCost(ISPDParser::Point(a.x, b.y), b, graph);
        double manh = static_cast<double>(std::abs(a.x - b.x) + std::abs(a.y - b.y));
        return std::min(hv, vh) + 0.01 * manh;
    }

    double segmentCost(const ISPDParser::Point& a,
                       const ISPDParser::Point& b,
                       const GridGraph2D& graph) const {
        double cost = 0.0;
        if (a.y == b.y) {
            int y = a.y;
            int x0 = std::min(a.x, b.x);
            int x1 = std::max(a.x, b.x);
            for (int x = x0; x < x1; ++x) {
                int ov = graph.getHorOverflow(x, y);
                int cap = graph.getHorCapacity(x, y);
                int dem = graph.getHorDemand(x, y);
                double util = cap > 0 ? static_cast<double>(dem) / cap : 1000.0;
                cost += 1.0 + 50.0 * util + 2000.0 * ov;
            }
        } else if (a.x == b.x) {
            int x = a.x;
            int y0 = std::min(a.y, b.y);
            int y1 = std::max(a.y, b.y);
            for (int y = y0; y < y1; ++y) {
                int ov = graph.getVerOverflow(x, y);
                int cap = graph.getVerCapacity(x, y);
                int dem = graph.getVerDemand(x, y);
                double util = cap > 0 ? static_cast<double>(dem) / cap : 1000.0;
                cost += 1.0 + 50.0 * util + 2000.0 * ov;
            }
        }
        return cost;
    }

    bool routeNetTwopins(ISPDParser::Net& net,
                         GridGraph2D& graph,
                         double presentWeight,
                         int extraLength) {
        std::stable_sort(net.twopin.begin(), net.twopin.end(),
            [](const ISPDParser::TwoPin& a, const ISPDParser::TwoPin& b) {
                long long aa = bboxArea(a);
                long long bb = bboxArea(b);
                if (aa != bb) return aa < bb;
                int la = std::abs(a.from.x - a.to.x) + std::abs(a.from.y - a.to.y);
                int lb = std::abs(b.from.x - b.to.x) + std::abs(b.from.y - b.to.y);
                return la < lb;
            });

        for (ISPDParser::TwoPin& tp : net.twopin) {
            std::vector<ISPDParser::RPoint> path;
            bool ok = monoRouter.route(tp, graph, 0.0, presentWeight, path);
            if (!ok || path.empty()) {
                path.clear();
                int manh = std::abs(tp.from.x - tp.to.x)
                         + std::abs(tp.from.y - tp.to.y);
                ok = findPathAdaptiveForTwoPin(tp, graph, path,
                                               0.0, presentWeight,
                                               5, 10, 120,
                                               manh + extraLength);
            }
            if (!ok || path.empty()) return false;
            tp.path = path;
            addPathDemand(tp, graph);
        }
        return true;
    }

    bool reallocateCurrentRoutedTree(ISPDParser::Net& net,
                                     GridGraph2D& graph) {
        if (net.pin2D.size() < 3 || net.twopin.empty()) return false;

        std::vector<ISPDParser::TwoPin> routed = net.twopin;
        std::vector<ISPDParser::TwoPin> rebuilt;
        if (!rebuildNetTwopinsFromCurrentTree(net, graph, rebuilt) ||
            rebuilt.empty()) {
            return false;
        }

        removeNetDemand(net, graph);
        net.twopin = rebuilt;
        addNetDemand(net, graph);

        if (netPinsConnected(net, graph)) return true;

        removeNetDemand(net, graph);
        net.twopin = routed;
        addNetDemand(net, graph);
        return false;
    }

    bool collectComponent(const std::unordered_map<int, std::vector<int>>& adj,
                          int seed,
                          std::vector<int>& component) const {
        component.clear();
        auto it = adj.find(seed);
        if (it == adj.end()) return false;

        std::unordered_set<int> seen;
        std::vector<int> stack;
        seen.reserve(256);
        stack.push_back(seed);
        seen.insert(seed);

        while (!stack.empty()) {
            int u = stack.back();
            stack.pop_back();
            component.push_back(u);
            auto ait = adj.find(u);
            if (ait == adj.end()) continue;
            for (int v : ait->second) {
                if (seen.insert(v).second) stack.push_back(v);
            }
        }
        return true;
    }

    bool reconstructBridgePath(int sourceId,
                               int sinkId,
                               int numX,
                               std::vector<ISPDParser::RPoint>& path) const {
        path.clear();
        std::vector<ISPDParser::RPoint> rev;
        int cur = sinkId;
        while (cur != sourceId) {
            int par = msParent[cur];
            if (par < 0) return false;
            int cx = cur % numX;
            int cy = cur / numX;
            int px = par % numX;
            int py = par / numX;
            if (cx != px) {
                rev.emplace_back(std::min(cx, px), cy, 0, true);
            } else if (cy != py) {
                rev.emplace_back(cx, std::min(cy, py), 0, false);
            } else {
                return false;
            }
            cur = par;
        }
        path.assign(rev.rbegin(), rev.rend());
        return !path.empty();
    }

    bool netPinsConnected(const ISPDParser::Net& net,
                          const GridGraph2D& graph) const {
        (void)graph;
        if (net.pin2D.size() <= 1 || net.pin3D.size() > 1000) return true;

        const int numX = graph.getNumX();
        std::unordered_map<int, std::vector<int>> adj;
        adj.reserve(static_cast<size_t>(net.twopin.size()) * 8);
        for (const ISPDParser::TwoPin& tp : net.twopin) {
            for (const ISPDParser::RPoint& e : tp.path) {
                int a = e.y * numX + e.x;
                int b = e.hori ? a + 1 : a + numX;
                adj[a].push_back(b);
                adj[b].push_back(a);
            }
        }

        int start = pointId(net.pin2D.front(), numX);
        auto it = adj.find(start);
        if (it == adj.end()) return false;

        std::unordered_set<int> seen;
        std::vector<int> stack;
        seen.reserve(256);
        seen.insert(start);
        stack.push_back(start);
        while (!stack.empty()) {
            int u = stack.back();
            stack.pop_back();
            auto ait = adj.find(u);
            if (ait == adj.end()) continue;
            for (int v : ait->second) {
                if (seen.insert(v).second) stack.push_back(v);
            }
        }

        for (const ISPDParser::Point& pin : net.pin2D) {
            if (!seen.count(pointId(pin, numX))) return false;
        }
        return true;
    }

    bool rebuildNetTwopinsFromCurrentTree(ISPDParser::Net& net,
                                          const GridGraph2D& graph,
                                          std::vector<ISPDParser::TwoPin>& rebuilt) const {
        rebuilt.clear();
        if (net.pin2D.size() <= 1) return true;

        const int numX = graph.getNumX();
        const int numY = graph.getNumY();
        const int size = graph.getSize();

        std::unordered_map<int, std::vector<int>> adj;
        adj.reserve(static_cast<size_t>(net.twopin.size()) * 10);
        std::set<std::pair<int, int>> uniqueEdges;
        for (const ISPDParser::TwoPin& tp : net.twopin) {
            for (const ISPDParser::RPoint& e : tp.path) {
                if (e.x < 0 || e.y < 0 ||
                    e.x >= numX || e.y >= numY ||
                    (e.hori && e.x + 1 >= numX) ||
                    (!e.hori && e.y + 1 >= numY)) {
                    return false;
                }
                int a = e.y * numX + e.x;
                int b = e.hori ? a + 1 : a + numX;
                if (a < 0 || a >= size || b < 0 || b >= size) return false;
                if (a > b) std::swap(a, b);
                if (uniqueEdges.insert(std::make_pair(a, b)).second) {
                    adj[a].push_back(b);
                    adj[b].push_back(a);
                }
            }
        }

        std::unordered_set<int> terminals;
        terminals.reserve(net.pin2D.size() * 2);
        for (const ISPDParser::Point& pin : net.pin2D) {
            int id = pointId(pin, numX);
            if (id < 0 || id >= size) return false;
            terminals.insert(id);
        }

        int root = pointId(net.pin2D.front(), numX);
        if (!adj.count(root)) return false;

        auto appendSegment = [&](const std::vector<int>& vertices) {
            if (vertices.size() <= 1) return;
            ISPDParser::TwoPin tp;
            tp.from = idPoint(vertices.front(), numX);
            tp.to = idPoint(vertices.back(), numX);
            tp.parNet = &net;
            tp.reroute = false;
            tp.path.reserve(vertices.size() - 1);
            for (size_t i = 1; i < vertices.size(); ++i) {
                int a = vertices[i - 1];
                int b = vertices[i];
                int ax = a % numX;
                int ay = a / numX;
                int bx = b % numX;
                int by = b / numX;
                if (ax != bx) {
                    tp.path.emplace_back(std::min(ax, bx), ay, 0, true);
                } else if (ay != by) {
                    tp.path.emplace_back(ax, std::min(ay, by), 0, false);
                }
            }
            if (!tp.path.empty()) rebuilt.push_back(tp);
        };

        std::unordered_set<int> visited;
        visited.reserve(uniqueEdges.size() + 1);
        std::vector<std::vector<int>> stack;
        stack.push_back(std::vector<int>(1, root));

        while (!stack.empty()) {
            std::vector<int> path = stack.back();
            stack.pop_back();

            int u = path.back();
            visited.insert(u);

            std::vector<int> next;
            auto it = adj.find(u);
            if (it != adj.end()) {
                for (int v : it->second) {
                    if (!visited.count(v)) next.push_back(v);
                }
            }

            bool cutHere = (path.size() > 1) &&
                           (terminals.count(u) || next.size() > 1);
            if (cutHere) {
                appendSegment(path);
                path.clear();
                path.push_back(u);
            }

            if (next.empty()) {
                if (terminals.count(u) && path.size() > 1) {
                    appendSegment(path);
                }
                continue;
            }

            for (size_t i = 1; i < next.size(); ++i) {
                std::vector<int> branch = path;
                branch.push_back(next[i]);
                stack.push_back(branch);
            }
            path.push_back(next[0]);
            stack.push_back(path);
        }

        if (rebuilt.empty()) return false;

        std::unordered_set<int> reached;
        reached.reserve(terminals.size() * 2);
        for (const ISPDParser::TwoPin& tp : rebuilt) {
            for (const ISPDParser::RPoint& e : tp.path) {
                int a = e.y * numX + e.x;
                int b = e.hori ? a + 1 : a + numX;
                reached.insert(a);
                reached.insert(b);
            }
        }
        for (int terminal : terminals) {
            if (!reached.count(terminal)) return false;
        }
        return true;
    }

    bool findTreeAwareBridge(ISPDParser::TwoPin& tp,
                             GridGraph2D& graph,
                             std::vector<ISPDParser::RPoint>& path,
                             double presentWeight,
                             int maxMargin,
                             int maxLength) {
        path.clear();
        ISPDParser::Net* net = tp.parNet;
        if (!net || net->pin2D.size() < 3 ||
            net->pin2D.size() > TREE_AWARE_MAX_PINS) return false;
        if (tp.path.empty()) return false;

        const int numX = graph.getNumX();
        const int numY = graph.getNumY();
        const int size = graph.getSize();

        std::unordered_map<int, std::vector<int>> adj;
        adj.reserve(static_cast<size_t>(net->twopin.size()) * 8);
        for (const ISPDParser::TwoPin& other : net->twopin) {
            if (&other == &tp) continue;
            for (const ISPDParser::RPoint& e : other.path) {
                int a = e.y * numX + e.x;
                int b = e.hori ? a + 1 : a + numX;
                if (a < 0 || a >= size || b < 0 || b >= size) continue;
                adj[a].push_back(b);
                adj[b].push_back(a);
            }
        }
        if (adj.empty()) return false;

        std::vector<int> srcComp;
        std::vector<int> dstComp;
        if (!collectComponent(adj, pointId(tp.from, numX), srcComp)) return false;
        if (!collectComponent(adj, pointId(tp.to, numX), dstComp)) return false;
        if (srcComp.empty() || dstComp.empty()) return false;

        std::unordered_set<int> srcSet;
        srcSet.reserve(srcComp.size());
        for (int id : srcComp) srcSet.insert(id);
        bool alreadyConnected = false;
        for (int id : dstComp) {
            if (srcSet.count(id)) {
                alreadyConnected = true;
                break;
            }
        }
        if (alreadyConnected) return false;

        int x0 = std::min(tp.from.x, tp.to.x) - maxMargin;
        int y0 = std::min(tp.from.y, tp.to.y) - maxMargin;
        int x1 = std::max(tp.from.x, tp.to.x) + maxMargin;
        int y1 = std::max(tp.from.y, tp.to.y) + maxMargin;
        x0 = std::max(0, x0);
        y0 = std::max(0, y0);
        x1 = std::min(numX - 1, x1);
        y1 = std::min(numY - 1, y1);

        if (static_cast<int>(msDist.size()) != size) {
            msDist.assign(size, 0);
            msParent.assign(size, -1);
            msSeen.assign(size, 0);
            msSink.assign(size, 0);
            msSteps.assign(size, 0);
            msGen = 1;
        }
        if (++msGen == std::numeric_limits<int>::max()) {
            std::fill(msSeen.begin(), msSeen.end(), 0);
            std::fill(msSink.begin(), msSink.end(), 0);
            msGen = 1;
        }

        struct QNode {
            long long cost;
            int id;
            bool operator<(const QNode& o) const { return cost > o.cost; }
        };
        std::priority_queue<QNode> pq;

        int sinkCount = 0;
        for (int id : dstComp) {
            int x = id % numX;
            int y = id / numX;
            if (x < x0 || x > x1 || y < y0 || y > y1) continue;
            msSink[id] = msGen;
            ++sinkCount;
        }
        if (sinkCount == 0) return false;

        int sourceCount = 0;
        for (int id : srcComp) {
            int x = id % numX;
            int y = id / numX;
            if (x < x0 || x > x1 || y < y0 || y > y1) continue;
            msSeen[id] = msGen;
            msDist[id] = 0;
            msParent[id] = -1;
            msSteps[id] = 0;
            pq.push({0, id});
            ++sourceCount;
        }
        if (sourceCount == 0) return false;

        const int demand = routeDemand(tp);
        int foundSink = -1;
        int foundSource = -1;
        const int dx[4] = {1, -1, 0, 0};
        const int dy[4] = {0, 0, 1, -1};

        while (!pq.empty()) {
            QNode cur = pq.top();
            pq.pop();
            if (cur.cost != msDist[cur.id]) continue;

            if (msSink[cur.id] == msGen) {
                foundSink = cur.id;
                int walk = cur.id;
                while (msParent[walk] >= 0) walk = msParent[walk];
                foundSource = walk;
                break;
            }

            int cx = cur.id % numX;
            int cy = cur.id / numX;
            if (maxLength >= 0 && msSteps[cur.id] > maxLength) continue;

            for (int dir = 0; dir < 4; ++dir) {
                int nx = cx + dx[dir];
                int ny = cy + dy[dir];
                if (nx < x0 || nx > x1 || ny < y0 || ny > y1) continue;
                int nid = ny * numX + nx;
                bool hori = (nx != cx);
                int ex = hori ? std::min(cx, nx) : cx;
                int ey = hori ? cy : std::min(cy, ny);
                double raw = hori
                           ? graph.horEdgeCost(ex, ey, 0.0, presentWeight, demand)
                           : graph.verEdgeCost(ex, ey, 0.0, presentWeight, demand);
                long long nd = cur.cost + static_cast<long long>(raw * 1000.0);
                if (msSeen[nid] != msGen || nd < msDist[nid]) {
                    msSeen[nid] = msGen;
                    msDist[nid] = nd;
                    msParent[nid] = cur.id;
                    msSteps[nid] = msSteps[cur.id] + 1;
                    pq.push({nd, nid});
                }
            }
        }

        if (foundSink < 0 || foundSource < 0) return false;
        if (!reconstructBridgePath(foundSource, foundSink, numX, path)) return false;
        tp.from = idPoint(foundSource, numX);
        tp.to = idPoint(foundSink, numX);
        return true;
    }

    void removeNetDemand(const ISPDParser::Net& net, GridGraph2D& graph) {
        for (const ISPDParser::TwoPin& tp : net.twopin) {
            if (!tp.path.empty()) removePathDemand(tp, graph);
        }
    }

    void addNetDemand(const ISPDParser::Net& net, GridGraph2D& graph) {
        for (const ISPDParser::TwoPin& tp : net.twopin) {
            if (!tp.path.empty()) addPathDemand(tp, graph);
        }
    }

    bool rerouteWithLocalDelta(ISPDParser::TwoPin& tp,
                               GridGraph2D& graph,
                               double presentWeight,
                               int initialMargin,
                               int marginStep,
                               int maxMargin,
                               int extraLength) {
        std::vector<ISPDParser::RPoint> oldPath = tp.path;
        if (oldPath.empty()) return false;

        long long beforeLocal = localOverflowSum(oldPath, oldPath, graph);
        int beforeMax = pathMaxOverflowFromEdges(oldPath, graph);
        int oldLen = static_cast<int>(oldPath.size());

        removePathDemand(tp, graph);
        std::vector<ISPDParser::RPoint> newPath;
        if (monoRouter.route(tp, graph, 0.0, presentWeight, newPath) && !newPath.empty()) {
            tp.path = newPath;
            addPathDemand(tp, graph);
            long long afterLocal = localOverflowSum(oldPath, newPath, graph);
            int afterMax = localMaxOverflow(oldPath, newPath, graph);
            if (afterLocal < beforeLocal ||
                (afterLocal == beforeLocal && afterMax < beforeMax)) {
                return true;
            }
            removePathDemand(tp, graph);
            newPath.clear();
        }

        bool ok = findPathAdaptiveForTwoPin(tp, graph, newPath,
                                            0.0, presentWeight,
                                            initialMargin, marginStep, maxMargin,
                                            oldLen + extraLength);
        if (ok && !newPath.empty()) {
            tp.path = newPath;
            addPathDemand(tp, graph);
            long long afterLocal = localOverflowSum(oldPath, newPath, graph);
            int afterMax = localMaxOverflow(oldPath, newPath, graph);
            if (afterLocal < beforeLocal ||
                (afterLocal == beforeLocal && afterMax < beforeMax)) {
                return true;
            }
            removePathDemand(tp, graph);
        }

        tp.path = oldPath;
        addPathDemand(tp, graph);
        return false;
    }

    bool rerouteWithTreeAwareLocalDelta(ISPDParser::TwoPin& tp,
                                        GridGraph2D& graph,
                                        double presentWeight,
                                        int initialMargin,
                                        int marginStep,
                                        int maxMargin,
                                        int extraLength) {
        std::vector<ISPDParser::RPoint> oldPath = tp.path;
        if (oldPath.empty()) return false;

        ISPDParser::Point oldFrom = tp.from;
        ISPDParser::Point oldTo = tp.to;
        const long long beforeLocal = localOverflowSum(oldPath, oldPath, graph);
        const int beforeMax = pathMaxOverflowFromEdges(oldPath, graph);
        const int oldLen = static_cast<int>(oldPath.size());

        removePathDemand(tp, graph);

        auto acceptOrUndo = [&](std::vector<ISPDParser::RPoint>& candidate) -> bool {
            if (candidate.empty()) return false;
            tp.path = candidate;
            addPathDemand(tp, graph);

            bool connected = true;
            if ((tp.from.x != oldFrom.x || tp.from.y != oldFrom.y ||
                 tp.to.x != oldTo.x || tp.to.y != oldTo.y) &&
                tp.parNet && tp.parNet->pin2D.size() > 2) {
                connected = netPinsConnected(*tp.parNet, graph);
            }

            long long afterLocal = localOverflowSum(oldPath, candidate, graph);
            int afterMax = localMaxOverflow(oldPath, candidate, graph);
            if (connected &&
                (afterLocal < beforeLocal ||
                 (afterLocal == beforeLocal && afterMax < beforeMax))) {
                return true;
            }

            removePathDemand(tp, graph);
            tp.path.clear();
            return false;
        };

        std::vector<ISPDParser::RPoint> newPath;
        if (findTreeAwareBridge(tp, graph, newPath,
                                presentWeight,
                                maxMargin,
                                oldLen + extraLength)) {
            if (acceptOrUndo(newPath)) return true;
            newPath.clear();
        }

        tp.from = oldFrom;
        tp.to = oldTo;

        if (monoRouter.route(tp, graph, 0.0, presentWeight, newPath) &&
            acceptOrUndo(newPath)) {
            return true;
        }
        newPath.clear();

        bool ok = findPathAdaptiveForTwoPin(tp, graph, newPath,
                                            0.0, presentWeight,
                                            initialMargin, marginStep, maxMargin,
                                            oldLen + extraLength);
        if (ok && acceptOrUndo(newPath)) {
            return true;
        }

        tp.from = oldFrom;
        tp.to = oldTo;
        tp.path = oldPath;
        addPathDemand(tp, graph);
        return false;
    }

    // ----------------------------------------------------------------
    // Technique 3 — Hybrid routing pipeline for a single two-pin net
    //
    // Small nets (BBox area <= threshold): Monotonic DP (fast, cost-aware)
    // Large nets or monotonic failure:     BLMR Maze (can detour)
    // ----------------------------------------------------------------
    void rerouteOne(ISPDParser::TwoPin& tp, GridGraph2D& graph) {
        if (!mazeRouter) return;

        std::vector<ISPDParser::RPoint> oldPath = tp.path;
        std::vector<ISPDParser::RPoint> path;
        long long area = bboxArea(tp);
        long long oldScore = oldPath.empty()
                            ? std::numeric_limits<long long>::max()
                            : pathOverflowScore(oldPath, graph, routeDemand(tp));

        // Stage 1: Monotonic routing for small nets (area <= 400)
        // Small nets have limited routing options, monotonic is
        // both fast and effective. Large nets need the maze router
        // to detour around hot spots.
        if (area <= 400) {
            if (monoRouter.route(tp, graph, hWeight, pWeight, path) && !path.empty()) {
                if (acceptCandidate(path, graph, routeDemand(tp), oldScore)) {
                    tp.path = path;
                    addPathDemand(tp, graph);
                    tp.reroute = false;
                    return;
                }
            }
        }

        // Stage 2: BLMR Maze routing
        path.clear();
        if (findPathAdaptiveForTwoPin(tp, graph, path,
                                      hWeight, pWeight,
                                      MazeRouter::ADAPTIVE_INITIAL_MARGIN,
                                      MazeRouter::ADAPTIVE_MARGIN_STEP,
                                      MazeRouter::ADAPTIVE_MAX_MARGIN,
                                      -1)) {
            if (acceptCandidate(path, graph, routeDemand(tp), oldScore)) {
                tp.path = path;
                addPathDemand(tp, graph);
                tp.reroute = false;
                return;
            }
        }

        // If both fail, restore the previous legal route.  Leaving path empty
        // here creates an unrouted net in the final output.
        if (!oldPath.empty()) {
            tp.path = oldPath;
            addPathDemand(tp, graph);
            tp.reroute = false;
        }
    }

    // (findMonotonicPath removed — now lives in MonotonicRouter.h)

    bool acceptCandidate(const std::vector<ISPDParser::RPoint>& candidate,
                         const GridGraph2D& graph,
                         int demand,
                         long long oldScore) const {
        long long newScore = pathOverflowScore(candidate, graph, demand);
        return newScore <= oldScore;
    }

    bool tryEdgeShift(const ISPDParser::TwoPin& tp,
                      const GridGraph2D& graph,
                      const std::vector<ISPDParser::RPoint>& oldPath,
                      std::vector<ISPDParser::RPoint>& bestPath) const {
        if (oldPath.empty()) return false;

        std::vector<ISPDParser::RPoint> candidate;
        long long oldScore = pathOverflowScore(oldPath, graph, routeDemand(tp));
        long long bestScore = oldScore;

        for (size_t i = 0; i < oldPath.size(); ++i) {
            const ISPDParser::RPoint& e = oldPath[i];
            if (!isHotEdge(e, graph, routeDemand(tp))) continue;
            if (e.hori) {
                tryShiftedEdge(tp, graph, oldPath, i, +1, candidate, bestPath, bestScore);
                tryShiftedEdge(tp, graph, oldPath, i, -1, candidate, bestPath, bestScore);
            } else {
                tryShiftedEdge(tp, graph, oldPath, i, +1, candidate, bestPath, bestScore);
                tryShiftedEdge(tp, graph, oldPath, i, -1, candidate, bestPath, bestScore);
            }
        }

        return bestScore < oldScore && !bestPath.empty();
    }

    bool isHotEdge(const ISPDParser::RPoint& e,
                   const GridGraph2D& graph,
                   int demand) const {
        if (e.hori) {
            int used = graph.getHorDemand(e.x, e.y);
            int cap = graph.getHorCapacity(e.x, e.y);
            return used + demand > cap;
        }
        int used = graph.getVerDemand(e.x, e.y);
        int cap = graph.getVerCapacity(e.x, e.y);
        return used + demand > cap;
    }

    void tryShiftedEdge(const ISPDParser::TwoPin& tp,
                        const GridGraph2D& graph,
                        const std::vector<ISPDParser::RPoint>& oldPath,
                        size_t edgeIndex,
                        int shift,
                        std::vector<ISPDParser::RPoint>& candidate,
                        std::vector<ISPDParser::RPoint>& bestPath,
                        long long& bestScore) const {
        const ISPDParser::RPoint& e = oldPath[edgeIndex];
        candidate.clear();
        candidate.reserve(oldPath.size() + 2);
        candidate.insert(candidate.end(), oldPath.begin(), oldPath.begin() + edgeIndex);

        int cx = tp.from.x;
        int cy = tp.from.y;
        if (!advanceAlongPath(cx, cy, oldPath, edgeIndex)) return;

        if (e.hori) {
            int y2 = e.y + shift;
            if (y2 < 0 || y2 >= graph.getNumY()) return;
            if (e.x < 0 || e.x >= graph.getNumX() - 1) return;

            int startX = (cx == e.x + 1) ? e.x + 1 : e.x;
            int endX = (startX == e.x) ? e.x + 1 : e.x;
            candidate.emplace_back(startX, std::min(e.y, y2), 0, false);
            candidate.emplace_back(e.x, y2, 0, true);
            candidate.emplace_back(endX, std::min(e.y, y2), 0, false);
        } else {
            int x2 = e.x + shift;
            if (x2 < 0 || x2 >= graph.getNumX()) return;
            if (e.y < 0 || e.y >= graph.getNumY() - 1) return;

            int startY = (cy == e.y + 1) ? e.y + 1 : e.y;
            int endY = (startY == e.y) ? e.y + 1 : e.y;
            candidate.emplace_back(std::min(e.x, x2), startY, 0, true);
            candidate.emplace_back(x2, e.y, 0, false);
            candidate.emplace_back(std::min(e.x, x2), endY, 0, true);
        }

        candidate.insert(candidate.end(), oldPath.begin() + edgeIndex + 1, oldPath.end());
        if (!isContinuousUnitPath(tp.from, candidate)) return;

        long long score = pathOverflowScore(candidate, graph, routeDemand(tp));
        if (score < bestScore) {
            bestScore = score;
            bestPath = candidate;
        }
    }

    bool isContinuousUnitPath(ISPDParser::Point source,
                              const std::vector<ISPDParser::RPoint>& path) const {
        int cx = source.x;
        int cy = source.y;

        for (const ISPDParser::RPoint& e : path) {
            if (e.hori) {
                if (cy != e.y) return false;
                if (cx == e.x) {
                    cx = e.x + 1;
                } else if (cx == e.x + 1) {
                    cx = e.x;
                } else {
                    return false;
                }
            } else {
                if (cx != e.x) return false;
                if (cy == e.y) {
                    cy = e.y + 1;
                } else if (cy == e.y + 1) {
                    cy = e.y;
                } else {
                    return false;
                }
            }
        }

        return true;
    }

    bool advanceAlongPath(int& cx, int& cy,
                          const std::vector<ISPDParser::RPoint>& path,
                          size_t endIndex) const {
        for (size_t i = 0; i < endIndex; ++i) {
            const ISPDParser::RPoint& e = path[i];
            if (e.hori) {
                if (cy != e.y) return false;
                if (cx == e.x) cx = e.x + 1;
                else if (cx == e.x + 1) cx = e.x;
                else return false;
            } else {
                if (cx != e.x) return false;
                if (cy == e.y) cy = e.y + 1;
                else if (cy == e.y + 1) cy = e.y;
                else return false;
            }
        }
        return true;
    }

    long long pathOverflowScore(const std::vector<ISPDParser::RPoint>& path,
                                const GridGraph2D& graph,
                                int demand) const {
        long long totalOverflow = 0;
        int maxOverflow = 0;
        for (const ISPDParser::RPoint& e : path) {
            int before;
            int after;
            if (e.hori) {
                int used = graph.getHorDemand(e.x, e.y);
                int cap = graph.getHorCapacity(e.x, e.y);
                before = used - cap;
                after = used + demand - cap;
            } else {
                int used = graph.getVerDemand(e.x, e.y);
                int cap = graph.getVerCapacity(e.x, e.y);
                before = used - cap;
                after = used + demand - cap;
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
    // Demand management helpers
    // ----------------------------------------------------------------
    void addPathDemand(const ISPDParser::TwoPin& tp, GridGraph2D& graph) {
        modifyPathDemand(tp, graph, +routeDemand(tp));
    }

    void removePathDemand(const ISPDParser::TwoPin& tp, GridGraph2D& graph) {
        modifyPathDemand(tp, graph, -routeDemand(tp));
    }

    void modifyPathDemand(const ISPDParser::TwoPin& tp,
                          GridGraph2D& graph, int delta) {
        for (const ISPDParser::RPoint& rp : tp.path) {
            if (netOwnershipEnabled) {
                const std::uint64_t key = ownershipKey(rp, graph.getNumX(), tp.parNet->id);
                if (delta > 0) {
                    int& count = edgeOwnerUse[key];
                    ++count;
                    if (count > 1) continue;
                } else if (delta < 0) {
                    auto it = edgeOwnerUse.find(key);
                    if (it == edgeOwnerUse.end()) continue;
                    --it->second;
                    if (it->second > 0) continue;
                    edgeOwnerUse.erase(it);
                } else {
                    continue;
                }
            }

            if (rp.hori) {
                int nd = graph.getHorDemand(rp.x, rp.y) + delta;
                graph.setHorDemand(rp.x, rp.y, nd < 0 ? 0 : nd);
            } else {
                int nd = graph.getVerDemand(rp.x, rp.y) + delta;
                graph.setVerDemand(rp.x, rp.y, nd < 0 ? 0 : nd);
            }
        }
    }

    inline int routeDemand(const ISPDParser::TwoPin& tp) const {
        return tp.parNet->minimumWidth + 1;
    }

    int overflowEdgeCount(const ISPDParser::TwoPin& tp,
                          const GridGraph2D& graph) const {
        int count = 0;
        for (const ISPDParser::RPoint& rp : tp.path) {
            if (rp.hori) {
                if (graph.getHorOverflow(rp.x, rp.y) > 0) ++count;
            } else {
                if (graph.getVerOverflow(rp.x, rp.y) > 0) ++count;
            }
        }
        return count;
    }

    int pathMaxOverflow(const ISPDParser::TwoPin& tp,
                        const GridGraph2D& graph) const {
        int maxOv = 0;
        for (const ISPDParser::RPoint& rp : tp.path) {
            int ov = rp.hori ? graph.getHorOverflow(rp.x, rp.y)
                             : graph.getVerOverflow(rp.x, rp.y);
            if (ov > maxOv) maxOv = ov;
        }
        return maxOv;
    }

    long long pathOverflowSum(const ISPDParser::TwoPin& tp,
                              const GridGraph2D& graph) const {
        long long sum = 0;
        for (const ISPDParser::RPoint& rp : tp.path) {
            int ov = rp.hori ? graph.getHorOverflow(rp.x, rp.y)
                             : graph.getVerOverflow(rp.x, rp.y);
            if (ov > 0) sum += ov;
        }
        return sum;
    }

    long long localOverflowSum(const std::vector<ISPDParser::RPoint>& a,
                               const std::vector<ISPDParser::RPoint>& b,
                               const GridGraph2D& graph) const {
        std::set<std::tuple<int, int, bool>> edges;
        for (const ISPDParser::RPoint& rp : a) {
            edges.insert(std::make_tuple(rp.x, rp.y, rp.hori));
        }
        for (const ISPDParser::RPoint& rp : b) {
            edges.insert(std::make_tuple(rp.x, rp.y, rp.hori));
        }

        long long sum = 0;
        for (const auto& e : edges) {
            int x = std::get<0>(e);
            int y = std::get<1>(e);
            bool hori = std::get<2>(e);
            sum += hori ? graph.getHorOverflow(x, y)
                        : graph.getVerOverflow(x, y);
        }
        return sum;
    }

    int localMaxOverflow(const std::vector<ISPDParser::RPoint>& a,
                         const std::vector<ISPDParser::RPoint>& b,
                         const GridGraph2D& graph) const {
        std::set<std::tuple<int, int, bool>> edges;
        for (const ISPDParser::RPoint& rp : a) {
            edges.insert(std::make_tuple(rp.x, rp.y, rp.hori));
        }
        for (const ISPDParser::RPoint& rp : b) {
            edges.insert(std::make_tuple(rp.x, rp.y, rp.hori));
        }

        int maxOv = 0;
        for (const auto& e : edges) {
            int x = std::get<0>(e);
            int y = std::get<1>(e);
            bool hori = std::get<2>(e);
            int ov = hori ? graph.getHorOverflow(x, y)
                          : graph.getVerOverflow(x, y);
            if (ov > maxOv) maxOv = ov;
        }
        return maxOv;
    }

    int pathMaxOverflowFromEdges(const std::vector<ISPDParser::RPoint>& path,
                                 const GridGraph2D& graph) const {
        int maxOv = 0;
        for (const ISPDParser::RPoint& rp : path) {
            int ov = rp.hori ? graph.getHorOverflow(rp.x, rp.y)
                             : graph.getVerOverflow(rp.x, rp.y);
            if (ov > maxOv) maxOv = ov;
        }
        return maxOv;
    }

    bool pathAddsNoOverflow(const ISPDParser::TwoPin& tp,
                            const std::vector<ISPDParser::RPoint>& path,
                            const GridGraph2D& graph) const {
        (void)tp;
        for (const ISPDParser::RPoint& rp : path) {
            int ov = rp.hori ? graph.getHorOverflow(rp.x, rp.y)
                             : graph.getVerOverflow(rp.x, rp.y);
            if (ov > 0) return false;
        }
        return true;
    }

    int boundedLength(const ISPDParser::TwoPin& tp) const {
        const int manh = std::abs(tp.from.x - tp.to.x)
                       + std::abs(tp.from.y - tp.to.y);
        if (manh <= 0) return 0;

        double factor = 1.0 + std::atan(static_cast<double>(currentIteration) - 9.0) + 1.5;
        if (factor < 1.50) factor = 1.50;
        if (factor > 3.00) factor = 3.00;
        return static_cast<int>(std::ceil(static_cast<double>(manh) * factor));
    }

    void refineWirelength(ISPDParser::ispdData& data, GridGraph2D& graph) {
        if (!mazeRouter) return;

        std::vector<ISPDParser::TwoPin*> candidates;
        candidates.reserve(4096);
        for (ISPDParser::Net* net : data.nets) {
            for (ISPDParser::TwoPin& tp : net->twopin) {
                int hpwl = std::abs(tp.from.x - tp.to.x) + std::abs(tp.from.y - tp.to.y);
                if (hpwl == 0 || tp.path.empty()) continue;
                if (static_cast<int>(tp.path.size()) > hpwl + 8 &&
                    static_cast<int>(tp.path.size()) * 100 > hpwl * 130) {
                    candidates.push_back(&tp);
                }
            }
        }

        std::stable_sort(candidates.begin(), candidates.end(),
            [](const ISPDParser::TwoPin* a, const ISPDParser::TwoPin* b) {
                int ah = std::abs(a->from.x - a->to.x) + std::abs(a->from.y - a->to.y);
                int bh = std::abs(b->from.x - b->to.x) + std::abs(b->from.y - b->to.y);
                int aw = static_cast<int>(a->path.size()) - ah;
                int bw = static_cast<int>(b->path.size()) - bh;
                return aw > bw;
            });

        const size_t limit = std::min<size_t>(candidates.size(), 2000);
        for (size_t i = 0; i < limit; ++i) {
            ISPDParser::TwoPin& tp = *candidates[i];
            std::vector<ISPDParser::RPoint> oldPath = tp.path;
            int oldLen = static_cast<int>(oldPath.size());
            GridGraph2D::CongestionStats before = graph.computeStats();

            removePathDemand(tp, graph);
            std::vector<ISPDParser::RPoint> newPath;
            bool ok = findPathAdaptiveForTwoPin(tp, graph, newPath,
                                                0.0, 0.0,
                                                0, 10, 30, oldLen - 1);
            if (ok && !newPath.empty() && static_cast<int>(newPath.size()) < oldLen) {
                tp.path = newPath;
                addPathDemand(tp, graph);
                GridGraph2D::CongestionStats after = graph.computeStats();
                if (after.totalOverflow <= before.totalOverflow &&
                    after.maxOverflow <= before.maxOverflow) {
                    continue;
                }
                removePathDemand(tp, graph);
            }

            tp.path = oldPath;
            addPathDemand(tp, graph);
        }
    }
};

} // namespace GlobalRouter
