#include "ispdData.h"
#include "LayerAssignment.h"
#include "GridGraph2D.h"
#include "Preprocessor.h"
#include "NetDecomposer.h"
#include "PatternRouter.h"
#include "RRREngine.h"

#include <iostream>
#include <fstream>
#include <algorithm>
#include <utility>
#include <string>
#include <cassert>
#include <chrono>
#include <vector>
#include <limits>
#include <set>
#include <map>

// ============================================================================
// Helper: expand waypoint-style paths to unit-edge representation
//
// Our routers store paths as a sequence of *waypoints* (intermediate
// vertices that the path visits).  For example, from (0,0) to (3,2),
// a path might be [(3,0), (3,2)].
//
// The LayerAssignment code (convertGRtoLA) expects each RPoint to be a
// *unit edge* with its (x,y) being the lower/left tile index and the
// `hori` flag indicating horizontal (true) or vertical (false).
//
// This function converts from the former to the latter.
// ============================================================================
namespace {

// Fast optimization loop knobs.
// NTHU-style optimization knobs.  Exploratory tests should temporarily lower
// the tail passes to keep adaptec1 near 10 minutes.
constexpr int FAST_RRR_ITERS = 12;
constexpr int FAST_INTERVAL_PASSES = 1;
constexpr int FAST_INTERVAL_RANGES = 64;
constexpr int FAST_INTERVAL_CANDIDATES = 2000;
constexpr int FAST_MAINTAINED_INTERVAL_PASSES = 0;
constexpr int FAST_MAINTAINED_INTERVAL_RANGES = 64;
constexpr int FAST_MAINTAINED_INTERVAL_CANDIDATES = 2000;
constexpr int FAST_MAINTAINED_INTERVAL_REALLOC_NETS = 1000;
constexpr int FAST_NTHU_BOX_SWEEP_PASSES = 0;
constexpr int FAST_NTHU_BOX_SWEEP_CANDIDATES = 2500;
constexpr int FAST_DIRTY_TREE_BRIDGE_PASSES = 0;
constexpr int FAST_DIRTY_TREE_BRIDGE_NETS = 600;
constexpr int FAST_DIRTY_TREE_REALLOC_NETS = 0;
constexpr int FAST_POST_TOPO_DIRTY_TREE_PASSES = 0;
constexpr int FAST_POST_TOPO_DIRTY_TREE_NETS = 300;
constexpr int FAST_HOTSPOT_PASSES = 1;
constexpr int FAST_HOTSPOT_EDGES = 512;
constexpr int FAST_HOTSPOT_CANDIDATES = 2500;
constexpr int FAST_GROUP_REPAIR_PASSES = 0;
constexpr int FAST_GROUP_REPAIR_EDGES = 96;
constexpr int FAST_GROUP_REPAIR_SIZE = 28;
constexpr int FAST_CLUSTER_REPAIR_PASSES = 0;
constexpr int FAST_CLUSTER_REPAIR_EDGES = 36;
constexpr int FAST_CLUSTER_REPAIR_SIZE = 90;
constexpr int FAST_TOPOLOGY_PASSES = 1;
constexpr int FAST_TOPOLOGY_NETS = 25600;
constexpr int FAST_POST_TOPO_HOTSPOT_PASSES = 6;
constexpr int FAST_POST_TOPO_HOTSPOT_EDGES = 768;
constexpr int FAST_POST_TOPO_HOTSPOT_CANDIDATES = 3600;
constexpr int FAST_TAIL_HOTSPOT_PASSES = 0;
constexpr int FAST_TAIL_HOTSPOT_EDGES = 384;
constexpr int FAST_TAIL_HOTSPOT_CANDIDATES = 1200;
constexpr int FAST_POST_TOPO_CLUSTER_PASSES = 0;
constexpr int FAST_OVERFLOW_FREE_POST_CANDIDATES = 0;
constexpr int FAST_RESIDUAL_REPAIR_PASSES = 6;
constexpr int FAST_RESIDUAL_REPAIR_EDGES = 384;
constexpr int FAST_RESIDUAL_REPAIR_CANDIDATES = 1800;
constexpr int FAST_RESIDUAL_TOPOLOGY_PASSES = 1;
constexpr int FAST_RESIDUAL_TOPOLOGY_NETS = 8000;
constexpr int FAST_FINAL_RESIDUAL_REPAIR_PASSES = 4;
constexpr int FAST_FINAL_RESIDUAL_REPAIR_EDGES = 512;
constexpr int FAST_FINAL_RESIDUAL_REPAIR_CANDIDATES = 2200;
constexpr int FAST_SECOND_RESIDUAL_TOPOLOGY_PASSES = 1;
constexpr int FAST_SECOND_RESIDUAL_TOPOLOGY_NETS = 8000;
constexpr int FAST_SECOND_FINAL_RESIDUAL_PASSES = 2;
constexpr int FAST_SECOND_FINAL_RESIDUAL_EDGES = 512;
constexpr int FAST_SECOND_FINAL_RESIDUAL_CANDIDATES = 2400;
constexpr int FAST_THIRD_RESIDUAL_TOPOLOGY_PASSES = 1;
constexpr int FAST_THIRD_RESIDUAL_TOPOLOGY_NETS = 8000;
constexpr int FAST_THIRD_FINAL_RESIDUAL_PASSES = 1;
constexpr int FAST_THIRD_FINAL_RESIDUAL_EDGES = 512;
constexpr int FAST_THIRD_FINAL_RESIDUAL_CANDIDATES = 2600;
constexpr int FAST_FOURTH_RESIDUAL_TOPOLOGY_PASSES = 1;
constexpr int FAST_FOURTH_RESIDUAL_TOPOLOGY_NETS = 8000;
constexpr int FAST_FOURTH_FINAL_RESIDUAL_PASSES = 1;
constexpr int FAST_FOURTH_FINAL_RESIDUAL_EDGES = 512;
constexpr int FAST_FOURTH_FINAL_RESIDUAL_CANDIDATES = 2600;
constexpr int FAST_FIFTH_RESIDUAL_TOPOLOGY_PASSES = 1;
constexpr int FAST_FIFTH_RESIDUAL_TOPOLOGY_NETS = 8000;
constexpr int FAST_FIFTH_FINAL_RESIDUAL_PASSES = 1;
constexpr int FAST_FIFTH_FINAL_RESIDUAL_EDGES = 512;
constexpr int FAST_FIFTH_FINAL_RESIDUAL_CANDIDATES = 2800;
constexpr int FAST_SIXTH_RESIDUAL_TOPOLOGY_PASSES = 1;
constexpr int FAST_SIXTH_RESIDUAL_TOPOLOGY_NETS = 8000;
constexpr int FAST_SIXTH_FINAL_RESIDUAL_PASSES = 1;
constexpr int FAST_SIXTH_FINAL_RESIDUAL_EDGES = 512;
constexpr int FAST_SIXTH_FINAL_RESIDUAL_CANDIDATES = 2800;
constexpr int FAST_RESIDUAL_CLUSTER_PASSES = 0;
constexpr int FAST_RESIDUAL_CLUSTER_EDGES = 64;
constexpr int FAST_RESIDUAL_CLUSTER_SIZE = 160;
constexpr int FAST_MADEOF_POST_PASSES = 0;
constexpr int FAST_MADEOF_POST_CANDIDATES = 1600;
constexpr int FAST_NTHU_P3_POST_PASSES = 4;
constexpr int FAST_NTHU_P3_POST_CANDIDATES = 3200;
constexpr int FAST_NTHU_P3_REALLOC_NETS = 0;
constexpr int FAST_POST_P3_RESIDUAL_PASSES = 3;
constexpr int FAST_POST_P3_RESIDUAL_EDGES = 512;
constexpr int FAST_POST_P3_RESIDUAL_CANDIDATES = 3200;
constexpr int FAST_FOCUSED_HOT_EDGE_PASSES = 4;
constexpr int FAST_FOCUSED_HOT_EDGE_EDGES = 128;
constexpr int FAST_FOCUSED_HOT_EDGE_CANDIDATES = 32;
constexpr bool FAST_FINAL_TREE_COMPACTION = false;
constexpr bool FAST_NTHU_NET_OWNERSHIP = true;

void expandPathsToUnitEdges(ISPDParser::ispdData &data) {
    for (auto *net : data.nets) {
        for (auto &twopin : net->twopin) {
            std::vector<ISPDParser::RPoint> edges;
            int currX = twopin.from.x;
            int currY = twopin.from.y;

            for (const auto &rp : twopin.path) {
                // Some rerouters already store unit edges: a horizontal edge
                // (x,y) connects (x,y)-(x+1,y), and a vertical edge connects
                // (x,y)-(x,y+1).  Preserve those directly instead of treating
                // them as waypoints; otherwise one-edge routes can vanish.
                if (rp.hori && currY == rp.y && (currX == rp.x || currX == rp.x + 1)) {
                    edges.emplace_back(rp.x, rp.y, rp.z, true);
                    currX = (currX == rp.x) ? rp.x + 1 : rp.x;
                    continue;
                }
                if (!rp.hori && currX == rp.x && (currY == rp.y || currY == rp.y + 1)) {
                    edges.emplace_back(rp.x, rp.y, rp.z, false);
                    currY = (currY == rp.y) ? rp.y + 1 : rp.y;
                    continue;
                }

                // Expand horizontal movement
                while (currX != rp.x) {
                    int step = (rp.x > currX) ? 1 : -1;
                    int edgeX = std::min(currX, currX + step);
                    edges.emplace_back(edgeX, currY, 0, true);
                    currX += step;
                }
                // Expand vertical movement
                while (currY != rp.y) {
                    int step = (rp.y > currY) ? 1 : -1;
                    int edgeY = std::min(currY, currY + step);
                    edges.emplace_back(currX, edgeY, 0, false);
                    currY += step;
                }
            }

            twopin.path.swap(edges);
        }
    }
}

struct EdgeKey {
    int x;
    int y;
    bool hori;

    bool operator<(const EdgeKey &o) const {
        if (x != o.x) return x < o.x;
        if (y != o.y) return y < o.y;
        return hori < o.hori;
    }
};

static inline std::pair<int, int> edgeA(const EdgeKey &e) {
    return {e.x, e.y};
}

static inline std::pair<int, int> edgeB(const EdgeKey &e) {
    return e.hori ? std::make_pair(e.x + 1, e.y)
                  : std::make_pair(e.x, e.y + 1);
}

void rebuildDemandFromPaths(ISPDParser::ispdData &data,
                            GlobalRouter::GridGraph2D &graph) {
    std::fill(graph.getHorDemandArray(),
              graph.getHorDemandArray() + graph.getSize(), 0);
    std::fill(graph.getVerDemandArray(),
              graph.getVerDemandArray() + graph.getSize(), 0);

    for (auto *net : data.nets) {
        int demand = net->minimumWidth + 1;
        for (const auto &tp : net->twopin) {
            for (const auto &rp : tp.path) {
                if (rp.hori) graph.addHorDemand(rp.x, rp.y, demand);
                else graph.addVerDemand(rp.x, rp.y, demand);
            }
        }
    }
}

bool connectsAllPins(const ISPDParser::Net &net,
                     const std::vector<ISPDParser::TwoPin> &twopins) {
    if (net.pin2D.empty()) return true;

    std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> adj;
    for (const auto &tp : twopins) {
        for (const auto &rp : tp.path) {
            EdgeKey e{rp.x, rp.y, rp.hori};
            auto a = edgeA(e);
            auto b = edgeB(e);
            adj[a].push_back(b);
            adj[b].push_back(a);
        }
    }

    std::pair<int, int> start{net.pin2D[0].x, net.pin2D[0].y};
    if (!adj.count(start)) return false;

    std::set<std::pair<int, int>> seen;
    std::vector<std::pair<int, int>> stack;
    seen.insert(start);
    stack.push_back(start);
    while (!stack.empty()) {
        auto u = stack.back();
        stack.pop_back();
        for (const auto &v : adj[u]) {
            if (seen.insert(v).second) stack.push_back(v);
        }
    }

    for (const auto &p : net.pin2D) {
        if (!seen.count({p.x, p.y})) return false;
    }
    return true;
}

void compactRoutedNetTrees(ISPDParser::ispdData &data,
                           GlobalRouter::GridGraph2D &graph) {
    long long oldTwopins = 0;
    long long newTwopins = 0;
    long long oldEdges = 0;
    long long uniqueEdges = 0;
    long long rejected = 0;

    for (auto *net : data.nets) {
        if (net->pin2D.size() <= 2 || net->pin3D.size() > 1000) {
            oldTwopins += static_cast<long long>(net->twopin.size());
            newTwopins += static_cast<long long>(net->twopin.size());
            for (const auto &tp : net->twopin) {
                oldEdges += static_cast<long long>(tp.path.size());
                uniqueEdges += static_cast<long long>(tp.path.size());
            }
            continue;
        }

        std::set<EdgeKey> edgeSet;
        for (const auto &tp : net->twopin) {
            oldTwopins++;
            oldEdges += static_cast<long long>(tp.path.size());
            for (const auto &rp : tp.path) {
                edgeSet.insert({rp.x, rp.y, rp.hori});
            }
        }
        if (edgeSet.empty()) continue;
        uniqueEdges += static_cast<long long>(edgeSet.size());

        std::map<std::pair<int, int>, std::vector<EdgeKey>> adj;
        for (const auto &e : edgeSet) {
            adj[edgeA(e)].push_back(e);
            adj[edgeB(e)].push_back(e);
        }

        std::set<std::pair<int, int>> terminals;
        for (const auto &p : net->pin2D) terminals.insert({p.x, p.y});

        std::set<std::pair<int, int>> junctions;
        for (const auto &kv : adj) {
            if (terminals.count(kv.first) || kv.second.size() != 2) {
                junctions.insert(kv.first);
            }
        }

        std::set<EdgeKey> visited;
        std::vector<ISPDParser::TwoPin> rebuilt;
        rebuilt.reserve(edgeSet.size());

        for (const auto &start : junctions) {
            auto it = adj.find(start);
            if (it == adj.end()) continue;

            for (const EdgeKey &firstEdge : it->second) {
                if (visited.count(firstEdge)) continue;

                std::vector<ISPDParser::RPoint> path;
                std::pair<int, int> prev = start;
                std::pair<int, int> cur = start;
                EdgeKey e = firstEdge;

                while (true) {
                    if (visited.count(e)) break;
                    visited.insert(e);
                    path.emplace_back(e.x, e.y, 0, e.hori);

                    std::pair<int, int> a = edgeA(e);
                    std::pair<int, int> b = edgeB(e);
                    std::pair<int, int> next = (cur == a) ? b : a;
                    prev = cur;
                    cur = next;

                    if (junctions.count(cur)) break;

                    auto ait = adj.find(cur);
                    if (ait == adj.end()) break;

                    bool foundNext = false;
                    for (const EdgeKey &ne : ait->second) {
                        if (visited.count(ne)) continue;
                        e = ne;
                        foundNext = true;
                        break;
                    }
                    if (!foundNext) break;
                }

                if (!path.empty() && start != cur) {
                    rebuilt.emplace_back();
                    ISPDParser::TwoPin &tp = rebuilt.back();
                    tp.from = ISPDParser::Point(start.first, start.second);
                    tp.to = ISPDParser::Point(cur.first, cur.second);
                    tp.parNet = net;
                    tp.reroute = false;
                    tp.path.swap(path);
                }
            }
        }

        if (!rebuilt.empty() && connectsAllPins(*net, rebuilt)) {
            net->twopin.swap(rebuilt);
        } else if (!rebuilt.empty()) {
            rejected++;
        }
        newTwopins += static_cast<long long>(net->twopin.size());
    }

    rebuildDemandFromPaths(data, graph);
    std::cout << "Tree compaction: twopin " << oldTwopins << " -> " << newTwopins
              << ", path edges " << oldEdges << " -> " << uniqueEdges
              << ", rejected=" << rejected << "\n";
}

// ============================================================================
// Write ALL nets to the output file, including those skipped by
// LayerAssignment (single-pin, same-tile, >1000 pins etc.).
//
// The verifier requires every net from the .gr file to appear in the
// output.  Nets with no routed segments simply get "netname id\n!\n".
//
// We call output3Dresult first for routed nets, then append any
// missing nets.
// ============================================================================
void appendMissingNets(const char *filename,
                       ISPDParser::ispdData &data,
                       const std::set<int> &writtenNetIds) {
    FILE *fp = fopen(filename, "a");  // append mode
    if (!fp) return;

    for (const auto *net : data.nets) {
        if (writtenNetIds.count(net->id)) continue;
        // This net was not written by LayerAssignment — output empty route
        fprintf(fp, "%s %d\n!\n", net->name.c_str(), net->id);
    }

    fclose(fp);
}

} // namespace


int main(int argc, char **argv) {

    assert(argc >= 3 && "Usage: ./router <inputFile> <outputFile>");
    std::ifstream fp(argv[1]);
    assert(fp.is_open() && "Failed to open input file");
    ISPDParser::ispdData *ispdData = ISPDParser::parse(fp);
    fp.close();

    // Keep a full copy of net pointers in original order for output
    // (before any filtering removes nets from the list)
    std::vector<ISPDParser::Net*> allNetsOriginal(ispdData->nets.begin(),
                                                   ispdData->nets.end());

    auto startTime = std::chrono::high_resolution_clock::now();

    // ============================================================================
    // PHASE 1: Preprocessing & 2D Projection
    // ============================================================================
    GlobalRouter::GridGraph2D graph2D;
    GlobalRouter::Preprocessor preprocessor;
    
    try {
        preprocessor.preprocess(*ispdData, graph2D);
    } catch (const std::exception &e) {
        std::cerr << "Preprocessing failed: " << e.what() << std::endl;
        delete ispdData;
        return 1;
    }

    // ============================================================================
    // PHASE 2: Net Decomposition
    // ============================================================================
    GlobalRouter::NetDecomposer decomposer;
    decomposer.decomposeAllNets(*ispdData);

    // ============================================================================
    // PHASE 3: Initial Routing (Monotonic DP + L-shaped Pattern Routing)
    // ============================================================================
    std::sort(ispdData->nets.begin(), ispdData->nets.end(),
        [](const ISPDParser::Net *a, const ISPDParser::Net *b) {
            long long areaA = 0, areaB = 0;
            for (const auto &tp : a->twopin) {
                long long dx = std::abs(tp.from.x - tp.to.x) + 1;
                long long dy = std::abs(tp.from.y - tp.to.y) + 1;
                areaA += dx * dy;
            }
            for (const auto &tp : b->twopin) {
                long long dx = std::abs(tp.from.x - tp.to.x) + 1;
                long long dy = std::abs(tp.from.y - tp.to.y) + 1;
                areaB += dx * dy;
            }
            return areaA < areaB;
        });

    GlobalRouter::PatternRouter patternRouter;
    patternRouter.routeAllNets(*ispdData, graph2D);

    // Normalize all initial routes to COLA's unit-edge representation before
    // RRR.  MonotonicRouter and MazeRouter already emit this format, and the
    // RRR demand accounting below assumes one RPoint per routed grid edge.
    expandPathsToUnitEdges(*ispdData);
    compactRoutedNetTrees(*ispdData, graph2D);

    // ============================================================================
    // PHASE 4: Rip-up and Reroute (RRR) Engine
    // ============================================================================
    GlobalRouter::RRREngine rrrEngine;
    rrrEngine.initialize(graph2D);
    if (FAST_NTHU_NET_OWNERSHIP) {
        rrrEngine.enableNetOwnershipAccounting(*ispdData, graph2D);
    }

    auto preRRRStats = rrrEngine.getCongestionStats(graph2D);
    if (preRRRStats.totalOverflow <= 5000) {
        rrrEngine.runConservativeOverflowRepair(*ispdData, graph2D, 8, 1000);
    } else if (preRRRStats.totalOverflow > 1000) {
        rrrEngine.runRRR(*ispdData, graph2D, FAST_RRR_ITERS);
    } else {
        std::cout << "Skip RRR: compacted tree TOF=" << preRRRStats.totalOverflow
                  << " is below overflow threshold 1000\n";
    }

    auto congStats = rrrEngine.getCongestionStats(graph2D);
    if (congStats.totalOverflow > 1000 && FAST_MAINTAINED_INTERVAL_PASSES > 0) {
        rrrEngine.runMaintainedIntervalRouter(*ispdData, graph2D,
                                              FAST_MAINTAINED_INTERVAL_PASSES,
                                              10,
                                              FAST_MAINTAINED_INTERVAL_RANGES,
                                              FAST_MAINTAINED_INTERVAL_CANDIDATES,
                                              FAST_MAINTAINED_INTERVAL_REALLOC_NETS);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 1000 && FAST_INTERVAL_PASSES > 0) {
        rrrEngine.runIntervalRangeRouter(*ispdData, graph2D,
                                         FAST_INTERVAL_PASSES,
                                         10,
                                         FAST_INTERVAL_RANGES,
                                         FAST_INTERVAL_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 1000 && FAST_NTHU_BOX_SWEEP_PASSES > 0) {
        rrrEngine.runNthuBoxSweepRepair(*ispdData, graph2D,
                                        FAST_NTHU_BOX_SWEEP_PASSES,
                                        FAST_NTHU_BOX_SWEEP_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 1000 && FAST_DIRTY_TREE_REALLOC_NETS > 0) {
        rrrEngine.runDirtyTreeReallocation(*ispdData, graph2D,
                                           FAST_DIRTY_TREE_REALLOC_NETS);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 1000 && FAST_DIRTY_TREE_BRIDGE_PASSES > 0) {
        rrrEngine.runDirtyTreeBridgeRepair(*ispdData, graph2D,
                                           FAST_DIRTY_TREE_BRIDGE_PASSES,
                                           FAST_DIRTY_TREE_BRIDGE_NETS);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 1000 && FAST_HOTSPOT_PASSES > 0) {
        rrrEngine.runHotspotRangeRepair(*ispdData, graph2D,
                                        FAST_HOTSPOT_PASSES,
                                        FAST_HOTSPOT_EDGES,
                                        FAST_HOTSPOT_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 1000 && FAST_GROUP_REPAIR_PASSES > 0) {
        rrrEngine.runGroupedHotspotRepair(*ispdData, graph2D,
                                          FAST_GROUP_REPAIR_PASSES,
                                          FAST_GROUP_REPAIR_EDGES,
                                          FAST_GROUP_REPAIR_SIZE);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 1000 && FAST_CLUSTER_REPAIR_PASSES > 0) {
        rrrEngine.runClusterHotspotRepair(*ispdData, graph2D,
                                          FAST_CLUSTER_REPAIR_PASSES,
                                          FAST_CLUSTER_REPAIR_EDGES,
                                          FAST_CLUSTER_REPAIR_SIZE);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 1000 && FAST_TOPOLOGY_PASSES > 0) {
        rrrEngine.runTopologyRebuildRepair(*ispdData, graph2D,
                                           FAST_TOPOLOGY_PASSES,
                                           FAST_TOPOLOGY_NETS);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 1000 && FAST_POST_TOPO_DIRTY_TREE_PASSES > 0) {
        rrrEngine.runDirtyTreeBridgeRepair(*ispdData, graph2D,
                                           FAST_POST_TOPO_DIRTY_TREE_PASSES,
                                           FAST_POST_TOPO_DIRTY_TREE_NETS);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 1000 && FAST_POST_TOPO_HOTSPOT_PASSES > 0) {
        rrrEngine.runHotspotRangeRepair(*ispdData, graph2D,
                                        FAST_POST_TOPO_HOTSPOT_PASSES,
                                        FAST_POST_TOPO_HOTSPOT_EDGES,
                                        FAST_POST_TOPO_HOTSPOT_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 1000 && FAST_TAIL_HOTSPOT_PASSES > 0) {
        rrrEngine.runHotspotRangeRepair(*ispdData, graph2D,
                                        FAST_TAIL_HOTSPOT_PASSES,
                                        FAST_TAIL_HOTSPOT_EDGES,
                                        FAST_TAIL_HOTSPOT_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 1000 && FAST_POST_TOPO_CLUSTER_PASSES > 0) {
        rrrEngine.runClusterHotspotRepair(*ispdData, graph2D,
                                          FAST_POST_TOPO_CLUSTER_PASSES,
                                          FAST_CLUSTER_REPAIR_EDGES,
                                          FAST_CLUSTER_REPAIR_SIZE);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_OVERFLOW_FREE_POST_CANDIDATES > 0) {
        rrrEngine.runOverflowFreePostRepair(*ispdData, graph2D,
                                            FAST_OVERFLOW_FREE_POST_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_RESIDUAL_REPAIR_PASSES > 0) {
        rrrEngine.runResidualOverflowRepair(*ispdData, graph2D,
                                            FAST_RESIDUAL_REPAIR_PASSES,
                                            FAST_RESIDUAL_REPAIR_EDGES,
                                            FAST_RESIDUAL_REPAIR_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_RESIDUAL_TOPOLOGY_PASSES > 0) {
        rrrEngine.runTopologyRebuildRepair(*ispdData, graph2D,
                                           FAST_RESIDUAL_TOPOLOGY_PASSES,
                                           FAST_RESIDUAL_TOPOLOGY_NETS);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_FINAL_RESIDUAL_REPAIR_PASSES > 0) {
        rrrEngine.runResidualOverflowRepair(*ispdData, graph2D,
                                            FAST_FINAL_RESIDUAL_REPAIR_PASSES,
                                            FAST_FINAL_RESIDUAL_REPAIR_EDGES,
                                            FAST_FINAL_RESIDUAL_REPAIR_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_SECOND_RESIDUAL_TOPOLOGY_PASSES > 0) {
        rrrEngine.runTopologyRebuildRepair(*ispdData, graph2D,
                                           FAST_SECOND_RESIDUAL_TOPOLOGY_PASSES,
                                           FAST_SECOND_RESIDUAL_TOPOLOGY_NETS);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_SECOND_FINAL_RESIDUAL_PASSES > 0) {
        rrrEngine.runResidualOverflowRepair(*ispdData, graph2D,
                                            FAST_SECOND_FINAL_RESIDUAL_PASSES,
                                            FAST_SECOND_FINAL_RESIDUAL_EDGES,
                                            FAST_SECOND_FINAL_RESIDUAL_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_THIRD_RESIDUAL_TOPOLOGY_PASSES > 0) {
        rrrEngine.runTopologyRebuildRepair(*ispdData, graph2D,
                                           FAST_THIRD_RESIDUAL_TOPOLOGY_PASSES,
                                           FAST_THIRD_RESIDUAL_TOPOLOGY_NETS);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_THIRD_FINAL_RESIDUAL_PASSES > 0) {
        rrrEngine.runResidualOverflowRepair(*ispdData, graph2D,
                                            FAST_THIRD_FINAL_RESIDUAL_PASSES,
                                            FAST_THIRD_FINAL_RESIDUAL_EDGES,
                                            FAST_THIRD_FINAL_RESIDUAL_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_FOURTH_RESIDUAL_TOPOLOGY_PASSES > 0) {
        rrrEngine.runTopologyRebuildRepair(*ispdData, graph2D,
                                           FAST_FOURTH_RESIDUAL_TOPOLOGY_PASSES,
                                           FAST_FOURTH_RESIDUAL_TOPOLOGY_NETS);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_FOURTH_FINAL_RESIDUAL_PASSES > 0) {
        rrrEngine.runResidualOverflowRepair(*ispdData, graph2D,
                                            FAST_FOURTH_FINAL_RESIDUAL_PASSES,
                                            FAST_FOURTH_FINAL_RESIDUAL_EDGES,
                                            FAST_FOURTH_FINAL_RESIDUAL_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_FIFTH_RESIDUAL_TOPOLOGY_PASSES > 0) {
        rrrEngine.runTopologyRebuildRepair(*ispdData, graph2D,
                                           FAST_FIFTH_RESIDUAL_TOPOLOGY_PASSES,
                                           FAST_FIFTH_RESIDUAL_TOPOLOGY_NETS);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_FIFTH_FINAL_RESIDUAL_PASSES > 0) {
        rrrEngine.runResidualOverflowRepair(*ispdData, graph2D,
                                            FAST_FIFTH_FINAL_RESIDUAL_PASSES,
                                            FAST_FIFTH_FINAL_RESIDUAL_EDGES,
                                            FAST_FIFTH_FINAL_RESIDUAL_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_SIXTH_RESIDUAL_TOPOLOGY_PASSES > 0) {
        rrrEngine.runTopologyRebuildRepair(*ispdData, graph2D,
                                           FAST_SIXTH_RESIDUAL_TOPOLOGY_PASSES,
                                           FAST_SIXTH_RESIDUAL_TOPOLOGY_NETS);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_SIXTH_FINAL_RESIDUAL_PASSES > 0) {
        rrrEngine.runResidualOverflowRepair(*ispdData, graph2D,
                                            FAST_SIXTH_FINAL_RESIDUAL_PASSES,
                                            FAST_SIXTH_FINAL_RESIDUAL_EDGES,
                                            FAST_SIXTH_FINAL_RESIDUAL_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_RESIDUAL_CLUSTER_PASSES > 0) {
        rrrEngine.runClusterHotspotRepair(*ispdData, graph2D,
                                          FAST_RESIDUAL_CLUSTER_PASSES,
                                          FAST_RESIDUAL_CLUSTER_EDGES,
                                          FAST_RESIDUAL_CLUSTER_SIZE);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_MADEOF_POST_PASSES > 0) {
        rrrEngine.runMadeOfPostProcessing(*ispdData, graph2D,
                                          FAST_MADEOF_POST_PASSES,
                                          FAST_MADEOF_POST_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_NTHU_P3_POST_PASSES > 0) {
        rrrEngine.runNthuP3PostProcessing(*ispdData, graph2D,
                                          FAST_NTHU_P3_POST_PASSES,
                                          FAST_NTHU_P3_POST_CANDIDATES,
                                          FAST_NTHU_P3_REALLOC_NETS);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_POST_P3_RESIDUAL_PASSES > 0) {
        rrrEngine.runResidualOverflowRepair(*ispdData, graph2D,
                                            FAST_POST_P3_RESIDUAL_PASSES,
                                            FAST_POST_P3_RESIDUAL_EDGES,
                                            FAST_POST_P3_RESIDUAL_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (congStats.totalOverflow > 100 && FAST_FOCUSED_HOT_EDGE_PASSES > 0) {
        rrrEngine.runFocusedHotEdgeRepair(*ispdData, graph2D,
                                          FAST_FOCUSED_HOT_EDGE_PASSES,
                                          FAST_FOCUSED_HOT_EDGE_EDGES,
                                          FAST_FOCUSED_HOT_EDGE_CANDIDATES);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    if (FAST_FINAL_TREE_COMPACTION) {
        compactRoutedNetTrees(*ispdData, graph2D);
        congStats = rrrEngine.getCongestionStats(graph2D);
    }
    std::cout << "After RRR: TOF=" << congStats.totalOverflow
              << " MOF=" << congStats.maxOverflow
              << " congH=" << congStats.numCongestedH
              << " congV=" << congStats.numCongestedV << std::endl;

    // Restore original net order (sorted by id) for LayerAssignment.
    // initialLA and convertGRtoLA iterate ispdData->nets[] in order
    // and build netArray[] assuming they match. The Phase 3 sort by
    // BBox area broke this correspondence.
    std::sort(ispdData->nets.begin(), ispdData->nets.end(),
        [](const ISPDParser::Net *a, const ISPDParser::Net *b) {
            return a->id < b->id;
        });

    // ============================================================================
    // PHASE 5: 3D Layer Assignment (COLA from NCTU-GR)
    // ============================================================================
    LayerAssignment::Graph laGraph;
    laGraph.initialLA(*ispdData, 1);
    laGraph.convertGRtoLA(*ispdData, true);
    laGraph.COLA(true);
    laGraph.output3Dresult(argv[2]);

    // ============================================================================
    // PHASE 6: Append missing nets to output
    //
    // The verifier requires ALL nets to appear. LayerAssignment only
    // writes routed nets with >=2 pins. We append any missing ones
    // (single-pin, same-tile, >1000 pins) with empty route blocks.
    // ============================================================================
    {
        // Collect IDs of nets that LA wrote
        std::set<int> writtenIds;
        for (const auto &lnet : laGraph.netArray) {
            writtenIds.insert(lnet.netID);
        }

        // Use allNetsOriginal which has the full unfiltered list
        // But we also need nets that were filtered out by Preprocessor.
        // Re-read the input to get those net names/ids.
        // Actually, Preprocessor only removes >1000 pin nets, and those
        // "don't have to be routed" per spec. The verifier should NOT
        // error on them. But to be safe, let's also output them.
        
        // For nets still in ispdData->nets:
        FILE *fpOut = fopen(argv[2], "a");
        if (fpOut) {
            for (const auto *net : ispdData->nets) {
                if (writtenIds.count(net->id)) continue;
                fprintf(fpOut, "%s %d\n!\n", net->name.c_str(), net->id);
            }
            fclose(fpOut);
        }
    }

    auto endTime = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);
    std::cout << "Total runtime: " << duration.count() / 1000.0 << "s" << std::endl;

    delete ispdData;
    return 0;

}
