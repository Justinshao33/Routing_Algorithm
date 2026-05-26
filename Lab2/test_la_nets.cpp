#include "ispdData.h"
#include "LayerAssignment.h"
#include "GridGraph2D.h"
#include "Preprocessor.h"
#include "NetDecomposer.h"
#include "PatternRouter.h"
#include <iostream>
#include <fstream>
#include <algorithm>

int main() {
    std::ifstream fp("adaptec1.gr");
    ISPDParser::ispdData *data = ISPDParser::parse(fp);
    fp.close();

    GlobalRouter::GridGraph2D graph;
    GlobalRouter::Preprocessor preprocessor;
    preprocessor.preprocess(*data, graph);

    GlobalRouter::NetDecomposer decomposer;
    decomposer.decomposeAllNets(*data);

    GlobalRouter::PatternRouter patternRouter;
    patternRouter.routeAllNets(*data, graph);

    // Expand paths
    for (auto *net : data->nets) {
        for (auto &twopin : net->twopin) {
            std::vector<ISPDParser::RPoint> edges;
            int currX = twopin.from.x;
            int currY = twopin.from.y;
            for (const auto &rp : twopin.path) {
                while (currX != rp.x) {
                    int step = (rp.x > currX) ? 1 : -1;
                    int edgeX = std::min(currX, currX + step);
                    edges.emplace_back(edgeX, currY, 0, true);
                    currX += step;
                }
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

    // Sort nets by ID
    std::sort(data->nets.begin(), data->nets.end(),
        [](const ISPDParser::Net *a, const ISPDParser::Net *b) {
            return a->id < b->id;
        });

    // Run LayerAssignment
    LayerAssignment::Graph laGraph;
    laGraph.initialLA(*data, 1);
    
    std::cout << "After initialLA: laGraph.netArray.size() = " << laGraph.netArray.size() << "\n";
    
    laGraph.convertGRtoLA(*data, false);
    
    std::cout << "After convertGRtoLA: laGraph.netArray.size() = " << laGraph.netArray.size() << "\n";

    // Count nets with non-empty edgeArray
    long long total_edges = 0;
    long long nets_with_edges = 0;
    for (const auto &lnet : laGraph.netArray) {
        if (lnet.edgeArray.size() > 0) {
            nets_with_edges++;
            total_edges += lnet.edgeArray.size();
        }
    }
    
    std::cout << "Nets with non-empty edgeArray: " << nets_with_edges << "\n";
    std::cout << "Total edges: " << total_edges << "\n";

    return 0;
}
