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
    laGraph.convertGRtoLA(*data, false);
    laGraph.COLA(false);

    // Find net 321 in laGraph
    for (const auto &lnet : laGraph.netArray) {
        if (lnet.netID == 321) {
            std::cout << "Net 321 in laGraph after COLA:\n";
            std::cout << "  edgeArray.size() = " << lnet.edgeArray.size() << "\n";
            std::cout << "  nodeArray.size() = " << lnet.nodeArray.size() << "\n";
            std::cout << "  pinArray.size() = " << lnet.pinArray.size() << "\n";
            
            if (lnet.edgeArray.size() > 0) {
                std::cout << "  edges:\n";
                for (size_t i = 0; i < lnet.edgeArray.size(); i++) {
                    const auto &e = lnet.edgeArray[i];
                    std::cout << "    (" << e.x << ", " << e.y << ", z=" << e.z << ", hori=" << (int)e.hori << ")\n";
                }
            }
            
            break;
        }
    }
    
    return 0;
}
