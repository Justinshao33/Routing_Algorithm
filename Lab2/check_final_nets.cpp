#include "ispdData.h"
#include "LayerAssignment.h"
#include "GridGraph2D.h"
#include "Preprocessor.h"
#include "NetDecomposer.h"
#include "PatternRouter.h"
#include <iostream>
#include <fstream>
#include <algorithm>
#include <set>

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
    
    // Check net count
    std::cout << "data->nets.size() = " << data->nets.size() << "\n";
    std::cout << "laGraph.netArray.size() = " << laGraph.netArray.size() << "\n";
    
    // Count nets in data with pin2D.size() > 1
    int multi_pin_nets = 0;
    for (const auto *net : data->nets) {
        if (net->pin2D.size() > 1) {
            multi_pin_nets++;
        }
    }
    std::cout << "data nets with pin2D.size() > 1: " << multi_pin_nets << "\n";
    
    // Count writtenIds
    std::set<int> writtenIds;
    for (const auto &lnet : laGraph.netArray) {
        writtenIds.insert(lnet.netID);
    }
    std::cout << "writtenIds.size() = " << writtenIds.size() << "\n";
    
    // Find nets in data but NOT in writtenIds
    int not_written = 0;
    for (const auto *net : data->nets) {
        if (!writtenIds.count(net->id)) {
            not_written++;
            if (not_written <= 10) {
                std::cout << "  Not written: net " << net->name << " id=" << net->id 
                          << " pin2D.size()=" << net->pin2D.size() << "\n";
            }
        }
    }
    std::cout << "Total nets in data but NOT in writtenIds: " << not_written << "\n";
    
    return 0;
}
