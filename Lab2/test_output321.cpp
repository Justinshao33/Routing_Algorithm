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
    
    // Output
    laGraph.output3Dresult("test321_output.txt");
    
    // Check the output
    std::ifstream out_fp("test321_output.txt");
    std::string line;
    int line_count = 0;
    while (std::getline(out_fp, line) && line_count < 20) {
        if (line.find("321") != std::string::npos) {
            std::cout << "Found net 321, printing next 10 lines:\n";
            std::cout << line << "\n";
            line_count++;
            for (int i = 0; i < 10 && std::getline(out_fp, line); i++, line_count++) {
                std::cout << line << "\n";
                if (line == "!") break;
            }
            break;
        }
    }
    out_fp.close();
    
    return 0;
}
