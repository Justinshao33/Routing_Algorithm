#include "ispdData.h"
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

    // Expand paths (same code as main.cpp)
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

    // Find net 321
    for (auto *net : data->nets) {
        if (net->id == 321) {
            std::cout << "Net 321 AFTER expansion:\n";
            std::cout << "  twopin count: " << net->twopin.size() << "\n";
            for (size_t i = 0; i < net->twopin.size(); i++) {
                auto &tp = net->twopin[i];
                std::cout << "  twopin " << i << ": (" << tp.from.x << "," << tp.from.y << ")->(" 
                          << tp.to.x << "," << tp.to.y << ") path.size=" << tp.path.size() << "\n";
                std::cout << "    path: ";
                for (const auto &p : tp.path) {
                    std::cout << "(" << p.x << "," << p.y << ",hori=" << (int)p.hori << ") ";
                }
                std::cout << "\n";
            }
            break;
        }
    }
    
    return 0;
}
