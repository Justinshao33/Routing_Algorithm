#include "ispdData.h"
#include "GridGraph2D.h"
#include "Preprocessor.h"
#include "NetDecomposer.h"
#include "PatternRouter.h"
#include <iostream>
#include <fstream>

int main() {
    std::ifstream fp("adaptec1.gr");
    ISPDParser::ispdData *data = ISPDParser::parse(fp);
    fp.close();

    GlobalRouter::GridGraph2D graph;
    GlobalRouter::Preprocessor preprocessor;
    preprocessor.preprocess(*data, graph);

    GlobalRouter::NetDecomposer decomposer;
    decomposer.decomposeAllNets(*data);

    // Find net 321 BEFORE pattern routing
    for (auto *net : data->nets) {
        if (net->id == 321) {
            std::cout << "Net 321 BEFORE pattern routing:\n";
            std::cout << "  twopin count: " << net->twopin.size() << "\n";
            for (size_t i = 0; i < net->twopin.size(); i++) {
                auto &tp = net->twopin[i];
                std::cout << "  twopin " << i << ": (" << tp.from.x << "," << tp.from.y << ")->(" 
                          << tp.to.x << "," << tp.to.y << ") path.size=" << tp.path.size() << "\n";
            }
            break;
        }
    }

    GlobalRouter::PatternRouter patternRouter;
    patternRouter.routeAllNets(*data, graph);

    // Find net 321 AFTER pattern routing
    for (auto *net : data->nets) {
        if (net->id == 321) {
            std::cout << "\nNet 321 AFTER pattern routing:\n";
            std::cout << "  twopin count: " << net->twopin.size() << "\n";
            for (size_t i = 0; i < net->twopin.size(); i++) {
                auto &tp = net->twopin[i];
                std::cout << "  twopin " << i << ": (" << tp.from.x << "," << tp.from.y << ")->(" 
                          << tp.to.x << "," << tp.to.y << ") path.size=" << tp.path.size() << "\n";
                if (tp.path.size() > 0) {
                    std::cout << "    path: ";
                    for (const auto &p : tp.path) {
                        std::cout << "(" << p.x << "," << p.y << "," << (int)p.hori << ") ";
                    }
                    std::cout << "\n";
                }
            }
            break;
        }
    }
    
    return 0;
}
