#include "ispdData.h"
#include "GridGraph2D.h"
#include "Preprocessor.h"
#include "NetDecomposer.h"
#include "PatternRouter.h"
#include <iostream>
#include <fstream>

int main(int argc, char* argv[]) {
    std::ifstream fp(argv[1]);
    ISPDParser::ispdData *data = ISPDParser::parse(fp);
    fp.close();

    GlobalRouter::GridGraph2D graph;
    GlobalRouter::Preprocessor preprocessor;
    preprocessor.preprocess(*data, graph);

    GlobalRouter::NetDecomposer decomposer;
    decomposer.decomposeAllNets(*data);

    // Count initial twopin paths
    long long total_routes_before = 0;
    for (auto *net : data->nets) {
        for (const auto &twopin : net->twopin) {
            total_routes_before += twopin.path.size();
        }
    }

    std::cout << "Before pattern routing: " << total_routes_before << " route segments\n";

    // Run pattern router
    GlobalRouter::PatternRouter patternRouter;
    for (auto *net : data->nets) {
        for (auto &twopin : net->twopin) {
            patternRouter.routeTwoPin(twopin, graph);
        }
    }

    long long total_routes_after = 0;
    for (auto *net : data->nets) {
        for (const auto &twopin : net->twopin) {
            total_routes_after += twopin.path.size();
        }
    }

    std::cout << "After pattern routing: " << total_routes_after << " route segments\n";
    
    return 0;
}
