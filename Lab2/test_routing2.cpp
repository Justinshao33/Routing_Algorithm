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

    // Run pattern router
    GlobalRouter::PatternRouter patternRouter;
    patternRouter.routeAllNets(*data, graph);

    // Count nets with/without routes
    long long total_routes = 0;
    long long total_twopin = 0;
    long long nets_with_routes = 0;
    long long nets_without_routes = 0;
    
    for (auto *net : data->nets) {
        for (const auto &twopin : net->twopin) {
            total_twopin++;
            total_routes += twopin.path.size();
            if (twopin.path.size() > 0) {
                nets_with_routes++;
            } else {
                nets_without_routes++;
            }
        }
    }

    std::cout << "Total twopins: " << total_twopin << "\n";
    std::cout << "Total route waypoints: " << total_routes << "\n";
    std::cout << "Twopins with routes: " << nets_with_routes << "\n";
    std::cout << "Twopins without routes: " << nets_without_routes << "\n";
    
    // Sample nets without routes
    int count = 0;
    std::cout << "\nFirst 10 nets with unrouted twopin:\n";
    for (auto *net : data->nets) {
        for (const auto &twopin : net->twopin) {
            if (twopin.path.size() == 0) {
                std::cout << "  Net " << net->name << " twopin: (" << twopin.from.x << "," << twopin.from.y 
                          << ") -> (" << twopin.to.x << "," << twopin.to.y << ")\n";
                if (++count >= 10) break;
            }
        }
        if (count >= 10) break;
    }
    
    return 0;
}
