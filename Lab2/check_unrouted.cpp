#include "ispdData.h"
#include "GridGraph2D.h"
#include "Preprocessor.h"
#include "NetDecomposer.h"
#include "PatternRouter.h"
#include <iostream>
#include <fstream>
#include <set>
#include <map>
#include <sstream>

int main(int argc, char* argv[]) {
    // Parse input file to get original net info
    std::map<int, std::pair<int, std::set<std::pair<int,int>>>> original_nets;
    int lowerLeftX = 136, lowerLeftY = 136, tileWidth = 35, tileHeight = 35;
    
    std::ifstream gr_input(argv[1]);
    std::string line;
    while (std::getline(gr_input, line)) {
        if (line.find("num net") != std::string::npos) break;
    }
    
    while (std::getline(gr_input, line)) {
        std::istringstream iss(line);
        std::string net_name;
        int net_id, num_pins;
        if (!(iss >> net_name >> net_id >> num_pins)) continue;
        if (!net_name.empty() && net_name[0] == 'n') {
            std::set<std::pair<int,int>> grid_locs;
            for (int i = 0; i < num_pins; i++) {
                int px, py, pz;
                if (!(gr_input >> px >> py >> pz)) break;
                int x = (px - lowerLeftX) / tileWidth;
                int y = (py - lowerLeftY) / tileHeight;
                grid_locs.insert({x, y});
            }
            original_nets[net_id] = {num_pins, grid_locs};
        }
    }
    gr_input.close();

    // Load ISPD data
    std::ifstream fp(argv[1]);
    ISPDParser::ispdData *data = ISPDParser::parse(fp);
    fp.close();

    GlobalRouter::GridGraph2D graph;
    GlobalRouter::Preprocessor preprocessor;
    preprocessor.preprocess(*data, graph);

    GlobalRouter::NetDecomposer decomposer;
    decomposer.decomposeAllNets(*data);

    GlobalRouter::PatternRouter patternRouter;
    patternRouter.routeAllNets(*data, graph);

    // Find nets that should have routes but don't
    long long unrouted_count = 0;
    
    for (auto *net : data->nets) {
        auto orig = original_nets.find(net->id);
        if (orig == original_nets.end()) continue;
        
        int num_pins = orig->second.first;
        int num_grid_locs = orig->second.second.size();
        
        // Check if net should be routed
        if (num_pins <= 1000 && num_grid_locs > 1) {
            // This net SHOULD have routes
            long long total_path_size = 0;
            for (const auto &twopin : net->twopin) {
                total_path_size += twopin.path.size();
            }
            
            if (total_path_size == 0) {
                unrouted_count++;
                if (unrouted_count <= 10) {
                    std::cout << "Unrouted: net " << net->name << " id=" << net->id 
                              << " pins=" << num_pins << " grid_locs=" << num_grid_locs 
                              << " twopin_count=" << net->twopin.size() << "\n";
                }
            }
        }
    }
    
    std::cout << "\nTotal unrouted nets (pattern router): " << unrouted_count << "\n";
    
    return 0;
}
