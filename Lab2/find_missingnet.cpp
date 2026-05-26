#include <sstream>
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
#include <map>

int main() {
    // Parse input file to get original info
    std::map<int, std::pair<int, int>> nets_info; // id -> (num_pins, num_grid_locs)
    int lowerLeftX = 136, lowerLeftY = 136, tileWidth = 35, tileHeight = 35;
    
    std::ifstream gr_input("adaptec1.gr");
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
            nets_info[net_id] = {num_pins, (int)grid_locs.size()};
        }
    }
    gr_input.close();

    // Run router phases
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
    
    // Find nets that would be appended by Phase 6
    std::set<int> writtenIds;
    for (const auto &lnet : laGraph.netArray) {
        writtenIds.insert(lnet.netID);
    }
    
    // Count appended nets
    long long appended_single = 0, appended_multi = 0;
    for (const auto *net : data->nets) {
        if (!writtenIds.count(net->id)) {
            auto info = nets_info[net->id];
            if (info.second == 1) {
                appended_single++;
            } else if (info.second > 1) {
                appended_multi++;
                if (appended_multi <= 20) {
                    std::cout << "Would be appended (WRONG!): net " << net->name << " id=" << net->id 
                              << " pins=" << info.first << " grid_locs=" << info.second 
                              << " pin2D.size()=" << net->pin2D.size() << "\n";
                }
            }
        }
    }
    
    std::cout << "\nAppended single-location nets: " << appended_single << "\n";
    std::cout << "Appended multi-location nets (ERRORS): " << appended_multi << "\n";
    
    return 0;
}
