#include "ispdData.h"
#include "GridGraph2D.h"
#include "Preprocessor.h"
#include "NetDecomposer.h"
#include <iostream>
#include <fstream>

int main(int argc, char* argv[]) {
    std::ifstream fp(argv[1]);
    ISPDParser::ispdData *data = ISPDParser::parse(fp);
    fp.close();

    GlobalRouter::GridGraph2D graph;
    GlobalRouter::Preprocessor preprocessor;
    preprocessor.preprocess(*data, graph);

    std::cout << "After preprocessing:" << std::endl;
    std::cout << "  Nets with 1 unique 2D pin: " << 
        std::count_if(data->nets.begin(), data->nets.end(), 
            [](const auto* n) { return n->pin2D.size() == 1; }) << std::endl;
    std::cout << "  Nets with >1 unique 2D pin: " << 
        std::count_if(data->nets.begin(), data->nets.end(), 
            [](const auto* n) { return n->pin2D.size() > 1; }) << std::endl;

    // Run decomposition
    GlobalRouter::NetDecomposer decomposer;
    decomposer.decomposeAllNets(*data);

    long long twopin_total = 0;
    long long nets_with_twopin = 0;
    for (const auto *net : data->nets) {
        twopin_total += net->twopin.size();
        if (net->twopin.size() > 0) nets_with_twopin++;
    }
    
    std::cout << "\nAfter decomposition:" << std::endl;
    std::cout << "  Total twopin nets created: " << twopin_total << std::endl;
    std::cout << "  Nets with at least 1 twopin: " << nets_with_twopin << std::endl;
    
    // Sample some nets
    std::cout << "\nSample nets:" << std::endl;
    for (int i = 0; i < 10 && i < (int)data->nets.size(); i++) {
        auto *net = data->nets[i];
        std::cout << "  Net " << net->name << ": pins2D=" << net->pin2D.size() 
                  << " twopin=" << net->twopin.size() << std::endl;
    }
    
    return 0;
}
