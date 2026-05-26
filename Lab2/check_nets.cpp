#include "ispdData.h"
#include "GridGraph2D.h"
#include "Preprocessor.h"
#include <iostream>
#include <fstream>

int main(int argc, char* argv[]) {
    if (argc != 2) {
        std::cerr << "Usage: " << argv[0] << " <input.gr>" << std::endl;
        return 1;
    }

    std::ifstream fp(argv[1]);
    ISPDParser::ispdData *data = ISPDParser::parse(fp);
    fp.close();

    std::cout << "Before preprocessing:" << std::endl;
    std::cout << "  Total nets: " << data->nets.size() << std::endl;
    if (data->nets.size() > 0) {
        std::cout << "  Net 0 pins: " << data->nets[0]->pins.size() << std::endl;
        std::cout << "  Net 0 pin2D size: " << data->nets[0]->pin2D.size() << std::endl;
    }
    
    // Run preprocessing
    GlobalRouter::GridGraph2D graph;
    GlobalRouter::Preprocessor preprocessor;
    preprocessor.preprocess(*data, graph);

    std::cout << "\nAfter preprocessing:" << std::endl;
    std::cout << "  Total nets: " << data->nets.size() << std::endl;
    
    // Count nets by 2D pin count
    int single_2d = 0, multi_2d = 0;
    for (const auto *net : data->nets) {
        if (net->pin2D.size() == 1) single_2d++;
        else if (net->pin2D.size() > 1) multi_2d++;
    }
    
    std::cout << "  Nets with 1 unique 2D pin: " << single_2d << std::endl;
    std::cout << "  Nets with >1 unique 2D pin: " << multi_2d << std::endl;
    if (data->nets.size() > 0) {
        std::cout << "  Net 0 pin2D size: " << data->nets[0]->pin2D.size() << std::endl;
    }
    
    return 0;
}
