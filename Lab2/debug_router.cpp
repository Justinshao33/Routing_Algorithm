#include "ispdData.h"
#include "ISPDParser.h"
#include "Preprocessor.h"
#include <iostream>

int main(int argc, char* argv[]) {
    if (argc != 2) {
        std::cerr << "Usage: " << argv[0] << " <input.gr>" << std::endl;
        return 1;
    }

    ISPDParser parser;
    ISPDParser::ispdData data;
    
    if (!parser.readISPD(argv[1], data)) {
        std::cerr << "Failed to parse input file" << std::endl;
        return 1;
    }

    std::cout << "Total nets after parsing: " << data.nets.size() << std::endl;
    
    // Count nets by original pin count and 2D pin count
    int single_2d = 0, multi_2d = 0;
    for (const auto *net : data.nets) {
        if (net->pin2D.size() == 1) single_2d++;
        else if (net->pin2D.size() > 1) multi_2d++;
    }
    
    std::cout << "Nets with 1 unique 2D pin: " << single_2d << std::endl;
    std::cout << "Nets with >1 unique 2D pin: " << multi_2d << std::endl;
    
    return 0;
}
