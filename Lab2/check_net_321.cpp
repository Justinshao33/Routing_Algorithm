#include "ispdData.h"
#include "GridGraph2D.h"
#include "Preprocessor.h"
#include <iostream>
#include <fstream>

int main() {
    std::ifstream fp("adaptec1.gr");
    ISPDParser::ispdData *data = ISPDParser::parse(fp);
    fp.close();

    GlobalRouter::GridGraph2D graph;
    GlobalRouter::Preprocessor preprocessor;
    preprocessor.preprocess(*data, graph);

    // Find net 321
    for (auto *net : data->nets) {
        if (net->id == 321) {
            std::cout << "Net 321:\n";
            std::cout << "  name: " << net->name << "\n";
            std::cout << "  numPins: " << net->numPins << "\n";
            std::cout << "  pin3D.size(): " << net->pin3D.size() << "\n";
            std::cout << "  pin2D.size(): " << net->pin2D.size() << "\n";
            
            std::cout << "  pin2D:\n";
            for (const auto &p : net->pin2D) {
                std::cout << "    (" << p.x << ", " << p.y << ")\n";
            }
            break;
        }
    }
    
    return 0;
}
