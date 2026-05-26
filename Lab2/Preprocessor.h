#pragma once

#include <vector>
#include <algorithm>
#include "ispdData.h"
#include "GridGraph2D.h"

namespace GlobalRouter {

/*
 * Preprocessing pipeline for global routing.
 * Handles grid compression, net filtering, and graph initialization.
 */
class Preprocessor {

public:
    Preprocessor() : isValid(false) {}

    // Main preprocessing pipeline
    void preprocess(ISPDParser::ispdData &data, GridGraph2D &graph) {
        // Step 1: Filter invalid nets
        filterInvalidNets(data);

        // Step 2: Initialize 2D grid with aggregated capacities
        graph.initialize(data);

        // Step 3: Apply capacity adjustments (congestion reductions)
        graph.applyCapacityAdjustments(data);

        // Step 4: Validate grid
        validateGrid(data, graph);

        isValid = true;
    }

    bool isValidated() const { return isValid; }

private:
    bool isValid;

    // Remove nets with >1000 pins or all pins in same tile
    void filterInvalidNets(ISPDParser::ispdData &data) {
        size_t originalSize = data.nets.size();

        // FIRST PASS: Convert all pins to 2D/3D grid coordinates
        for (auto *net : data.nets) {
            for (auto &pin : net->pins) {
                int x = (std::get<0>(pin) - data.lowerLeftX) / data.tileWidth;
                int y = (std::get<1>(pin) - data.lowerLeftY) / data.tileHeight;
                int z = std::get<2>(pin) - 1;  // 1-based to 0-based

                // Check for duplicates in 3D
                if (std::any_of(
                    net->pin3D.begin(), 
                    net->pin3D.end(),
                    [x, y, z](const auto &p) {
                        return p.x == x && p.y == y && p.z == z;
                    }
                )) {
                    continue;
                }
                net->pin3D.emplace_back(x, y, z);

                // Check for duplicates in 2D
                if (std::any_of(
                    net->pin2D.begin(),
                    net->pin2D.end(),
                    [x, y](const auto &p) {
                        return p.x == x && p.y == y;
                    }
                )) {
                    continue;
                }
                net->pin2D.emplace_back(x, y);
            }
        }

        // SECOND PASS: Filter - Remove ONLY if >1000 pins
        // data.nets.erase(
        //     std::remove_if(
        //         data.nets.begin(),
        //         data.nets.end(),
        //         [&](ISPDParser::Net *net) {
        //             return net->pin3D.size() > 1000;
        //         }
        //     ),
        //     data.nets.end()
        // );

        data.numNet = static_cast<int>(data.nets.size());
    }

    // Validate grid dimensions and capacities
    void validateGrid(const ISPDParser::ispdData &data, const GridGraph2D &graph) {
        // Check grid dimensions
        if (graph.getNumX() <= 0 || graph.getNumY() <= 0 || graph.getNumLayers() <= 0) {
            throw std::runtime_error("Invalid grid dimensions after preprocessing");
        }

        // Check that all pins fall within grid bounds
        for (const auto *net : data.nets) {
            for (const auto &pin : net->pin2D) {
                if (pin.x < 0 || pin.x >= graph.getNumX() ||
                    pin.y < 0 || pin.y >= graph.getNumY()) {
                    throw std::runtime_error(
                        "Pin coordinate out of bounds: (" + 
                        std::to_string(pin.x) + ", " + 
                        std::to_string(pin.y) + ")"
                    );
                }
            }
        }

        // Check 3D coordinates are within layer bounds
        for (const auto *net : data.nets) {
            for (const auto &pin : net->pin3D) {
                if (pin.z < 0 || pin.z >= graph.getNumLayers()) {
                    throw std::runtime_error(
                        "Layer coordinate out of bounds: " + std::to_string(pin.z)
                    );
                }
            }
        }
    }
};

} // namespace GlobalRouter
