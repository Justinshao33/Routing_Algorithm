#pragma once

#include "ispdData.h"

namespace GlobalRouter {

/*
 * Adapter to convert 2D routing results to 3D for layer assignment.
 * Assigns 2D routes to a default layer (typically middle layer).
 */
class RoutingAdapter {

public:
    // Convert all 2D routed two-pin nets to 3D with default layer assignment
    static void convert2DTo3D(ISPDParser::ispdData &data, int defaultLayer = 0) {
        for (auto *net : data.nets) {
            for (auto &twopin : net->twopin) {
                // Copy from 2D point to 3D
                if (twopin.from.z == 0 && twopin.to.z == 0) {
                    twopin.from.z = defaultLayer;
                    twopin.to.z = defaultLayer;
                }

                // Assign layer to all path points if not already assigned
                for (auto &rp : twopin.path) {
                    if (rp.z == 0) {
                        rp.z = defaultLayer;
                    }
                }
            }
        }
    }

    // Ensure each net has at least 2D pins converted from 3D if needed
    static void ensurePin3D(ISPDParser::ispdData &data) {
        for (auto *net : data.nets) {
            if (net->pin3D.empty() && !net->pin2D.empty()) {
                for (const auto &p2d : net->pin2D) {
                    net->pin3D.emplace_back(p2d.x, p2d.y, 0);
                }
            }
        }
    }
};

} // namespace GlobalRouter
