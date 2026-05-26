#pragma once

#include "ispdData.h"
#include "flute/flute-ds.h"
#include "flute/flute-function.h"

#include <algorithm>
#include <cstdlib>
#include <set>
#include <utility>
#include <vector>

namespace GlobalRouter {

class FluteRST {
public:
    static bool build(const std::vector<ISPDParser::Point>& inputPins,
                      std::vector<std::pair<ISPDParser::Point, ISPDParser::Point>>& edges) {
        edges.clear();
        ensureLUT();

        std::vector<ISPDParser::Point> pins = inputPins;
        std::sort(pins.begin(), pins.end(),
            [](const ISPDParser::Point& a, const ISPDParser::Point& b) {
                if (a.x != b.x) return a.x < b.x;
                return a.y < b.y;
            });
        pins.erase(std::unique(pins.begin(), pins.end(),
            [](const ISPDParser::Point& a, const ISPDParser::Point& b) {
                return a.x == b.x && a.y == b.y;
            }), pins.end());

        const int degree = static_cast<int>(pins.size());
        if (degree < 2 || degree > 350) return false;

        std::vector<DTYPE> xs(degree), ys(degree);
        for (int i = 0; i < degree; ++i) {
            xs[i] = static_cast<DTYPE>(pins[i].x);
            ys[i] = static_cast<DTYPE>(pins[i].y);
        }

        Tree tree = flute(degree, xs.data(), ys.data(), 3);
        if (!tree.branch) return false;

        const int branchCount = 2 * tree.deg - 2;
        std::set<std::pair<std::pair<int, int>, std::pair<int, int>>> seen;
        for (int i = 0; i < branchCount; ++i) {
            int j = tree.branch[i].n;
            if (j < 0 || j >= branchCount || j == i) continue;

            ISPDParser::Point a(static_cast<int>(tree.branch[i].x),
                                static_cast<int>(tree.branch[i].y));
            ISPDParser::Point b(static_cast<int>(tree.branch[j].x),
                                static_cast<int>(tree.branch[j].y));
            if (a.x == b.x && a.y == b.y) continue;

            std::pair<int, int> pa(a.x, a.y);
            std::pair<int, int> pb(b.x, b.y);
            if (pb < pa) std::swap(pa, pb);
            if (seen.insert({pa, pb}).second) {
                edges.push_back({a, b});
            }
        }

        std::free(tree.branch);
        return !edges.empty();
    }

private:
    static void ensureLUT() {
        static bool loaded = false;
        if (!loaded) {
            readLUT();
            loaded = true;
        }
    }
};

} // namespace GlobalRouter
