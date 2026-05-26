#pragma once

#include <vector>
#include <map>
#include <chrono>
#include <random>
#include <string>

using namespace std;

// Shared structs
struct HSeg { int net, x1, x2, y; };
struct VSeg { int net, x, y1, y2; };

struct SubNet {
    int orig_net;
    int left, right;
    int track;
};

struct Result {
    int v_shorts, h_shorts, max_track;
    double coupling;
    int wl, vias;
    vector<HSeg> h_segs;
    vector<VSeg> v_segs;
};

struct SavedConfig {
    vector<SubNet> sn;
    map<int,vector<int>> n2s;
    int tracks;
    int depth;
};

// Functions defined in main.cpp, used by csp.cpp
extern vector<vector<int>> build_vcg(const vector<SubNet>& sn, const map<int,vector<int>>& net_to_sn);
extern void reduce_vcg_depth(vector<SubNet>& sn, map<int,vector<int>>& net_to_sn, int target_depth, mt19937& rng);
extern Result generate_from_preset_tracks(vector<SubNet> sn, map<int,vector<int>> net_to_sn, bool relax_coupling);
extern double total_cost(const Result& r);
extern map<int, vector<int>> constrained_partners;

// CSP post-processing (defined in csp.cpp)
extern void csp_post_process(Result& best, vector<SavedConfig>& saved,
                             chrono::steady_clock::time_point start);
