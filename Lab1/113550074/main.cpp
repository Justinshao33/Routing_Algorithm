#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <sstream>
#include <map>
#include <set>
#include <algorithm>
#include <queue>
#include <functional>
#include <random>
#include <chrono>

#include "csp.h"

using namespace std;

// HSeg, VSeg, SubNet, Result, SavedConfig defined in csp.h

int W, max_net;
// Ranking: Cost = alpha*exp(trackNum/delta) + beta*(WL+5*vias) + gamma*SpillOverTrack
double cost_alpha = 10.0, cost_beta = 0.00001, cost_gamma = 5.0, cost_delta = 20.0;
vector<int> top_pins, bottom_pins;
map<int,int> net_left, net_right;
vector<pair<int,int>> constraints;          // coupling constraint pairs
map<int, vector<int>> constrained_partners; // net -> list of partner nets

// ======================== Helpers ========================

int find_sn(const vector<SubNet>& sn, const map<int,vector<int>>& net_to_sn, int net, int col) {
    auto it = net_to_sn.find(net);
    if (it == net_to_sn.end()) return -1;
    for (int idx : it->second)
        if (sn[idx].left <= col && col <= sn[idx].right) return idx;
    return -1;
}

vector<vector<int>> build_vcg(const vector<SubNet>& sn, const map<int,vector<int>>& net_to_sn) {
    int N = (int)sn.size();
    vector<set<int>> adj_set(N);
    for (int x = 0; x < W; x++) {
        int T = top_pins[x], B = bottom_pins[x];
        if (T > 0 && B > 0 && T != B) {
            int st = find_sn(sn, net_to_sn, T, x);
            int sb = find_sn(sn, net_to_sn, B, x);
            if (st >= 0 && sb >= 0 && st != sb)
                adj_set[st].insert(sb);
        }
    }
    vector<vector<int>> adj(N);
    for (int i = 0; i < N; i++)
        adj[i].assign(adj_set[i].begin(), adj_set[i].end());
    return adj;
}

int vcg_depth(const vector<SubNet>& sn, const map<int,vector<int>>& net_to_sn) {
    auto adj = build_vcg(sn, net_to_sn);
    int N = (int)adj.size();
    if (N == 0) return 0;
    vector<int> in_d(N, 0), fwd(N, 0);
    for (int u = 0; u < N; u++)
        for (int v : adj[u]) in_d[v]++;
    queue<int> q;
    for (int i = 0; i < N; i++)
        if (in_d[i] == 0) q.push(i);
    while (!q.empty()) {
        int u = q.front(); q.pop();
        for (int v : adj[u]) {
            fwd[v] = max(fwd[v], fwd[u] + 1);
            if (--in_d[v] == 0) q.push(v);
        }
    }
    return *max_element(fwd.begin(), fwd.end()) + 1;
}

pair<int,int> count_shorts(const vector<HSeg>& h_segs, const vector<VSeg>& v_segs) {
    map<int, vector<pair<int,pair<int,int>>>> col_vsegs;
    for (auto& s : v_segs)
        col_vsegs[s.x].push_back({s.net, {s.y1, s.y2}});
    int v_shorts = 0;
    for (auto& [col, segs] : col_vsegs)
        for (int i = 0; i < (int)segs.size(); i++)
            for (int j = i+1; j < (int)segs.size(); j++)
                if (segs[i].first != segs[j].first) {
                    int lo = max(segs[i].second.first, segs[j].second.first);
                    int hi = min(segs[i].second.second, segs[j].second.second);
                    if (hi >= lo) v_shorts++;
                }
    
    map<int, vector<pair<int,pair<int,int>>>> track_hsegs;
    for (auto& s : h_segs)
        track_hsegs[s.y].push_back({s.net, {s.x1, s.x2}});
    int h_shorts = 0;
    for (auto& [track, segs] : track_hsegs)
        for (int i = 0; i < (int)segs.size(); i++)
            for (int j = i+1; j < (int)segs.size(); j++)
                if (segs[i].first != segs[j].first) {
                    int lo = max(segs[i].second.first, segs[j].second.first);
                    int hi = min(segs[i].second.second, segs[j].second.second);
                    if (hi >= lo) h_shorts++;
                }
    return {v_shorts, h_shorts};
}

// Compute coupling score: max over all constrained nets of (coupling_length / net_span)
double compute_coupling(const vector<HSeg>& h_segs) {
    if (constraints.empty()) return 0.0;
    map<int, map<int, vector<pair<int,int>>>> net_track_intervals;
    for (auto& s : h_segs)
        net_track_intervals[s.net][s.y].push_back({s.x1, s.x2});
    
    // For each constrained pair, compute coupling length
    map<int, double> net_coupling; // per-net total coupling length
    for (auto& [a, b] : constraints) {
        auto it_a = net_track_intervals.find(a);
        auto it_b = net_track_intervals.find(b);
        if (it_a == net_track_intervals.end() || it_b == net_track_intervals.end()) continue;
        
        double pair_coupling = 0;
        for (auto& [ta, ivs_a] : it_a->second) {
            for (int dt : {-1, 1}) {
                int tb = ta + dt;
                auto jt = it_b->second.find(tb);
                if (jt == it_b->second.end()) continue;
                for (auto& [a1, a2] : ivs_a)
                    for (auto& [b1, b2] : jt->second) {
                        int overlap = min(a2, b2) - max(a1, b1);
                        if (overlap > 0) pair_coupling += overlap;
                    }
            }
        }
        net_coupling[a] += pair_coupling;
        net_coupling[b] += pair_coupling;
    }
    
    double max_ratio = 0.0;
    for (auto& [net, cl] : net_coupling) {
        int span = net_right[net] - net_left[net];
        if (span <= 0) continue;
        double ratio = cl / span;
        max_ratio = max(max_ratio, ratio);
    }
    return max_ratio;
}

vector<HSeg> merge_h(vector<HSeg>& segs) {
    if (segs.empty()) return {};
    sort(segs.begin(), segs.end(), [](auto& a, auto& b) {
        return a.y != b.y ? a.y < b.y : a.x1 < b.x1;
    });
    vector<HSeg> res;
    HSeg cur = segs[0];
    for (int i = 1; i < (int)segs.size(); i++) {
        if (segs[i].y == cur.y && segs[i].x1 <= cur.x2)
            cur.x2 = max(cur.x2, segs[i].x2);
        else { if (cur.x1 < cur.x2) res.push_back(cur); cur = segs[i]; }
    }
    if (cur.x1 < cur.x2) res.push_back(cur);
    return res;
}

vector<VSeg> merge_v(vector<VSeg>& segs) {
    if (segs.empty()) return {};
    sort(segs.begin(), segs.end(), [](auto& a, auto& b) {
        return a.x != b.x ? a.x < b.x : a.y1 < b.y1;
    });
    vector<VSeg> res;
    VSeg cur = segs[0];
    for (int i = 1; i < (int)segs.size(); i++) {
        if (segs[i].x == cur.x && segs[i].y1 <= cur.y2)
            cur.y2 = max(cur.y2, segs[i].y2);
        else { if (cur.y1 < cur.y2) res.push_back(cur); cur = segs[i]; }
    }
    if (cur.y1 < cur.y2) res.push_back(cur);
    return res;
}

// ======================== Phase 1: Break cycles ========================

void break_cycles(vector<SubNet>& sn, map<int,vector<int>>& net_to_sn, mt19937& rng) {
    auto split_subnet = [&](int idx, int col) -> bool {
        if (col <= sn[idx].left || col > sn[idx].right) return false;
        int orig = sn[idx].orig_net;
        SubNet left_part = {orig, sn[idx].left, col - 1, 0};
        SubNet right_part = {orig, col, sn[idx].right, 0};
        sn[idx] = left_part;
        int new_idx = (int)sn.size();
        sn.push_back(right_part);
        net_to_sn[orig].push_back(new_idx);
        return true;
    };

    for (int iter = 0; iter < 1000; iter++) {
        auto adj_vcg = build_vcg(sn, net_to_sn);
        int N = (int)adj_vcg.size();
        
        // Find cycle with randomized DFS
        vector<int> color(N, 0);
        pair<int,int> back_edge = {-1,-1};
        vector<int> order(N);
        iota(order.begin(), order.end(), 0);
        shuffle(order.begin(), order.end(), rng);
        
        function<bool(int)> dfs = [&](int u) -> bool {
            color[u] = 1;
            vector<int> nbrs = adj_vcg[u];
            shuffle(nbrs.begin(), nbrs.end(), rng);
            for (int v : nbrs) {
                if (color[v] == 1) { back_edge = {u, v}; return true; }
                if (color[v] == 0 && dfs(v)) return true;
            }
            color[u] = 2;
            return false;
        };
        bool found = false;
        for (int i : order)
            if (color[i] == 0 && dfs(i)) { found = true; break; }
        if (!found) break;
        
        auto [u, v] = back_edge;
        int net_u = sn[u].orig_net, net_v = sn[v].orig_net;
        
        vector<int> conflict_cols;
        for (int x = max(sn[u].left, sn[v].left); x <= min(sn[u].right, sn[v].right); x++) {
            if (top_pins[x] == net_u && bottom_pins[x] == net_v) {
                int su = find_sn(sn, net_to_sn, net_u, x);
                int sv = find_sn(sn, net_to_sn, net_v, x);
                if (su == u && sv == v) conflict_cols.push_back(x);
            }
        }
        
        bool split_done = false;
        if (!conflict_cols.empty()) {
            int col = conflict_cols[rng() % conflict_cols.size()];
            if (rng() % 2 == 0) {
                if (col > sn[v].left && col <= sn[v].right)
                    split_done = split_subnet(v, col);
                if (!split_done && col + 1 > sn[u].left && col + 1 <= sn[u].right)
                    split_done = split_subnet(u, col + 1);
            } else {
                if (col + 1 > sn[u].left && col + 1 <= sn[u].right)
                    split_done = split_subnet(u, col + 1);
                if (!split_done && col > sn[v].left && col <= sn[v].right)
                    split_done = split_subnet(v, col);
            }
        }
        if (!split_done) {
            int target = (rng() % 2 == 0) ? v : u;
            if (sn[target].right - sn[target].left < 2) target = (target == v) ? u : v;
            int lo = sn[target].left + 1, hi = sn[target].right;
            if (lo <= hi) split_subnet(target, lo + rng() % (hi - lo + 1));
        }
    }
}

// ======================== Proactive splitting ========================

void split_to_max_span(vector<SubNet>& sn, map<int,vector<int>>& net_to_sn, int max_span) {
    // Split all subnets longer than max_span into pieces
    int orig_size = (int)sn.size();
    for (int i = 0; i < orig_size; i++) {
        while (sn[i].right - sn[i].left + 1 > max_span) {
            int orig = sn[i].orig_net;
            int mid = sn[i].left + max_span;
            SubNet right_part = {orig, mid, sn[i].right, 0};
            sn[i].right = mid - 1;
            int new_idx = (int)sn.size();
            sn.push_back(right_part);
            net_to_sn[orig].push_back(new_idx);
        }
    }
}

void reduce_vcg_depth(vector<SubNet>& sn, map<int,vector<int>>& net_to_sn, int target_depth, mt19937& rng) {
    auto split_at = [&](int idx, int col) -> bool {
        if (col <= sn[idx].left || col > sn[idx].right) return false;
        int orig = sn[idx].orig_net;
        SubNet rp = {orig, col, sn[idx].right, 0};
        sn[idx].right = col - 1;
        int ni = (int)sn.size();
        sn.push_back(rp);
        net_to_sn[orig].push_back(ni);
        return true;
    };
    
    for (int it = 0; it < 500; it++) {
        auto adj = build_vcg(sn, net_to_sn);
        int N = (int)adj.size();
        if (N == 0) break;
        
        // Compute forward distance and predecessor for path tracing
        vector<int> fwd(N, 0), pred(N, -1), in_d(N, 0);
        for (int u = 0; u < N; u++)
            for (int v : adj[u]) in_d[v]++;
        queue<int> q;
        for (int i = 0; i < N; i++)
            if (in_d[i] == 0) q.push(i);
        while (!q.empty()) {
            int u = q.front(); q.pop();
            for (int v : adj[u]) {
                if (fwd[u] + 1 > fwd[v]) {
                    fwd[v] = fwd[u] + 1;
                    pred[v] = u;
                }
                if (--in_d[v] == 0) q.push(v);
            }
        }
        
        int longest = *max_element(fwd.begin(), fwd.end()) + 1;
        if (longest <= target_depth) break;
        
        // Trace the longest path
        int end_node = max_element(fwd.begin(), fwd.end()) - fwd.begin();
        vector<int> path;
        for (int n = end_node; n >= 0; n = pred[n]) path.push_back(n);
        reverse(path.begin(), path.end());
        
        if ((int)path.size() < 3) break;
        
        // Try to split a node on the path to disconnect the chain.
        // For each interior node v with predecessor u and successor w on path:
        // Find the specific constraint columns for edges u→v and v→w.
        // If they're at different positions, split v between them.
        bool split_done = false;
        
        // Shuffle interior indices for diversity
        vector<int> interior;
        for (int i = 1; i + 1 < (int)path.size(); i++) interior.push_back(i);
        shuffle(interior.begin(), interior.end(), rng);
        
        for (int idx : interior) {
            if (split_done) break;
            int v = path[idx];
            if (sn[v].right - sn[v].left < 2) continue;
            
            int u = path[idx - 1]; // predecessor on path
            int w = path[idx + 1]; // successor on path
            
            // Find constraint column for edge u→v
            int pred_col = -1;
            int nu = sn[u].orig_net, nv = sn[v].orig_net;
            for (int x = max(sn[u].left, sn[v].left); x <= min(sn[u].right, sn[v].right); x++) {
                if (top_pins[x] == nu && bottom_pins[x] == nv &&
                    find_sn(sn, net_to_sn, nu, x) == u &&
                    find_sn(sn, net_to_sn, nv, x) == v) {
                    pred_col = x; break;
                }
            }
            
            // Find constraint column for edge v→w
            int succ_col = -1;
            int nw = sn[w].orig_net;
            for (int x = max(sn[v].left, sn[w].left); x <= min(sn[v].right, sn[w].right); x++) {
                if (top_pins[x] == nv && bottom_pins[x] == nw &&
                    find_sn(sn, net_to_sn, nv, x) == v &&
                    find_sn(sn, net_to_sn, nw, x) == w) {
                    succ_col = x; break;
                }
            }
            
            if (pred_col < 0 || succ_col < 0) continue;
            if (pred_col == succ_col) continue; // same column, can't separate
            
            // Split between the two constraint columns
            int split_col;
            if (pred_col < succ_col)
                split_col = pred_col + 1;
            else
                split_col = succ_col + 1;
            
            if (split_col > sn[v].left && split_col <= sn[v].right) {
                split_done = split_at(v, split_col);
            }
        }
        
        // Fallback: split the widest node on the path at midpoint
        if (!split_done) {
            int best_node = -1, best_w = -1;
            for (int i = 0; i < (int)path.size(); i++) {
                int w = sn[path[i]].right - sn[path[i]].left;
                if (w >= 2 && w > best_w) { best_w = w; best_node = path[i]; }
            }
            if (best_node < 0) break;
            int col = (sn[best_node].left + sn[best_node].right + 1) / 2;
            if (!split_at(best_node, col)) break;
        }
    }
}

// ======================== Phase 2: Assign tracks + generate segments ========================

// Result struct defined in csp.h

// ======================== Classical Greedy Channel Router ========================
// Implements column-by-column greedy routing with:
//   Opt 1: Smart conflict resolution (search for empty track before growing)
//   Opt 2: Early track freeing (free finished nets before jogging)
//   Opt 3: Urgency-driven jog ordering
Result greedy_column_route(mt19937& rng, int compact_interval, bool relax_coupling) {
    int H = 0;
    vector<int> track;           // track[y-1] for y in [1..H], 0 if free
    map<int,int> net_track;      // net -> track y (1-indexed)
    map<int,int> seg_start;      // net -> column where current h-run started

    vector<HSeg> all_h;
    vector<VSeg> all_v;

    struct PinInfo { int net, col, track; };
    vector<PinInfo> top_pin_info, bot_pin_info;

    map<int,int> rightmost;
    for (auto& [n, r] : net_right) rightmost[n] = r;

    // Build global VCG
    map<int, set<int>> must_above;
    for (int c = 0; c < W; c++) {
        int T = top_pins[c], B = bottom_pins[c];
        if (T > 0 && B > 0 && T != B)
            must_above[T].insert(B);
    }

    // Precompute sorted pin column lists for next-pin queries
    map<int, vector<int>> top_pin_cols, bot_pin_cols;
    for (int c = 0; c < W; c++) {
        if (top_pins[c] > 0) top_pin_cols[top_pins[c]].push_back(c);
        if (bottom_pins[c] > 0) bot_pin_cols[bottom_pins[c]].push_back(c);
    }
    auto get_next_top = [&](int net, int x) -> int {
        auto it = top_pin_cols.find(net);
        if (it == top_pin_cols.end()) return W + 1;
        auto jt = upper_bound(it->second.begin(), it->second.end(), x);
        return (jt != it->second.end()) ? *jt : W + 1;
    };
    auto get_next_bot = [&](int net, int x) -> int {
        auto it = bot_pin_cols.find(net);
        if (it == bot_pin_cols.end()) return W + 1;
        auto jt = upper_bound(it->second.begin(), it->second.end(), x);
        return (jt != it->second.end()) ? *jt : W + 1;
    };

    auto end_hseg = [&](int net, int end_col) {
        if (seg_start.count(net) && seg_start[net] < end_col)
            all_h.push_back({net, seg_start[net], end_col, net_track[net]});
    };

    // Grow H by 1 at top. Returns the new track number.
    auto add_top_track = [&]() -> int {
        H++;
        track.push_back(0);
        return H;
    };

    // Move net to new_y at column col, creating a dogleg V-seg
    auto move_net = [&](int net, int new_y, int col) {
        int old_y = net_track[net];
        if (old_y == new_y) return;
        end_hseg(net, col);
        all_v.push_back({net, col, min(old_y, new_y), max(old_y, new_y)});
        track[old_y - 1] = 0;
        track[new_y - 1] = net;
        net_track[net] = new_y;
        seg_start[net] = col;
    };

    auto find_free_low = [&](int min_y) -> int {
        for (int y = max(min_y, 1); y <= H; y++)
            if (track[y-1] == 0) return y;
        return -1;
    };

    auto find_free_high = [&](int max_y) -> int {
        for (int y = min(max_y, H); y >= 1; y--)
            if (track[y-1] == 0) return y;
        return -1;
    };

    // Direction preference: true = prefer high track (next pin is on top boundary)
    auto prefer_high = [&](int net, int x) -> bool {
        int nt = get_next_top(net, x - 1);
        int nb = get_next_bot(net, x - 1);
        return (nt <= nb);
    };

    // Compute blocked ranges from pin verticals at column x
    auto compute_blocked = [&](int x) -> vector<bool> {
        vector<bool> blocked(H + 2, false);
        int T = top_pins[x], B = bottom_pins[x];
        if (T > 0 && net_track.count(T)) {
            int yt = net_track[T];
            for (int y = yt; y <= H + 1; y++) blocked[y] = true;
        }
        if (B > 0 && net_track.count(B)) {
            int yb = net_track[B];
            for (int y = 0; y <= yb; y++) blocked[y] = true;
        }
        return blocked;
    };

    auto can_jog = [&](int y, int y2, const vector<bool>& blocked) -> bool {
        if (y == y2) return true;
        int lo = min(y, y2), hi = max(y, y2);
        for (int t = lo; t <= hi; t++)
            if (blocked[t]) return false;
        // Also check that no occupied track lies between y and y2
        // (a V-seg crossing an occupied track creates a V-short)
        for (int t = lo + 1; t < hi; t++)
            if (track[t-1] != 0) return false;
        return true;
    };

    // ==================== Column-by-column L-to-R ====================
    for (int x = 0; x < W; x++) {
        int T = top_pins[x], B = bottom_pins[x];

        // ---- Phase A: Entering nets ----
        vector<int> entering;
        for (auto& [n, l] : net_left)
            if (l == x && !net_track.count(n)) entering.push_back(n);

        sort(entering.begin(), entering.end(), [&](int a, int b) {
            int pa = (a == B) ? -1 : (a == T) ? 1 : 0;
            int pb = (b == B) ? -1 : (b == T) ? 1 : 0;
            if (pa != pb) return pa < pb;
            return net_right[a] > net_right[b];
        });

        for (int n : entering) {
            int vcg_min = 1, vcg_max = H + 100;
            for (int below : must_above[n])
                if (net_track.count(below))
                    vcg_min = max(vcg_min, net_track[below] + 1);
            for (auto& [other, below_set] : must_above)
                if (below_set.count(n) && net_track.count(other))
                    vcg_max = min(vcg_max, net_track[other] - 1);

            bool hi = prefer_high(n, x);
            int assigned = -1;

            if (!hi) {
                assigned = find_free_low(max(vcg_min, 1));
                if (assigned > 0 && assigned > vcg_max) assigned = -1;
            } else {
                assigned = find_free_high(min(vcg_max, H));
                if (assigned > 0 && assigned < vcg_min) assigned = -1;
            }

            if (assigned < 0) assigned = add_top_track();

            track[assigned - 1] = n;
            net_track[n] = assigned;
            seg_start[n] = x;
        }

        // ---- Phase B: Handle T/B pin conflict (Opt 1: Smart Conflict Resolution) ----
        if (T != 0 && B != 0 && T != B) {
            int yT = net_track.count(T) ? net_track[T] : -1;
            int yB = net_track.count(B) ? net_track[B] : -1;

            if (yT > 0 && yB > 0 && yT <= yB) {
                // Conflict: T not above B. Fix using existing empty tracks first.
                bool resolved = false;

                // Strategy A: move T to an empty track above yB
                int E = find_free_low(yB + 1);
                if (E > 0) {
                    move_net(T, E, x);
                    resolved = true;
                }

                // Strategy B: move B to an empty track below yT
                if (!resolved) {
                    E = find_free_high(yT - 1);
                    if (E > 0) {
                        move_net(B, E, x);
                        resolved = true;
                    }
                }

                // Strategy C: last resort — grow H
                if (!resolved) {
                    int new_t = add_top_track();
                    move_net(T, new_t, x);
                }
            } else if (yT < 0 && yB > 0) {
                // T not yet placed — place above B
                int slot = find_free_low(yB + 1);
                if (slot < 0) slot = add_top_track();
                track[slot - 1] = T;
                net_track[T] = slot;
                seg_start[T] = x;
            } else if (yT > 0 && yB < 0) {
                // B not yet placed — place below T
                int slot = find_free_high(yT - 1);
                if (slot < 0) {
                    int new_t = find_free_low(yT + 1);
                    if (new_t < 0) new_t = add_top_track();
                    move_net(T, new_t, x);
                    slot = yT;
                }
                track[slot - 1] = B;
                net_track[B] = slot;
                seg_start[B] = x;
            }
        }

        // Record pin info
        if (T > 0 && net_track.count(T))
            top_pin_info.push_back({T, x, net_track[T]});
        if (B > 0 && net_track.count(B))
            bot_pin_info.push_back({B, x, net_track[B]});

        // ---- Opt 2: Early Track Freeing (BEFORE Jogging) ----
        {
            vector<int> to_free;
            for (auto& [n, y] : net_track)
                if (rightmost[n] <= x)
                    to_free.push_back(n);
            for (int n : to_free) {
                end_hseg(n, rightmost[n]);
                seg_start.erase(n);
                track[net_track[n] - 1] = 0;
                net_track.erase(n);
            }
        }

        // ---- Phase C: Collapse empty top tracks ----
        while (H > 0 && track[H-1] == 0) {
            track.pop_back();
            H--;
        }

        // ---- Phase D: Jogging Engine (Opt 3: Urgency-driven order) ----
        // Only jog at non-pin columns and only for nets with upcoming pins
        if (T <= 0 && B <= 0) {
        auto blocked = compute_blocked(x);

        bool jogged = true;
        while (jogged) {
            jogged = false;

            vector<pair<int,int>> jog_order;
            for (int y = 1; y <= H; y++) {
                if (track[y-1] == 0) continue;
                int n = track[y-1];
                int nt = get_next_top(n, x);
                int nb = get_next_bot(n, x);
                int urgency = min(nt, nb) - x;
                // Only jog if next pin is within 3 columns
                if (urgency > 3) continue;
                jog_order.push_back({urgency, y});
            }
            sort(jog_order.begin(), jog_order.end());

            for (auto& [urg, y] : jog_order) {
                if (track[y-1] == 0) continue;
                int n = track[y-1];
                bool hi = prefer_high(n, x);
                int target = -1;

                if (hi && y < H) {
                    for (int y2 = H; y2 > y; y2--) {
                        if (track[y2-1] == 0 && can_jog(y, y2, blocked)) {
                            target = y2;
                            break;
                        }
                    }
                } else if (!hi && y > 1) {
                    for (int y2 = 1; y2 < y; y2++) {
                        if (track[y2-1] == 0 && can_jog(y, y2, blocked)) {
                            target = y2;
                            break;
                        }
                    }
                }

                if (target > 0) {
                    move_net(n, target, x);
                    blocked = compute_blocked(x);
                    jogged = true;
                }
            }
        }
        } // end if (T <= 0 && B <= 0) — jogging guard

        // ---- Phase E: Collapse top after jogging ----
        while (H > 0 && track[H-1] == 0) {
            track.pop_back();
            H--;
        }
    }

    // Finalize remaining h-segs
    for (auto& [n, t] : net_track)
        end_hseg(n, net_right[n]);

    // ==================== Post-routing: gap compaction ====================
    set<int> used_tracks;
    for (auto& s : all_h) used_tracks.insert(s.y);
    for (auto& s : all_v) { used_tracks.insert(s.y1); used_tracks.insert(s.y2); }
    for (auto& p : top_pin_info) used_tracks.insert(p.track);
    for (auto& p : bot_pin_info) used_tracks.insert(p.track);

    vector<int> sorted_tracks(used_tracks.begin(), used_tracks.end());
    sort(sorted_tracks.begin(), sorted_tracks.end());
    map<int, int> tmap;
    int new_H = 0;
    for (int t : sorted_tracks) tmap[t] = ++new_H;

    for (auto& s : all_h) s.y = tmap[s.y];
    for (auto& s : all_v) {
        int y1 = tmap[s.y1], y2 = tmap[s.y2];
        s.y1 = min(y1, y2); s.y2 = max(y1, y2);
    }
    for (auto& p : top_pin_info) p.track = tmap[p.track];
    for (auto& p : bot_pin_info) p.track = tmap[p.track];
    H = new_H;

    // ==================== Generate pin connections ====================
    int final_top = H + 1;
    for (auto& p : top_pin_info) {
        int actual_t = p.track;
        for (auto& s : all_h)
            if (s.net == p.net && s.x1 <= p.col && p.col <= s.x2)
                { actual_t = s.y; break; }
        all_v.push_back({p.net, p.col, actual_t, final_top});
    }
    for (auto& p : bot_pin_info) {
        int actual_t = p.track;
        for (auto& s : all_h)
            if (s.net == p.net && s.x1 <= p.col && p.col <= s.x2)
                { actual_t = s.y; break; }
        all_v.push_back({p.net, p.col, 0, actual_t});
    }

    // ==================== Merge and evaluate ====================
    vector<HSeg> mh; vector<VSeg> mv;
    for (int n = 1; n <= max_net; n++) {
        vector<HSeg> nh; vector<VSeg> nv;
        for (auto& s : all_h) if (s.net == n) nh.push_back(s);
        for (auto& s : all_v) if (s.net == n) nv.push_back(s);
        auto m1 = merge_h(nh); auto m2 = merge_v(nv);
        for (auto& s : m1) mh.push_back(s);
        for (auto& s : m2) mv.push_back(s);
    }

    auto [vs, hs] = count_shorts(mh, mv);
    double cs = compute_coupling(mh);

    int total_wl = 0;
    for (auto& s : mh) total_wl += abs(s.x2 - s.x1);
    for (auto& s : mv) total_wl += abs(s.y2 - s.y1);

    int via_count = 0;
    map<int, vector<tuple<int,int,int>>> net_hsegs_map;
    for (auto& s : mh) net_hsegs_map[s.net].push_back({s.x1, s.x2, s.y});
    for (auto& s : mv) {
        auto it = net_hsegs_map.find(s.net);
        if (it == net_hsegs_map.end()) continue;
        for (int y_end : {s.y1, s.y2}) {
            for (auto& [hx1, hx2, hy] : it->second) {
                if (hy == y_end && hx1 <= s.x && s.x <= hx2) {
                    via_count++;
                    break;
                }
            }
        }
    }

    return {vs, hs, H, cs, total_wl, via_count, mh, mv};
}

Result assign_and_generate(vector<SubNet> sn, map<int,vector<int>> net_to_sn, int strategy, mt19937& rng, bool relax_coupling = false) {
    // strategy: 0=random topo, 1=widest-first topo, 2=left-edge topo, 3=wl-biased topo, 4=DSATUR, 5=narrowest-first
    int N = (int)sn.size();
    auto adj = build_vcg(sn, net_to_sn);
    
    // Precompute pin counts per subnet
    vector<int> sn_top_pins(N, 0), sn_bot_pins(N, 0);
    for (int si = 0; si < N; si++) {
        int net = sn[si].orig_net;
        for (int x = sn[si].left; x <= sn[si].right; x++) {
            if (top_pins[x] == net && find_sn(sn, net_to_sn, net, x) == si) sn_top_pins[si]++;
            if (bottom_pins[x] == net && find_sn(sn, net_to_sn, net, x) == si) sn_bot_pins[si]++;
        }
    }
    
    // Kahn's topo sort with different tie-breaking strategies
    vector<vector<int>> rev_adj(N);
    for (int u = 0; u < N; u++)
        for (int v : adj[u]) rev_adj[v].push_back(u);

    vector<int> out_deg(N, 0);
    for (int u = 0; u < N; u++) {
        out_deg[u] = (int)adj[u].size();
    }
    
    vector<int> ready;
    for (int i = 0; i < N; i++)
        if (out_deg[i] == 0) ready.push_back(i);
    
    vector<int> topo_order;
    while (!ready.empty()) {
        int pick;
        if (strategy == 1) {
            // Widest subnet first (hardest to place → assign early)
            pick = 0;
            int best_w = sn[ready[0]].right - sn[ready[0]].left;
            for (int i = 1; i < (int)ready.size(); i++) {
                int w = sn[ready[i]].right - sn[ready[i]].left;
                if (w > best_w || (w == best_w && rng() % 2)) {
                    best_w = w; pick = i;
                }
            }
        } else if (strategy == 2) {
            // Left-edge first
            pick = 0;
            int best_l = sn[ready[0]].left;
            for (int i = 1; i < (int)ready.size(); i++) {
                int l = sn[ready[i]].left;
                if (l < best_l || (l == best_l && rng() % 2)) {
                    best_l = l; pick = i;
                }
            }
        } else if (strategy == 3) {
            // WL-biased: bottom-heavy nets first
            pick = 0;
            int best_bias = sn_bot_pins[ready[0]] - sn_top_pins[ready[0]];
            for (int i = 1; i < (int)ready.size(); i++) {
                int bias = sn_bot_pins[ready[i]] - sn_top_pins[ready[i]];
                if (bias > best_bias || (bias == best_bias && rng() % 2)) {
                    best_bias = bias; pick = i;
                }
            }
        } else if (strategy == 4) {
            // DSATUR: highest saturation degree among VCG neighbors
            pick = 0;
            int best_sat = -1;
            for (int i = 0; i < (int)ready.size(); i++) {
                int u = ready[i];
                set<int> colors;
                for (int v : adj[u])
                    if (sn[v].track > 0) colors.insert(sn[v].track);
                for (int v : rev_adj[u])
                    if (sn[v].track > 0) colors.insert(sn[v].track);
                int sat = (int)colors.size();
                int width = sn[u].right - sn[u].left;
                int bwidth = sn[ready[pick]].right - sn[ready[pick]].left;
                if (sat > best_sat || (sat == best_sat && width > bwidth)) {
                    best_sat = sat; pick = i;
                }
            }
        } else if (strategy == 5) {
            // Narrowest first (easiest to fit, saves room for harder)
            pick = 0;
            int best_w = sn[ready[0]].right - sn[ready[0]].left;
            for (int i = 1; i < (int)ready.size(); i++) {
                int w = sn[ready[i]].right - sn[ready[i]].left;
                if (w < best_w || (w == best_w && rng() % 2)) {
                    best_w = w; pick = i;
                }
            }
        } else {
            // Random
            pick = rng() % ready.size();
        }
        int u = ready[pick];
        ready[pick] = ready.back(); ready.pop_back();
        topo_order.push_back(u);
        for (int v : rev_adj[u])
            if (--out_deg[v] == 0) ready.push_back(v);
    }
    if ((int)topo_order.size() < N) {
        set<int> done(topo_order.begin(), topo_order.end());
        for (int i = 0; i < N; i++)
            if (!done.count(i)) topo_order.push_back(i);
    }
    
    // Strategy 6/7: re-sort by VCG level (bottom-up) then left-edge/widest
    if (strategy >= 6) {
        vector<int> lev(N, 0);
        // Compute levels: leaf/bottom = 0, parent = max(child level) + 1
        for (int u : topo_order)
            for (int v : rev_adj[u])
                lev[v] = max(lev[v], lev[u] + 1);
        if (strategy == 6) {
            // Level-ordered + left-edge within each level
            sort(topo_order.begin(), topo_order.end(), [&](int a, int b) {
                if (lev[a] != lev[b]) return lev[a] < lev[b];
                return sn[a].left < sn[b].left;
            });
        } else {
            // Level-ordered + widest-first within each level
            sort(topo_order.begin(), topo_order.end(), [&](int a, int b) {
                if (lev[a] != lev[b]) return lev[a] < lev[b];
                int wa = sn[a].right - sn[a].left, wb = sn[b].right - sn[b].left;
                return wa > wb;
            });
        }
    }
    
    // Track assignment
    // strategy 0-1,4-7: lowest available (aggressive packing)
    // strategy 2-3: WL-scored with high new-track penalty (safer, fewer shorts)
    bool pack_mode = (strategy <= 1 || strategy >= 4);
    int H = 0;
    vector<vector<pair<int,int>>> track_intervals;
    map<int, map<int, vector<pair<int,int>>>> net_track_ivs;
    
    for (int si : topo_order) {
        int sl = sn[si].left, sr = sn[si].right;
        int min_track = 1;
        for (int child : adj[si])
            if (sn[child].track > 0)
                min_track = max(min_track, sn[child].track + 1);
        
        int net = sn[si].orig_net;
        auto cit = constrained_partners.find(net);
        
        if (pack_mode) {
            // Lowest available track with coupling avoidance
            int assigned = -1;
            int assigned_fallback = -1;
            for (int t = min_track; t <= (int)track_intervals.size(); t++) {
                bool ok = true;
                for (auto& [ol, or_] : track_intervals[t-1])
                    if (ol <= sr && sl <= or_) { ok = false; break; }
                if (!ok) continue;
                
                bool coupling_ok = true;
                if (!relax_coupling && cit != constrained_partners.end()) {
                    for (int partner : cit->second) {
                        auto pit = net_track_ivs.find(partner);
                        if (pit == net_track_ivs.end()) continue;
                        for (int dt : {-1, 1}) {
                            auto tit = pit->second.find(t + dt);
                            if (tit == pit->second.end()) continue;
                            for (auto& [ol2, or2] : tit->second) {
                                int ov = min(sr, or2) - max(sl, ol2);
                                if (ov > 0) { coupling_ok = false; break; }
                            }
                            if (!coupling_ok) break;
                        }
                        if (!coupling_ok) break;
                    }
                }
                if (coupling_ok) { assigned = t; break; }
                if (assigned_fallback < 0) assigned_fallback = t;
            }
            
            // Try new tracks above existing to avoid coupling
            if (assigned < 0 && !relax_coupling && cit != constrained_partners.end()) {
                for (int t = (int)track_intervals.size() + 1; t <= (int)track_intervals.size() + 5; t++) {
                    bool coupling_ok = true;
                    for (int partner : cit->second) {
                        auto pit = net_track_ivs.find(partner);
                        if (pit == net_track_ivs.end()) continue;
                        for (int dt : {-1, 1}) {
                            auto tit = pit->second.find(t + dt);
                            if (tit == pit->second.end()) continue;
                            for (auto& [ol2, or2] : tit->second) {
                                int ov = min(sr, or2) - max(sl, ol2);
                                if (ov > 0) { coupling_ok = false; break; }
                            }
                            if (!coupling_ok) break;
                        }
                        if (!coupling_ok) break;
                    }
                    if (coupling_ok) { assigned = t; break; }
                }
            }
            if (assigned < 0) {
                if (assigned_fallback > 0)
                    assigned = assigned_fallback;
                else
                    assigned = (int)track_intervals.size() + 1;
            }
            
            sn[si].track = assigned;
        } else {
            // WL-scored assignment with heavy new-track penalty
            vector<int> candidates;
            for (int t = min_track; t <= (int)track_intervals.size(); t++) {
                bool ok = true;
                for (auto& [ol, or_] : track_intervals[t-1])
                    if (ol <= sr && sl <= or_) { ok = false; break; }
                if (ok) candidates.push_back(t);
            }
            int new_track = (int)track_intervals.size() + 1;
            candidates.push_back(new_track);
            
            int sibling_track = -1;
            for (int sidx : net_to_sn[net])
                if (sidx != si && sn[sidx].track > 0) { sibling_track = sn[sidx].track; break; }
            
            int cur_H = max(H, (int)track_intervals.size());
            int top_b = cur_H + 2;
            
            int assigned = candidates[0];
            double best_score = 1e18;
            for (int t : candidates) {
                double wl = sn_top_pins[si] * (top_b - t) + sn_bot_pins[si] * t;
                
                double coupling = 0;
                if (cit != constrained_partners.end()) {
                    for (int partner : cit->second) {
                        auto pit = net_track_ivs.find(partner);
                        if (pit == net_track_ivs.end()) continue;
                        for (int dt : {-1, 1}) {
                            auto tit = pit->second.find(t + dt);
                            if (tit == pit->second.end()) continue;
                            for (auto& [ol2, or2] : tit->second) {
                                int ov = min(sr, or2) - max(sl, ol2);
                                if (ov > 0) coupling += ov;
                            }
                        }
                    }
                }
                
                double sib = (sibling_track > 0) ? abs(t - sibling_track) * 5.0 : 0;
                double height = (t == new_track) ? 5000.0 : 0;
                
                double score = wl + coupling * 200.0 + sib + height;
                if (score < best_score) { best_score = score; assigned = t; }
            }
            
            sn[si].track = assigned;
        }
        
        while ((int)track_intervals.size() < sn[si].track) track_intervals.push_back({});
        track_intervals[sn[si].track-1].push_back({sl, sr});
        net_track_ivs[net][sn[si].track].push_back({sl, sr});
        H = max(H, sn[si].track);
    }
    
    // Track compression pass: iteratively try to move each subnet to lowest valid track
    for (int pass = 0; pass < 30; pass++) {
        bool moved = false;
        for (int si = 0; si < N; si++) {
            int sl = sn[si].left, sr = sn[si].right;
            int cur_t = sn[si].track;
            int net = sn[si].orig_net;
            
            int min_t = 1;
            for (int c : adj[si])
                if (sn[c].track > 0) min_t = max(min_t, sn[c].track + 1);
            
            auto cit2 = constrained_partners.find(net);
            
            for (int t = min_t; t < cur_t; t++) {
                bool fits = true;
                for (auto& [ol, or_] : track_intervals[t-1])
                    if (ol <= sr && sl <= or_) { fits = false; break; }
                if (!fits) continue;
                
                bool coupling_ok = true;
                if (!relax_coupling && cit2 != constrained_partners.end()) {
                    for (int partner : cit2->second) {
                        auto pit = net_track_ivs.find(partner);
                        if (pit == net_track_ivs.end()) continue;
                        for (int dt : {-1, 1}) {
                            auto tit = pit->second.find(t + dt);
                            if (tit == pit->second.end()) continue;
                            for (auto& [ol2, or2] : tit->second) {
                                int ov = min(sr, or2) - max(sl, ol2);
                                if (ov > 0) { coupling_ok = false; break; }
                            }
                            if (!coupling_ok) break;
                        }
                        if (!coupling_ok) break;
                    }
                }
                if (!coupling_ok) continue;
                
                auto& oi = track_intervals[cur_t-1];
                oi.erase(remove_if(oi.begin(), oi.end(),
                    [&](auto& p) { return p.first == sl && p.second == sr; }), oi.end());
                track_intervals[t-1].push_back({sl, sr});
                auto& old_ivs = net_track_ivs[net][cur_t];
                old_ivs.erase(remove_if(old_ivs.begin(), old_ivs.end(),
                    [&](auto& p) { return p.first == sl && p.second == sr; }), old_ivs.end());
                net_track_ivs[net][t].push_back({sl, sr});
                sn[si].track = t;
                moved = true;
                break;
            }
        }
        if (!moved) break;
    }
    
    // Repack: try to reduce H by complete left-edge re-assignment
    {
        int cur_H = 0;
        for (int i = 0; i < N; i++) cur_H = max(cur_H, sn[i].track);
        
        // Compute VCG levels (bottom=0)
        vector<int> lev(N, 0);
        {
            vector<int> od(N, 0);
            for (int u = 0; u < N; u++) od[u] = (int)adj[u].size();
            queue<int> q_lev;
            for (int i = 0; i < N; i++) if (od[i] == 0) q_lev.push(i);
            while (!q_lev.empty()) {
                int u = q_lev.front(); q_lev.pop();
                for (int v : rev_adj[u]) {
                    lev[v] = max(lev[v], lev[u] + 1);
                    if (--od[v] == 0) q_lev.push(v);
                }
            }
        }
        
        int best_repack_H = cur_H;
        vector<int> best_assign(N);
        for (int i = 0; i < N; i++) best_assign[i] = sn[i].track;
        
        for (int ord_type = 0; ord_type < 8; ord_type++) {
            vector<int> order(N);
            iota(order.begin(), order.end(), 0);
            if (ord_type == 0) {
                sort(order.begin(), order.end(), [&](int a, int b) {
                    if (lev[a] != lev[b]) return lev[a] < lev[b];
                    return sn[a].left < sn[b].left;
                });
            } else if (ord_type == 1) {
                sort(order.begin(), order.end(), [&](int a, int b) {
                    if (lev[a] != lev[b]) return lev[a] < lev[b];
                    int wa = sn[a].right - sn[a].left, wb = sn[b].right - sn[b].left;
                    return wa > wb;
                });
            } else if (ord_type == 2) {
                sort(order.begin(), order.end(), [&](int a, int b) {
                    if (lev[a] != lev[b]) return lev[a] < lev[b];
                    return sn[a].right > sn[b].right;
                });
            } else if (ord_type == 3) {
                sort(order.begin(), order.end(), [&](int a, int b) {
                    if (lev[a] != lev[b]) return lev[a] < lev[b];
                    int wa = sn[a].right - sn[a].left, wb = sn[b].right - sn[b].left;
                    return wa < wb;
                });
            } else {
                // Random shuffle within each VCG level for diversity
                sort(order.begin(), order.end(), [&](int a, int b) {
                    return lev[a] < lev[b];
                });
                // Shuffle subnets within each level
                int start = 0;
                for (int i = 1; i <= N; i++) {
                    if (i == N || lev[order[i]] != lev[order[start]]) {
                        for (int j = i - 1; j > start; j--) {
                            int k = rng() % (j - start + 1) + start;
                            swap(order[j], order[k]);
                        }
                        start = i;
                    }
                }
            }
            
            // Try both first-fit and best-fit placement
            for (int target = best_repack_H - 1; target >= max(cur_H - 20, 1); target--) {
                vector<int> asgn(N, 0);
                vector<vector<pair<int,int>>> t_ivs(target);
                bool ok = true;
                
                for (int si : order) {
                    int sl = sn[si].left, sr = sn[si].right;
                    int min_t = 1;
                    for (int c : adj[si])
                        min_t = max(min_t, asgn[c] + 1);
                    
                    int placed = -1;
                    for (int t = min_t; t <= target; t++) {
                        bool fits = true;
                        for (auto& [ol, or_] : t_ivs[t-1])
                            if (ol <= sr && sl <= or_) { fits = false; break; }
                        if (fits) { placed = t; break; }
                    }
                    
                    if (placed < 0) { ok = false; break; }
                    asgn[si] = placed;
                    t_ivs[placed-1].push_back({sl, sr});
                }
                
                if (ok) {
                    best_repack_H = target;
                    best_assign = asgn;
                } else {
                    break;
                }
            }
        }
        
        if (best_repack_H < cur_H) {
            for (int i = 0; i < N; i++) sn[i].track = best_assign[i];
            track_intervals.clear();
            track_intervals.resize(best_repack_H);
            net_track_ivs.clear();
            for (int i = 0; i < N; i++) {
                int t = sn[i].track;
                track_intervals[t-1].push_back({sn[i].left, sn[i].right});
                net_track_ivs[sn[i].orig_net][t].push_back({sn[i].left, sn[i].right});
            }
        }
    }
    
    // Sibling repair: try to move subnet pieces of same net to same/closer tracks
    H = 0;
    for (int i = 0; i < N; i++) H = max(H, sn[i].track);
    
    vector<int> max_track_for(N, H);
    for (int p = 0; p < N; p++)
        for (int c : adj[p])
            if (sn[p].track > 0)
                max_track_for[c] = min(max_track_for[c], sn[p].track - 1);
    
    for (auto& [net, indices] : net_to_sn) {
        if ((int)indices.size() < 2) continue;
        auto sorted_idx = indices;
        sort(sorted_idx.begin(), sorted_idx.end(), [&](int a, int b) {
            return sn[a].left < sn[b].left;
        });
        for (int i = 1; i < (int)sorted_idx.size(); i++) {
            int si = sorted_idx[i], prev_si = sorted_idx[i-1];
            if (sn[si].track == sn[prev_si].track) continue;
            int sib_track = sn[prev_si].track;
            int sl = sn[si].left, sr = sn[si].right;
            int min_t = 1;
            for (int child : adj[si])
                if (sn[child].track > 0) min_t = max(min_t, sn[child].track + 1);
            int max_t = max_track_for[si];
            
            int best_t = -1, best_dist = abs(sn[si].track - sib_track);
            for (int d = 0; d <= H; d++) {
                for (int sign : {0, -1, 1}) {
                    if (d == 0 && sign != 0) continue;
                    int t = sib_track + sign * d;
                    if (t < min_t || t > max_t || t < 1 || t > H) continue;
                    if (t == sn[si].track) continue;
                    if (abs(t - sib_track) >= best_dist) continue;
                    bool fits = true;
                    for (auto& [ol, or_] : track_intervals[t-1])
                        if (ol <= sr && sl <= or_) { fits = false; break; }
                    if (fits) { best_t = t; best_dist = abs(t - sib_track); break; }
                }
                if (best_dist == 0 || (best_t > 0 && d > best_dist)) break;
            }
            if (best_t > 0) {
                int old = sn[si].track;
                auto& oi = track_intervals[old-1];
                oi.erase(remove_if(oi.begin(), oi.end(),
                    [&](auto& p) { return p.first == sl && p.second == sr; }), oi.end());
                track_intervals[best_t-1].push_back({sl, sr});
                auto& old_ivs = net_track_ivs[net][old];
                old_ivs.erase(remove_if(old_ivs.begin(), old_ivs.end(),
                    [&](auto& p) { return p.first == sl && p.second == sr; }), old_ivs.end());
                net_track_ivs[net][best_t].push_back({sl, sr});
                sn[si].track = best_t;
            }
        }
    }
    
    // Track compaction: renumber used tracks to remove gaps
    {
        set<int> used;
        for (int i = 0; i < N; i++) used.insert(sn[i].track);
        map<int,int> remap;
        int idx = 1;
        for (int t : used) remap[t] = idx++;
        for (int i = 0; i < N; i++) sn[i].track = remap[sn[i].track];
        H = idx - 1;
        track_intervals.clear();
        track_intervals.resize(H);
        net_track_ivs.clear();
        for (int i = 0; i < N; i++) {
            int t = sn[i].track;
            track_intervals[t-1].push_back({sn[i].left, sn[i].right});
            net_track_ivs[sn[i].orig_net][t].push_back({sn[i].left, sn[i].right});
        }
    }
    
    // WL optimization pass: try moving each subnet to reduce WL without increasing H
    int top_boundary_est = H + 1;
    for (int pass = 0; pass < 3; pass++) {
        bool improved = false;
        for (int si = 0; si < N; si++) {
            int net = sn[si].orig_net;
            int sl = sn[si].left, sr = sn[si].right;
            int cur_t = sn[si].track;
            
            int min_t = 1;
            for (int c : adj[si])
                if (sn[c].track > 0) min_t = max(min_t, sn[c].track + 1);
            int max_t = H; // don't exceed current H
            for (int p = 0; p < N; p++)
                for (int c : adj[p])
                    if (c == si && sn[p].track > 0)
                        max_t = min(max_t, sn[p].track - 1);
            
            double cur_wl = sn_top_pins[si] * (top_boundary_est - cur_t) + sn_bot_pins[si] * cur_t;
            for (int sidx : net_to_sn[net])
                if (sidx != si && sn[sidx].track > 0)
                    cur_wl += abs(cur_t - sn[sidx].track);
            
            int best_t = cur_t;
            double best_wl = cur_wl;
            
            for (int t = min_t; t <= max_t; t++) {
                if (t == cur_t) continue;
                bool fits = true;
                for (auto& [ol, or_] : track_intervals[t-1])
                    if (ol <= sr && sl <= or_) { fits = false; break; }
                if (!fits) continue;
                
                auto cit3 = constrained_partners.find(net);
                double coupling = 0;
                if (cit3 != constrained_partners.end()) {
                    for (int partner : cit3->second) {
                        auto pit = net_track_ivs.find(partner);
                        if (pit == net_track_ivs.end()) continue;
                        for (int dt : {-1, 1}) {
                            auto tit = pit->second.find(t + dt);
                            if (tit == pit->second.end()) continue;
                            for (auto& [ol2, or2] : tit->second) {
                                int ov = min(sr, or2) - max(sl, ol2);
                                if (ov > 0) coupling += ov;
                            }
                        }
                    }
                }
                if (!relax_coupling && coupling > 0) continue;
                
                double new_wl = sn_top_pins[si] * (top_boundary_est - t) + sn_bot_pins[si] * t;
                for (int sidx : net_to_sn[net])
                    if (sidx != si && sn[sidx].track > 0)
                        new_wl += abs(t - sn[sidx].track);
                
                if (new_wl < best_wl) { best_wl = new_wl; best_t = t; }
            }
            
            if (best_t != cur_t) {
                auto& oi = track_intervals[cur_t-1];
                oi.erase(remove_if(oi.begin(), oi.end(),
                    [&](auto& p) { return p.first == sl && p.second == sr; }), oi.end());
                track_intervals[best_t-1].push_back({sl, sr});
                auto& old_ivs = net_track_ivs[net][cur_t];
                old_ivs.erase(remove_if(old_ivs.begin(), old_ivs.end(),
                    [&](auto& p) { return p.first == sl && p.second == sr; }), old_ivs.end());
                net_track_ivs[net][best_t].push_back({sl, sr});
                sn[si].track = best_t;
                improved = true;
            }
        }
        if (!improved) break;
    }
    H = 0;
    for (int i = 0; i < N; i++) H = max(H, sn[i].track);
    
    // Track elimination: try to remove tracks by relocating their subnets
    // Precompute parent info for VCG upper bound
    vector<vector<int>> rev_adj2(N);
    for (int u = 0; u < N; u++)
        for (int v : adj[u]) rev_adj2[v].push_back(u);
    
    // Helper lambdas for track elimination
    auto get_vcg_bounds = [&](int si) -> pair<int,int> {
        int min_t = 1, max_t = H;
        for (int c : adj[si])
            if (sn[c].track > 0) min_t = max(min_t, sn[c].track + 1);
        for (int p : rev_adj2[si])
            if (sn[p].track > 0) max_t = min(max_t, sn[p].track - 1);
        return {min_t, max_t};
    };
    
    auto move_subnet = [&](int si, int new_t) {
        int sl = sn[si].left, sr = sn[si].right;
        int net = sn[si].orig_net;
        int old_t = sn[si].track;
        auto& oi = track_intervals[old_t-1];
        oi.erase(remove_if(oi.begin(), oi.end(),
            [&](auto& p) { return p.first == sl && p.second == sr; }), oi.end());
        track_intervals[new_t-1].push_back({sl, sr});
        auto& old_ivs = net_track_ivs[net][old_t];
        old_ivs.erase(remove_if(old_ivs.begin(), old_ivs.end(),
            [&](auto& p) { return p.first == sl && p.second == sr; }), old_ivs.end());
        net_track_ivs[net][new_t].push_back({sl, sr});
        sn[si].track = new_t;
    };
    
    auto compact_tracks = [&]() {
        set<int> used;
        for (int i = 0; i < N; i++) used.insert(sn[i].track);
        map<int,int> remap;
        int idx = 1;
        for (int t : used) remap[t] = idx++;
        for (int i = 0; i < N; i++) sn[i].track = remap[sn[i].track];
        H = idx - 1;
        track_intervals.clear();
        track_intervals.resize(H);
        net_track_ivs.clear();
        for (int i = 0; i < N; i++) {
            int t = sn[i].track;
            track_intervals[t-1].push_back({sn[i].left, sn[i].right});
            net_track_ivs[sn[i].orig_net][t].push_back({sn[i].left, sn[i].right});
        }
    };
    
    // Try to eliminate track target_track by moving all its subnets elsewhere
    auto try_eliminate_track = [&](int target_track) -> bool {
        vector<int> track_subs;
        for (int i = 0; i < N; i++)
            if (sn[i].track == target_track) track_subs.push_back(i);
        if (track_subs.empty()) return true;
        // Sort by width (narrowest first = easiest to move)
        sort(track_subs.begin(), track_subs.end(), [&](int a, int b) {
            return (sn[a].right - sn[a].left) < (sn[b].right - sn[b].left);
        });
        
        auto saved_sn2 = sn;
        auto saved_ti2 = track_intervals;
        auto saved_nt2 = net_track_ivs;
        
        bool all_moved = true;
        for (int si : track_subs) {
            int sl = sn[si].left, sr = sn[si].right;
            auto [min_t, max_t] = get_vcg_bounds(si);
            
            // Direct placement
            bool found = false;
            for (int t = min_t; t <= max_t; t++) {
                if (t == target_track) continue;
                bool fits = true;
                for (auto& [ol, or_] : track_intervals[t-1])
                    if (ol <= sr && sl <= or_) { fits = false; break; }
                if (!fits) continue;
                move_subnet(si, t);
                found = true;
                break;
            }
            
            // Single-blocker displacement
            if (!found) {
                for (int t = min_t; t <= max_t && !found; t++) {
                    if (t == target_track) continue;
                    vector<int> blockers;
                    for (int j = 0; j < N; j++) {
                        if (sn[j].track != t) continue;
                        if (sn[j].left <= sr && sl <= sn[j].right)
                            blockers.push_back(j);
                        if ((int)blockers.size() > 2) break;
                    }
                    if (blockers.size() != 1) continue;
                    int bj = blockers[0];
                    int bsl = sn[bj].left, bsr = sn[bj].right;
                    auto [b_min_t, b_max_t] = get_vcg_bounds(bj);
                    for (int bt = b_min_t; bt <= b_max_t; bt++) {
                        if (bt == t || bt == target_track) continue;
                        bool b_fits = true;
                        for (auto& [ol, or_] : track_intervals[bt-1])
                            if (ol <= bsr && bsl <= or_) { b_fits = false; break; }
                        if (!b_fits) continue;
                        move_subnet(bj, bt);
                        move_subnet(si, t);
                        found = true;
                        break;
                    }
                }
            }
            
            // 2-blocker chain displacement (only for small tracks to limit cost)
            if (!found && (int)track_subs.size() <= 4) {
                for (int t = min_t; t <= max_t && !found; t++) {
                    if (t == target_track) continue;
                    vector<int> blockers;
                    for (int j = 0; j < N; j++) {
                        if (sn[j].track != t) continue;
                        if (sn[j].left <= sr && sl <= sn[j].right)
                            blockers.push_back(j);
                        if ((int)blockers.size() > 2) break;
                    }
                    if ((int)blockers.size() != 2) continue;
                    // Try to displace both blockers
                    for (int order = 0; order < 2 && !found; order++) {
                        int b0 = blockers[order], b1 = blockers[1 - order];
                        auto [b0min, b0max] = get_vcg_bounds(b0);
                        for (int bt0 = b0min; bt0 <= b0max && !found; bt0++) {
                            if (bt0 == t || bt0 == target_track) continue;
                            bool f0 = true;
                            for (auto& [ol, or_] : track_intervals[bt0-1])
                                if (ol <= sn[b0].right && sn[b0].left <= or_) { f0 = false; break; }
                            if (!f0) continue;
                            // Tentatively move b0
                            move_subnet(b0, bt0);
                            // Now try to move b1
                            auto [b1min, b1max] = get_vcg_bounds(b1);
                            bool displaced_b1 = false;
                            for (int bt1 = b1min; bt1 <= b1max; bt1++) {
                                if (bt1 == t || bt1 == target_track) continue;
                                bool f1 = true;
                                for (auto& [ol, or_] : track_intervals[bt1-1])
                                    if (ol <= sn[b1].right && sn[b1].left <= or_) { f1 = false; break; }
                                if (!f1) continue;
                                move_subnet(b1, bt1);
                                move_subnet(si, t);
                                found = true;
                                displaced_b1 = true;
                                break;
                            }
                            if (!displaced_b1) {
                                // Undo b0 move
                                move_subnet(b0, t);
                            }
                        }
                    }
                }
            }
            
            if (!found) { all_moved = false; break; }
        }
        
        if (!all_moved) {
            sn = saved_sn2;
            track_intervals = saved_ti2;
            net_track_ivs = saved_nt2;
        }
        return all_moved;
    };
    
    for (int elim = 0; elim < 30; elim++) {
        if (H <= 1) break;
        
        // Score each track by total width of subnets (lower = easier to eliminate)
        vector<pair<int,int>> track_score; // (score, track)
        for (int t = 1; t <= H; t++) {
            int score = 0;
            for (auto& [ol, or_] : track_intervals[t-1])
                score += or_ - ol + 1;
            track_score.push_back({score, t});
        }
        sort(track_score.begin(), track_score.end());
        
        bool eliminated = false;
        int tries = min((int)track_score.size(), 3); // Try top 3 easiest tracks
        for (int i = 0; i < tries; i++) {
            auto& [score, t] = track_score[i];
            if (t < 1 || t > H) continue;
            if (try_eliminate_track(t)) {
                compact_tracks();
                eliminated = true;
                break;
            }
        }
        if (!eliminated) break;
    }
    
    int top_boundary = H + 1;
    
    // Generate segments
    vector<HSeg> h_segs;
    vector<VSeg> v_segs;
    
    for (int si = 0; si < N; si++) {
        int net = sn[si].orig_net, t = sn[si].track;
        int l = sn[si].left, r = sn[si].right;
        if (l < r) h_segs.push_back({net, l, r, t});
        for (int x = l; x <= r; x++) {
            if (top_pins[x] == net && find_sn(sn, net_to_sn, net, x) == si)
                v_segs.push_back({net, x, t, top_boundary});
            if (bottom_pins[x] == net && find_sn(sn, net_to_sn, net, x) == si)
                v_segs.push_back({net, x, 0, t});
        }
    }
    
    // Dogleg connections with conflict-aware column selection
    map<int, vector<pair<int,pair<int,int>>>> col_vsegs;
    for (auto& s : v_segs) col_vsegs[s.x].push_back({s.net, {s.y1, s.y2}});
    map<int, vector<pair<int,pair<int,int>>>> track_hsegs;
    for (auto& s : h_segs) track_hsegs[s.y].push_back({s.net, {s.x1, s.x2}});
    
    for (auto& [net, indices] : net_to_sn) {
        if ((int)indices.size() < 2) continue;
        sort(indices.begin(), indices.end(), [&](int a, int b) {
            return sn[a].left < sn[b].left;
        });
        for (int i = 0; i + 1 < (int)indices.size(); i++) {
            int li = indices[i], ri = indices[i+1];
            int t1 = sn[li].track, t2 = sn[ri].track;
            int dogleg_col = sn[ri].left;
            
            if (t1 != t2) {
                int ymin = min(t1, t2), ymax = max(t1, t2);
                int best_col = -1, best_conflicts = 1000000;
                
                // Get constrained partners of this net for coupling check
                auto cpit = constrained_partners.find(net);
                
                // Search within subnet span first, then extend if needed
                int search_lo = sn[li].left, search_hi = sn[ri].right;
                for (int pass = 0; pass < 2; pass++) {
                    for (int x = search_lo; x <= search_hi; x++) {
                        int conflicts = 0;
                        // V-short with existing V-segs
                        for (auto& [vn, vr] : col_vsegs[x]) {
                            if (vn == net) continue;
                            if (min(ymax, vr.second) >= max(ymin, vr.first)) conflicts++;
                        }
                        // V-short with pin verticals
                        int T = top_pins[x], B = bottom_pins[x];
                        if (T > 0 && T != net) {
                            int tsn = find_sn(sn, net_to_sn, T, x);
                            if (tsn >= 0 && sn[tsn].track > 0 && min(ymax, top_boundary) >= max(ymin, sn[tsn].track))
                                conflicts++;
                        }
                        if (B > 0 && B != net) {
                            int bsn = find_sn(sn, net_to_sn, B, x);
                            if (bsn >= 0 && sn[bsn].track > 0 && min(ymax, sn[bsn].track) >= max(ymin, 0))
                                conflicts++;
                        }
                        // H-short from bridge segments
                        if (x < sn[ri].left) {
                            for (auto& [hn, hr] : track_hsegs[t2])
                                if (hn != net && hr.first <= sn[ri].left && hr.second >= x) conflicts += 10;
                        }
                        if (x > sn[li].right) {
                            for (auto& [hn, hr] : track_hsegs[t1])
                                if (hn != net && hr.first <= x && hr.second >= sn[li].right) conflicts += 10;
                        }
                        // Extra H-short check for extended range
                        if (x < sn[li].left) {
                            for (auto& [hn, hr] : track_hsegs[t1])
                                if (hn != net && hr.first <= sn[li].left && hr.second >= x) conflicts += 10;
                            for (auto& [hn, hr] : track_hsegs[t2])
                                if (hn != net && hr.first <= sn[ri].left && hr.second >= x) conflicts += 10;
                        }
                        if (x > sn[ri].right) {
                            for (auto& [hn, hr] : track_hsegs[t1])
                                if (hn != net && hr.first <= x && hr.second >= sn[li].right) conflicts += 10;
                            for (auto& [hn, hr] : track_hsegs[t2])
                                if (hn != net && hr.first <= x && hr.second >= sn[ri].right) conflicts += 10;
                        }
                        // Coupling penalty from bridge segments on adjacent tracks
                        if (!relax_coupling && cpit != constrained_partners.end()) {
                            // Bridge on t1: from min(sn[li].left, x) to max(sn[li].right, x)
                            int b1_lo = min(sn[li].left, x), b1_hi = max(sn[li].right, x);
                            // Bridge on t2: from min(sn[ri].left, x) to max(sn[ri].right, x)
                            int b2_lo = min(sn[ri].left, x), b2_hi = max(sn[ri].right, x);
                            for (int partner : cpit->second) {
                                // Check bridge on t1 vs partner on t1±1
                                for (int dt : {-1, 1}) {
                                    for (auto& [hn, hr] : track_hsegs[t1 + dt]) {
                                        if (hn != partner) continue;
                                        int ov = min(b1_hi, hr.second) - max(b1_lo, hr.first);
                                        if (ov > 0) conflicts += ov;
                                    }
                                    for (auto& [hn, hr] : track_hsegs[t2 + dt]) {
                                        if (hn != partner) continue;
                                        int ov = min(b2_hi, hr.second) - max(b2_lo, hr.first);
                                        if (ov > 0) conflicts += ov;
                                    }
                                }
                            }
                        }
                        if (conflicts < best_conflicts) {
                            best_conflicts = conflicts; best_col = x;
                            if (conflicts == 0) break;
                        }
                    }
                    if (best_conflicts == 0) break;
                    // Extend search range by 30 columns each side
                    search_lo = max(0, sn[li].left - 30);
                    search_hi = min(W - 1, sn[ri].right + 30);
                }
                if (best_col >= 0) dogleg_col = best_col;
            }
            
            // Bridge on t1: connect dogleg_col to subnet li
            if (dogleg_col > sn[li].right) {
                h_segs.push_back({net, sn[li].right, dogleg_col, t1});
                track_hsegs[t1].push_back({net, {sn[li].right, dogleg_col}});
            } else if (dogleg_col < sn[li].left) {
                h_segs.push_back({net, dogleg_col, sn[li].left, t1});
                track_hsegs[t1].push_back({net, {dogleg_col, sn[li].left}});
            }
            // Bridge on t2: connect dogleg_col to subnet ri
            if (dogleg_col < sn[ri].left) {
                h_segs.push_back({net, dogleg_col, sn[ri].left, t2});
                track_hsegs[t2].push_back({net, {dogleg_col, sn[ri].left}});
            } else if (dogleg_col > sn[ri].right) {
                h_segs.push_back({net, sn[ri].right, dogleg_col, t2});
                track_hsegs[t2].push_back({net, {sn[ri].right, dogleg_col}});
            }
            if (t1 != t2) {
                int ymin = min(t1, t2), ymax = max(t1, t2);
                v_segs.push_back({net, dogleg_col, ymin, ymax});
                col_vsegs[dogleg_col].push_back({net, {ymin, ymax}});
            }
        }
    }
    
    // Merge per net
    vector<HSeg> mh; vector<VSeg> mv;
    for (int n = 1; n <= max_net; n++) {
        vector<HSeg> nh; vector<VSeg> nv;
        for (auto& s : h_segs) if (s.net == n) nh.push_back(s);
        for (auto& s : v_segs) if (s.net == n) nv.push_back(s);
        auto m1 = merge_h(nh); auto m2 = merge_v(nv);
        for (auto& s : m1) mh.push_back(s);
        for (auto& s : m2) mv.push_back(s);
    }
    
    auto [vs, hs] = count_shorts(mh, mv);
    double cs = compute_coupling(mh);
    
    // Compute WL and vias
    int total_wl = 0;
    for (auto& s : mh) total_wl += abs(s.x2 - s.x1);
    for (auto& s : mv) total_wl += abs(s.y2 - s.y1);
    
    // Count vias: V endpoint on H segment of same net
    int via_count = 0;
    map<int, vector<tuple<int,int,int>>> net_hsegs_map; // net -> [(x1,x2,y)]
    for (auto& s : mh) net_hsegs_map[s.net].push_back({s.x1, s.x2, s.y});
    for (auto& s : mv) {
        auto it = net_hsegs_map.find(s.net);
        if (it == net_hsegs_map.end()) continue;
        for (int y_end : {s.y1, s.y2}) {
            for (auto& [hx1, hx2, hy] : it->second) {
                if (hy == y_end && hx1 <= s.x && s.x <= hx2) {
                    via_count++;
                    break;
                }
            }
        }
    }
    
    return {vs, hs, H, cs, total_wl, via_count, mh, mv};
}

// Standalone segment generation from pre-assigned tracks (for CSP post-processing)
Result generate_from_preset_tracks(vector<SubNet> sn, map<int,vector<int>> net_to_sn, bool relax_coupling = false) {
    int N = (int)sn.size();
    int H = 0;
    for (int i = 0; i < N; i++) H = max(H, sn[i].track);
    int top_boundary = H + 1;

    // Generate segments
    vector<HSeg> h_segs;
    vector<VSeg> v_segs;

    for (int si = 0; si < N; si++) {
        int net = sn[si].orig_net, t = sn[si].track;
        int l = sn[si].left, r = sn[si].right;
        if (l < r) h_segs.push_back({net, l, r, t});
        for (int x = l; x <= r; x++) {
            if (top_pins[x] == net && find_sn(sn, net_to_sn, net, x) == si)
                v_segs.push_back({net, x, t, top_boundary});
            if (bottom_pins[x] == net && find_sn(sn, net_to_sn, net, x) == si)
                v_segs.push_back({net, x, 0, t});
        }
    }

    // Dogleg connections with conflict-aware column selection
    map<int, vector<pair<int,pair<int,int>>>> col_vsegs;
    for (auto& s : v_segs) col_vsegs[s.x].push_back({s.net, {s.y1, s.y2}});
    map<int, vector<pair<int,pair<int,int>>>> track_hsegs;
    for (auto& s : h_segs) track_hsegs[s.y].push_back({s.net, {s.x1, s.x2}});

    for (auto& [net, indices] : net_to_sn) {
        if ((int)indices.size() < 2) continue;
        sort(indices.begin(), indices.end(), [&](int a, int b) {
            return sn[a].left < sn[b].left;
        });
        for (int i = 0; i + 1 < (int)indices.size(); i++) {
            int li = indices[i], ri = indices[i+1];
            int t1 = sn[li].track, t2 = sn[ri].track;
            int dogleg_col = sn[ri].left;

            if (t1 != t2) {
                int ymin = min(t1, t2), ymax = max(t1, t2);
                int best_col = -1, best_conflicts = 1000000;
                auto cpit = constrained_partners.find(net);
                int search_lo = sn[li].left, search_hi = sn[ri].right;
                for (int pass = 0; pass < 2; pass++) {
                    for (int x = search_lo; x <= search_hi; x++) {
                        int conflicts = 0;
                        for (auto& [vn, vr] : col_vsegs[x]) {
                            if (vn == net) continue;
                            if (min(ymax, vr.second) >= max(ymin, vr.first)) conflicts++;
                        }
                        int T = top_pins[x], B = bottom_pins[x];
                        if (T > 0 && T != net) {
                            int tsn = find_sn(sn, net_to_sn, T, x);
                            if (tsn >= 0 && sn[tsn].track > 0 && min(ymax, top_boundary) >= max(ymin, sn[tsn].track))
                                conflicts++;
                        }
                        if (B > 0 && B != net) {
                            int bsn = find_sn(sn, net_to_sn, B, x);
                            if (bsn >= 0 && sn[bsn].track > 0 && min(ymax, sn[bsn].track) >= max(ymin, 0))
                                conflicts++;
                        }
                        if (x < sn[ri].left) {
                            for (auto& [hn, hr] : track_hsegs[t2])
                                if (hn != net && hr.first <= sn[ri].left && hr.second >= x) conflicts += 10;
                        }
                        if (x > sn[li].right) {
                            for (auto& [hn, hr] : track_hsegs[t1])
                                if (hn != net && hr.first <= x && hr.second >= sn[li].right) conflicts += 10;
                        }
                        if (x < sn[li].left) {
                            for (auto& [hn, hr] : track_hsegs[t1])
                                if (hn != net && hr.first <= sn[li].left && hr.second >= x) conflicts += 10;
                            for (auto& [hn, hr] : track_hsegs[t2])
                                if (hn != net && hr.first <= sn[ri].left && hr.second >= x) conflicts += 10;
                        }
                        if (x > sn[ri].right) {
                            for (auto& [hn, hr] : track_hsegs[t1])
                                if (hn != net && hr.first <= x && hr.second >= sn[li].right) conflicts += 10;
                            for (auto& [hn, hr] : track_hsegs[t2])
                                if (hn != net && hr.first <= x && hr.second >= sn[ri].right) conflicts += 10;
                        }
                        if (!relax_coupling && cpit != constrained_partners.end()) {
                            int b1_lo = min(sn[li].left, x), b1_hi = max(sn[li].right, x);
                            int b2_lo = min(sn[ri].left, x), b2_hi = max(sn[ri].right, x);
                            for (int partner : cpit->second) {
                                for (int dt : {-1, 1}) {
                                    for (auto& [hn, hr] : track_hsegs[t1 + dt]) {
                                        if (hn != partner) continue;
                                        int ov = min(b1_hi, hr.second) - max(b1_lo, hr.first);
                                        if (ov > 0) conflicts += ov;
                                    }
                                    for (auto& [hn, hr] : track_hsegs[t2 + dt]) {
                                        if (hn != partner) continue;
                                        int ov = min(b2_hi, hr.second) - max(b2_lo, hr.first);
                                        if (ov > 0) conflicts += ov;
                                    }
                                }
                            }
                        }
                        if (conflicts < best_conflicts) {
                            best_conflicts = conflicts; best_col = x;
                            if (conflicts == 0) break;
                        }
                    }
                    if (best_conflicts == 0) break;
                    search_lo = max(0, sn[li].left - 30);
                    search_hi = min(W - 1, sn[ri].right + 30);
                }
                if (best_col >= 0) dogleg_col = best_col;
            }

            if (dogleg_col > sn[li].right) {
                h_segs.push_back({net, sn[li].right, dogleg_col, t1});
                track_hsegs[t1].push_back({net, {sn[li].right, dogleg_col}});
            } else if (dogleg_col < sn[li].left) {
                h_segs.push_back({net, dogleg_col, sn[li].left, t1});
                track_hsegs[t1].push_back({net, {dogleg_col, sn[li].left}});
            }
            if (dogleg_col < sn[ri].left) {
                h_segs.push_back({net, dogleg_col, sn[ri].left, t2});
                track_hsegs[t2].push_back({net, {dogleg_col, sn[ri].left}});
            } else if (dogleg_col > sn[ri].right) {
                h_segs.push_back({net, sn[ri].right, dogleg_col, t2});
                track_hsegs[t2].push_back({net, {sn[ri].right, dogleg_col}});
            }
            if (t1 != t2) {
                int ymin = min(t1, t2), ymax = max(t1, t2);
                v_segs.push_back({net, dogleg_col, ymin, ymax});
                col_vsegs[dogleg_col].push_back({net, {ymin, ymax}});
            }
        }
    }

    // Merge per net
    vector<HSeg> mh; vector<VSeg> mv;
    for (int n = 1; n <= max_net; n++) {
        vector<HSeg> nh; vector<VSeg> nv;
        for (auto& s : h_segs) if (s.net == n) nh.push_back(s);
        for (auto& s : v_segs) if (s.net == n) nv.push_back(s);
        auto m1 = merge_h(nh); auto m2 = merge_v(nv);
        for (auto& s : m1) mh.push_back(s);
        for (auto& s : m2) mv.push_back(s);
    }

    auto [vs, hs] = count_shorts(mh, mv);
    double cs = compute_coupling(mh);

    int total_wl = 0;
    for (auto& s : mh) total_wl += abs(s.x2 - s.x1);
    for (auto& s : mv) total_wl += abs(s.y2 - s.y1);

    int via_count = 0;
    map<int, vector<tuple<int,int,int>>> net_hsegs_map;
    for (auto& s : mh) net_hsegs_map[s.net].push_back({s.x1, s.x2, s.y});
    for (auto& s : mv) {
        auto it = net_hsegs_map.find(s.net);
        if (it == net_hsegs_map.end()) continue;
        for (int y_end : {s.y1, s.y2}) {
            for (auto& [hx1, hx2, hy] : it->second) {
                if (hy == y_end && hx1 <= s.x && s.x <= hx2) {
                    via_count++;
                    break;
                }
            }
        }
    }

    return {vs, hs, H, cs, total_wl, via_count, mh, mv};
}

// SavedConfig in csp.h, csp_post_process in csp.cpp

double total_cost(const Result& r) {
    double base = cost_alpha * exp((double)r.max_track / cost_delta)
         + cost_beta * (r.wl + cost_gamma * r.vias);
    if (r.coupling >= 0.2) base += 20000.0;
    return base;
}

// ======================== Main ========================

int main(int argc, char* argv[]) {
    if (argc < 3) return 1;
    ifstream fin(argv[1]);
    ofstream fout(argv[2]);
    
    string line;
    getline(fin, line);
    { stringstream ss(line); ss >> cost_alpha >> cost_beta >> cost_gamma >> cost_delta; }
    getline(fin, line);
    { stringstream ss(line); int v; while (ss >> v) top_pins.push_back(v); }
    getline(fin, line);
    { stringstream ss(line); int v; while (ss >> v) bottom_pins.push_back(v); }
    int nc = 0;
    if (fin >> nc) {
        for (int i = 0; i < nc; i++) {
            int u, v; fin >> u >> v;
            constraints.push_back({u, v});
            constrained_partners[u].push_back(v);
            constrained_partners[v].push_back(u);
        }
    }
    
    W = (int)max(top_pins.size(), bottom_pins.size());
    top_pins.resize(W, 0); bottom_pins.resize(W, 0);
    max_net = 0;
    for (int x = 0; x < W; x++) {
        for (int n : {top_pins[x], bottom_pins[x]}) {
            if (n <= 0) continue;
            max_net = max(max_net, n);
            if (!net_left.count(n)) net_left[n] = x;
            net_left[n] = min(net_left[n], x);
            net_right[n] = max(net_right.count(n) ? net_right[n] : x, x);
        }
    }
    
    // Compute channel density
    int channel_density = 0;
    {
        vector<int> col_density(W, 0);
        for (auto& [n, l] : net_left)
            for (int x = l; x <= net_right[n]; x++)
                col_density[x]++;
        for (int x = 0; x < W; x++)
            channel_density = max(channel_density, col_density[x]);
    }
    cerr << "Channel density: " << channel_density << ", delta: " << cost_delta << endl;
    
    // Stagnation detection parameters
    int stagnation_threshold = 8000;
    double stagnation_elapsed_min = 150.0;
    
    auto start = chrono::steady_clock::now();
    auto elapsed = [&]() {
        return chrono::duration<double>(chrono::steady_clock::now() - start).count();
    };
    
    mt19937 rng(42);
    Result best; best.v_shorts = 1e9; best.h_shorts = 1e9; best.max_track = 1e9; 
    best.coupling = 1e9; best.wl = 1e9; best.vias = 0;
    
    // total_cost is now a global function
    
    auto is_better = [&](const Result& a, const Result& b) {
        int ta = a.v_shorts + a.h_shorts, tb = b.v_shorts + b.h_shorts;
        if (ta != tb) return ta < tb;
        return total_cost(a) < total_cost(b);
    };
    
    // Save diverse 0-short configs for optimization
    vector<SavedConfig> saved;
    const int MAX_SAVED = 20;
    
    // Separate pool for incrementally VCG-reduced configs
    vector<SavedConfig> saved_vcg;
    const int MAX_SAVED_VCG = 15;
    
    auto save_config = [&](const vector<SubNet>& sn, const map<int,vector<int>>& n2s, int tracks) {
        if ((int)saved.size() < MAX_SAVED || tracks < saved.back().tracks) {
            saved.push_back({sn, n2s, tracks, 0});
            sort(saved.begin(), saved.end(), [](auto& a, auto& b) { return a.tracks < b.tracks; });
            if ((int)saved.size() > MAX_SAVED) saved.resize(MAX_SAVED);
        }
    };
    
    auto save_vcg_config = [&](const vector<SubNet>& sn, const map<int,vector<int>>& n2s, int tracks) {
        int d = vcg_depth(sn, n2s);
        if ((int)saved_vcg.size() < MAX_SAVED_VCG || d < saved_vcg.back().depth) {
            saved_vcg.push_back({sn, n2s, tracks, d});
            sort(saved_vcg.begin(), saved_vcg.end(), [](auto& a, auto& b) { return a.depth < b.depth; });
            if ((int)saved_vcg.size() > MAX_SAVED_VCG) saved_vcg.resize(MAX_SAVED_VCG);
        }
    };
    
    // Pool for near-valid configs (V=1-5, H=0) with low track counts
    vector<SavedConfig> saved_nearvalid;
    const int MAX_SAVED_NV = 10;
    auto save_nearvalid = [&](const vector<SubNet>& sn, const map<int,vector<int>>& n2s, int tracks) {
        if ((int)saved_nearvalid.size() < MAX_SAVED_NV || tracks < saved_nearvalid.back().tracks) {
            saved_nearvalid.push_back({sn, n2s, tracks, 0});
            sort(saved_nearvalid.begin(), saved_nearvalid.end(), [](auto& a, auto& b) { return a.tracks < b.tracks; });
            if ((int)saved_nearvalid.size() > MAX_SAVED_NV) saved_nearvalid.resize(MAX_SAVED_NV);
        }
    };
    
    int trials = 0;
    int last_inline_trigger = -1000;
    int last_improvement_trial = 0;
    bool have_valid = false; // track if we have a V=0 config
    double time_limit = 280.0;
    int seed_phase = 0;
    
    // === Run greedy column-by-column router first (separate RNG to not affect main loop) ===
    {
        mt19937 grng(123);
        int compact_vals[] = {0, 5, 10, 20, 50};
        for (int ci : compact_vals) {
            Result r = greedy_column_route(grng, ci, false);
            if (is_better(r, best)) {
                best = r;
                cerr << "Greedy(ci=" << ci << "): V=" << r.v_shorts 
                     << " H=" << r.h_shorts << " tracks=" << r.max_track 
                     << " coupling=" << r.coupling
                     << " WL=" << r.wl << " vias=" << r.vias
                     << " cost=" << total_cost(r) << endl;
            }
        }
    }
    
    while (elapsed() < time_limit) {
        trials++;
        
        // Stagnation detection: if V=0 found and no track improvement, reseed for diversity
        if (best.v_shorts + best.h_shorts == 0 && trials - last_improvement_trial > stagnation_threshold && elapsed() > stagnation_elapsed_min) {
            cerr << "Stagnation detected at trial " << trials << " (" << elapsed() << "s), reseeding" << endl;
            last_improvement_trial = trials; // reset for next stagnation check
            seed_phase += 100;
            rng.seed(42 + seed_phase * 7919);
        }
        
        // Reseed every 10K trials for trajectory diversity
        if (trials > 1 && trials % 10000 == 0) {
            seed_phase++;
            rng.seed(42 + seed_phase * 7919);
        }
        
        vector<SubNet> sn;
        map<int,vector<int>> n2s;
        bool relax = false;
        int mode;
        
        if ((!saved.empty() || !saved_vcg.empty()) && rng() % 3 == 0) {
            // Reuse a saved config
            int coin = rng() % 4;
            if (coin == 0 && !saved.empty()) {
                // Mode 2: Re-split saved config for tighter packing
                mode = 2;
                int ci = rng() % min((int)saved.size(), 5);
                sn = saved[ci].sn;
                n2s = saved[ci].n2s;
                for (auto& s : sn) s.track = 0;
                int span = 8 + rng() % 30; // 8-37
                split_to_max_span(sn, n2s, span);
                break_cycles(sn, n2s, rng);
                relax = true;
            } else if (!saved.empty()) {
                mode = 1;
                int ci = rng() % min((int)saved.size(), 5);
                sn = saved[ci].sn;
                n2s = saved[ci].n2s;
                for (auto& s : sn) s.track = 0;
                if (rng() % 2 == 0) {
                    int span = 15 + rng() % 65; // 15-80
                    split_to_max_span(sn, n2s, span);
                }
                relax = (rng() % 2 == 0);
            } else {
                // Only vcg pool available, use it directly
                mode = 1;
                int ci = rng() % min((int)saved_vcg.size(), 5);
                sn = saved_vcg[ci].sn;
                n2s = saved_vcg[ci].n2s;
                for (auto& s : sn) s.track = 0;
                relax = (rng() % 2 == 0);
            }
        } else {
            // Fresh config
            mode = 0;
            for (auto& [n, l] : net_left) {
                int idx = (int)sn.size();
                sn.push_back({n, l, net_right[n], 0});
                n2s[n].push_back(idx);
            }
            // Diverse splitting thresholds for aggressive interval packing
            int choice = rng() % 10;
            int spans[] = {0, 10, 15, 20, 25, 30, 40, 50, 70, 100};
            if (spans[choice] > 0) {
                split_to_max_span(sn, n2s, spans[choice]);
            }
            break_cycles(sn, n2s, rng);
            relax = (rng() % 3 != 0); // 67% relax coupling for tighter packing
        }
        
        int strat = rng() % 8;
        Result r = assign_and_generate(sn, n2s, strat, rng, relax);
        
        if (is_better(r, best)) {
            if (r.v_shorts + r.h_shorts == 0 && (r.max_track < best.max_track || !have_valid)) {
                last_improvement_trial = trials;
            }
            if (r.v_shorts + r.h_shorts == 0) have_valid = true;
            best = r;
            cerr << "Trial " << trials << " @ " << elapsed() << "s: V=" << r.v_shorts 
                 << " H=" << r.h_shorts << " tracks=" << r.max_track 
                 << " coupling=" << r.coupling
                 << " WL=" << r.wl << " vias=" << r.vias
                 << " cost=" << total_cost(r) << " (m" << mode 
                 << " s" << strat << ")" << endl;
        }
        
        // Save all 0-short configs for reuse
        if (r.v_shorts + r.h_shorts == 0) {
            save_config(sn, n2s, r.max_track);
            save_vcg_config(sn, n2s, r.max_track);
        }
        
        // Save near-valid configs (V=1-5, H=0) for targeted retry
        if (r.v_shorts > 0 && r.v_shorts <= 5 && r.h_shorts == 0) {
            save_nearvalid(sn, n2s, r.max_track);
        }
        
        // Retry near-valid solutions with all strategies to find 0-short
        // V≤3: always retry when beneficial; V=4-8: only when we have 0-short and config has fewer tracks
        bool do_retry = false;
        if (r.h_shorts == 0 && r.v_shorts > 0) {
            if (r.v_shorts <= 3 && (best.v_shorts + best.h_shorts > 0 || r.max_track <= best.max_track + 5))
                do_retry = true;
            else if (r.v_shorts <= 8 && best.v_shorts + best.h_shorts == 0 && r.max_track <= best.max_track - 3)
                do_retry = true;
        }
        if (do_retry) {
            mt19937 retry_rng(trials * 6571 + strat);
            for (int rs = 0; rs < 8; rs++) {
                for (int rl = 0; rl < 2; rl++) {
                    Result rr = assign_and_generate(sn, n2s, rs, retry_rng, rl == 0);
                    if (is_better(rr, best)) {
                        if (rr.v_shorts + rr.h_shorts == 0 && 
                            (rr.max_track < best.max_track || best.v_shorts + best.h_shorts > 0))
                            last_improvement_trial = trials;
                        best = rr;
                        cerr << "Retry(" << trials << " s" << rs << " r" << rl
                             << "): V=" << rr.v_shorts << " tracks=" << rr.max_track
                             << " cost=" << total_cost(rr) << endl;
                    }
                    if (rr.v_shorts + rr.h_shorts == 0) {
                        save_config(sn, n2s, rr.max_track);
                        save_vcg_config(sn, n2s, rr.max_track);
                    }
                }
            }
        }
        
        // Chained inline perturbation when main trial itself finds V=0
        if (r.v_shorts + r.h_shorts == 0 && best.v_shorts + best.h_shorts == 0 && 
            (r.max_track == best.max_track || 
             (r.max_track == best.max_track + 1 && trials - last_inline_trigger > 1000))) {
            last_inline_trigger = trials;
            mt19937 irng(trials * 777 + r.max_track * 13 + strat);
            auto chain_sn = sn;
            auto chain_n2s = n2s;
            int chain_tracks = r.max_track;
            for (int iq = 0; iq < 15; iq++) {
                auto psn = chain_sn;
                auto pn2s = chain_n2s;
                for (auto& s : psn) s.track = 0;
                int op = irng() % 3; // 0=merge, 1=merge+split, 2=re-split
                if (op <= 1) {
                    int nm = 1 + irng() % 3;
                    for (int mg = 0; mg < nm; mg++) {
                        vector<int> mn2;
                        for (auto& [net, idxs] : pn2s)
                            if ((int)idxs.size() >= 2) mn2.push_back(net);
                        if (mn2.empty()) break;
                        int net = mn2[irng() % mn2.size()];
                        auto& idxs = pn2s[net];
                        sort(idxs.begin(), idxs.end(), [&](int a, int b) { return psn[a].left < psn[b].left; });
                        int pi = irng() % ((int)idxs.size() - 1);
                        int li = idxs[pi], ri2 = idxs[pi + 1];
                        psn[li].right = max(psn[li].right, psn[ri2].right);
                        psn[li].left = min(psn[li].left, psn[ri2].left);
                        psn[ri2].left = psn[ri2].right = psn[li].left;
                        idxs.erase(idxs.begin() + pi + 1);
                    }
                    if (op == 1 || irng() % 2 == 0) {
                        vector<int> wide;
                        for (int i = 0; i < (int)psn.size(); i++)
                            if (psn[i].right - psn[i].left >= 10) wide.push_back(i);
                        if (!wide.empty()) {
                            int wi = wide[irng() % wide.size()];
                            int mid = psn[wi].left + 1 + irng() % (psn[wi].right - psn[wi].left);
                            int orig = psn[wi].orig_net;
                            SubNet rp = {orig, mid, psn[wi].right, 0};
                            psn[wi].right = mid - 1;
                            int ni = (int)psn.size();
                            psn.push_back(rp);
                            pn2s[orig].push_back(ni);
                        }
                    }
                } else {
                    int nresplit = 1 + irng() % 2;
                    for (int rs2 = 0; rs2 < nresplit; rs2++) {
                        vector<int> mn2;
                        for (auto& [net, idxs] : pn2s)
                            if ((int)idxs.size() >= 2) mn2.push_back(net);
                        if (mn2.empty()) break;
                        int net = mn2[irng() % mn2.size()];
                        auto& idxs = pn2s[net];
                        sort(idxs.begin(), idxs.end(), [&](int a, int b) { return psn[a].left < psn[b].left; });
                        int pi = irng() % ((int)idxs.size() - 1);
                        int li = idxs[pi], ri2 = idxs[pi + 1];
                        int merged_l = min(psn[li].left, psn[ri2].left);
                        int merged_r = max(psn[li].right, psn[ri2].right);
                        if (merged_r - merged_l >= 2) {
                            int new_split = merged_l + 1 + irng() % (merged_r - merged_l);
                            psn[li].left = merged_l;
                            psn[li].right = new_split - 1;
                            psn[ri2].left = new_split;
                            psn[ri2].right = merged_r;
                        }
                    }
                }
                break_cycles(psn, pn2s, irng);
                for (int ps = 0; ps < 8; ps++) {
                    Result pr = assign_and_generate(psn, pn2s, ps, irng, irng() % 2 == 0);
                    if (is_better(pr, best)) {
                        if (pr.v_shorts + pr.h_shorts == 0 && pr.max_track < best.max_track)
                            last_improvement_trial = trials;
                        best = pr;
                        cerr << "InlinePerturb(" << trials << " q" << iq << " s" << ps
                             << "): tracks=" << pr.max_track << " V=" << pr.v_shorts
                             << " cost=" << total_cost(pr) << endl;
                    }
                    if (pr.v_shorts + pr.h_shorts == 0) {
                        save_config(psn, pn2s, pr.max_track);
                        if (pr.max_track < chain_tracks) {
                            chain_sn = psn;
                            chain_n2s = pn2s;
                            chain_tracks = pr.max_track;
                        }
                    }
                }
            }
        }
        
        // Focused improvement: every 10K trials
        if (trials % 10000 == 0) {
            cerr << "FocusStart @ " << elapsed() << "s" << endl;
            mt19937 frng(trials + 9973);
            double focus_deadline = min(elapsed() + 8.0, time_limit - 5.0);
            int focus_best_tracks = 9999, focus_best_v = 9999;
            
            // Phase 1: Fresh unsplit configs with various spans
            for (int fspan = 8; fspan <= 60 && elapsed() < focus_deadline; fspan += 3) {
                vector<SubNet> fsn;
                map<int,vector<int>> fn2s;
                for (auto& [n, l] : net_left) {
                    int idx = (int)fsn.size();
                    fsn.push_back({n, l, net_right[n], 0});
                    fn2s[n].push_back(idx);
                }
                split_to_max_span(fsn, fn2s, fspan);
                break_cycles(fsn, fn2s, frng);
                reduce_vcg_depth(fsn, fn2s, channel_density, frng);
                
                for (int fs = 0; fs < 8 && elapsed() < focus_deadline; fs++) {
                    for (int rl = 0; rl < 2; rl++) {
                        Result fr = assign_and_generate(fsn, fn2s, fs, frng, rl == 0);
                        if (fr.v_shorts + fr.h_shorts < focus_best_v) {
                            focus_best_v = fr.v_shorts + fr.h_shorts;
                            focus_best_tracks = fr.max_track;
                        } else if (fr.v_shorts + fr.h_shorts == focus_best_v && fr.max_track < focus_best_tracks) {
                            focus_best_tracks = fr.max_track;
                        }
                        if (is_better(fr, best)) {
                            best = fr;
                            cerr << "Focus(sp=" << fspan << " s" << fs << " r" << rl
                                 << "): tracks=" << fr.max_track << " V=" << fr.v_shorts
                                 << " cost=" << total_cost(fr) << endl;
                        }
                        if (fr.v_shorts + fr.h_shorts == 0) {
                            save_config(fsn, fn2s, fr.max_track);
                            save_vcg_config(fsn, fn2s, fr.max_track);
                        }
                        if (fr.v_shorts > 0 && fr.v_shorts <= 5 && fr.h_shorts == 0)
                            save_nearvalid(fsn, fn2s, fr.max_track);
                        // Retry near-valid with higher threshold in focused phase
                        if (fr.v_shorts > 0 && fr.v_shorts <= 5 && fr.h_shorts == 0) {
                            for (int rs = 0; rs < 8; rs++) {
                                Result rr = assign_and_generate(fsn, fn2s, rs, frng, !rl);
                                if (is_better(rr, best)) {
                                    best = rr;
                                    cerr << "FocusRetry(sp=" << fspan << " s" << rs
                                         << "): V=" << rr.v_shorts << " tracks=" << rr.max_track
                                         << " cost=" << total_cost(rr) << endl;
                                }
                                if (rr.v_shorts + rr.h_shorts == 0) {
                                    save_config(fsn, fn2s, rr.max_track);
                                    save_vcg_config(fsn, fn2s, rr.max_track);
                                }
                            }
                        }
                    }
                }
            }
            
            // Phase 2: Saved configs with all strategies + VCG-reduced variants
            for (int fi = 0; fi < min((int)saved.size(), 3) && elapsed() < focus_deadline; fi++) {
                for (int fs = 0; fs < 8; fs++) {
                    auto fsn = saved[fi].sn;
                    auto fn2s = saved[fi].n2s;
                    for (auto& s : fsn) s.track = 0;
                    Result fr = assign_and_generate(fsn, fn2s, fs, frng, true);
                    if (is_better(fr, best)) {
                        best = fr;
                        cerr << "FocusSaved(" << fi << " s" << fs
                             << "): tracks=" << fr.max_track << " cost=" << total_cost(fr) << endl;
                    }
                    if (fr.v_shorts + fr.h_shorts == 0) {
                        save_config(fsn, fn2s, fr.max_track);
                        save_vcg_config(fsn, fn2s, fr.max_track);
                    }
                }
                // Try VCG-reduced variant
                {
                    auto fsn = saved[fi].sn;
                    auto fn2s = saved[fi].n2s;
                    for (auto& s : fsn) s.track = 0;
                    reduce_vcg_depth(fsn, fn2s, channel_density, frng);
                    for (int fs = 0; fs < 8 && elapsed() < focus_deadline; fs++) {
                        Result fr = assign_and_generate(fsn, fn2s, fs, frng, true);
                        if (is_better(fr, best)) {
                            best = fr;
                            cerr << "FocusVCG(" << fi << " s" << fs
                                 << "): tracks=" << fr.max_track << " cost=" << total_cost(fr) << endl;
                        }
                        if (fr.v_shorts + fr.h_shorts == 0) {
                            save_config(fsn, fn2s, fr.max_track);
                            save_vcg_config(fsn, fn2s, fr.max_track);
                        }
                    }
                }
            }
            
            // Phase 3: Iterative chained perturbation on best saved configs
            // Each successful perturbation becomes the new base for further perturbation
            for (int fi = 0; fi < min((int)saved.size(), 5) && elapsed() < focus_deadline; fi++) {
                auto chain_sn = saved[fi].sn;
                auto chain_n2s = saved[fi].n2s;
                int chain_best_tracks = saved[fi].tracks;
                
                for (int perturb = 0; perturb < 30 && elapsed() < focus_deadline; perturb++) {
                    auto fsn = chain_sn;
                    auto fn2s = chain_n2s;
                    for (auto& s : fsn) s.track = 0;
                    
                    int op = frng() % 4; // 0=merge, 1=merge+split, 2=re-split, 3=full restructure
                    if (op <= 1) {
                        // Multi-merge: do 1-3 random merges per perturbation
                        int n_merges = 1 + frng() % 3;
                        for (int mg = 0; mg < n_merges; mg++) {
                            vector<int> multi_nets;
                            for (auto& [net, indices] : fn2s)
                                if ((int)indices.size() >= 2) multi_nets.push_back(net);
                            if (multi_nets.empty()) break;
                            int net = multi_nets[frng() % multi_nets.size()];
                            auto& idxs = fn2s[net];
                            sort(idxs.begin(), idxs.end(), [&](int a, int b) {
                                return fsn[a].left < fsn[b].left;
                            });
                            int pi = frng() % ((int)idxs.size() - 1);
                            int li = idxs[pi], ri = idxs[pi + 1];
                            fsn[li].right = max(fsn[li].right, fsn[ri].right);
                            fsn[li].left = min(fsn[li].left, fsn[ri].left);
                            fsn[ri].left = fsn[ri].right = fsn[li].left;
                            idxs.erase(idxs.begin() + pi + 1);
                        }
                        // Optionally split a random wide subnet
                        if (op == 1 || frng() % 2 == 0) {
                            vector<int> wide;
                            for (int i = 0; i < (int)fsn.size(); i++)
                                if (fsn[i].right - fsn[i].left >= 10) wide.push_back(i);
                            if (!wide.empty()) {
                                int wi = wide[frng() % wide.size()];
                                int mid = fsn[wi].left + 1 + frng() % (fsn[wi].right - fsn[wi].left);
                                int orig = fsn[wi].orig_net;
                                SubNet rp = {orig, mid, fsn[wi].right, 0};
                                fsn[wi].right = mid - 1;
                                int ni = (int)fsn.size();
                                fsn.push_back(rp);
                                fn2s[orig].push_back(ni);
                            }
                        }
                    } else if (op == 2) {
                        // Re-split: merge adjacent pair then split at different column
                        int nresplit = 1 + frng() % 2;
                        for (int rs = 0; rs < nresplit; rs++) {
                            vector<int> mn2;
                            for (auto& [net, idxs] : fn2s)
                                if ((int)idxs.size() >= 2) mn2.push_back(net);
                            if (mn2.empty()) break;
                            int net = mn2[frng() % mn2.size()];
                            auto& idxs = fn2s[net];
                            sort(idxs.begin(), idxs.end(), [&](int a, int b) { return fsn[a].left < fsn[b].left; });
                            int pi = frng() % ((int)idxs.size() - 1);
                            int li = idxs[pi], ri = idxs[pi + 1];
                            int merged_l = min(fsn[li].left, fsn[ri].left);
                            int merged_r = max(fsn[li].right, fsn[ri].right);
                            if (merged_r - merged_l >= 2) {
                                int new_split = merged_l + 1 + frng() % (merged_r - merged_l);
                                fsn[li].left = merged_l;
                                fsn[li].right = new_split - 1;
                                fsn[ri].left = new_split;
                                fsn[ri].right = merged_r;
                            }
                        }
                    } else {
                        // Full-net restructure: merge all subnets of 1-2 nets, then re-split
                        int n_restructure = 1 + frng() % 2;
                        for (int nr = 0; nr < n_restructure; nr++) {
                            vector<int> mn2;
                            for (auto& [net, idxs] : fn2s)
                                if ((int)idxs.size() >= 2) mn2.push_back(net);
                            if (mn2.empty()) break;
                            int net = mn2[frng() % mn2.size()];
                            auto& idxs = fn2s[net];
                            int merged_l = fsn[idxs[0]].left, merged_r = fsn[idxs[0]].right;
                            for (int k = 1; k < (int)idxs.size(); k++) {
                                merged_l = min(merged_l, fsn[idxs[k]].left);
                                merged_r = max(merged_r, fsn[idxs[k]].right);
                                fsn[idxs[k]].left = fsn[idxs[k]].right = merged_l;
                            }
                            fsn[idxs[0]].left = merged_l;
                            fsn[idxs[0]].right = merged_r;
                            int kept = idxs[0];
                            int old_count = (int)idxs.size();
                            idxs = {kept};
                            int new_count = max(2, old_count - (int)(frng() % 2));
                            int span = merged_r - merged_l;
                            if (span >= new_count) {
                                vector<int> cuts;
                                for (int c = merged_l + 1; c <= merged_r; c++) cuts.push_back(c);
                                for (int c = 0; c < new_count - 1 && !cuts.empty(); c++) {
                                    int ci2 = frng() % (int)cuts.size();
                                    int cut = cuts[ci2];
                                    cuts.erase(cuts.begin() + ci2);
                                    SubNet ns = {net, cut, fsn[kept].right, 0};
                                    fsn[kept].right = cut - 1;
                                    int ni2 = (int)fsn.size();
                                    fsn.push_back(ns);
                                    idxs.push_back(ni2);
                                    kept = ni2;
                                }
                            }
                        }
                    }
                    
                    break_cycles(fsn, fn2s, frng);
                    
                    for (int fs = 0; fs < 8 && elapsed() < focus_deadline; fs++) {
                        Result fr = assign_and_generate(fsn, fn2s, fs, frng, frng() % 2 == 0);
                        if (is_better(fr, best)) {
                            best = fr;
                            cerr << "FocusPerturb(" << fi << " p" << perturb << " s" << fs
                                 << "): tracks=" << fr.max_track << " V=" << fr.v_shorts
                                 << " cost=" << total_cost(fr) << endl;
                        }
                        if (fr.v_shorts + fr.h_shorts == 0) {
                            save_config(fsn, fn2s, fr.max_track);
                            save_vcg_config(fsn, fn2s, fr.max_track);
                            // Chain: if better tracks, use as new base
                            if (fr.max_track < chain_best_tracks) {
                                chain_sn = fsn;
                                chain_n2s = fn2s;
                                chain_best_tracks = fr.max_track;
                            }
                        }
                    }
                }
            }
            
            cerr << "FocusSummary: best_v=" << focus_best_v
                 << " best_tracks=" << focus_best_tracks << endl;
            
            // Phase 4: Retry near-valid configs (V=1-5) to find 0-short
            for (int fi = 0; fi < (int)saved_nearvalid.size() && elapsed() < focus_deadline; fi++) {
                for (int fs = 0; fs < 8 && elapsed() < focus_deadline; fs++) {
                    for (int rl = 0; rl < 2 && elapsed() < focus_deadline; rl++) {
                        Result fr = assign_and_generate(saved_nearvalid[fi].sn, saved_nearvalid[fi].n2s, fs, frng, rl == 0);
                        if (is_better(fr, best)) {
                            best = fr;
                            cerr << "FocusNV(" << fi << " s" << fs << " r" << rl
                                 << "): tracks=" << fr.max_track << " V=" << fr.v_shorts
                                 << " cost=" << total_cost(fr) << endl;
                        }
                        if (fr.v_shorts + fr.h_shorts == 0) {
                            save_config(saved_nearvalid[fi].sn, saved_nearvalid[fi].n2s, fr.max_track);
                        }
                    }
                }
                // Also try with VCG depth reduction
                if (elapsed() < focus_deadline) {
                    auto fsn = saved_nearvalid[fi].sn;
                    auto fn2s = saved_nearvalid[fi].n2s;
                    for (auto& s : fsn) s.track = 0;
                    reduce_vcg_depth(fsn, fn2s, channel_density, frng);
                    for (int fs = 0; fs < 8 && elapsed() < focus_deadline; fs++) {
                        Result fr = assign_and_generate(fsn, fn2s, fs, frng, true);
                        if (is_better(fr, best)) {
                            best = fr;
                            cerr << "FocusNV_VCG(" << fi << " s" << fs
                                 << "): tracks=" << fr.max_track << " V=" << fr.v_shorts
                                 << " cost=" << total_cost(fr) << endl;
                        }
                        if (fr.v_shorts + fr.h_shorts == 0)
                            save_config(fsn, fn2s, fr.max_track);
                    }
                }
            }
        }
    }
    
    // Post-loop intensive optimization: use remaining time for deep search
    {
        double post_limit = 290.0; // Reserve time for CSP post-processing
        mt19937 prng(best.max_track * 31337 + 1);
        int post_trials = 0;
        // Try fresh configs with systematic spans
        for (int fspan = 5; fspan <= 80 && elapsed() < post_limit; fspan += 2) {
            vector<SubNet> fsn;
            map<int,vector<int>> fn2s;
            for (auto& [n, l] : net_left) {
                int idx = (int)fsn.size();
                fsn.push_back({n, l, net_right[n], 0});
                fn2s[n].push_back(idx);
            }
            split_to_max_span(fsn, fn2s, fspan);
            break_cycles(fsn, fn2s, prng);
            reduce_vcg_depth(fsn, fn2s, channel_density, prng);
            for (int fs = 0; fs < 8 && elapsed() < post_limit; fs++) {
                for (int rl = 0; rl < 2 && elapsed() < post_limit; rl++) {
                    Result fr = assign_and_generate(fsn, fn2s, fs, prng, rl == 0);
                    post_trials++;
                    if (is_better(fr, best)) {
                        best = fr;
                        cerr << "Post(sp=" << fspan << " s=" << fs << " r=" << rl
                             << "): tracks=" << fr.max_track << " V=" << fr.v_shorts
                             << " cost=" << total_cost(fr) << endl;
                    }
                    if (fr.v_shorts + fr.h_shorts == 0)
                        save_config(fsn, fn2s, fr.max_track);
                    // Retry near-valid
                    if (fr.v_shorts > 0 && fr.v_shorts <= 5 && fr.h_shorts == 0 &&
                        fr.max_track <= best.max_track + 3) {
                        for (int rs = 0; rs < 8 && elapsed() < post_limit; rs++) {
                            Result rr = assign_and_generate(fsn, fn2s, rs, prng, !rl);
                            post_trials++;
                            if (is_better(rr, best)) {
                                best = rr;
                                cerr << "PostRetry(sp=" << fspan << " s" << rs
                                     << "): V=" << rr.v_shorts << " tracks=" << rr.max_track
                                     << " cost=" << total_cost(rr) << endl;
                            }
                            if (rr.v_shorts + rr.h_shorts == 0)
                                save_config(fsn, fn2s, rr.max_track);
                        }
                    }
                }
            }
        }
        if (post_trials > 0)
            cerr << "Post-loop: " << post_trials << " extra trials" << endl;
        
        // Deep saved-config reprocessing: re-run saved 0-short configs with all strategies
        int deep_trials = 0;
        for (int ci = 0; ci < (int)saved.size() && elapsed() < post_limit; ci++) {
            for (int fs = 0; fs < 8 && elapsed() < post_limit; fs++) {
                for (int rl = 0; rl < 2 && elapsed() < post_limit; rl++) {
                    Result fr = assign_and_generate(saved[ci].sn, saved[ci].n2s, fs, prng, rl == 0);
                    deep_trials++;
                    if (is_better(fr, best)) {
                        best = fr;
                        cerr << "DeepSaved(c" << ci << " s" << fs << " r" << rl
                             << "): tracks=" << fr.max_track << " V=" << fr.v_shorts
                             << " cost=" << total_cost(fr) << endl;
                    }
                    if (fr.v_shorts + fr.h_shorts == 0)
                        save_config(saved[ci].sn, saved[ci].n2s, fr.max_track);
                }
            }
        }
        // Chained perturbation on each saved config - use remaining time
        int num_deep_configs = min((int)saved.size(), 5);
        for (int ci = 0; ci < num_deep_configs && elapsed() < post_limit; ci++) {
            auto chain_sn = saved[ci].sn;
            auto chain_n2s = saved[ci].n2s;
            int chain_best = saved[ci].tracks;
            // Time-based: each config gets proportional share of remaining time
            double config_deadline = elapsed() + (post_limit - elapsed()) / (num_deep_configs - ci);
            for (int perturb = 0; elapsed() < config_deadline; perturb++) {
                auto fsn = chain_sn;
                auto fn2s = chain_n2s;
                for (auto& s : fsn) s.track = 0;
                int op = (perturb % 4 == 3) ? 3 : (prng() % 3); // every 4th iteration: full restructure
                if (op <= 1) {
                    // Multi-merge: 1-3 random merges per perturbation
                    int n_merges = 1 + prng() % 3;
                    for (int mg = 0; mg < n_merges; mg++) {
                        vector<int> multi_nets;
                        for (auto& [net, indices] : fn2s)
                            if (indices.size() >= 2) multi_nets.push_back(net);
                        if (multi_nets.empty()) break;
                        int mn = multi_nets[prng() % multi_nets.size()];
                        auto& idx = fn2s[mn];
                        sort(idx.begin(), idx.end(), [&](int a, int b) {
                            return fsn[a].left < fsn[b].left;
                        });
                        int mi = prng() % (idx.size() - 1);
                        int a2 = idx[mi], b2 = idx[mi + 1];
                        fsn[a2].right = max(fsn[a2].right, fsn[b2].right);
                        fsn[a2].left = min(fsn[a2].left, fsn[b2].left);
                        fsn[b2].left = fsn[b2].right = fsn[a2].left;
                        idx.erase(idx.begin() + mi + 1);
                    }
                    // Random split a wide subnet for diversity
                    if (op == 1 || prng() % 2 == 0) {
                        vector<int> wide;
                        for (int i = 0; i < (int)fsn.size(); i++)
                            if (fsn[i].right - fsn[i].left >= 10) wide.push_back(i);
                        if (!wide.empty()) {
                            int wi = wide[prng() % wide.size()];
                            int mid = fsn[wi].left + 1 + prng() % (fsn[wi].right - fsn[wi].left);
                            int orig = fsn[wi].orig_net;
                            SubNet rp = {orig, mid, fsn[wi].right, 0};
                            fsn[wi].right = mid - 1;
                            int ni = (int)fsn.size();
                            fsn.push_back(rp);
                            fn2s[orig].push_back(ni);
                        }
                    }
                } else if (op == 2) {
                    // Re-split: merge adjacent pair then split at different column
                    int nresplit = 1 + prng() % 2;
                    for (int rs = 0; rs < nresplit; rs++) {
                        vector<int> mn2;
                        for (auto& [net, idxs] : fn2s)
                            if (idxs.size() >= 2) mn2.push_back(net);
                        if (mn2.empty()) break;
                        int net = mn2[prng() % mn2.size()];
                        auto& idxs = fn2s[net];
                        sort(idxs.begin(), idxs.end(), [&](int a, int b) { return fsn[a].left < fsn[b].left; });
                        int pi = prng() % ((int)idxs.size() - 1);
                        int li = idxs[pi], ri = idxs[pi + 1];
                        int merged_l = min(fsn[li].left, fsn[ri].left);
                        int merged_r = max(fsn[li].right, fsn[ri].right);
                        if (merged_r - merged_l >= 2) {
                            int new_split = merged_l + 1 + prng() % (merged_r - merged_l);
                            fsn[li].left = merged_l;
                            fsn[li].right = new_split - 1;
                            fsn[ri].left = new_split;
                            fsn[ri].right = merged_r;
                        }
                    }
                } else {
                    // Full-net restructure
                    int n_restructure = 1 + prng() % 2;
                    for (int nr = 0; nr < n_restructure; nr++) {
                        vector<int> mn2;
                        for (auto& [net, idxs] : fn2s)
                            if (idxs.size() >= 2) mn2.push_back(net);
                        if (mn2.empty()) break;
                        int net = mn2[prng() % mn2.size()];
                        auto& idxs = fn2s[net];
                        int merged_l = fsn[idxs[0]].left, merged_r = fsn[idxs[0]].right;
                        for (int k = 1; k < (int)idxs.size(); k++) {
                            merged_l = min(merged_l, fsn[idxs[k]].left);
                            merged_r = max(merged_r, fsn[idxs[k]].right);
                            fsn[idxs[k]].left = fsn[idxs[k]].right = merged_l;
                        }
                        fsn[idxs[0]].left = merged_l;
                        fsn[idxs[0]].right = merged_r;
                        int kept = idxs[0];
                        int old_count = (int)idxs.size();
                        idxs = {kept};
                        int new_count = max(2, old_count - (int)(prng() % 2));
                        int span = merged_r - merged_l;
                        if (span >= new_count) {
                            vector<int> cuts;
                            for (int c = merged_l + 1; c <= merged_r; c++) cuts.push_back(c);
                            for (int c = 0; c < new_count - 1 && !cuts.empty(); c++) {
                                int ci2 = prng() % (int)cuts.size();
                                int cut = cuts[ci2];
                                cuts.erase(cuts.begin() + ci2);
                                SubNet ns = {net, cut, fsn[kept].right, 0};
                                fsn[kept].right = cut - 1;
                                int ni2 = (int)fsn.size();
                                fsn.push_back(ns);
                                idxs.push_back(ni2);
                                kept = ni2;
                            }
                        }
                    }
                }
                break_cycles(fsn, fn2s, prng);
                for (int fs = 0; fs < 8 && elapsed() < post_limit; fs++) {
                    Result fr = assign_and_generate(fsn, fn2s, fs, prng, prng() % 2 == 0);
                    deep_trials++;
                    if (is_better(fr, best)) {
                        best = fr;
                        cerr << "DeepPerturb(c" << ci << " p" << perturb << " s" << fs
                             << "): tracks=" << fr.max_track << " V=" << fr.v_shorts
                             << " cost=" << total_cost(fr) << endl;
                    }
                    if (fr.v_shorts + fr.h_shorts == 0) {
                        save_config(fsn, fn2s, fr.max_track);
                        if (fr.max_track < chain_best) {
                            chain_sn = fsn;
                            chain_n2s = fn2s;
                            chain_best = fr.max_track;
                        }
                    }
                }
            }
        }
        // VCG reduction + perturbation on best saved configs
        for (int ci = 0; ci < min((int)saved.size(), 3) && elapsed() < post_limit; ci++) {
            for (int vi = 0; vi < 10 && elapsed() < post_limit; vi++) {
                auto fsn = saved[ci].sn;
                auto fn2s = saved[ci].n2s;
                for (auto& s : fsn) s.track = 0;
                // First apply VCG reduction, then a random perturbation
                reduce_vcg_depth(fsn, fn2s, channel_density, prng);
                if (vi > 0) { // Also perturb after VCG reduction for diversity
                    int op = prng() % 3;
                    if (op == 0) { // merge
                        vector<int> mn2;
                        for (auto& [net, idxs] : fn2s)
                            if ((int)idxs.size() >= 2) mn2.push_back(net);
                        if (!mn2.empty()) {
                            int net = mn2[prng() % mn2.size()];
                            auto& idxs = fn2s[net];
                            sort(idxs.begin(), idxs.end(), [&](int a, int b) { return fsn[a].left < fsn[b].left; });
                            int pi = prng() % ((int)idxs.size() - 1);
                            int li = idxs[pi], ri = idxs[pi + 1];
                            fsn[li].right = max(fsn[li].right, fsn[ri].right);
                            fsn[li].left = min(fsn[li].left, fsn[ri].left);
                            fsn[ri].left = fsn[ri].right = fsn[li].left;
                            idxs.erase(idxs.begin() + pi + 1);
                        }
                    }
                    break_cycles(fsn, fn2s, prng);
                }
                for (int fs = 0; fs < 8 && elapsed() < post_limit; fs++) {
                    Result fr = assign_and_generate(fsn, fn2s, fs, prng, prng() % 2 == 0);
                    deep_trials++;
                    if (is_better(fr, best)) {
                        best = fr;
                        cerr << "DeepVCG(c" << ci << " v" << vi << " s" << fs
                             << "): tracks=" << fr.max_track << " V=" << fr.v_shorts
                             << " cost=" << total_cost(fr) << endl;
                    }
                    if (fr.v_shorts + fr.h_shorts == 0)
                        save_config(fsn, fn2s, fr.max_track);
                }
            }
        }
        // Deep retry on near-valid configs with VCG reduction
        for (int ci = 0; ci < (int)saved_nearvalid.size() && elapsed() < post_limit; ci++) {
            // Direct retry
            for (int fs = 0; fs < 8 && elapsed() < post_limit; fs++) {
                for (int rl = 0; rl < 2 && elapsed() < post_limit; rl++) {
                    Result fr = assign_and_generate(saved_nearvalid[ci].sn, saved_nearvalid[ci].n2s, fs, prng, rl == 0);
                    deep_trials++;
                    if (is_better(fr, best)) {
                        best = fr;
                        cerr << "DeepNV(c" << ci << " s" << fs << " r" << rl
                             << "): tracks=" << fr.max_track << " V=" << fr.v_shorts
                             << " cost=" << total_cost(fr) << endl;
                    }
                    if (fr.v_shorts + fr.h_shorts == 0)
                        save_config(saved_nearvalid[ci].sn, saved_nearvalid[ci].n2s, fr.max_track);
                }
            }
            // VCG-reduced retry
            auto fsn = saved_nearvalid[ci].sn;
            auto fn2s = saved_nearvalid[ci].n2s;
            for (auto& s : fsn) s.track = 0;
            reduce_vcg_depth(fsn, fn2s, channel_density, prng);
            for (int fs = 0; fs < 8 && elapsed() < post_limit; fs++) {
                Result fr = assign_and_generate(fsn, fn2s, fs, prng, true);
                deep_trials++;
                if (is_better(fr, best)) {
                    best = fr;
                    cerr << "DeepNV_VCG(c" << ci << " s" << fs
                         << "): tracks=" << fr.max_track << " V=" << fr.v_shorts
                         << " cost=" << total_cost(fr) << endl;
                }
                if (fr.v_shorts + fr.h_shorts == 0)
                    save_config(fsn, fn2s, fr.max_track);
            }
        }
        if (deep_trials > 0)
            cerr << "DeepSaved: " << deep_trials << " trials" << endl;
    }
    
    cerr << "Total trials: " << trials << ", best: V=" << best.v_shorts 
         << " H=" << best.h_shorts << " tracks=" << best.max_track
         << " coupling=" << best.coupling
         << " WL=" << best.wl << " vias=" << best.vias
         << " cost=" << total_cost(best) << endl;
    
    // CSP-based track reduction (isolated in separate function)
    csp_post_process(best, saved, start);
    
    cerr << "Final: V=" << best.v_shorts << " H=" << best.h_shorts 
         << " tracks=" << best.max_track << " cost=" << total_cost(best) << endl;
    
    for (int n = 1; n <= max_net; n++) {
        vector<HSeg> nh; vector<VSeg> nv;
        for (auto& s : best.h_segs) if (s.net == n) nh.push_back(s);
        for (auto& s : best.v_segs) if (s.net == n) nv.push_back(s);
        if (nh.empty() && nv.empty()) continue;
        fout << ".begin " << n << "\n";
        for (auto& s : nh) fout << ".H " << s.x1 << " " << s.y << " " << s.x2 << "\n";
        for (auto& s : nv) fout << ".V " << s.x << " " << s.y1 << " " << s.y2 << "\n";
        fout << ".end\n";
    }
    return 0;
}
