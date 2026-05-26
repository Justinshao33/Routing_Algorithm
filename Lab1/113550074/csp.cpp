#include "csp.h"
#include <iostream>
#include <algorithm>
#include <queue>
#include <functional>
#include <set>

using namespace std;

__attribute__((noinline))
void csp_post_process(Result& best, vector<SavedConfig>& saved, 
                      chrono::steady_clock::time_point start) {
    auto elapsed = [&]() {
        return chrono::duration<double>(chrono::steady_clock::now() - start).count();
    };
    if (best.v_shorts + best.h_shorts != 0 || elapsed() >= 295.0) return;
    int target_H = best.max_track - 1;
    
    struct CspConfig {
        int ci, vr_seed;
        vector<SubNet> sn;
        map<int,vector<int>> n2s;
        vector<vector<int>> vcg, rev, overlap, coup_overlap;
        vector<int> lb, ub;
        int NN;
        int best_shorts;
        vector<SubNet> best_sn;
    };
    
    auto build_config = [&](int ci, int vr_seed, CspConfig& out) -> bool {
        auto test_sn = saved[ci].sn;
        auto test_n2s = saved[ci].n2s;
        mt19937 vrng(ci * 7919 + vr_seed * 31337 + 42);
        reduce_vcg_depth(test_sn, test_n2s, target_H, vrng);
        
        auto vcg = build_vcg(test_sn, test_n2s);
        int NN = (int)test_sn.size();
        vector<vector<int>> rev(NN);
        for (int u = 0; u < NN; u++)
            for (int v : vcg[u]) rev[v].push_back(u);
        
        vector<int> lb(NN, 1), ub(NN, target_H);
        {
            vector<int> od(NN);
            for (int u = 0; u < NN; u++) od[u] = (int)vcg[u].size();
            queue<int> q;
            for (int i = 0; i < NN; i++) if (od[i] == 0) q.push(i);
            vector<int> topo;
            while (!q.empty()) {
                int u = q.front(); q.pop();
                topo.push_back(u);
                for (int p : rev[u]) if (--od[p] == 0) q.push(p);
            }
            for (int u : topo)
                for (int p : rev[u]) lb[p] = max(lb[p], lb[u] + 1);
            reverse(topo.begin(), topo.end());
            for (int u : topo)
                for (int c : vcg[u]) ub[c] = min(ub[c], ub[u] - 1);
        }
        
        int depth = 0;
        for (int i = 0; i < NN; i++) depth = max(depth, lb[i]);
        if (depth > target_H) return false;
        for (int i = 0; i < NN; i++)
            if (lb[i] > ub[i]) return false;
        
        vector<vector<int>> overlap(NN);
        for (int i = 0; i < NN; i++)
            for (int j = i+1; j < NN; j++)
                if (test_sn[i].left <= test_sn[j].right && test_sn[j].left <= test_sn[i].right) {
                    overlap[i].push_back(j);
                    overlap[j].push_back(i);
                }
        
        // Coupling overlap: constrained net pairs with overlapping ranges must be >=2 tracks apart
        vector<vector<int>> coup_overlap(NN);
        for (int i = 0; i < NN; i++) {
            auto cit = constrained_partners.find(test_sn[i].orig_net);
            if (cit == constrained_partners.end()) continue;
            for (int j = i+1; j < NN; j++) {
                if (test_sn[i].orig_net == test_sn[j].orig_net) continue;
                bool is_partner = false;
                for (int p : cit->second)
                    if (p == test_sn[j].orig_net) { is_partner = true; break; }
                if (!is_partner) continue;
                if (test_sn[i].left <= test_sn[j].right && test_sn[j].left <= test_sn[i].right) {
                    coup_overlap[i].push_back(j);
                    coup_overlap[j].push_back(i);
                }
            }
        }
        
        out.ci = ci; out.vr_seed = vr_seed;
        out.sn = test_sn; out.n2s = test_n2s;
        out.vcg = vcg; out.rev = rev; out.overlap = overlap;
        out.coup_overlap = coup_overlap;
        out.lb = lb; out.ub = ub; out.NN = NN;
        out.best_shorts = 1000000;
        
        cerr << "CspCfg[" << ci << "/" << vr_seed << "]: depth=" << depth 
             << " subnets=" << NN << endl;
        return true;
    };
    
    // Build one config per saved config (single VCG seed)
    vector<CspConfig> configs;
    for (int ci = 0; ci < min((int)saved.size(), 5); ci++) {
        if (saved[ci].tracks > best.max_track) continue;
        CspConfig tmp;
        if (build_config(ci, 0, tmp)) configs.push_back(tmp);
    }
    if (configs.empty()) return;
    
    // CSP solver helper
    auto try_csp = [&](CspConfig& cfg, int seed, double timeout_s, long long max_nodes) -> bool {
        vector<vector<bool>> domain(cfg.NN, vector<bool>(target_H + 1, false));
        for (int i = 0; i < cfg.NN; i++)
            for (int t = cfg.lb[i]; t <= cfg.ub[i]; t++)
                domain[i][t] = true;
        
        vector<int> track(cfg.NN, 0);
        long long nodes = 0;
        auto csp_start = chrono::steady_clock::now();
        mt19937 csp_rng(seed * 999979 + cfg.ci * 7919 + cfg.vr_seed * 11);
        
        function<bool()> solve = [&]() -> bool {
            nodes++;
            if (nodes > max_nodes) return false;
            if (chrono::duration<double>(chrono::steady_clock::now() - csp_start).count() > timeout_s)
                return false;
            int bv = -1, bc = target_H + 2;
            for (int i = 0; i < cfg.NN; i++) {
                if (track[i]) continue;
                int c = 0;
                for (int t = 1; t <= target_H; t++) if (domain[i][t]) c++;
                if (c == 0) return false;
                if (c < bc) { bc = c; bv = i; }
            }
            if (bv == -1) return true;
            
            vector<int> vals;
            for (int t = cfg.lb[bv]; t <= cfg.ub[bv]; t++)
                if (domain[bv][t]) vals.push_back(t);
            if (seed > 0) shuffle(vals.begin(), vals.end(), csp_rng);
            
            for (int t : vals) {
                // Check coupling constraints against already-assigned neighbors
                bool coup_ok = true;
                for (int nb : cfg.coup_overlap[bv])
                    if (track[nb] && abs(track[nb] - t) <= 1) { coup_ok = false; break; }
                if (!coup_ok) continue;
                
                track[bv] = t;
                vector<pair<int,int>> ch;
                bool ok = true;
                for (int nb : cfg.overlap[bv]) {
                    if (track[nb]) continue;
                    if (domain[nb][t]) {
                        domain[nb][t] = false; ch.push_back({nb, t});
                        bool any = false;
                        for (int tt = cfg.lb[nb]; tt <= cfg.ub[nb]; tt++)
                            if (domain[nb][tt]) { any = true; break; }
                        if (!any) { ok = false; break; }
                    }
                }
                if (ok) for (int c : cfg.vcg[bv]) {
                    if (track[c]) continue;
                    for (int tt = t; tt <= target_H; tt++)
                        if (domain[c][tt]) { domain[c][tt] = false; ch.push_back({c, tt}); }
                    bool any = false;
                    for (int tt = cfg.lb[c]; tt <= cfg.ub[c]; tt++)
                        if (domain[c][tt]) { any = true; break; }
                    if (!any) { ok = false; break; }
                }
                if (ok) for (int p : cfg.rev[bv]) {
                    if (track[p]) continue;
                    for (int tt = 1; tt <= t; tt++)
                        if (domain[p][tt]) { domain[p][tt] = false; ch.push_back({p, tt}); }
                    bool any = false;
                    for (int tt = cfg.lb[p]; tt <= cfg.ub[p]; tt++)
                        if (domain[p][tt]) { any = true; break; }
                    if (!any) { ok = false; break; }
                }
                // Coupling constraints: adjacent tracks forbidden for constrained net pairs
                if (ok) for (int nb : cfg.coup_overlap[bv]) {
                    if (track[nb]) continue;
                    for (int dt : {-1, 0, 1}) {
                        int tt = t + dt;
                        if (tt >= 1 && tt <= target_H && domain[nb][tt]) {
                            domain[nb][tt] = false; ch.push_back({nb, tt});
                        }
                    }
                    bool any = false;
                    for (int tt = cfg.lb[nb]; tt <= cfg.ub[nb]; tt++)
                        if (domain[nb][tt]) { any = true; break; }
                    if (!any) { ok = false; break; }
                }
                if (ok && solve()) return true;
                track[bv] = 0;
                for (auto& [v, tr] : ch) domain[v][tr] = true;
            }
            return false;
        };
        
        if (!solve()) return false;
        
        auto test_sn = cfg.sn;
        for (int i = 0; i < cfg.NN; i++) test_sn[i].track = track[i];
        Result fr = generate_from_preset_tracks(test_sn, cfg.n2s, false);
        int shorts = fr.v_shorts + fr.h_shorts;
        
        if (shorts == 0 && total_cost(fr) < total_cost(best)) {
            best = fr;
            cerr << "CSP: NEW BEST tracks=" << fr.max_track 
                 << " coupling=" << fr.coupling
                 << " cost=" << total_cost(fr) << endl;
            return true;
        }
        
        if (shorts < cfg.best_shorts) {
            cfg.best_shorts = shorts;
            cfg.best_sn = test_sn;
            cerr << "CSP[" << cfg.ci << "/" << cfg.vr_seed << " s" << seed 
                 << "]: V=" << fr.v_shorts << " H=" << fr.h_shorts << endl;
        }
        return false;
    };
    
    // Phase 1: Quick scan (1s) — 3 seeds per config
    double phase1_end = min(elapsed() + 1.0, 296.0);
    int best_idx = -1, global_best = 1000000;
    
    for (int idx = 0; idx < (int)configs.size() && elapsed() < phase1_end; idx++) {
        for (int seed = 0; seed < 3 && elapsed() < phase1_end; seed++) {
            if (try_csp(configs[idx], seed, 0.3, 200000)) return;
            if (configs[idx].best_shorts < global_best) {
                global_best = configs[idx].best_shorts;
                best_idx = idx;
            }
        }
    }
    
    if (best_idx < 0) { cerr << "CSP: no solutions in Phase 1" << endl; return; }
    cerr << "Phase1: best_shorts=" << global_best << " cfg " 
         << configs[best_idx].ci << "/" << configs[best_idx].vr_seed 
         << " @" << elapsed() << "s" << endl;
    
    // Phase 2: Deep dive on best config (until 2.5s before deadline)
    auto& bc = configs[best_idx];
    int phase2_seeds = 0;
    cerr << "Phase2 start @" << elapsed() << "s on cfg " << bc.ci << "/" << bc.vr_seed << endl;
    for (int seed = 3; seed < 50000 && elapsed() < 295.0; seed++) {
        if (try_csp(bc, seed, 0.15, 100000)) return;
        phase2_seeds++;
    }
    cerr << "Phase2: " << phase2_seeds << " seeds, best=" << bc.best_shorts 
         << " @" << elapsed() << "s" << endl;
    
    // Phase 3: Local search with first-improvement + random perturbation restarts
    if (bc.best_shorts > 0 && bc.best_shorts <= 10 && !bc.best_sn.empty() && elapsed() < 299.0) {
        cerr << "LS start: " << bc.best_shorts << " shorts @" << elapsed() << "s" << endl;
        
        auto valid_move = [&](const vector<SubNet>& sn, int si, int t) -> bool {
            for (int nb : bc.overlap[si])
                if (sn[nb].track == t) return false;
            for (int c : bc.vcg[si])
                if (sn[c].track >= t) return false;
            for (int p : bc.rev[si])
                if (sn[p].track <= t) return false;
            for (int nb : bc.coup_overlap[si])
                if (abs(sn[nb].track - t) <= 1) return false;
            return true;
        };
        
        auto ls_sn = bc.best_sn;
        Result fr = generate_from_preset_tracks(ls_sn, bc.n2s, false);
        int global_best_ls = fr.v_shorts + fr.h_shorts;
        auto global_best_sn = ls_sn;
        auto global_best_fr = fr;
        mt19937 ls_rng(12345);
        int restarts = 0;
        
        while (elapsed() < 299.5 && global_best_ls > 0) {
            // First-improvement LS rounds
            bool any_improved = true;
            while (any_improved && elapsed() < 299.5 && fr.v_shorts + fr.h_shorts > 0) {
                any_improved = false;
                vector<int> order(bc.NN);
                iota(order.begin(), order.end(), 0);
                shuffle(order.begin(), order.end(), ls_rng);
                
                for (int si : order) {
                    if (elapsed() >= 299.5) break;
                    int cur_t = ls_sn[si].track;
                    int cur_shorts = fr.v_shorts + fr.h_shorts;
                    
                    // Try nearby tracks first, then farther ones
                    vector<int> tracks_to_try;
                    for (int dt : {-1, 1, -2, 2})
                        if (cur_t + dt >= bc.lb[si] && cur_t + dt <= bc.ub[si])
                            tracks_to_try.push_back(cur_t + dt);
                    for (int t = bc.lb[si]; t <= bc.ub[si]; t++)
                        if (t != cur_t && abs(t - cur_t) > 2)
                            tracks_to_try.push_back(t);
                    
                    for (int t : tracks_to_try) {
                        if (!valid_move(ls_sn, si, t)) continue;
                        ls_sn[si].track = t;
                        Result fr2 = generate_from_preset_tracks(ls_sn, bc.n2s, false);
                        int s = fr2.v_shorts + fr2.h_shorts;
                        if (s < cur_shorts) {
                            fr = fr2;
                            any_improved = true;
                            break;
                        }
                        ls_sn[si].track = cur_t;
                    }
                    if (fr.v_shorts + fr.h_shorts == 0) break;
                }
            }
            // Swap moves if single moves stalled 
            if (fr.v_shorts + fr.h_shorts > 0 && elapsed() < 299.0) {
                vector<int> order(bc.NN);
                iota(order.begin(), order.end(), 0);
                shuffle(order.begin(), order.end(), ls_rng);
                
                for (int ii = 0; ii < min(bc.NN, 30) && elapsed() < 299.3; ii++) {
                    int si = order[ii];
                    for (int sj = 0; sj < bc.NN && elapsed() < 299.3; sj++) {
                        if (si == sj || ls_sn[si].track == ls_sn[sj].track) continue;
                        int ti = ls_sn[si].track, tj = ls_sn[sj].track;
                        bool ok = true;
                        for (int c : bc.vcg[si])
                            if (c != sj && ls_sn[c].track >= tj) { ok = false; break; }
                        if (ok) for (int p : bc.rev[si])
                            if (p != sj && ls_sn[p].track <= tj) { ok = false; break; }
                        if (ok) for (int c : bc.vcg[sj])
                            if (c != si && ls_sn[c].track >= ti) { ok = false; break; }
                        if (ok) for (int p : bc.rev[sj])
                            if (p != si && ls_sn[p].track <= ti) { ok = false; break; }
                        if (ok) for (int nb : bc.overlap[si])
                            if (nb != sj && ls_sn[nb].track == tj) { ok = false; break; }
                        if (ok) for (int nb : bc.overlap[sj])
                            if (nb != si && ls_sn[nb].track == ti) { ok = false; break; }
                        if (ok) for (int nb : bc.coup_overlap[si])
                            if (nb != sj && abs(ls_sn[nb].track - tj) <= 1) { ok = false; break; }
                        if (ok) for (int nb : bc.coup_overlap[sj])
                            if (nb != si && abs(ls_sn[nb].track - ti) <= 1) { ok = false; break; }
                        if (!ok) continue;
                        
                        ls_sn[si].track = tj; ls_sn[sj].track = ti;
                        Result fr2 = generate_from_preset_tracks(ls_sn, bc.n2s, false);
                        if (fr2.v_shorts + fr2.h_shorts < fr.v_shorts + fr.h_shorts) {
                            fr = fr2;
                            break;
                        }
                        ls_sn[si].track = ti; ls_sn[sj].track = tj;
                    }
                    if (fr.v_shorts + fr.h_shorts == 0) break;
                }
            }
            
            int cur_shorts = fr.v_shorts + fr.h_shorts;
            if (cur_shorts < global_best_ls) {
                global_best_ls = cur_shorts;
                global_best_sn = ls_sn;
                global_best_fr = fr;
                cerr << "LS[r" << restarts << "]: V=" << fr.v_shorts << " H=" << fr.h_shorts 
                     << " @" << elapsed() << "s" << endl;
            }
            if (cur_shorts == 0) break;
            
            // Random perturbation from global best
            restarts++;
            ls_sn = global_best_sn;
            int n_perturb = 2 + (ls_rng() % 5);
            for (int p = 0; p < n_perturb; p++) {
                int si = ls_rng() % bc.NN;
                vector<int> valid_tracks;
                for (int t = bc.lb[si]; t <= bc.ub[si]; t++)
                    if (t != ls_sn[si].track && valid_move(ls_sn, si, t))
                        valid_tracks.push_back(t);
                if (!valid_tracks.empty())
                    ls_sn[si].track = valid_tracks[ls_rng() % valid_tracks.size()];
            }
            fr = generate_from_preset_tracks(ls_sn, bc.n2s, false);
        }
        
        cerr << "LS done: " << restarts << " restarts, best V=" << global_best_fr.v_shorts 
             << " H=" << global_best_fr.h_shorts << endl;
        if (global_best_ls == 0 && total_cost(global_best_fr) < total_cost(best)) {
            best = global_best_fr;
            cerr << "CSP+LS: NEW BEST tracks=" << global_best_fr.max_track 
                 << " coupling=" << global_best_fr.coupling
                 << " cost=" << total_cost(global_best_fr) << endl;
        }
    }
}
