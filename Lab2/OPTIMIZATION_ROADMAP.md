# Router Optimization Roadmap

## Current Best Known Result

Benchmark: `adaptec1`

Best verified output so far:

```text
adaptec1.out
Tot OF = 2352
Max OF = 4
WL     = 6042941
Runtime = 28:55.72
```

Previous 5-minute fast-loop output:

```text
test_postonly3_fast.out
Tot OF = 65872
Max OF = 18
WL     = 5772122
Runtime = 4:59.28
```

Current safe 10-12 minute fast-loop output:

```text
test_dirty_tree_600_10m.out
Tot OF = 6816
Max OF = 6
WL     = 6022675
Runtime = 12:02.55
```

These are legal and have no unrouted-net error, but they are still far from the final goal:

```text
Target: TOF < 1
```

## Implemented Techniques

### Routing Correctness / Infrastructure

- Fixed missing routed paths caused by `TwoPin` copy behavior.
- Normalized all routing paths into COLA-compatible unit-edge `RPoint` format.
- Preserved COLA coordinate convention: unit edges use bottom-left/min coordinates.
- Added demand rebuild from routed paths.
- Added tree compaction after initial routing to remove duplicate routed edges inside multi-pin nets.
- Kept final output legal by appending skipped/unrouted single-location nets.

### Initial Topology

- 2-pin nets are routed directly.
- 3-pin nets use median Steiner decomposition.
- 4-pin nets use small Hanan-grid Steiner search.
- Larger nets default to MST decomposition.
- FLUTE LUT integration exists through:
  - `FluteRST.h`
  - `flute/flute.cpp`
  - `POWV9.dat`
  - `POST9.dat`
- Broad FLUTE use is currently disabled in default flow because direct FLUTE branch-to-two-pin conversion increased segment count and worsened adaptec1 congestion.

### Initial Routing

- L-shape routing with congestion-aware horizontal-first / vertical-first choice.
- Monotonic DP initial routing for smaller bounding boxes.
- Initial monotonic DP threshold was reduced to keep experiments fast.

### RRR / Negotiation

- PathFinder-style cost with history and present congestion penalty.
- Selective rip-up: only routes touching overflow are rerouted.
- Adaptive-margin maze routing.
- Monotonic reroute before maze in local repair paths.
- Main RRR is intentionally shortened for fast experiments.

### NTHU-style Range Repair

- Added interval-based range router:
  - Divides overflow edges into severity intervals.
  - Builds expanded ranges around the hottest interval edges.
  - Uses endpoint-cell query to collect local two-pin candidates.
  - Reroutes candidates with monotonic first, maze second.
- Added hotspot repair:
  - Collects candidates crossing top hot edges.
  - Sorts by path overflow sum / max overflow / overflow edge count.
  - Accepts only local overflow improvements.
- Added post-topology hotspot repair:
  - Runs hotspot cleanup again after topology rebuild changes the congestion map.
  - This is currently the strongest fast-loop improvement.
- Added NTHU-style global box-size sweep after interval ranges:
  - Mirrors nthu-route's final `two_pin_list` sweep after interval range processing.
  - Scans remaining overflow-touching two-pins, skips bbox length 1, sorts large bbox first.
  - Reroutes with monotonic first, then bounded maze, and accepts only local overflow improvement.
  - This is safe in verifier because it keeps original two-pin endpoints fixed.
- Added NTHU-style dirty-net bridge and reallocation:
  - Operates on whole nets instead of dangling two-pin pointers.
  - Removes the net demand, tries one tree-aware multi-source/multi-sink bridge,
    rebuilds the net's two-pin list from the resulting routed edge tree, then
    re-adds demand.
  - Accepts only if global TOF/MOF improves.
  - This mirrors NTHU's `NetDirtyBit` plus `reallocate_two_pin_list()` mechanism
    closely enough to keep verifier connectivity legal.
- Updated post/range candidate ordering to match nthu-route's `comp_stn_2pin` spirit:
  - Sort by current overflow contribution first.
  - Then prioritize higher max overflow and more overflowed edges.
  - Then route larger Manhattan bbox / longer two-pin segments first.
  - This follows NTHU's large-`boxSize()`-first post-processing behavior.
- Added an NTHU-style local multi-source / multi-sink bridge in hotspot repair:
  - Temporarily removes a congested two-pin route.
  - Builds the two remaining same-net subtrees from already-routed edges.
  - Searches a bounded box from any source-subtree point to any sink-subtree point.
  - Accepts only when local overflow improves and all pins of the net remain connected.
  - Restricted to small multi-pin nets by default to avoid LayerAssignment side effects.
- Added an NTHU-style MADEOF post-routing cost mode to MazeRouter:
  - Normal RRR still uses PathFinder history/present cost.
  - Hotspot fallback maze can use `BASE + p * isFull(edge)` to mimic NTHU P3 behavior.
  - A/B result: faster but worse on adaptec1 (`TOF=15118` vs `12888` for the current exponential-cost fast default), so it is kept as an optional path but disabled by default.
- Added overflow-free post repair:
  - NTHU-style conservative cleanup that only accepts paths that add no overflow and improve global TOF/MOF.
  - Kept as a tunable tool, but disabled in the fast default because 900 candidates exceeded the 330s test window.

### Experimental / Not Yet Default-Winning

- Batch hotspot rip-up:
  - Rips up a group of hot two-pins together, reroutes them, then accepts only if global TOF improves.
  - First test rejected the batch, so it is not currently in the main flow.
- Hot-edge-only edge shifting:
  - Improved early interval behavior but produced worse final hotspot convergence.
  - Removed from default flow.
- Net-level topology rebuild:
  - Rebuilds an entire multi-pin net using congestion-aware MST plus median vertical/horizontal trunk variants.
  - Accepts the best routed whole-net topology only when global TOF/MOF improves.
- Grouped hotspot repair:
  - Rips up a small group of two-pin routes crossing one hot edge.
  - Correct, but currently disabled in the fast flow because post-topology hotspot repair uses the time better.
- Cluster hotspot repair:
  - Rips up routes crossing a rectangle around a hot edge.
  - Correct, but currently disabled in the fast flow because its marginal TOF gain is too small.
- Final tree compaction after RRR:
  - Tested as a net-aware demand cleanup inspired by nthu-route's per-net edge ownership.
  - It reduced duplicate path edges but worsened fast-loop TOF/runtime, so it is not in the default flow.

## Lessons From Tests

### Effective

- Full candidate scan before hotspot sorting.
- Sorting candidates by `pathOverflowSum`.
- Larger detour margin in hotspot repair.
- Interval range router before hotspot repair.
- Reducing huge initial monotonic DP calls for runtime.
- Running hotspot repair after topology rebuild:
  - 1 post pass: verifier TOF = 71084.
  - 2 post passes: verifier TOF = 66644.
  - 3 post passes without pre group/cluster: verifier TOF = 65872 in 4:59.
- Expanding topology rebuild under the 10-minute budget:
  - topology=800, post=5: verifier TOF = 45162.
  - topology=3200, post=5: verifier TOF = 35812.
  - topology=6400, post=5: verifier TOF = 28374.
  - topology=12800, post=5: verifier TOF = 21438.
  - topology=25600, post=6: verifier TOF = 18362.
  - topology=25600, post=7: verifier TOF = 18070.
- NTHU-style P3 parameter widening:
  - topology=25600, post=6, hot edges=768, candidates=3200: verifier TOF = 16968 in 8:49.
- NTHU-style P3 box-growth:
  - Later post passes enlarge maze margin and length allowance, matching nthu-route's `BOXSIZE_INC += box_size_inc_p3` idea.
  - topology=25600, post=3, hot edges=768, candidates=3200: verifier TOF = 16448 in 8:53.
  - topology=25600, post=6, hot edges=768, candidates=3600: verifier TOF = 13524 in 17:24.
  - topology=25600, post=8, hot edges=768, candidates=4000: verifier TOF = 12128 in 22:49.
  - topology=25600, post=9, hot edges=768, candidates=4000: verifier TOF = 11926 in 27:02.
  - topology=25600, post=9, candidates=4000, tail=1200: verifier TOF = 11910 in 28:17.
  - topology=25600, post=9, candidates=4000, tail=1800: verifier TOF = 11898 in 28:56.
- NTHU-style large-bbox post ordering under the 10-minute test budget:
  - topology=25600, post=3, candidates=3600: verifier TOF = 16902 in 8:10 router time.
  - topology=25600, post=4, candidates=3600: verifier TOF = 15624, but router time is 10:52.
  - topology=25600, post=4, candidates=3200: verifier TOF = 15492, but router time is 9:56 before verifier.
- NTHU-style multi-source / multi-sink bridge:
  - topology=25600, post=3, candidates=3600: verifier TOF = 14426 in 7:50 router time.
  - topology=25600, post=4, candidates=3200: verifier TOF = 12888 in 10:07 router time.
  - topology=25600, post=4, candidates=3600: verifier TOF = 11924 in 10:44 router time.
  - topology=25600, post=5, candidates=3600: verifier TOF = 10674 in 9:01 router time.
  - topology=25600, post=6, candidates=3200: verifier TOF = 10288 in 10:03 router time.
  - topology=25600, post=6, candidates=3600: verifier TOF = 9820 in 11:10 router time.
  - topology=25600, post=6, candidates=3600, tree-aware max pins=20: verifier TOF = 8290 in 9:57 router time.
  - topology=25600, post=6, candidates=3600, tree-aware max pins=30: verifier TOF = 8204 in 10:16 router time.
  - topology=25600, post=6, candidates=3600, tree-aware max pins=50: verifier TOF = 7866 in 9:40 router time.
  - topology=25600, post=6, candidates=3600, tree-aware max pins=80: verifier TOF = 7732 in 9:47 router time.
  - topology=25600, post=6, candidates=3600, tree-aware max pins=1000: verifier TOF = 7656 in 9:27 router time.
  - topology=25600, post=7, candidates=3600, tree-aware max pins=1000: verifier TOF = 7238 in 11:07 router time.
  - topology=25600, post=8, candidates=3600, tree-aware max pins=1000: verifier TOF = 6968 in 12:55 router time.
- NTHU same-net edge ownership:
  - topology=25600, post=9, candidates=3600, tree-aware max pins=1000, ownership=on: verifier TOF = 6508 in 14:47 router time.
  - topology=25600, post=10, candidates=3600, tree-aware max pins=1000, ownership=on: verifier TOF = 6436 in 17:06 router time.
- Residual overflow elimination:
  - post=10, candidates=3600, ownership=on, residual passes=2: verifier TOF = 6288, MOF = 6 in 19:01 router time.
  - post=10, candidates=3600, ownership=on, residual passes=4: verifier TOF = 6132, MOF = 6 in 20:59 router time.
  - post=10, candidates=3600, ownership=on, residual passes=6: verifier TOF = 6116, MOF = 6 in 23:34 router time.
- Iterated residual topology loop:
  - residual topology + residual: verifier TOF = 4744 in 22:24 router time.
  - two residual topology cycles: verifier TOF = 3956 in 26:52 router time.
  - four residual topology cycles: verifier TOF = 3758 in 28:04 router time.
- Congestion-driven trunk topology:
  - Adds vertical/horizontal trunk candidates selected from Hanan/bbox coordinates by current congestion cost.
  - With six short residual topology cycles: verifier TOF = 3498, MOF = 6 in 27:27 router time.
- NTHU-style topology edge ordering:
  - Whole-net topology rebuild now routes constrained/small-bbox two-pin edges first.
  - With congestion-driven trunk and six short residual topology cycles: verifier TOF = 3364, MOF = 4 in 27:20 router time.
- Focused hot-edge cleanup:
  - Added a final targeted pass over the highest-overflow edges.
  - For each hot edge, reroutes only two-pin paths that actually use that edge.
  - Accepts only if that edge's overflow decreases without worsening global TOF/MOF.
  - With the previous best full-quality flow:
    verifier TOF = 3358, MOF = 4, WL = 6036743 in 28:31 wall time.
  - Added full-net connectivity validation before accepting focused reroutes.
  - Increasing focused candidates from 8 to 16:
    verifier TOF = 3352, MOF = 4, WL = 6036644 in 27:31 wall time.
  - Increasing focused candidates to 32:
    verifier TOF = 3350, MOF = 4, WL = 6036647 in 27:19 wall time.
  - Increasing focused candidates to 64 did not improve TOF and worsened WL:
    verifier TOF = 3350, MOF = 4, WL = 6036874 in 27:20 wall time.
- NTHU P3 post-processing after the residual-topology loop:
  - Strict P3 candidates sorted by path overflow sum and large bbox first.
  - P3=4, candidates=3200, no post-P3 residual:
    verifier TOF = 2560, MOF = 4, WL = 6040155 in 27:55 wall time.
  - P3=4 plus one post-P3 residual pass:
    verifier TOF = 2496, MOF = 4, WL = 6039524 in 27:50 wall time.
  - P3=4 plus three post-P3 residual passes:
    verifier TOF = 2448, MOF = 4, WL = 6042363 in 29:15 wall time.
- NTHU-style tree-aware focused hot-edge cleanup:
  - Focused repair now tries a multi-source / multi-sink subtree bridge before
    falling back to ordinary two-pin maze routing.
  - Acceptance remains conservative: the target hot edge must improve, global
    TOF/MOF must not worsen, and multi-pin net connectivity must remain legal.
  - 1 focused pass:
    verifier TOF = 2444, MOF = 4, WL = 6042989 in 26:18 wall time.
  - 2 focused passes:
    verifier TOF = 2394, MOF = 4, WL = 6042965 in 26:49 wall time.
  - 4 focused passes:
    verifier TOF = 2352, MOF = 4, WL = 6042941 in 28:55 wall time.
- NTHU-style routed-tree reallocation inside topology rebuild:
  - After each successfully routed whole-net topology candidate, rebuild the
    net's two-pin list from the actual routed edge tree before evaluating it.
  - This mirrors NTHU's `reallocate_two_pin_list()` more closely than only
    replacing the abstract topology.
  - 10-minute profile result:
    verifier TOF = 6596, MOF = 6, WL = 5990964 in 10:03 wall time.
  - Important: doing this only after a candidate already looks good is worse
    because dangling branches are removed by the reallocation itself:
    verifier TOF = 7080, MOF = 8, WL = 5989111 in 9:48 wall time.
  - Full-quality confirmation is still pending; the default full flow keeps the
    hook enabled because the fast profile showed a real positive signal.
- FLUTE-as-topology-candidate experiment:
  - Safe global-accept candidate worked early but finished worse for TOF: verifier TOF = 3634, MOF = 6 in 29:36 router time.
  - Kept implemented but disabled by default because the goal is overflow, not WL.
- Topology rebuild max pin expansion:
  - Raising 80 -> 120 pins produced the same verifier TOF = 3364 but slower runtime, so default returned to 80.
- NTHU MADEOF-style fallback cost:
  - topology=25600, post=4, candidates=3200: verifier TOF = 15118 in 6:16 router time.
  - Faster, but worse than exponential-cost post routing in this implementation.
- NTHU global box-size sweep:
  - interval -> box sweep(2500) -> hotspot -> topology=25600 -> post=6:
    verifier TOF = 7002, MOF = 8, WL = 6000380 in 12:17 wall time.
  - box sweep passes=2 with post=5 was worse:
    verifier TOF = 7464, MOF = 8, WL = 6014199 in 11:13 wall time.
  - A tree-aware endpoint-changing version reached verifier TOF = 6390, MOF = 6,
    but produced `pin not attached`; it is not safe without full dirty-net two-pin
    reallocation, so the default sweep keeps two-pin endpoints fixed.
- NTHU dirty-net bridge with full reallocation:
  - dirty nets=600, post=6:
    verifier TOF = 6816, MOF = 6, WL = 6022675 in 12:02 wall time.
  - dirty nets=1000, post=5:
    verifier TOF = 7106, MOF = 10, WL = 6024448 in 10:09 wall time.
  - Wider dirty repair improves early TOF but creates sharper residual hotspots,
    so the safe default is the more conservative 600-net batch.
- Dirty-tree plus residual cleanup experiments:
  - dirty=600, post=5, residual=2:
    verifier TOF = 6860, MOF = 6, WL = 6024830 in 10:17 wall time.
  - dirty=600, post=6, residual=2:
    verifier TOF = 6528, MOF = 6, WL = 6028516 in 11:41 wall time.
  - dirty=600, post=6, residual=4:
    verifier TOF = 6332, MOF = 6, WL = 6034650 in 13:23 wall time.
  - dirty=600, post=6, residual=6:
    verifier TOF = 6254, MOF = 6, WL = 6037429 in 15:58 wall time.
- Dirty-tree plus iterated residual topology:
  - dirty=600, post=6, residual=4, one residual topology cycle:
    verifier TOF = 4750, MOF = 6, WL = 6042682 in 14:46 wall time.
  - two residual topology cycles:
    verifier TOF = 4246, MOF = 6, WL = 6043741 in 16:11 wall time.
  - three residual topology cycles:
    verifier TOF = 4068, MOF = 6, WL = 6044223 in 18:25 wall time.
  - six residual topology cycles:
    verifier TOF = 3976, MOF = 6, WL = 6044782 in 20:53 wall time.
  - A full-quality attempt with dirty=600, post=10, residual=6, six cycles
    hit the 31-minute timeout before verifier. It reached internal TOF = 3828
    but is not accepted as a legal result because the run did not finish.
  - These dirty-tree variants improve the 10-20 minute fast loop, but still do
    not beat the existing best legal full-quality `adaptec1.out` TOF = 3364.
- Same-net ownership-aware maze cost:
  - Implemented as an optional MazeRouter callback so a route can treat edges
    already owned by the same net as zero extra demand, matching NTHU's
    `used_net` semantics.
  - Global use was too slow and was stopped after exceeding the 12-minute
    exploration budget.
  - Scoped use in topology/tree-aware bridge was legal but worse:
    verifier TOF = 7058, MOF = 10, WL = 5984344 in 10:24 wall time.
  - The code remains available for future targeted experiments, but it is off
    on the default path.
- Maintained interval router:
  - Added a wrapper that runs one interval range pass followed immediately by
    dirty-tree reallocation, matching NTHU's route/reallocate rhythm.
  - Two maintained passes exceeded the exploration budget and were stopped.
  - One pass with 1000 realloc nets finished but was worse:
    verifier TOF = 7040, MOF = 8, WL = 5988505 in 9:40 wall time.
  - Disabled by default.
- Congestion trunk edge-shift experiments:
  - Windowed trunk coordinate scanning improves the immediate topology-rebuild
    TOF but creates harder residual hotspots:
    verifier TOF = 6776, MOF = 8, WL = 5992557 in 11:35 wall time.
  - Adding an MOF-aware topology score reduced intermediate MOF but still lost:
    verifier TOF = 6852, MOF = 8, WL = 5995228 in 10:31 wall time.
  - MOF-aware score without windowed scanning also lost:
    verifier TOF = 6860, MOF = 6, WL = 5992949 in 10:25 wall time.
  - Reverted; next edge-shifting attempt should update the explicit tree
    adjacency like NTHU instead of broad coordinate sampling.
- Trading late residual-topology cycles for more P3 iterations:
  - Disabled the final two low-yield residual-topology cycles and raised P3
    passes from 4 to 6.
  - The run reached P3 pass 1 only after about 25 minutes and was stopped.
  - This is not a good default direction; extra focused hot-edge passes are
    currently much more efficient than more broad P3 passes.

### Harmful Or Not Worth It So Far

- Broad FLUTE replacement for 5-9 pin nets.
- Full FLUTE replacement for all <=350 pin nets.
- Global edge shifting on every path edge.
- Batch hotspot repair with current routing order.
- Too many low-severity interval buckets: runtime rises sharply while TOF improvement is small.
- Tree-aware endpoint changes inside the global box sweep without full dirty-tree
  reallocation: lower TOF, but invalid final connectivity on adaptec1.
- Repeating the safe NTHU box sweep while reducing post-hotspot passes:
  stronger early TOF, worse final verifier TOF.
- Post-topology dirty bridge:
  - post-dirty=300, post=5: verifier TOF = 7294, worse than no post-dirty.
  - post-dirty=300, post=6: verifier TOF = 6866, still worse than no post-dirty.
- Dirty=1000 with stricter MOF-preserving accept:
  verifier TOF = 7150, worse than dirty=600.
- Raising fast RRR from 12 to 24 iterations: slower and slightly worse verifier TOF.
- Pre-topology grouped/cluster repair: small TOF gain, worse use of the 5-minute budget than post-topology hotspot passes.
- 4 post-topology hotspot passes: exceeded the 330s timeout.
- 3 post-topology passes with 1800 candidates: faster, but worse TOF than 2500 candidates.
- Final RRR compaction with 2 post passes: verifier TOF = 67014 in 5:03, worse than the 3-pass fast best.
- Overflow-free post repair with 900 candidates: exceeded the 330s timeout before completion.
- Full topology sweep candidate cap 51200 reached only 30212 candidates and was slightly worse than topology=25600:
  - topology=51200, post=5: verifier TOF = 19430.
- Wider post candidates are useful but hit the 10-minute boundary:
  - candidates=3400: verifier TOF = 16800, runtime 10:29.
  - candidates=3600: verifier TOF = 16600, runtime 10:47.
  - candidates=4000: verifier TOF = 16150, runtime 10:30.
- Older P3 box-growth with post=9, candidates=4000, and a 1800-candidate tail sweep
  was the previous best under the 30-minute limit.
  It has been superseded by the strict P3 plus tree-aware focused hot-edge flow.

## Current Fast-Test Policy

The current exploration budget has two modes:

- Fast experiments: roughly 10-11 minutes per `adaptec1` run.
- Quality confirmation: below the 30-minute spec limit, currently about 29 minutes.

The fast-test constants live near the top of `main.cpp`:

```cpp
FAST_RRR_ITERS
FAST_INTERVAL_PASSES
FAST_INTERVAL_RANGES
FAST_INTERVAL_CANDIDATES
FAST_HOTSPOT_PASSES
FAST_HOTSPOT_EDGES
FAST_HOTSPOT_CANDIDATES
FAST_GROUP_REPAIR_PASSES
FAST_CLUSTER_REPAIR_PASSES
FAST_TOPOLOGY_PASSES
FAST_TOPOLOGY_NETS
FAST_POST_TOPO_HOTSPOT_PASSES
FAST_POST_TOPO_HOTSPOT_CANDIDATES
```

Default fast flow:

```text
short RRR
-> one interval range pass
-> one hotspot pass
-> topology rebuild on selected high-overflow multi-pin nets
-> repeated post-topology hotspot passes
-> COLA
-> verifier
```

Recommended 10-minute test command:

```bash
make && timeout 660s bash -lc "/usr/bin/time -f 'TIME %E' stdbuf -oL ./router \
  'ISPD 2008 Benchmarks-20230410T050756Z-001/adaptec1.gr' \
  test_10m.out && \
python3 verifier.py \
  'ISPD 2008 Benchmarks-20230410T050756Z-001/adaptec1.gr' \
  test_10m.out"
```

The current default is tuned for the current best quality mode:

```text
topology=25600
post-topology hotspot passes=6
post-topology candidates=3600
tree-aware max pins=1000
NTHU same-net ownership=on
residual overflow repair passes=6
residual candidates=1800
iterated residual topology cycles=6
congestion-driven trunk variants=on
topology edge ordering=small-bbox first
FLUTE topology candidate=off
NTHU P3 post passes=4
NTHU P3 candidates=3200
post-P3 residual passes=3
post-P3 residual candidates=3200
tree-aware focused hot-edge passes=4
focused hot-edge candidates/edge=32
```

For strict 10-minute experiments, use:

```text
post-topology hotspot passes=6
post-topology candidates=3600
tree-aware max pins=1000
NTHU same-net ownership=off or on depending on the experiment
```

For older aggressive quality confirmation, restore:

```text
post-topology hotspot passes=9
post-topology candidates=4000
tail hotspot passes=1
tail hotspot candidates=1800
```

## Next Optimization Plan

### 1. Same-Net Edge Ownership

Goal: match NTHU's `used_net` congestion semantics.

NTHU only increments edge demand the first time a net uses an edge; repeated two-pin branches from the same net share ownership instead of increasing demand again. Our current graph increments demand per two-pin path, so multi-pin nets can over-penalize their own shared trunks during routing.

Planned implementation:

- Add a lightweight edge ownership table for RRR/post-routing stages. (Implemented)
- On `addPathDemand`, increment physical demand only when `(edge, net_id)` ownership count changes from 0 to 1. (Implemented)
- On `removePathDemand`, decrement physical demand only when ownership count drops from 1 to 0. (Implemented)
- Keep final output unchanged; this is an internal routing model change.
- Verify carefully against `verifier.py`, because the local verifier currently counts all emitted segments.

Risks:

- If final output still contains duplicate same-net edges, verifier may continue to count them even if internal routing does not.
- Requires a final output compaction or segment de-dup path if the verifier remains stricter than NTHU's internal model.

### 2. Full Multi-Source / Multi-Sink Maze Tree Maintenance

Goal: complete the NTHU `adjust_twopin_element()` idea.

Current implementation builds source/sink subtrees from routed paths and validates connectivity after each accepted bridge. NTHU also updates an explicit net tree adjacency so later multi-source searches operate on the modified tree directly.

Planned implementation:

- Maintain per-net lightweight adjacency for post-routing.
- Update adjacency whenever a tree-aware bridge changes a two-pin's endpoints.
- Use this maintained tree to avoid rebuilding adjacency from all paths on every attempt.
- Allow safe expansion beyond 10-pin nets after tree maintenance is exact.
- Current safe expansion test: `TREE_AWARE_MAX_PINS=1000` with same-net ownership improves adaptec1 to TOF 6436 without detached-pin warnings.

### 3. Congestion-Driven Topology Rebuild

Goal: keep breaking the current 18k TOF plateau by changing multi-pin net topology, not only individual two-pin paths.

Implemented baseline:

- Pick multi-pin nets with highest current overflow contribution.
- Rip up the whole net.
- Build several candidate trees:
  - congestion-aware MST
  - median vertical trunk
  - median horizontal trunk
  - congestion-driven vertical trunk
  - congestion-driven horizontal trunk
- Route each candidate tree in a cleared local state.
- Accept the whole-tree replacement only if global TOF decreases.

Next changes:

- Add a gated FLUTE candidate only when estimated congestion is better than current topology variants.
- Replace fixed tail cycles with a convergent maintained-net-tree loop.
- Expand topology candidate count in full-quality mode after maintained tree updates prove useful.

### 2. Better Batch Hotspot Repair

Current batch repair reroutes too greedily and can move overflow elsewhere.

Planned changes:

- Sort batch candidates by shared hot-edge group.
- Route smaller / constrained nets first.
- Reserve capacity on newly cleared edges only after evaluating group result.
- Add rollback per subgroup instead of one huge rollback.
- Prefer post-topology batches because topology rebuild exposes better alternate channels.

### 3. Residual Overflow Elimination

Once TOF is much lower, switch from WL-conscious repair to overflow-only repair:

- Larger maze margins. (Implemented)
- Higher present penalty. (Implemented)
- Allow longer detours. (Implemented)
- Accept WL increase if TOF decreases. (Implemented)
- Stop optimizing WL until TOF reaches 0.

Current implementation is a strict global-acceptance tail pass:

- Collect routes crossing the hottest residual overflow edges.
- Try tree-aware multi-source/multi-sink bridge first.
- Fall back to high-penalty adaptive BLMR.
- Accept only if global TOF/MOF improves and multi-pin connectivity is preserved.

### 4. Final Full Run

After fast tests show strong improvement:

- Increase RRR iterations.
- Increase interval passes.
- Increase hotspot candidates.
- Enable topology rebuild with larger candidate net count.
- Produce final `adaptec1.out`.
