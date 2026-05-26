# Global Router Analysis & Documentation Index

## Quick Navigation

### 📊 Start Here (Executive Summary - 5 min read)
- **[SUMMARY.txt](SUMMARY.txt)** - Complete analysis document
  - Executive summary of current status
  - What's working vs. what's broken
  - Root cause analysis of unrouted nets
  - Detailed action plan with priorities
  - Comparison to ISPD 2008 reference

### 🎯 Strategic Overview (10 min read)
- **[README_ANALYSIS.md](README_ANALYSIS.md)** - High-level problem analysis
  - Current status: BROKEN (6,282 unrouted nets)
  - Missing algorithms vs. reference
  - Feature comparison table
  - Quick roadmap for fixes
  - Verification status

### 📋 Detailed Comparison (15 min read)
- **[COMPARISON_CHART.txt](COMPARISON_CHART.txt)** - Phase-by-phase breakdown
  - Feature-by-feature comparison with NTHU-Route 2.0
  - Quality metrics comparison (TOF, MOF, WL, runtime)
  - Implementation roadmap with effort estimates
  - Critical bugs and issues detailed

### 🔧 Technical Specifications (20 min read)
- **[MISSING_FEATURES_DETAIL.txt](MISSING_FEATURES_DETAIL.txt)** - Deep technical dive
  - 12 major missing features with code examples
  - Algorithm descriptions and pseudocode
  - Data structures needed
  - Performance characteristics
  - Implementation priorities

---

## Document Overview

| Document | Size | Time | Content |
|----------|------|------|---------|
| SUMMARY.txt | 13 KB | 15 min | Complete analysis + action plan |
| README_ANALYSIS.md | 7.5 KB | 10 min | High-level overview + roadmap |
| COMPARISON_CHART.txt | 15 KB | 15 min | Feature comparison + metrics |
| MISSING_FEATURES_DETAIL.txt | 18 KB | 20 min | Technical specifications |
| **Total** | **~50 KB** | **60 min** | Complete understanding |

---

## Key Findings Summary

### Current Status: ❌ BROKEN
- **Unrouted Nets**: 6,282 (should be 0)
- **Verification**: FAILS - "ERROR has unrouted net"
- **Root Cause**: Route loss between Layer Assignment and Phase 6 output

### What's Working ✓
- Preprocessing & 2D projection
- Net decomposition (MST)
- Pattern routing (L-shaped + DP)
- Maze routing with basic cost function
- Rip-up & reroute engine
- Layer assignment (3D conversion)

### What's Missing ❌
- Adaptive bounding box expansion (CRITICAL)
- Maze router fallback (CRITICAL)
- FLUTE Steiner tree decomposition (HIGH)
- History-based cost function (HIGH)
- Range router with intervals (MEDIUM)
- Post-processing refinement (MEDIUM)
- Multi-threading (LOW)

### Performance Gap
| Metric | Current | NTHU-Route 2.0 | Gap |
|--------|---------|----------------|-----|
| Total Overflow | 101,218 | ~40,000 | 2.5× worse |
| Unrouted Nets | 6,282 | 0 | CRITICAL |
| Wirelength | 3,415,183 | ~2,500,000 | 1.4× worse |
| Runtime | 5.4s | 3-4s | 1.4× slower |

---

## Action Plan (Priority Order)

### 🔴 CRITICAL (Today - 2-3 hours)
1. Debug: Add logging to find where 6,282 nets lose their routes
2. Fix: Likely RRR engine or expandPathsToUnitEdges bug
3. Test: Verify unrouted count drops to 43,078 (singles only)
4. Result: adaptec1.gr should pass verification

### 🟡 HIGH (Next 1-2 days)
1. Adaptive bbox expansion in maze router
2. Maze router fallback when L-pattern fails
3. Test: Should route all nets in adaptec1.gr
4. Result: 0 unrouted nets, verification passes

### 🟢 MEDIUM (Next 3-5 days)
1. FLUTE Steiner tree decomposition
2. History-based cost function
3. Result: TOF ~50,000 (close to ISPD target)

### 🔵 OPTIMIZATION (Next 1-2 weeks)
1. Range router with intervals
2. Post-processing refinement
3. Multi-threading support
4. Result: Match ISPD 2008 quality (~40k TOF)

---

## Technical Debt

### Bugs
- 6,282 nets mysteriously unrouted despite having valid routes
- RRR may rip up routes permanently without rerouting
- Phase 6 may not collect all routed nets from LayerAssignment

### Suboptimal Designs
- MST decomposition instead of FLUTE (O(n²) vs O(1))
- Static cost function instead of history-aware
- Global RRR instead of targeted range router
- No adaptive bounding box in maze router

### Missing Components
- No post-processing refinement stage
- No edge shifting optimization
- No multi-threading support
- Limited logging and debugging output

---

## Comparison to Reference Implementation

NTHU-Route 2.0 (ISPD 2008 Contest Winner) implemented:
- ✓ FLUTE Steiner tree decomposition
- ✓ History-based congestion cost function
- ✓ Adaptive bounding box expansion (25→1000)
- ✓ Range router with 10 congestion intervals
- ✓ Targeted hotspot routing
- ✓ Edge shifting optimization
- ✓ Post-processing refinement stage
- ✓ Multi-threading with pthread
- ✓ Comprehensive logging and profiling

Our implementation has: ~50% of these features

---

## Next Steps

1. **Read SUMMARY.txt** (15 min) - Get the full picture
2. **Read COMPARISON_CHART.txt** (15 min) - Understand gaps
3. **Read MISSING_FEATURES_DETAIL.txt** (20 min) - Technical specs
4. **Debug Phase 4-6** (2-3 hours) - Find unrouted bug
5. **Implement fixes** (Priority order)
6. **Test and verify** - Confirm improvements

---

## File Locations

All analysis documents are in: `/home/justinshao/The_applications_of_algorithms_on_routing_problems/Lab2/`

Implementation files:
- `main.cpp` - Main routing pipeline
- `GridGraph2D.h` - 2D routing graph
- `Preprocessor.h` - Phase 1
- `NetDecomposer.h` - Phase 2
- `PatternRouter.h` - Phase 3
- `RRREngine.h` - Phase 4
- `RoutingAdapter.h` - Helper
- `LayerAssignment.h/.cpp` - Phase 5

---

## Questions & Answers

**Q: Why are there 6,282 unrouted nets?**
A: Routes exist after pattern routing but disappear by final output. RRR or expandPathsToUnitEdges likely culprit.

**Q: How do we match ISPD 2008 reference?**
A: Implement FLUTE + history costs + range router = ~40k TOF (vs. current 101k)

**Q: Why is MST suboptimal?**
A: FLUTE generates near-optimal Steiner trees; MST creates arbitrary topologies worse for congestion.

**Q: What's the quickest path to passing verification?**
A: Fix unrouted bug (2-3 hours) → implements adaptive bbox + maze fallback (1 day) → verify!

---

Generated: May 20, 2024
Project: High-Performance C++14 Global Router for ISPD 2008 Benchmarks
Status: Analysis complete, ready for implementation phase
