# Project Guidelines

## Overview

VLSI Greedy Channel Router — academic lab project implementing a column-by-column greedy routing algorithm for two-layer channel routing.

## Code Style

- **C++17**, procedural style (no classes/OOP), `snake_case` naming
- Data structures: STL `vector`, `map`, `string`; structs `HSeg` and `VSeg`
- Constants in UPPERCASE (`MAX_TRACKS`)
- Lambda captures with `[&]`
- Comments may be in Chinese
- Python 3 for visualization (`plotter.py`)

## Architecture

Single-file design (`main.cpp`):
1. Parse input (channel width, top/bottom pin arrays, net constraints)
2. Greedy column-by-column track assignment (R1+R6 rules)
3. Merge adjacent horizontal/vertical segments per net
4. Output `.begin`/`.H`/`.V`/`.end` blocks

Key structs: `HSeg{net, x1, x2, y}`, `VSeg{net, x, y1, y2}`

## Build and Test

```bash
make                # Build Lab1 executable (g++ -std=c++17 -g -static -Wall -O3)
make clean          # Remove obj/ and Lab1 binary

./Lab1 testcase/testcase1.txt output1.txt    # Run router
./Lab1 testcase/testcase2.txt output2.txt

# Visualize (requires .venv with matplotlib, numpy)
source .venv/bin/activate
python plotter.py --in_file testcase/testcase1.txt --out_file output1.txt --img_name result1.png
```

## Conventions

- **Input format**: Line 1 = `W epsilon max_cols max_rows`; Line 2 = top pins; Line 3 = bottom pins; remaining = constraint pairs `u v`
- **Output format**: `.begin net_id` / `.H x1 y x2` / `.V x y1 y2` / `.end` blocks, one per net
- **Coordinate system**: Y=0 bottom edge, Y=1..H routing tracks, Y=H+1 top edge; X=column index
- **Track management**: `tracks[]` array maps track index → net occupying it; `find_free_track()` finds lowest available
- Commented-out code in `main.cpp` contains an alternative algorithm (jogging, track merging) — not active
