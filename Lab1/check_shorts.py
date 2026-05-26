#!/usr/bin/env python3
"""Check for V-shorts and H-shorts in channel routing output."""
import sys
from collections import defaultdict

def parse_output(filename):
    h_segs = []  # (net, x1, y, x2)
    v_segs = []  # (net, x, y1, y2)
    current_net = None
    with open(filename) as f:
        for line in f:
            parts = line.strip().split()
            if not parts:
                continue
            if parts[0] == '.begin':
                current_net = int(parts[1])
            elif parts[0] == '.end':
                current_net = None
            elif parts[0] == '.H' and current_net is not None:
                x1, y, x2 = int(parts[1]), int(parts[2]), int(parts[3])
                h_segs.append((current_net, min(x1,x2), y, max(x1,x2)))
            elif parts[0] == '.V' and current_net is not None:
                x, y1, y2 = int(parts[1]), int(parts[2]), int(parts[3])
                v_segs.append((current_net, x, min(y1,y2), max(y1,y2)))
    return h_segs, v_segs

def check(filename):
    h_segs, v_segs = parse_output(filename)
    
    # V-shorts: two vertical segs of different nets at same x, overlapping y
    v_by_col = defaultdict(list)
    for net, x, y1, y2 in v_segs:
        v_by_col[x].append((net, y1, y2))
    
    v_shorts = 0
    for x, segs in v_by_col.items():
        for i in range(len(segs)):
            for j in range(i+1, len(segs)):
                n1, y1a, y1b = segs[i]
                n2, y2a, y2b = segs[j]
                if n1 != n2:
                    overlap = min(y1b, y2b) - max(y1a, y2a)
                    if overlap >= 0:
                        v_shorts += 1
                        print(f"  V-short: net {n1} [{y1a},{y1b}] vs net {n2} [{y2a},{y2b}] at col {x}")
    
    # H-shorts: two horizontal segs of different nets at same y, overlapping x
    h_by_track = defaultdict(list)
    for net, x1, y, x2 in h_segs:
        h_by_track[y].append((net, x1, x2))
    
    h_shorts = 0
    for y, segs in h_by_track.items():
        for i in range(len(segs)):
            for j in range(i+1, len(segs)):
                n1, x1a, x1b = segs[i]
                n2, x2a, x2b = segs[j]
                if n1 != n2:
                    overlap = min(x1b, x2b) - max(x1a, x2a)
                    if overlap >= 0:
                        h_shorts += 1
                        print(f"  H-short: net {n1} [{x1a},{x1b}] vs net {n2} [{x2a},{x2b}] at track {y}")
    
    print(f"{filename}: V-shorts={v_shorts}, H-shorts={h_shorts}")

for f in sys.argv[1:]:
    check(f)
