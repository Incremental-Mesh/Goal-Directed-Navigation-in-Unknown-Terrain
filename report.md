# Mesh vs lattice with a 1×1 robot

Across the six algorithm and radius combinations, Mesh used 92.6–93.7% fewer collision checks. Its median paired search time was 0.62–0.74× the lattice time, and its median paired OPEN step count was 10.5–12.1× the lattice count. Mean search time was higher for Mesh in all six combinations.

All 2,400 episodes reached the goal. The benchmark covers 200 exact-pose queries, 50 on each of four maps, with six planner variants and visibility radii of 20 and 50 cells. The measurements come from commit `e34a05b`, built with MSVC x64 (`/O2 /GL /LTCG`). Two-query batches ran in up to six concurrent processes, so search times can reflect CPU contention. Executed trajectories were independently replayed to check clearance and final poses.

The robot occupies one grid cell. The sensor reveals terrain inside a disk around that cell, and execution checks the cells traversed by each primitive against the true map. An occupied start cell produces `invalid_start` with zero planner calls.

[Query list](data/long_queries.txt) · [Raw 1×1 results (gzip)](res/mesh_robot_1x1_R20_R50.txt.gz)

## Visual comparisons

### Paired search time and OPEN work

Each pair uses the same map, query, algorithm, and visibility radius. Both variants reached the goal in all 200 pairs per group. The dots show the median ratio, the horizontal lines span the 25th to 75th percentiles, and the dashed line marks parity.

![Paired Mesh-to-lattice search-time ratios by algorithm and visibility radius](res/figures/mesh-paired-time.svg)

![Paired Mesh-to-lattice OPEN search-step ratios by algorithm and visibility radius](res/figures/mesh-paired-search-steps.svg)

Search steps measure processing at each graph’s granularity. Lattice processes poses and Mesh processes extended cells. The recorded counter includes goal checks and Mesh cells pruned after removal from OPEN.

### Timing distribution

The median, mean, and upper percentiles show how slow episodes affect each algorithm’s aggregate. For each algorithm, the chart pools successful pairs across maps and visibility radii. Time includes search and path reconstruction across every planner call.

![Median, mean, 90th and 99th percentile search times for lattice and Mesh by algorithm](res/figures/mesh-time-tail.svg)

### Mean and median search time by map

Each pair of bars compares lattice and Mesh on successful matched episodes for the same algorithm and map, pooling radii 20 and 50. Each bar summarizes 100 episodes.

![Mean search time for successful matched episodes by algorithm and map, 1×1 robot](res/figures/mesh-mean-time-by-map-1x1.svg)

![Median search time for successful matched episodes by algorithm and map, 1×1 robot](res/figures/mesh-median-time-by-map-1x1.svg)

### Mean and median search time across all maps

The pooled charts combine all four maps and both visibility radii. Each algorithm contributes 400 pairs in which both variants reached the goal. The mean and median are computed over the individual episodes for each graph.

![Mean search time for successful matched episodes pooled across all four maps, 1×1 robot](res/figures/mesh-mean-time-all-maps-1x1.svg)

![Median search time for successful matched episodes pooled across all four maps, 1×1 robot](res/figures/mesh-median-time-all-maps-1x1.svg)

### Collision checks and replans

Collision-check reductions use the lattice total as the baseline. Replan ratios use the Mesh total divided by the lattice total for the same group.

![Collision-check reductions and replan ratios by algorithm and visibility radius](res/figures/mesh-collision-checks-and-replans.svg)

## Mesh and lattice results

Each row contains 200 successful episodes per variant at one radius. Paired values are lattice / Mesh. Search timings sum search and reconstruction across an episode’s planner calls. The time ratio divides Mesh time by lattice time for each successful pair with positive search times. Checks count cell queries in the planning map. The final column counts pairs that executed identical primitive sequences.

| Radius | Planner | Goals reached | Collision checks | Replans | Median search (ms) | Mean search (ms) | Median paired Mesh/lattice | Same path / both reached |
| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 20 | Repeated A* | 200 / 200 | 16.55B / 1.13B | 2,397 / 2,490 | 142.7 / 71.1 | 2652.3 / 2740.0 | 0.62× | 8 / 200 |
| 20 | Adaptive A* | 200 / 200 | 7.41B / 484.99M | 2,021 / 2,515 | 127.8 / 83.1 | 1608.1 / 1683.2 | 0.62× | 9 / 200 |
| 20 | MPAA* | 200 / 200 | 6.40B / 472.15M | 1,987 / 2,532 | 136.8 / 80.9 | 1370.1 / 1628.3 | 0.64× | 9 / 200 |
| 50 | Repeated A* | 200 / 200 | 11.08B / 697.94M | 1,047 / 995 | 108.3 / 67.9 | 1587.6 / 1626.2 | 0.65× | 13 / 200 |
| 50 | Adaptive A* | 200 / 200 | 4.89B / 347.15M | 902 / 1,133 | 102.8 / 83.4 | 951.4 / 1119.6 | 0.74× | 11 / 200 |
| 50 | MPAA* | 200 / 200 | 4.81B / 318.04M | 903 / 1,135 | 100.6 / 76.3 | 965.1 / 983.2 | 0.74× | 11 / 200 |

## Known map with hidden obstacles

The planner starts with the original map. The simulation blocks a uniformly sampled set of distinct free cells, leaving the start and goal cells available. All planner variants and both radii use the same obstacle layout for each query. The 5% and 10% runs both use seed 42, so the 5% sample is a subset of the 10% sample. Added obstacles become known to the planner when sensed within its visibility disk.

The test uses the same 200 queries, six planner variants, and two radii as the unknown-map benchmark above. The executable was built with MSVC x64 (`/O2 /GL /LTCG`). Three-query batches ran in up to six concurrent processes, so search timings can reflect CPU contention. All 4,800 recorded trajectories were replayed against the generated maps to verify clearance and final poses.

[Raw 5% results (gzip)](res/mesh_hidden_obstacles_5pct_R20_R50.txt.gz) · [Raw 10% results (gzip)](res/mesh_hidden_obstacles_10pct_R20_R50.txt.gz)

### Goal outcomes

All variants and radii reached the same set of queries at each density. The 5% runs reached 174 of 200 queries per variant and radius (87.0%). The 10% runs reached 137 of 200 (68.5%). Each other episode ended with `no_path`.

| Map | Goals reached at 5% | Goals reached at 10% |
| --- | ---: | ---: |
| Labyrinth | 528 / 600 | 420 / 600 |
| ht_0_hightown | 552 / 600 | 432 / 600 |
| Moscow_0_512 | 480 / 600 | 360 / 600 |
| AR0304SR | 528 / 600 | 432 / 600 |
| **Total** | **2,088 / 2,400** | **1,644 / 2,400** |

### Search time and work on successful pairs

Each row includes 200 episodes per graph for the given algorithm and radius. The time and work columns use only pairs where both graphs reached the goal. The mean and median include search and reconstruction across all planner calls in an episode. Ratios are medians of the per-query Mesh-to-lattice ratios. The checks column uses the total lattice collision checks as its baseline. OPEN steps count poses for lattice and extended cells for Mesh.

Mesh used 92.0–94.2% fewer collision checks across the twelve groups, and its median paired search time was 0.67–0.83× the lattice time. Its median paired OPEN step count was 8.53–11.60× the lattice count. Mesh had a lower arithmetic mean search time in nine groups.

| Hidden obstacles | Radius | Algorithm | Reached (lattice / Mesh) | Successful pairs | Mean ms (lattice / Mesh) | Median ms (lattice / Mesh) | Median time ratio | Median OPEN step ratio | Fewer collision checks |
| ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 5% | 20 | Repeated A* | 174 / 174 | 174 | 383.7 / 395.8 | 122.7 / 82.1 | 0.74× | 11.60× | 93.0% |
| 5% | 20 | Adaptive A* | 174 / 174 | 174 | 247.8 / 228.5 | 88.8 / 54.6 | 0.73× | 10.48× | 93.8% |
| 5% | 20 | MPAA* | 174 / 174 | 174 | 221.6 / 200.9 | 89.4 / 54.4 | 0.72× | 10.82× | 93.6% |
| 5% | 50 | Repeated A* | 174 / 174 | 174 | 319.6 / 363.2 | 99.4 / 72.2 | 0.78× | 11.27× | 92.0% |
| 5% | 50 | Adaptive A* | 174 / 174 | 174 | 231.1 / 206.6 | 85.4 / 62.9 | 0.76× | 10.10× | 93.3% |
| 5% | 50 | MPAA* | 174 / 174 | 174 | 222.8 / 219.4 | 88.8 / 66.7 | 0.81× | 10.27× | 93.1% |
| 10% | 20 | Repeated A* | 137 / 137 | 137 | 545.7 / 557.1 | 156.6 / 125.0 | 0.72× | 11.25× | 92.9% |
| 10% | 20 | Adaptive A* | 137 / 137 | 137 | 312.4 / 259.7 | 114.8 / 78.1 | 0.67× | 8.97× | 94.2% |
| 10% | 20 | MPAA* | 137 / 137 | 137 | 277.6 / 233.6 | 115.4 / 77.4 | 0.68× | 9.30× | 93.8% |
| 10% | 50 | Repeated A* | 137 / 137 | 137 | 346.7 / 343.0 | 100.8 / 71.3 | 0.79× | 10.07× | 92.1% |
| 10% | 50 | Adaptive A* | 137 / 137 | 137 | 222.3 / 215.9 | 84.4 / 60.6 | 0.81× | 8.53× | 93.3% |
| 10% | 50 | MPAA* | 137 / 137 | 137 | 214.7 / 211.4 | 77.8 / 62.1 | 0.83× | 8.68× | 93.1% |

## Reproduce

```sh
make
./mesh_astar --mode benchmark --suite all --out res/benchmark_1x1.txt
./mesh_astar --mode benchmark --suite all --hidden-obstacles 5 --seed 42 --out res/benchmark_hidden_5pct.txt
./mesh_astar --mode benchmark --suite all --hidden-obstacles 10 --seed 42 --out res/benchmark_hidden_10pct.txt
```

To regenerate the unknown-map figures from the archived log, run `node tools/plot_footprint_benchmarks.cjs`.

The earlier endpoint-search measurements are available in the [historical A* logs](res/long_all_algorithms_R20_R50.txt).
