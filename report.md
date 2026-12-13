# Mesh vs lattice by robot footprint

Mesh reduced collision checks by 92.6–94.5% across the 18 planner, footprint, and radius combinations. Median paired search-time ratios ranged from 0.62× to 0.74×, and median paired OPEN step ratios ranged from 10.1× to 12.1×. The arithmetic mean search time was higher for Mesh in all 18 combinations.

All 7,200 episodes cover 200 exact-pose queries on four maps, six planner variants, and visibility radii of 20 and 50 for each of the three robot sizes. The executable was built from commit `e34a05b` with MSVC x64 (`/O2 /GL /LTCG`). Two-query batches ran in up to six concurrent processes. Executed trajectories were independently replayed to check footprint clearance and final poses. Search times can reflect CPU contention.

The robot footprint is an axis-aligned rectangle centered on the pose cell. It covers the same cells at every heading. The sensor reveals terrain inside a disk around the center. Each observed obstacle blocks every center whose footprint would overlap it. Map bounds apply from the start and movement checks the full footprint against the true terrain. A start outside footprint clearance is recorded as `invalid_start` with zero planner calls. Goal occupancy is resolved through normal observations and planning.

[Query list](data/long_queries.txt) · [Raw 1x1 results (gzip)](res/mesh_robot_1x1_R20_R50.txt.gz) · [Raw 3x3 results (gzip)](res/mesh_robot_3x3_R20_R50.txt.gz) · [Raw 5x5 results (gzip)](res/mesh_robot_5x5_R20_R50.txt.gz)

## Outcomes

| Robot | Valid starts / 200 | Goals reached / 2,400 | Invalid starts | No path | Blocked in execution | Other |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1x1 | 200 | 2,400 | 0 | 0 | 0 | 0 |
| 3x3 | 190 | 2,014 | 120 | 266 | 0 | 0 |
| 5x5 | 174 | 1,482 | 312 | 606 | 0 | 0 |

| Robot | Labyrinth | ht_0_hightown | Moscow_0_512 | AR0304SR |
| --- | ---: | ---: | ---: | ---: |
| 1x1 | 50/50 | 50/50 | 50/50 | 50/50 |
| 3x3 | 49/50 | 46/50 | 47/50 | 48/50 |
| 5x5 | 47/50 | 36/50 | 45/50 | 46/50 |

## Visual comparisons

### Paired search time and OPEN work

Each pair uses the same map, query, robot size, planner, and visibility radius. Both variants reached the goal, yielding 122 to 200 pairs per group. The dots show the median ratio and the lines span the 25th to 75th percentiles. The dashed line marks parity.

![Paired Mesh-to-lattice search-time ratios by algorithm, robot size, and visibility radius](res/figures/mesh-paired-time.svg)

![Paired Mesh-to-lattice OPEN search-step ratios by algorithm, robot size, and visibility radius](res/figures/mesh-paired-search-steps.svg)

Search steps measure processing at each graph’s granularity. Lattice processes poses and Mesh processes extended cells. The recorded counter includes goal checks and Mesh cells pruned after removal from OPEN.

### Timing distribution

The median, mean, and upper percentiles show how slow episodes affect the aggregate. Time includes replanning and path reconstruction. The comparison pools algorithms and radii at each footprint and includes all valid starts, including unsuccessful runs.

![Median, mean, 90th and 99th percentile search times for lattice and Mesh at each robot size](res/figures/mesh-time-tail.svg)

### Mean and median search time by map and robot size

Each pair of bars compares lattice and Mesh on the same queries. Both graphs reached the goal for the same robot size, algorithm, map, and visibility radius. The charts pool radii 20 and 50 within each size, and `n` shows the number of matched episodes per bar. For each map and statistic, the vertical scale is shared across the three robot sizes.

#### 1x1

![Mean search time for successful matched episodes by algorithm and map, 1x1 robot](res/figures/mesh-mean-time-by-map-1x1.svg)

![Median search time for successful matched episodes by algorithm and map, 1x1 robot](res/figures/mesh-median-time-by-map-1x1.svg)

#### 3x3

![Mean search time for successful matched episodes by algorithm and map, 3x3 robot](res/figures/mesh-mean-time-by-map-3x3.svg)

![Median search time for successful matched episodes by algorithm and map, 3x3 robot](res/figures/mesh-median-time-by-map-3x3.svg)

#### 5x5

![Mean search time for successful matched episodes by algorithm and map, 5x5 robot](res/figures/mesh-mean-time-by-map-5x5.svg)

![Median search time for successful matched episodes by algorithm and map, 5x5 robot](res/figures/mesh-median-time-by-map-5x5.svg)

### Collision checks, replans, and outcomes

Collision-check reductions use the lattice total as the baseline. Replan ratios use the Mesh total divided by the lattice total for the same group.

![Collision-check reductions and replan ratios by algorithm, footprint, and visibility radius](res/figures/mesh-collision-checks-and-replans.svg)

![Reached goals, unsuccessful runs with a valid start, and invalid starts by map, graph, and robot size](res/figures/mesh-goal-outcomes.svg)

## Mesh and lattice results

Each row contains 200 episodes per variant at one radius. Paired values are lattice / mesh. Search timings sum search and reconstruction across an episode’s planner calls. Medians and means use valid starts, including unsuccessful runs. The time ratio uses pairs that reached the goal in both variants and had positive search times. Ratios below 1 favor mesh. Checks count center-cell queries in the planning map. The final column counts identical executed primitive sequences among pairs that both reached the goal.

### 1x1

| Radius | Planner | Goals reached | Collision checks | Replans | Median search (ms) | Mean search (ms) | Median paired mesh/lattice | Same path / both reached |
| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 20 | Repeated A* | 200 / 200 | 16.55B / 1.13B | 2,397 / 2,490 | 142.7 / 71.1 | 2652.3 / 2740.0 | 0.62× | 8 / 200 |
| 20 | Adaptive A* | 200 / 200 | 7.41B / 484.99M | 2,021 / 2,515 | 127.8 / 83.1 | 1608.1 / 1683.2 | 0.62× | 9 / 200 |
| 20 | MPAA* | 200 / 200 | 6.40B / 472.15M | 1,987 / 2,532 | 136.8 / 80.9 | 1370.1 / 1628.3 | 0.64× | 9 / 200 |
| 50 | Repeated A* | 200 / 200 | 11.08B / 697.94M | 1,047 / 995 | 108.3 / 67.9 | 1587.6 / 1626.2 | 0.65× | 13 / 200 |
| 50 | Adaptive A* | 200 / 200 | 4.89B / 347.15M | 902 / 1,133 | 102.8 / 83.4 | 951.4 / 1119.6 | 0.74× | 11 / 200 |
| 50 | MPAA* | 200 / 200 | 4.81B / 318.04M | 903 / 1,135 | 100.6 / 76.3 | 965.1 / 983.2 | 0.74× | 11 / 200 |

### 3x3

| Radius | Planner | Goals reached | Collision checks | Replans | Median search (ms) | Mean search (ms) | Median paired mesh/lattice | Same path / both reached |
| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 20 | Repeated A* | 167 / 165 | 23.65B / 1.36B | 2,221 / 2,108 | 168.1 / 88.8 | 4376.7 / 4636.3 | 0.62× | 6 / 165 |
| 20 | Adaptive A* | 166 / 167 | 16.33B / 897.21M | 1,705 / 2,265 | 126.1 / 88.5 | 3704.0 / 4477.8 | 0.62× | 6 / 166 |
| 20 | MPAA* | 168 / 167 | 15.73B / 884.22M | 1,854 / 2,244 | 134.2 / 83.5 | 3768.1 / 4383.3 | 0.62× | 6 / 167 |
| 50 | Repeated A* | 169 / 169 | 20.79B / 1.29B | 995 / 947 | 110.0 / 83.2 | 3680.3 / 4417.9 | 0.69× | 8 / 169 |
| 50 | Adaptive A* | 169 / 169 | 15.31B / 979.46M | 883 / 1,038 | 110.0 / 82.3 | 3446.8 / 5026.1 | 0.70× | 9 / 169 |
| 50 | MPAA* | 169 / 169 | 15.44B / 985.65M | 890 / 1,059 | 110.2 / 80.5 | 3696.8 / 4867.3 | 0.72× | 9 / 169 |

### 5x5

| Radius | Planner | Goals reached | Collision checks | Replans | Median search (ms) | Mean search (ms) | Median paired mesh/lattice | Same path / both reached |
| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 20 | Repeated A* | 122 / 122 | 25.17B / 1.53B | 2,145 / 2,202 | 153.5 / 90.2 | 5056.2 / 5444.2 | 0.64× | 6 / 122 |
| 20 | Adaptive A* | 122 / 122 | 15.60B / 895.40M | 1,645 / 2,027 | 118.2 / 67.0 | 4048.7 / 4906.5 | 0.62× | 10 / 122 |
| 20 | MPAA* | 122 / 122 | 14.17B / 882.60M | 1,648 / 2,038 | 121.6 / 73.2 | 3630.5 / 4747.6 | 0.63× | 10 / 122 |
| 50 | Repeated A* | 125 / 125 | 54.18B / 3.90B | 1,314 / 1,373 | 111.3 / 76.4 | 11694.4 / 14135.9 | 0.70× | 8 / 125 |
| 50 | Adaptive A* | 125 / 125 | 29.76B / 2.09B | 1,104 / 1,454 | 104.2 / 86.8 | 7719.8 / 10339.0 | 0.72× | 10 / 125 |
| 50 | MPAA* | 125 / 125 | 27.60B / 1.97B | 1,110 / 1,458 | 116.5 / 78.8 | 7008.6 / 9824.8 | 0.69× | 10 / 125 |

## Reproduce

```sh
make
for robot in 1x1 3x3 5x5; do
    ./mesh_astar --mode benchmark --suite all --robot-size "$robot" --out "res/benchmark_$robot.txt"
done
```

To regenerate the figures from the archived logs, run `node tools/plot_footprint_benchmarks.cjs`.

The earlier endpoint-search measurements are available in the [historical A* logs](res/long_all_algorithms_R20_R50.txt).
