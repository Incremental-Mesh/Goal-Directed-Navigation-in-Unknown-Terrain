# Long incremental benchmark — corrected trajectories

**5,199 of 5,200 episodes reached the goal.**

- **R=20:** On the 199 queries solved by all variants, D* Extra Lite — lattice had the lowest measured mean planning time (1,486.9 ms). D* Extra Lite — lattice made the fewest planner collision checks (649.94M).
- **R=50:** On the 200 queries solved by all variants, D* Extra Lite — lattice had the lowest measured mean planning time (1,146.5 ms). Repeated original MeshA* made the fewest planner collision checks (448.33M).
- Across the matched lattice/mesh comparisons, mesh reduced planner collision checks by 55.5% to 65.3%. Median per-query mesh/lattice planning-time ratios ranged from 0.951× to 1.025×.

Ran 50 identical exact-pose queries on each of Labyrinth, ht_0_hightown, Moscow_0_512, and AR0304SR at each visibility radius (20 and 50). All 13 incremental variants used the same start/goal pairs from the [previous long benchmark](legacy_endpoint_50long_R20_R50.txt), the current [base control set](../data/base_control_set.txt) and, for original MeshA*, the current [base mesh](../data/base_mesh_info.txt). Heuristic weight was 1. Each episode starts with a fresh planner and observed map.

The [raw results](long_all_algorithms_R20_R50.txt) retain all statuses and executed primitive IDs. Three timing columns are summed: **Search** is the planner’s reported search + reconstruction; **Planning** is elapsed time inside calls to solve; **Episode** also includes sensing, moving, and cached-plan checks. Episode timing excludes planner/scenario construction and teardown. Planner collision checks exclude those for motion execution and validation of the cached plan. For D* Extra Lite, repair is included in solve time. Six workers overlapped, with planner order rotated per trial; wall-clock differences are load-dependent.

Source revision: e03d9cd; compiler: clang version 19.1.7 with C++17 and release optimization. Git blob IDs for the working-tree input data: base control set dbd48f2268af500ec1fc9b31c457c1795ce5c876, base mesh aab2c945a68fd3828a40bbd79bf2671728ccd31d.

## All trials (200 per row)

| Radius | Planner | Goals reached | Collision checks | Replans | Search (s) | Planning (s) | Episode (s) |
|---:|---|---:|---:|---:|---:|---:|---:|
| 20 | Repeated LBA* (legacy) | 200/200 | 16.22B | 2,484 | 1,540.2 | 2,472.1 | 2,472.2 |
| 20 | Repeated LazyLBA* (legacy) | 200/200 | 1.32B | 2,461 | 1,903.1 | 2,893.2 | 2,893.3 |
| 20 | Repeated original MeshA* | 200/200 | 878.97M | 2,567 | 991.1 | 1,427.3 | 1,427.5 |
| 20 | Repeated revised MeshA* (legacy) | 200/200 | 4.40B | 2,454 | 1,304.6 | 2,202.6 | 2,202.8 |
| 20 | Repeated A* — lattice | 200/200 | 16.55B | 2,397 | 1,026.3 | 1,490.0 | 1,490.1 |
| 20 | Repeated A* — endpoint mesh | 200/200 | 5.79B | 2,397 | 904.0 | 1,357.6 | 1,357.8 |
| 20 | Adaptive A* — lattice | 200/200 | 7.41B | 2,021 | 619.6 | 1,053.8 | 1,053.9 |
| 20 | Adaptive A* — endpoint mesh | 200/200 | 2.62B | 2,021 | 599.5 | 1,037.4 | 1,037.5 |
| 20 | MPAA* — lattice (pose tie-break) | 200/200 | 6.40B | 1,987 | 529.5 | 937.1 | 937.2 |
| 20 | MPAA* — endpoint mesh (pose tie-break) | 200/200 | 2.26B | 1,987 | 508.8 | 914.8 | 914.9 |
| 20 | MPAA* — lattice (FIFO) | 200/200 | 6.54B | 1,952 | 532.6 | 926.1 | 926.2 |
| 20 | MPAA* — endpoint mesh (FIFO) | 200/200 | 2.91B | 2,455 | 633.3 | 1,130.6 | 1,130.7 |
| 20 | D* Extra Lite — lattice | 199/200 | 762.67M | 1,929 | 376.0 | 376.0 | 376.1 |
| 50 | Repeated LBA* (legacy) | 200/200 | 9.82B | 1,033 | 855.5 | 1,254.7 | 1,255.1 |
| 50 | Repeated LazyLBA* (legacy) | 200/200 | 939.83M | 1,058 | 1,195.6 | 1,661.1 | 1,661.3 |
| 50 | Repeated original MeshA* | 200/200 | 448.33M | 978 | 557.1 | 731.5 | 731.8 |
| 50 | Repeated revised MeshA* (legacy) | 200/200 | 2.47B | 988 | 820.0 | 1,224.1 | 1,224.4 |
| 50 | Repeated A* — lattice | 200/200 | 11.08B | 1,047 | 716.3 | 935.3 | 935.6 |
| 50 | Repeated A* — endpoint mesh | 200/200 | 3.85B | 1,047 | 602.7 | 814.7 | 815.0 |
| 50 | Adaptive A* — lattice | 200/200 | 4.89B | 902 | 357.8 | 557.7 | 558.3 |
| 50 | Adaptive A* — endpoint mesh | 200/200 | 1.69B | 902 | 378.5 | 590.2 | 590.5 |
| 50 | MPAA* — lattice (pose tie-break) | 200/200 | 4.81B | 903 | 387.7 | 591.4 | 591.6 |
| 50 | MPAA* — endpoint mesh (pose tie-break) | 200/200 | 1.67B | 903 | 360.9 | 562.6 | 562.9 |
| 50 | MPAA* — lattice (FIFO) | 200/200 | 4.65B | 861 | 363.9 | 549.7 | 550.0 |
| 50 | MPAA* — endpoint mesh (FIFO) | 200/200 | 1.82B | 949 | 369.7 | 572.1 | 572.4 |
| 50 | D* Extra Lite — lattice | 200/200 | 550.21M | 843 | 229.3 | 229.3 | 229.7 |

## Matched lattice vs. endpoint mesh

Each row uses queries solved by both variants. Check reduction is computed from totals. The timing ratio is the median of per-query mesh time divided by lattice time (lower favors mesh). Paths match when the entire executed primitive sequence is identical.

| Radius | Planner | Joint successes | Mesh check reduction | Median mesh / lattice planning time | Identical executed paths |
|---:|---|---:|---:|---:|---:|
| 20 | Repeated A* | 200 | 65.0% | 0.985× | 200/200 |
| 20 | Adaptive A* | 200 | 64.6% | 0.982× | 200/200 |
| 20 | MPAA* (pose tie-break) | 200 | 64.7% | 0.992× | 200/200 |
| 20 | MPAA* (FIFO) | 200 | 55.5% | 1.025× | 131/200 |
| 50 | Repeated A* | 200 | 65.3% | 0.951× | 200/200 |
| 50 | Adaptive A* | 200 | 65.3% | 0.981× | 200/200 |
| 50 | MPAA* (pose tie-break) | 200 | 65.3% | 0.994× | 200/200 |
| 50 | MPAA* (FIFO) | 200 | 60.9% | 0.973× | 129/200 |

## Goal arrivals by map

| Planner | Labyrinth R20 / R50 | ht_0_hightown R20 / R50 | Moscow_0_512 R20 / R50 | AR0304SR R20 / R50 |
|---|---:|---:|---:|---:|
| Repeated LBA* (legacy) | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |
| Repeated LazyLBA* (legacy) | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |
| Repeated original MeshA* | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |
| Repeated revised MeshA* (legacy) | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |
| Repeated A* — lattice | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |
| Repeated A* — endpoint mesh | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |
| Adaptive A* — lattice | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |
| Adaptive A* — endpoint mesh | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |
| MPAA* — lattice (pose tie-break) | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |
| MPAA* — endpoint mesh (pose tie-break) | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |
| MPAA* — lattice (FIFO) | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |
| MPAA* — endpoint mesh (FIFO) | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |
| D* Extra Lite — lattice | 50/50 / 50/50 | 49/50 / 50/50 | 50/50 / 50/50 | 50/50 / 50/50 |

## Episodes that did not reach the goal

| Planner | no path | cycle | blocked | other |
|---|---:|---:|---:|---:|
| D* Extra Lite — lattice | 1 | 0 | 0 | 0 |

On Hightown query 224 at R=20, D* Extra Lite stopped at pose (300, 316, 0) after five moves. Replaying those moves and running both planners from scratch on the resulting observed map reproduced the no-path result (97 forward search steps for endpoint A*; 4,190,127 backward search steps for D* Extra Lite). The executed route reached a pose with no path to the exact goal, even with unknown cells treated as free; the failure was not specific to reusing the D* search tree.

## Travel cost and time on jointly reached queries

This table excludes a query/radius combination from **all** planners if any planner did not reach the goal. Costs use the corrected trajectory lengths; lower planning time is better.

| Radius | Shared queries | Planner | Mean travel cost | Mean planning time (ms) | Mean episode time (ms) |
|---:|---:|---|---:|---:|---:|
| 20 | 199 | Repeated LBA* (legacy) | 138.87 | 12,419.4 | 12,420.0 |
| 20 | 199 | Repeated LazyLBA* (legacy) | 138.61 | 14,534.6 | 14,535.3 |
| 20 | 199 | Repeated original MeshA* | 140.69 | 7,168.1 | 7,168.8 |
| 20 | 199 | Repeated revised MeshA* (legacy) | 138.58 | 11,064.4 | 11,065.2 |
| 20 | 199 | Repeated A* — lattice | 139.87 | 7,484.5 | 7,485.2 |
| 20 | 199 | Repeated A* — endpoint mesh | 139.87 | 6,819.5 | 6,820.1 |
| 20 | 199 | Adaptive A* — lattice | 142.14 | 5,292.2 | 5,292.8 |
| 20 | 199 | Adaptive A* — endpoint mesh | 142.14 | 5,210.2 | 5,210.9 |
| 20 | 199 | MPAA* — lattice (pose tie-break) | 139.85 | 4,706.2 | 4,706.8 |
| 20 | 199 | MPAA* — endpoint mesh (pose tie-break) | 139.85 | 4,594.3 | 4,594.9 |
| 20 | 199 | MPAA* — lattice (FIFO) | 142.10 | 4,651.0 | 4,651.7 |
| 20 | 199 | MPAA* — endpoint mesh (FIFO) | 141.93 | 5,679.0 | 5,679.6 |
| 20 | 199 | D* Extra Lite — lattice | 141.78 | 1,486.9 | 1,487.7 |
| 50 | 200 | Repeated LBA* (legacy) | 120.53 | 6,273.7 | 6,275.3 |
| 50 | 200 | Repeated LazyLBA* (legacy) | 120.35 | 8,305.3 | 8,306.7 |
| 50 | 200 | Repeated original MeshA* | 120.35 | 3,657.5 | 3,659.0 |
| 50 | 200 | Repeated revised MeshA* (legacy) | 120.43 | 6,120.6 | 6,122.2 |
| 50 | 200 | Repeated A* — lattice | 120.39 | 4,676.5 | 4,678.2 |
| 50 | 200 | Repeated A* — endpoint mesh | 120.39 | 4,073.6 | 4,075.1 |
| 50 | 200 | Adaptive A* — lattice | 120.53 | 2,788.7 | 2,791.3 |
| 50 | 200 | Adaptive A* — endpoint mesh | 120.53 | 2,951.2 | 2,952.6 |
| 50 | 200 | MPAA* — lattice (pose tie-break) | 120.48 | 2,956.8 | 2,958.1 |
| 50 | 200 | MPAA* — endpoint mesh (pose tie-break) | 120.48 | 2,813.2 | 2,814.4 |
| 50 | 200 | MPAA* — lattice (FIFO) | 120.41 | 2,748.7 | 2,750.0 |
| 50 | 200 | MPAA* — endpoint mesh (FIFO) | 120.39 | 2,860.5 | 2,861.8 |
| 50 | 200 | D* Extra Lite — lattice | 120.37 | 1,146.5 | 1,148.6 |
