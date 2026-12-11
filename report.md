# Lattice vs. endpoint mesh in repeated planning

The endpoint mesh reduced collision checks by **62–63%** across Repeated A*, Adaptive A*, and MPAA*. Within each lattice/mesh pair in the larger benchmark, the planners had the same outcomes, executed paths, search steps, and number of replans. The collision-check savings therefore reflect shared-prefix checking rather than a change in which states were searched.

## Benchmark setup

Both runs used the shared legacy A* engine, the base control set, exact pose goals, heuristic weight 1, and a pose-based tie-break. The maps were Labyrinth, ht_0_hightown, Moscow_0_512, and AR0304SR. Visibility radii were 20 and 50 cells. The endpoint mesh was compiled before timing.

Each table reports totals as **lattice → mesh**. **Search + reconstruction** excludes search-tree setup and cleanup; **planning wall time** includes them. Neither timer includes sensing or executing motion primitives. M and B denote millions and billions of collision checks.

## Configured benchmark: six jointly solved longer queries

The [raw report](res/legacy_endpoint_full_R20_R50.txt) contains 576 episodes: 40 configured queries and eight longer queries, each tested at both radii with all six planner variants. The table covers the six longer queries solved by every variant at both radii. The two other longer queries returned `no_path` for every variant at both radii and are retained in the raw report.

| Planner | Radius | Collision checks | Search + reconstruction | Planning wall time |
|---|---:|---:|---:|---:|
| Repeated A* | 20 | 22.86M → 8.63M | 528 → 467 ms | 2.258 → 2.238 s |
| Adaptive A* | 20 | 17.22M → 6.47M | 434 → 394 ms | 2.199 → 2.150 s |
| MPAA* | 20 | 17.09M → 6.42M | 446 → 397 ms | 2.216 → 2.186 s |
| Repeated A* | 50 | 16.35M → 6.04M | 405 → 324 ms | 1.023 → 0.932 s |
| Adaptive A* | 50 | 16.31M → 6.03M | 403 → 365 ms | 1.025 → 0.988 s |
| MPAA* | 50 | 16.31M → 6.03M | 402 → 381 ms | 1.038 → 1.025 s |

## Expanded benchmark: 50 long queries per map

The [raw report](res/legacy_endpoint_50long_R20_R50.txt) contains 2,400 episodes: 200 queries, two radii, and six planner variants. Queries were sampled across three straight-line distance bands from 55 to under 135 cells and screened for exact-pose reachability on a fully known crop. No partial-map result was used to select queries. Every episode reached its goal.

| Planner | Radius | Collision checks | Search + reconstruction | Planning wall time |
|---|---:|---:|---:|---:|
| Repeated A* | 20 | 16.43B → 6.16B | 631.3 → 567.3 s | 928.5 → 859.4 s |
| Adaptive A* | 20 | 6.98B → 2.63B | 302.8 → 326.8 s | 554.8 → 595.5 s |
| MPAA* | 20 | 6.50B → 2.45B | 318.1 → 290.0 s | 574.2 → 542.1 s |
| Repeated A* | 50 | 13.45B → 4.98B | 443.9 → 417.9 s | 580.7 → 557.3 s |
| Adaptive A* | 50 | 5.52B → 2.05B | 257.3 → 245.4 s | 394.9 → 383.1 s |
| MPAA* | 50 | 5.28B → 1.96B | 227.7 → 233.8 s | 353.9 → 367.7 s |

Across the six planner/radius groups, the median paired query took **7–9% less search + reconstruction time** and **2–3% less planning wall time** with mesh. The summed timings did not always favor mesh: Adaptive A* at radius 20 and MPAA* at radius 50 were exceptions. A few long episodes and overlapping benchmark workers make those timing totals load-dependent. The collision-check reduction is the more reliable comparison.
