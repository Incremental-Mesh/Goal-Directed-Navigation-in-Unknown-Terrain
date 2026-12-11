# Latest long benchmarks for incremental planning

Mesh reduced collision checks by **64.6–65.3%** for Repeated A*, Adaptive A*, and MPAA*, and by **43.5–45.9%** for D* Extra Lite. All lattice/mesh pairs followed identical paths within each algorithm. The A* mesh variants took **5.4–8.7% less** search time on the median paired query; D* Extra Lite stayed within **1%** of lattice.

## Benchmark setup

The two runs cover **8 planner variants and 3,200 episodes**. Each variant used the same 50 long exact-pose queries per map on Labyrinth, ht_0_hightown, Moscow_0_512, and AR0304SR, at visibility radius 20 and 50. Both runs used corrected base trajectories and unscaled Euclidean distance (weight 1). The six A* variants used the same pose tie-break.

**Search time** is the internal timer summed over an episode’s replans. The tables show the median and arithmetic mean across all 200 episodes per row. The timer excludes per-search setup and cleanup. Neither includes sensing, executing motion, or validating the saved plan outside the planner. Collision checks and replans are totals; M and B denote millions and billions.

[Benchmark query list](data/long_queries.txt) · [Raw A* results](res/long_all_algorithms_R20_R50.txt) · [Raw D* Extra Lite results](res/dstar_extra_lite_50long_R20_R50.txt)

## Radius 20

| Algorithm | Variant | Goals reached | Collision checks | Replans | Median search time (ms) | Mean search time (ms) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Repeated A* | Lattice | 200/200 | 16.55B | 2,397 | 302.5 | 5,131.6 |
| Repeated A* | Mesh | 200/200 | 5.79B | 2,397 | 295.5 | 4,520.2 |
| Adaptive A* | Lattice | 200/200 | 7.41B | 2,021 | 260.6 | 3,098.1 |
| Adaptive A* | Mesh | 200/200 | 2.62B | 2,021 | 268.9 | 2,997.6 |
| MPAA* | Lattice | 200/200 | 6.40B | 1,987 | 289.2 | 2,647.6 |
| MPAA* | Mesh | 200/200 | 2.26B | 1,987 | 275.5 | 2,544.2 |
| D* Extra Lite | Lattice | 199/200 | 762.67M | 1,929 | 249.9 | 985.7 |
| D* Extra Lite | Mesh | 199/200 | 412.53M | 1,929 | 242.1 | 999.8 |

## Radius 50

| Algorithm | Variant | Goals reached | Collision checks | Replans | Median search time (ms) | Mean search time (ms) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Repeated A* | Lattice | 200/200 | 11.08B | 1,047 | 217.7 | 3,581.7 |
| Repeated A* | Mesh | 200/200 | 3.85B | 1,047 | 217.8 | 3,013.6 |
| Adaptive A* | Lattice | 200/200 | 4.89B | 902 | 236.2 | 1,789.2 |
| Adaptive A* | Mesh | 200/200 | 1.69B | 902 | 239.2 | 1,892.4 |
| MPAA* | Lattice | 200/200 | 4.81B | 903 | 267.0 | 1,938.7 |
| MPAA* | Mesh | 200/200 | 1.67B | 903 | 233.4 | 1,804.6 |
| D* Extra Lite | Lattice | 200/200 | 550.21M | 843 | 206.6 | 726.3 |
| D* Extra Lite | Mesh | 200/200 | 310.83M | 843 | 208.8 | 698.9 |

## Mesh vs. lattice by algorithm and radius

Check reduction is based on the total collision checks. The time ratio is the median of the **per-query** mesh/lattice search time ratios, not the ratio of the two medians shown above. A ratio below 1.0 favors mesh.

| Algorithm | Radius | Mesh check reduction | Median search time ratio |
| --- | ---: | ---: | ---: |
| Repeated A* | 20 | 65.0% | 0.940× |
| Adaptive A* | 20 | 64.6% | 0.938× |
| MPAA* | 20 | 64.7% | 0.946× |
| D* Extra Lite | 20 | 45.9% | 1.005× |
| Repeated A* | 50 | 65.3% | 0.913× |
| Adaptive A* | 50 | 65.3% | 0.932× |
| MPAA* | 50 | 65.3% | 0.920× |
| D* Extra Lite | 50 | 43.5% | 1.009× |

Both D* Extra Lite variants returned `no_path` on Hightown query 224 at radius 20, stopping at the same pose `(300, 316, 0)`. The other 399 queries reached the goal for both variants.
