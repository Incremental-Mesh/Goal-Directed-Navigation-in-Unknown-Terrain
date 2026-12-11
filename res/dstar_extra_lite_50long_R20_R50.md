# D* Extra Lite: lattice vs. endpoint mesh on long queries

**800 episodes: 400 paired queries.** Each variant ran 50 exact-pose queries per map on Labyrinth, ht_0_hightown, Moscow_0_512, and AR0304SR at both visibility radii, 20 and 50.

Across all pairs, **400/400 outcomes**, **400/400 executed primitive sequences**, and **400/400 search-step counts** matched.

| Radius | Goals reached (lattice → mesh) | Collision checks (lattice → mesh) | Check reduction | Total planning time (lattice → mesh) | Median mesh / lattice planning time |
|---:|---:|---:|---:|---:|---:|
| 20 | 199/200 → 199/200 | 762.67M → 412.53M | 45.9% | 197.1 → 200.0 s | 1.005× |
| 50 | 200/200 → 200/200 | 550.21M → 310.83M | 43.5% | 145.3 → 139.8 s | 1.009× |

## By map

All totals include unsuccessful episodes. The ratio is paired by query; below 1.0 favors mesh.

| Map | Radius | Goals reached (lattice → mesh) | Collision checks (lattice → mesh) | Planning time (lattice → mesh) | Median mesh / lattice |
|---|---:|---:|---:|---:|---:|
| Labyrinth | 20 | 50/50 → 50/50 | 116.26M → 62.01M | 27.2 → 32.4 s | 1.020× |
| Labyrinth | 50 | 50/50 → 50/50 | 119.79M → 65.69M | 32.8 → 32.3 s | 1.010× |
| ht_0_hightown | 20 | 49/50 → 49/50 | 452.42M → 248.32M | 129.3 → 126.1 s | 1.002× |
| ht_0_hightown | 50 | 50/50 → 50/50 | 236.91M → 142.56M | 66.2 → 64.1 s | 1.003× |
| Moscow_0_512 | 20 | 50/50 → 50/50 | 81.67M → 42.19M | 14.7 → 15.0 s | 1.012× |
| Moscow_0_512 | 50 | 50/50 → 50/50 | 67.68M → 34.47M | 12.9 → 12.8 s | 1.012× |
| AR0304SR | 20 | 50/50 → 50/50 | 112.32M → 60.02M | 25.9 → 26.5 s | 1.000× |
| AR0304SR | 50 | 50/50 → 50/50 | 125.84M → 68.12M | 33.4 → 30.5 s | 1.009× |

## Outcomes and repair

| Metric | Pairs that agree |
|---|---:|
| Status | 400/400 |
| Final pose | 400/400 |
| Executed path | 400/400 |
| Executed cost | 400/400 |
| Replans | 400/400 |
| Search steps | 400/400 |
| Cut nodes | 400/400 |
| Reopened seeds | 400/400 |

Non-arrivals:

- ht_0_hightown query 224, R=20: lattice **no_path** at (300, 316, 0); mesh **no_path** at (300, 316, 0).

## Method

The run used the same start/goal poses as the [long benchmark query list](../data/long_queries.txt), the [base control set](../data/base_control_set.txt), and unscaled Euclidean distance. Each episode received a fresh planner and observed map. Both variants use the same search tree, tie-breaking, obstacle handling, and repair. Only the backward predecessor collision checks differ.

**Planning time** is time inside calls to solve, including repair and path reconstruction; it excludes constructor work, building the mesh, sensing, executing motion, and checking the cached plan. **Planner collision checks** count occupancy probes within the planner, including repair, and exclude sensing, execution and validation of the cached plan. Four workers overlapped; the order within each pair alternated. Timings are wall-clock measurements and affected by host load. [Raw episode results](dstar_extra_lite_50long_R20_R50.txt) also include episode time and the executed primitive IDs.

Source revision: 07b218b; clang version 19.1.7 with C++17 and release optimization. Git blob IDs: base control set dbd48f2268af500ec1fc9b31c457c1795ce5c876. The recorded query source was the earlier benchmark log; its poses are preserved in the query list above.
