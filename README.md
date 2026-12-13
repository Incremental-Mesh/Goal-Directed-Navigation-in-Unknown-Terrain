# Goal-Directed Navigation in Unknown Terrain

This project compares the **Mesh** and **lattice** approaches to goal-directed navigation in unknown terrain with motion primitives. An agent must reach a specified grid cell with a given heading while discovering obstacles within a limited visibility range. It treats unknown cells as free, follows short trajectories called motion primitives, and replans when a newly observed obstacle blocks its path.

Lattice search expands poses and checks the full swept trace of each candidate motion primitive. Mesh search expands extended cells `(row, column, configuration)` as in [MeshA*](https://arxiv.org/html/2412.10320#S4). A configuration represents the primitives that share the current trace prefix. Intermediate edges have zero cost, and the final edge charges the primitive's length and records its ID. The benchmark compares both graph types for Repeated A*, Adaptive A*, and Multipath Adaptive A*.

Mesh search uses precomputed configuration transitions and prunes a prefix when each completion is out of bounds or dominated by a known route. Regular extended cells live only in OPEN. Path reconstruction, adaptive heuristic updates, and MPAA* suffix caching use the initial extended cells.

![Animated run of the Multipath Adaptive A* Mesh planner on the Moscow_0_512 map](examples/Moscow_0_512-MPAA_-Mesh.gif)

*MPAA\* navigating the `Moscow_0_512` map with the earlier endpoint-search implementation.*

## Build

Run the commands below in a Linux shell from the repository root. Building the planner requires GNU Make and g++ with C++17 support.

```sh
make
```

## Run the corridor example

In the [example](examples/), the agent travels from left to right along a straight corridor. Run all six A* variants on the same map with the command below.

```sh
./mesh_astar --mode repeated-compare --map examples/corridor.map --start "2 1 0" --goal "2 17 0" --visibility-radius 20
```

All six variants should reach the goal after one planner call at a total cost of 16. The number of moves and primitive IDs can vary because the corridor has several equal-cost paths. The [reference report](examples/result_EndpointComparison.txt) records the earlier endpoint-search implementation.

```text
Status: reached
Final pose: 2 17 0
Replans: 1
Executed cost: 16
```

## Inputs and outputs for a single run

| Option | Value |
| --- | --- |
| `--map` | Path to a MovingAI grid map. The header contains `type octile`, `height`, `width`, and `map`, followed by the rows of the grid. In the [corridor map](examples/corridor.map), `.` marks a free cell and `@` marks a wall. |
| `--start`, `--goal` | Three quoted integers in the order `"row column heading"`. Rows and columns start at zero in the upper-left corner. Heading indices range from 0 to 15. Heading 0 points right in the example. |
| `--visibility-radius` | Nonnegative observation radius in grid cells. |
| `--hidden-obstacles` | Use the input map as known terrain and add this percentage of hidden blocked cells. Accepts values from 0 to 100. |
| `--seed` | Reproducible hidden-obstacle seed, from 0 to 4,294,967,295. Defaults to 42 and requires `--hidden-obstacles`. |
| `--prim` | Motion primitive file. Each record describes the starting heading, relative endpoint and final heading, path length, ID, trajectory points, and cells to check for collisions. Defaults to the [base control set](data/base_control_set.txt). |
| `--out-prefix` | Optional report filename prefix. To write to an existing directory, include a trailing `/` in its path. Defaults to `res/`. |

The `repeated-compare` mode writes `result_EndpointComparison.txt`.

The robot occupies one grid cell (1×1) at every heading. The sensor reveals obstacles within the visibility radius, and motion execution checks every cell traversed by the primitive against the true map. A blocked start cell is reported as `invalid_start`.

Each algorithm reports its status, final pose, number of planner calls (`Replans` includes the first call), number and total cost of executed moves, and the primitive IDs in execution order. `Search steps` counts queue processing at the respective graph granularity (poses for lattice and extended cells for mesh). `Planner collision checks` counts cell queries by the planner. Timings are in seconds. `Search + reconstruction` measures search and path reconstruction, while `Episode wall time` also includes sensing and movement.

### Known map with hidden obstacles

Use `--hidden-obstacles` in either mode to give the planner the input map before its first observation. The simulation blocks a uniformly sampled set of distinct free cells. It rounds the requested share of all free cells to the nearest whole cell and caps the count to keep the start and goal cells free of added obstacles. A run with `--hidden-obstacles 0` uses the known map with no added obstacles. Omitting the option runs the original unknown-map scenario.

The seed and endpoint cells determine the sample for each query. All variants and both radii use the same sample, and the 5% sample is a subset of the 10% sample at the same seed. The sensor reveals added obstacles only inside its visibility disk and the planner remembers them. Motion is checked against the true map, so a primitive that encounters an obstacle beyond sensor range can still end the episode with `blocked`.

## Reproduce the benchmark

The [query list](data/long_queries.txt) contains 200 queries, 50 for each of the four [benchmark maps](maps/). Each data row gives the map name without its extension, a query ID unique within that map, the start pose, and the goal pose. For example, the first row uses `maps/Labyrinth.map`.

```text
Labyrinth 186 465 637 12 495 574 5
```

Run all six planner variants on each query at visibility radii of 20 and 50 cells, for a total of 2,400 episodes.

```sh
./mesh_astar --mode benchmark --suite all --out res/benchmark_1x1.txt
./mesh_astar --mode benchmark --suite all --hidden-obstacles 5 --seed 42 --out res/benchmark_hidden_5pct.txt
./mesh_astar --mode benchmark --suite all --hidden-obstacles 10 --seed 42 --out res/benchmark_hidden_10pct.txt
```

Use `--queries` to supply a query file in the same format. The `all` and `astar` suites run all six variants. Use `--suite repeated` for the Repeated A* pair. Each run overwrites the specified output file. Each episode header identifies the map, query ID, and visibility radius.

The [benchmark report](report.md) summarizes measurements and links to the raw logs.

## Utilities

### Search visualization

The [visualizer](tools/Search%20Visualization/) displays an individual run in a browser. With Node.js installed, build the visualization runner and start its local server.

```sh
vis='tools/Search Visualization'
mkdir -p "$vis/build"
g++ -std=c++17 -O2 -I include "$vis/runner.cpp" \
    src/heap.cpp src/incremental.cpp src/mesh_astar.cpp src/mesh_graph.cpp src/mpaa.cpp \
    src/search_params.cpp src/searching.cpp src/structs.cpp -o "$vis/build/runner"
node "$vis/server.cjs"
```

Open the local URL printed in the terminal. Select **Known map with hidden obstacles** to set the percentage and seed, and use **All observed terrain** to see how added obstacles are revealed during playback. Press Ctrl+C in the terminal to stop the server.

### Control set generation

[Control set generation](tools/Generating%20control%20set/) contains Jupyter notebooks for generating the base and additional primitive sets, a trajectory optimizer, and an export script. The generated sets are available in [data/](data/).

## Code attribution and license

This project uses code from [PathPlanning/MeshAStar](https://github.com/PathPlanning/MeshAStar), released under the MIT License. Copyright (c) 2026 Marat Agranovskiy (PathPlanning). See the [MeshAStar MIT license](LICENSES/MeshAStar-MIT.txt) for the full upstream notice.

## Research references

### Comparing navigation algorithms

Hernandez Ulloa, C., Baier, J. A., & Asin-Acha, R. (2020). Multipath Adaptive A*: Factors That Influence Performance in Goal-Directed Navigation in Unknown Terrain. *IEEE Access*, 8, 116724–116732. [IEEE article](https://ieeexplore.ieee.org/stamp/stamp.jsp?tp=&arnumber=9120005) · [DOI](https://doi.org/10.1109/ACCESS.2020.3003344)

The paper examines how heuristic accuracy affects goal-directed navigation in unknown terrain and provides background for using MPAA* in this benchmark.

### Original MeshA* method

If you use the upstream MeshA* implementation or method in your research, please cite the original paper.

**APA:**

Agranovskiy, M., & Yakovlev, K. (2026). MeshA*: Efficient Path Planning with Motion Primitives. Proceedings of the AAAI Conference on Artificial Intelligence, 40(43), 36785-36792. https://doi.org/10.1609/aaai.v40i43.41004

**BibTeX:**
```bibtex
@article{Agranovskiy_Yakovlev_2026,
  title={MeshA*: Efficient Path Planning with Motion Primitives},
  author={Agranovskiy, Marat and Yakovlev, Konstantin},
  url={https://ojs.aaai.org/index.php/AAAI/article/view/41004},
  DOI={10.1609/aaai.v40i43.41004},
  journal={Proceedings of the AAAI Conference on Artificial Intelligence},
  month={Mar.},
  year={2026},
  number={43},
  volume={40},
  pages={36785-36792}
}
```
