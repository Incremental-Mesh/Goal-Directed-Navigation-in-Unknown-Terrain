# Goal-Directed Navigation in Unknown Terrain

This project compares the **Mesh** and **lattice** approaches to goal-directed navigation in unknown terrain with motion primitives. An agent must reach a specified grid cell with a given heading while discovering obstacles within a limited visibility range. It treats unknown cells as free, follows short trajectories called motion primitives, and replans when a newly observed obstacle blocks its path.

Lattice search expands poses and checks the full swept trace of each candidate motion primitive. Mesh search expands extended cells `(row, column, configuration)` as in [MeshA*](https://arxiv.org/html/2412.10320#S4). A configuration represents the primitives that share the current trace prefix. Intermediate edges have zero cost, and the final edge charges the primitive's length and records its ID. Repeated A*, Adaptive A*, and Multipath Adaptive A* search forward. D* Extra Lite searches the same mesh graph backward and repairs its search tree when cells change.

Forward mesh search uses precomputed configuration transitions and prunes a prefix when each completion is out of bounds or dominated by a known route. Regular extended cells live only in OPEN. Path reconstruction, adaptive heuristic updates, and MPAA* suffix caching use the initial extended cells. D* Extra Lite retains intermediate labels so that occupancy changes can invalidate the branches that cross those cells.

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
| `--robot-size` | Centered, axis-aligned footprint in `widthxheight` cells. Dimensions must be positive and odd. Defaults to `1x1`. |
| `--prim` | Motion primitive file. Each record describes the starting heading, relative endpoint and final heading, path length, ID, trajectory points, and cells to check for collisions. Defaults to the [base control set](data/base_control_set.txt). |
| `--out-prefix` | Optional report filename prefix. To write to an existing directory, include a trailing `/` in its path. Defaults to `res/`. |

The `repeated-compare` mode writes `result_EndpointComparison.txt`. To compare both D* Extra Lite variants on the same inputs, change the mode to `repeated-dstar-extra-lite` and open `result_DStarExtraLite.txt` in the output directory.

The footprint stays aligned to the grid at every heading. The known map bounds block any footprint that extends beyond the map. A terrain obstacle blocks overlapping robot centers once the sensor observes that obstacle. Execution checks the whole footprint against the true map. An obstructed initial footprint is reported as `invalid_start`.

Each algorithm reports its status, final pose, number of planner calls (`Replans` includes the first call), number and total cost of executed moves, and the primitive IDs in execution order. `Search steps` counts queue processing at the respective graph granularity (poses for lattice and extended cells for mesh). `Planner collision checks` counts cell queries by the planner. Timings are in seconds. `Search + reconstruction` measures search and path reconstruction, while `Episode wall time` also includes sensing and movement.

## Reproduce the benchmark

The [query list](data/long_queries.txt) contains 200 queries, 50 for each of the four [benchmark maps](maps/). Each data row gives the map name without its extension, a query ID unique within that map, the start pose, and the goal pose. For example, the first row uses `maps/Labyrinth.map`.

```text
Labyrinth 186 465 637 12 495 574 5
```

Run all eight planner variants sequentially on each query at visibility range of 20 and 50 cells, for a total of 3,200 episodes.

```sh
for robot in 1x1 3x3 5x5; do
    ./mesh_astar --mode benchmark --robot-size "$robot" --out "res/benchmark_$robot.txt"
done
```

Use `--queries` to supply a query file in the same format. Use `--suite astar` for the six A* variants, `--suite repeated` for the Repeated A* pair, or `--suite dstar` for the two D* Extra Lite variants. Each run overwrites the specified output file. Each episode header identifies the map, query ID, and visibility radius.

The [benchmark report](report.md) summarizes measurements and links to the raw logs.

## Utilities

### Search visualization

The [visualizer](tools/Search%20Visualization/) displays an individual run in a browser and offers `1x1`, `3x3`, and `5x5` footprints. With Node.js installed, build the visualization runner and start its local server.

```sh
vis='tools/Search Visualization'
mkdir -p "$vis/build"
g++ -std=c++17 -O2 -I include "$vis/runner.cpp" \
    src/dstar_extra_lite.cpp src/heap.cpp src/incremental.cpp \
    src/mesh_astar.cpp src/mesh_dstar.cpp src/mesh_graph.cpp src/mpaa.cpp \
    src/search_params.cpp src/searching.cpp src/structs.cpp -o "$vis/build/runner"
node "$vis/server.cjs"
```

Open the local URL printed in the terminal. Press Ctrl+C in the terminal to stop the server.

### Control set generation

[Control set generation](tools/Generating%20control%20set/) contains Jupyter notebooks for generating the base and additional primitive sets, a trajectory optimizer, and an export script. The generated sets are available in [data/](data/).

## Code attribution and license

This project uses code from [PathPlanning/MeshAStar](https://github.com/PathPlanning/MeshAStar), released under the MIT License. Copyright (c) 2026 Marat Agranovskiy (PathPlanning). See the [MeshAStar MIT license](LICENSES/MeshAStar-MIT.txt) for the full upstream notice.

## Research references

### Comparing navigation algorithms

Hernandez Ulloa, C., Baier, J. A., & Asin-Acha, R. (2020). Multipath Adaptive A*: Factors That Influence Performance in Goal-Directed Navigation in Unknown Terrain. *IEEE Access*, 8, 116724–116732. [IEEE article](https://ieeexplore.ieee.org/stamp/stamp.jsp?tp=&arnumber=9120005) · [DOI](https://doi.org/10.1109/ACCESS.2020.3003344)

The paper compares MPAA*, D* Lite, and D* Extra Lite and examines how heuristic accuracy affects their relative performance. It provides background for the choice of planners in this repository’s Mesh–lattice comparison.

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
