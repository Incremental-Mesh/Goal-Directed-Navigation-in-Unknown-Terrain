# MeshAStar: incremental motion-primitive planning

This repository compares lattice and endpoint-mesh variants of four incremental planners: Repeated A*, Adaptive A*, Multipath Adaptive A* (MPAA*), and D* Extra Lite. Lattice checks primitive traces separately; endpoint mesh shares checks along common swept-cell traces. D* Extra Lite checks incoming traces backward.

The agent observes a disk of the map, plans to an exact goal pose, executes one whole primitive at a time, and reuses the saved path as long as it remains clear. Unknown cells are treated as free by the planner. Both variants of each planner use the same search settings and unscaled Euclidean distance (weight 1).

## Build

A C++17 compiler is required. Build from the repository root:

~~~sh
make
~~~

On Windows with Clang and an initialized compiler environment, run this in PowerShell:

~~~powershell
$src = (Get-ChildItem src -Filter '*.cpp').FullName
clang++ -std=c++17 -O3 -Wall -Wextra -Werror -I include $src -o mesh_astar.exe
~~~

## Run the long benchmark

~~~sh
./mesh_astar --mode benchmark
~~~

The default [query list](data/long_queries.txt) has 50 exact-pose queries per map for Labyrinth, ht_0_hightown, Moscow_0_512, and AR0304SR. The benchmark runs the eight variants at radii 20 and 50 and writes a new log to res/benchmark.txt. It runs sequentially. Use --suite astar or --suite dstar to select a subset, --out to choose a different log, and --queries to use another query list in the same format.

See [report.md](report.md) for the latest recorded results and raw logs. Those recordings came from parallel workers, so their timings should not be directly compared with a new sequential run.

## Run one query

~~~sh
./mesh_astar --mode repeated-compare --map maps/Labyrinth.map \
  --start "465 637 12" --goal "495 574 5" --visibility-radius 20
~~~

Use --mode repeated-dstar-extra-lite to run the two D* Extra Lite variants instead. The command uses data/base_control_set.txt unless --prim is supplied. Optional --out-prefix controls where the report is written; the default is res/. Neither suite requires a mesh configuration file.

Primitive costs are the lengths of the sampled paths from the origin to the exact grid endpoints. The [control-set exporter](tools/Generating%20control%20set/create_prims_file.py) builds each collision trace by walking the segments between the stored trajectory points.

## Citation

If you use this code or ideas in your research, please cite our AAAI paper:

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
