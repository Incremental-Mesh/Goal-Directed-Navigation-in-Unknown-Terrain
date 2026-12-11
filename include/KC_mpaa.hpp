#pragma once

#include "KC_searching.hpp"

#include <unordered_map>

struct StateLatticeParams;

// A common endpoint search engine for an exact goal on a fixed-size map.
// In adaptive modes, traversable cells may become blocked between calls
// with the same goal, but not the reverse.
class EndpointAstar {
public:
    enum class Successors { Lattice, Mesh };
    enum class Mode { Repeated, Adaptive, Multipath };
    enum class TieBreak { FIFO, Pose };

    EndpointAstar(Map &map, ControlSet &controls, Successors successors,
                  Mode mode = Mode::Multipath, TieBreak tie_break = TieBreak::FIFO);
    void solve(const Vertex *start, const Vertex *finish);

    const char *const name;
    vector<int> path;
    bool is_solved = false;
    double cost_path = -1.0;
    double total_runtime = 0.0;
    int steps = 0;
    int checked_cells = 0;
    size_t suffix_reuses = 0; // Successful early stops since the goal was set.

private:
    int key(const Vertex &v) const;
    Vertex pose(int state) const;
    double heuristic(int state) const;
    bool reusable_suffix(int state, StateLatticeParams &params, vector<int> &suffix);
    void search(const Vertex *start, const Vertex *finish);

    Map &map;
    ControlSet &controls;
    const Successors successors;
    const Mode mode;
    const TieBreak tie_break;
    double distance_scale = 0.0;
    int goal = -1;
    std::unordered_map<int, double> learned;
    std::unordered_map<int, int> next_primitive;
};

// Keep the existing basic MPAA* entry point and its FIFO defaults.
using MultipathAdaptiveAstar = EndpointAstar;
