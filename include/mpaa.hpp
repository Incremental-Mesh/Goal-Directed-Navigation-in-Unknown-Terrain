#pragma once

#include "searching.hpp"
#include "mesh_graph.hpp"

#include <unordered_map>

struct StateLatticeParams;

// Replanning to an exact pose on a fixed-size map.
// In adaptive modes, traversable cells may become blocked between calls
// with the same goal, but not the reverse.
class EndpointAstar {
public:
    enum class Successors { Lattice, Mesh };
    enum class Mode { Repeated, Adaptive, Multipath };

    EndpointAstar(Map &map, ControlSet &controls, Successors successors,
                  Mode mode = Mode::Multipath);
    void solve(const Vertex *start, const Vertex *finish);

    const char *const name;
    vector<int> path;
    bool is_solved = false;
    double cost_path = -1.0;
    double total_runtime = 0.0;
    std::int64_t steps = 0, checked_cells = 0;
    size_t suffix_reuses = 0; // Successful early stops since the goal was set.

private:
    int key(const Vertex &v) const;
    Vertex pose(int state) const;
    double heuristic(int state) const;
    bool reusable_suffix(int state, StateLatticeParams &params, vector<int> &suffix);
    void search(const Vertex *start);
    void search_mesh(const Vertex &start, const Vertex &finish);
    double mesh_heuristic(MeshState state, const Vertex &finish) const;
    bool reusable_mesh_suffix(MeshState::Id state, MeshState::Id target,
                              const Vertex &finish, vector<int> &suffix);

    struct MeshLink {
        MeshState::Id next;
        int primitive;
    };

    Map &map;
    ControlSet &controls;
    const Mode mode;
    int goal = -1;
    std::unordered_map<int, double> learned;
    std::unordered_map<int, int> next_primitive;
    const MeshGraph *mesh = nullptr;
    std::unordered_map<MeshState::Id, double> mesh_learned;
    std::unordered_map<MeshState::Id, MeshLink> mesh_suffix;
};
