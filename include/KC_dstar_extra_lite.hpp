#pragma once

#include "KC_searching.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <unordered_set>

#include "common.hpp"

// Both predecessor generators search the directed motion-primitive lattice.
// The map and control set must stay the same size/content (except occupancy).
class DStarExtraLite {
public:
    enum class Predecessors { Lattice, Mesh };
    DStarExtraLite(Map &map, ControlSet &controls,
                   Predecessors predecessors = Predecessors::Lattice);
    // Call after changing occupancy in the planning map. Multiple changes
    // may be batched until the next solve; the true map is never consulted.
    void notify_cell_changed(int row, int column);
    void solve(const Vertex *start, const Vertex *finish);

    const char *const name;
    vector<int> path;
    bool is_solved = false;
    double cost_path = -1.0, total_runtime = 0.0;
    int steps = 0, checked_cells = 0;
    size_t nodes_cut = 0, seeds_reopened = 0;

private:
    struct Label {
        double g;
        int next = -1, primitive = -1;
        bool queued = false;
    };
    struct SweepOffset {
        int i, j, primitive;
    };
    struct MeshCell {
        int i, j;
        std::uint64_t checked_at = 0;
        bool free = false;
    };

    Map &map;
    ControlSet &controls;
    const Predecessors predecessors;
    double key_bias = 0.0;
    int start = -1, goal = -1;
    std::array<vector<int>, NUM_HEADINGS> incoming;
    vector<SweepOffset> sweep_offsets;
    vector<MeshCell> predecessor_mesh;
    vector<vector<size_t>> reverse_traces;
    std::uint64_t mesh_expansion = 0;
    std::unordered_map<int, Label> tree;
    std::unordered_map<int, bool> changed_cells;
    std::unique_ptr<SearchTree> frontier;

    bool valid_pose(const Vertex &v) const;
    int key(const Vertex &v) const;
    Vertex pose(int state) const;
    double distance(int a, int b) const;
    double first_key(int state, double g) const;
    void compile_predecessor_mesh();
    bool mesh_motion_is_free(const Vertex &to, int primitive_id);
    void enqueue(int state);
    void repair();
    void cut_branches(vector<int> roots, std::unordered_set<int> &seeds);
    void search();
};
