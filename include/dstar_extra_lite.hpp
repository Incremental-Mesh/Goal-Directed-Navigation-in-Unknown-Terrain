#pragma once

#include "searching.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <tuple>
#include <unordered_set>

#include "common.hpp"
#include "mesh_graph.hpp"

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
    std::int64_t steps = 0, checked_cells = 0;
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

    Map &map;
    ControlSet &controls;
    double key_bias = 0.0;
    int start = -1, goal = -1;
    std::array<vector<int>, NUM_HEADINGS> incoming;
    vector<SweepOffset> sweep_offsets;
    std::unordered_map<int, Label> tree;
    std::unordered_map<int, bool> changed_cells;
    std::unique_ptr<SearchTree> frontier;

    bool valid_pose(const Vertex &v) const;
    int key(const Vertex &v) const;
    Vertex pose(int state) const;
    double distance(int a, int b) const;
    double first_key(int state, double g) const;
    void enqueue(int state);
    void repair();
    void cut_branches(vector<int> roots, std::unordered_set<int> &seeds);
    void search();

    struct MeshLabel {
        double g;
        MeshState::Id next = MeshState::none;
        int primitive = -1;
        size_t cell_slot = 0;
        std::uint64_t revision = 0;
    };
    using MeshEntry = std::tuple<double, double, MeshState::Id, std::uint64_t>;

    const MeshGraph *mesh = nullptr;
    MeshState::Id mesh_start = MeshState::none, mesh_goal = MeshState::none;
    std::unordered_map<MeshState::Id, MeshLabel> mesh_tree;
    std::unordered_map<int, vector<int>> mesh_cells;
    std::priority_queue<MeshEntry, vector<MeshEntry>, std::greater<MeshEntry>> mesh_open;
    std::uint64_t mesh_revision = 0;

    int cell_index(MeshState state) const;
    double mesh_first_key(MeshState state, double g) const;
    void mesh_enqueue(MeshState state, MeshLabel &label);
    void repair_mesh();
    void search_mesh();
    void solve_mesh(const Vertex &from, const Vertex &finish);
};
