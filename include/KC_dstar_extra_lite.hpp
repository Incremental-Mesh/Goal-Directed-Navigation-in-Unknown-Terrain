#pragma once

#include "KC_searching.hpp"

#include <array>
#include <memory>
#include <unordered_set>

#include "common.hpp"

// D* Extra Lite on the directed motion-primitive lattice. The map and
// control set must stay the same size/content (except occupancy) for a run.
class DStarExtraLite {
public:
    DStarExtraLite(Map &map, ControlSet &controls);
    // Call after changing occupancy in the planning map. Multiple changes
    // may be batched until the next solve; the true map is never consulted.
    void notify_cell_changed(int row, int column);
    void solve(const Vertex *start, const Vertex *finish);

    const char *const name = "D* Extra Lite";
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
};
