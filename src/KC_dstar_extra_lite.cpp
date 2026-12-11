#include "KC_dstar_extra_lite.hpp"

#include "KC_search_params.hpp"

#include <chrono>
#include <cmath>
#include <map>
#include <set>
#include <tuple>

namespace {

Vertex predecessor(const Vertex &to, const Primitive &primitive) {
    return Vertex(to.i - primitive.goal->i, to.j - primitive.goal->j, primitive.start_theta);
}

Vertex successor(const Vertex &from, const Primitive &primitive) {
    return Vertex(from.i + primitive.goal->i, from.j + primitive.goal->j, primitive.goal->theta);
}

} // namespace

DStarExtraLite::DStarExtraLite(Map &map, ControlSet &controls, Predecessors predecessors)
    : name(predecessors == Predecessors::Mesh ? "D* Extra Lite-Mesh" : "D* Extra Lite-Lattice"),
      map(map), controls(controls), predecessors(predecessors) {
    for (const Primitive *primitive : controls.list_all_prims) {
        if (!primitive) continue;
        incoming[primitive->goal->theta].push_back(primitive->id);

        // A cell can invalidate a primitive even when both endpoint cells
        // remain free. Index the swept offsets and the endpoint itself.
        std::set<std::pair<int, int>> offsets;
        for (size_t k = 0; k < primitive->swept_cells_i.size(); ++k)
            offsets.emplace(primitive->swept_cells_i[k], primitive->swept_cells_j[k]);
        offsets.emplace(primitive->goal->i, primitive->goal->j);
        for (const auto &offset : offsets)
            sweep_offsets.push_back({offset.first, offset.second, primitive->id});
    }
    if (predecessors == Predecessors::Mesh) compile_predecessor_mesh();
}

void DStarExtraLite::compile_predecessor_mesh() {
    // Key a branch by its parent and its cell relative to the motion endpoint.
    // Incoming motions with identical reverse prefixes use the same nodes.
    std::map<std::tuple<size_t, int, int>, size_t> children;
    predecessor_mesh.push_back({0, 0});
    reverse_traces.resize(controls.list_all_prims.size());
    for (const Primitive *primitive : controls.list_all_prims) {
        if (!primitive) continue;
        auto &trace = reverse_traces[primitive->id];
        size_t branch = 0;
        trace.push_back(branch); // Match the lattice check of the endpoint itself.
        for (size_t k = primitive->swept_cells_i.size(); k > 0; --k) {
            const int i = primitive->swept_cells_i[k - 1] - primitive->goal->i;
            const int j = primitive->swept_cells_j[k - 1] - primitive->goal->j;
            if (i == 0 && j == 0) continue; // Already checked at the root.
            const auto child = children.emplace(std::make_tuple(branch, i, j), predecessor_mesh.size());
            branch = child.first->second;
            if (child.second) predecessor_mesh.push_back({i, j});
            trace.push_back(branch);
        }
    }
}

bool DStarExtraLite::mesh_motion_is_free(const Vertex &to, int primitive_id) {
    // Evaluate the reverse mesh lazily, after the usual cost-dominance check.
    // Cached results belong only to this endpoint expansion, never a replan.
    for (size_t branch : reverse_traces[primitive_id]) {
        auto &cell = predecessor_mesh[branch];
        if (cell.checked_at != mesh_expansion) {
            const int i = to.i + cell.i;
            const int j = to.j + cell.j;
            ++checked_cells;
            cell.free = map.in_bounds(i, j) && map.traversable(i, j);
            cell.checked_at = mesh_expansion;
        }
        if (!cell.free) return false; // All descendants cross this blocked cell.
    }
    return true;
}

bool DStarExtraLite::valid_pose(const Vertex &v) const {
    return map.in_bounds(v.i, v.j) && v.theta >= 0 && v.theta < NUM_HEADINGS;
}

int DStarExtraLite::key(const Vertex &v) const {
    return (v.i * map.width + v.j) * NUM_HEADINGS + v.theta;
}

Vertex DStarExtraLite::pose(int state) const {
    const int cell = state / NUM_HEADINGS;
    return Vertex(cell / map.width, cell % map.width, state % NUM_HEADINGS);
}

double DStarExtraLite::distance(int a, int b) const {
    const Vertex u = pose(a), v = pose(b);
    return std::hypot(u.i - v.i, u.j - v.j);
}

double DStarExtraLite::first_key(int state, double g) const {
    return g + distance(start, state) + key_bias;
}

void DStarExtraLite::enqueue(int state) {
    auto &label = tree.at(state);
    const auto v = pose(state);
    // Queue entries are immutable snapshots. The engine discards an old
    // entry lazily, so neither rekeying nor cutting corrupts the heap.
    if (label.queued) frontier->remove_from_open(v.i, v.j, v.theta);
    const auto entry = HEAP->new_SearchNode(HEAP->new_Vertex(v.i, v.j, v.theta));
    entry->g = label.g;
    entry->f = first_key(state, label.g);
    label.queued = true;
    frontier->add_to_open(entry);
}

void DStarExtraLite::notify_cell_changed(int row, int column) {
    if (frontier && map.in_bounds(row, column))
        changed_cells[row * map.width + column] = !map.traversable(row, column);
}

void DStarExtraLite::cut_branches(vector<int> roots, std::unordered_set<int> &seeds) {
    // Algorithm 3 follows the old tree's incoming edges, not the incoming
    // edges of the updated map: a blocked edge may be what we are cutting.
    while (!roots.empty()) {
        const int state = roots.back();
        roots.pop_back();
        const auto label = tree.find(state);
        if (label == tree.end()) continue;
        const auto v = pose(state);
        if (label->second.queued) frontier->remove_from_open(v.i, v.j, v.theta);
        tree.erase(label);
        ++nodes_cut;

        // Surviving successors of the removed branch fill the gap on OPEN.
        for (int id : controls.get_prims_by_heading(v.theta)) {
            const auto &primitive = *controls.list_all_prims[id];
            const auto to = successor(v, primitive);
            if (!valid_pose(to)) continue;
            const int next = key(to);
            if (tree.count(next) && !seeds.count(next) &&
                endpoint_motion_is_free(map, v, primitive, checked_cells))
                seeds.insert(next);
        }
        for (int id : incoming[v.theta]) {
            const auto from = predecessor(v, *controls.list_all_prims[id]);
            if (!valid_pose(from)) continue;
            const int child = key(from);
            const auto child_label = tree.find(child);
            if (child_label != tree.end() && child_label->second.next == state &&
                child_label->second.primitive == id)
                roots.push_back(child);
        }
    }
}

void DStarExtraLite::repair() {
    if (changed_cells.empty()) return;

    vector<int> roots;
    std::set<std::pair<int, int>> reopened_edges;
    for (const auto &cell : changed_cells) {
        const int row = cell.first / map.width;
        const int column = cell.first % map.width;
        for (const auto &offset : sweep_offsets) {
            const auto &primitive = *controls.list_all_prims[offset.primitive];
            const Vertex from(row - offset.i, column - offset.j, primitive.start_theta);
            if (!valid_pose(from)) continue;
            const int state = key(from);
            if (cell.second) {
                const auto label = tree.find(state);
                if (label != tree.end() && label->second.primitive == primitive.id)
                    roots.push_back(state);
            } else {
                const auto to = successor(from, primitive);
                if (valid_pose(to) && tree.count(key(to)))
                    reopened_edges.emplace(state, primitive.id);
            }
        }
    }

    std::unordered_set<int> seeds;
    cut_branches(std::move(roots), seeds);
    // For a decrease, reopen the visited endpoint if the swept trace has
    // become free. Its next backward expansion can improve the source.
    for (const auto &edge : reopened_edges) {
        const auto from = pose(edge.first);
        const auto &primitive = *controls.list_all_prims[edge.second];
        const int next = key(successor(from, primitive));
        if (tree.count(next) && !seeds.count(next) &&
            endpoint_motion_is_free(map, from, primitive, checked_cells))
            seeds.insert(next);
    }
    for (int state : seeds) {
        const auto label = tree.find(state);
        if (label != tree.end() && !label->second.queued) {
            enqueue(state);
            ++seeds_reopened;
        }
    }
    changed_cells.clear();
}

void DStarExtraLite::search() {
    while (true) {
        auto top = frontier->peek_best_node_from_open();
        if (top == NULL_Node) return;
        const auto agent = tree.find(start);
        if (agent != tree.end() &&
            std::make_pair(top->f, top->g) >= std::make_pair(first_key(start, agent->second.g), agent->second.g))
            return; // OPEN cannot improve the path from the current start.

        const auto entry = frontier->get_best_node_from_open();
        const Vertex to = *entry->vertex.operator->();
        const double old_key = entry->f;
        const int state = key(to);
        HEAP->delete_SearchNode(entry);
        auto &label = tree.at(state);
        label.queued = false;
        const double g = label.g;
        if (old_key < first_key(state, g)) {
            enqueue(state); // The moving start increased this entry's key.
            continue;
        }

        ++steps;
        const bool use_mesh = predecessors == Predecessors::Mesh;
        if (use_mesh) ++mesh_expansion;
        for (int id : incoming[to.theta]) {
            const auto &primitive = *controls.list_all_prims[id];
            const Vertex from = predecessor(to, primitive);
            if (!valid_pose(from)) continue;
            const int previous = key(from);
            const double cost = g + controls.cost(id);
            const auto old = tree.find(previous);
            if (old != tree.end() && old->second.g <= cost) continue;
            const bool free = use_mesh ? mesh_motion_is_free(to, id)
                                       : endpoint_motion_is_free(map, from, primitive, checked_cells);
            if (!free) continue;
            const bool queued = old != tree.end() && old->second.queued;
            tree[previous] = {cost, state, id, queued};
            enqueue(previous);
        }
    }
}

void DStarExtraLite::solve(const Vertex *from, const Vertex *finish) {
    const auto begin = std::chrono::steady_clock::now();
    path.clear();
    is_solved = false;
    cost_path = -1.0;
    steps = checked_cells = 0;
    if (from && finish && valid_pose(*from) && valid_pose(*finish) &&
        map.traversable(from->i, from->j) && map.traversable(finish->i, finish->j)) {
        const int new_start = key(*from);
        const int new_goal = key(*finish);
        if (new_goal != goal) {
            frontier = std::make_unique<SearchTree>(OpenTieBreak::LowCost, false);
            tree.clear();
            changed_cells.clear();
            start = new_start;
            goal = new_goal;
            key_bias = 0.0;
            nodes_cut = seeds_reopened = 0;
            tree.emplace(goal, Label{0.0});
            enqueue(goal);
        } else {
            key_bias += distance(start, new_start);
            start = new_start;
            repair();
        }

        search();
        if (tree.count(start)) {
            double cost = 0.0;
            int state = start;
            while (state != goal && path.size() < tree.size()) {
                const auto link = tree.find(state);
                if (link == tree.end() || link->second.primitive < 0) break;
                path.push_back(link->second.primitive);
                cost += controls.cost(link->second.primitive);
                state = link->second.next;
            }
            if (state == goal) {
                is_solved = true;
                cost_path = cost;
            } else {
                path.clear();
            }
        }
    }
    total_runtime = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
}
