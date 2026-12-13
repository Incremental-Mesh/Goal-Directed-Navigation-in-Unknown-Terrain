#include "dstar_extra_lite.hpp"

int DStarExtraLite::cell_index(MeshState state) const {
    return state.i * map.width + state.j;
}

double DStarExtraLite::mesh_first_key(MeshState state, double g) const {
    const auto agent = MeshState::decode(mesh_start);
    const auto &config = (*mesh)[state.configuration];
    // The forward prefix has zero cost and keeps the same primitive origin.
    // Measuring to the origin makes this heuristic consistent on reversed edges.
    return g + mesh_distance(agent.i - state.i + config.i, agent.j - state.j + config.j) + key_bias;
}

void DStarExtraLite::mesh_enqueue(MeshState state, MeshLabel &label) {
    label.revision = ++mesh_revision;
    mesh_open.emplace(mesh_first_key(state, label.g), label.g, state.key(), label.revision);
}

void DStarExtraLite::repair_mesh() {
    if (changed_cells.empty()) return;

    vector<MeshState::Id> roots;
    std::unordered_set<MeshState::Id> seeds;
    const auto seed_successors = [this, &seeds](MeshState state) {
        for (const auto &edge : (*mesh)[state.configuration].outgoing) {
            const auto next = edge.follow(state);
            if (this->map.in_bounds(next.i, next.j) && mesh_tree.count(next.key()))
                seeds.insert(next.key());
        }
    };
    for (const auto &change : changed_cells) {
        const int i = change.first / map.width;
        const int j = change.first % map.width;
        if (change.second) {
            const auto known = mesh_cells.find(change.first);
            if (known == mesh_cells.end()) continue;
            for (int config : known->second) roots.push_back(MeshState{i, j, config}.key());
        } else {
            // A newly free projection can make any of its configurations reachable.
            for (int config = 0; config < mesh->size(); ++config)
                seed_successors({i, j, config});
        }
    }

    while (!roots.empty()) {
        const auto id = roots.back();
        roots.pop_back();
        const auto label = mesh_tree.find(id);
        if (label == mesh_tree.end()) continue;
        const auto state = MeshState::decode(id);
        const auto cell = mesh_cells.find(cell_index(state));
        auto &configs = cell->second;
        const size_t slot = label->second.cell_slot;
        if (slot != configs.size() - 1) {
            configs[slot] = configs.back();
            mesh_tree.at(MeshState{state.i, state.j, configs[slot]}.key()).cell_slot = slot;
        }
        configs.pop_back();
        if (configs.empty()) mesh_cells.erase(cell);
        mesh_tree.erase(label);
        ++nodes_cut;

        seed_successors(state);
        for (const auto &edge : (*mesh)[state.configuration].incoming) {
            const auto child = edge.follow(state);
            if (!map.in_bounds(child.i, child.j)) continue;
            const auto known = mesh_tree.find(child.key());
            if (known != mesh_tree.end() && known->second.next == id) roots.push_back(child.key());
        }
    }

    for (auto id : seeds) {
        const auto label = mesh_tree.find(id);
        if (label == mesh_tree.end() || label->second.revision) continue;
        mesh_enqueue(MeshState::decode(id), label->second);
        ++seeds_reopened;
    }
    changed_cells.clear();
}

void DStarExtraLite::search_mesh() {
    while (!mesh_open.empty()) {
        const auto [f, g, id, revision] = mesh_open.top();
        const auto known = mesh_tree.find(id);
        if (known == mesh_tree.end() || known->second.revision != revision) {
            mesh_open.pop();
            continue;
        }
        const auto agent = mesh_tree.find(mesh_start);
        if (agent != mesh_tree.end() && std::make_pair(f, g) >=
            std::make_pair(mesh_first_key(MeshState::decode(mesh_start), agent->second.g), agent->second.g))
            return;

        mesh_open.pop();
        const auto state = MeshState::decode(id);
        auto &label = known->second;
        label.revision = 0;
        if (f < mesh_first_key(state, g)) {
            mesh_enqueue(state, label);
            continue;
        }

        ++steps;
        for (const auto &edge : (*mesh)[state.configuration].incoming) {
            const auto prev = edge.follow(state);
            if (!map.in_bounds(prev.i, prev.j)) {
                ++checked_cells;
                continue;
            }
            const double cost = g + edge.cost;
            const auto old = mesh_tree.find(prev.key());
            if (old != mesh_tree.end()) {
                auto &previous = old->second;
                if (previous.g <= cost) continue;
                previous.g = cost;
                previous.next = id;
                previous.primitive = edge.primitive;
                mesh_enqueue(prev, previous);
                continue;
            }
            ++checked_cells;
            if (!map.traversable(prev.i, prev.j)) continue;
            auto &configs = mesh_cells[cell_index(prev)];
            auto &previous = mesh_tree.emplace(prev.key(), MeshLabel{cost, id, edge.primitive, configs.size()})
                                      .first->second;
            configs.push_back(prev.configuration);
            mesh_enqueue(prev, previous);
        }
    }
}

void DStarExtraLite::solve_mesh(const Vertex &from, const Vertex &finish) {
    const MeshState start_cell{from.i, from.j, from.theta};
    const MeshState goal_cell{finish.i, finish.j, finish.theta};
    if (goal_cell.key() != mesh_goal) {
        mesh_start = start_cell.key();
        mesh_goal = goal_cell.key();
        key_bias = 0.0;
        nodes_cut = seeds_reopened = 0;
        mesh_tree.clear();
        mesh_cells.clear();
        changed_cells.clear();
        mesh_open = {};
        mesh_cells[cell_index(goal_cell)].push_back(goal_cell.configuration);
        mesh_enqueue(goal_cell, mesh_tree.emplace(mesh_goal, MeshLabel{0.0}).first->second);
    } else {
        const auto previous = MeshState::decode(mesh_start);
        key_bias += mesh_distance(previous.i - from.i, previous.j - from.j);
        mesh_start = start_cell.key();
        repair_mesh();
    }

    search_mesh();
    double cost = 0.0;
    auto state = mesh_start;
    for (size_t length = 0; state != mesh_goal && length < mesh_tree.size(); ++length) {
        const auto link = mesh_tree.find(state);
        if (link == mesh_tree.end()) break;
        const int primitive = link->second.primitive;
        if (primitive >= 0) {
            path.push_back(primitive);
            cost += controls.cost(primitive);
        }
        state = link->second.next;
    }
    if (state == mesh_goal) {
        is_solved = true;
        cost_path = cost;
    } else {
        path.clear();
    }
}
