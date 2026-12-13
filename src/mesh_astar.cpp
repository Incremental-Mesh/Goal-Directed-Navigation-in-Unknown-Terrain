#include "mpaa.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace {

struct MeshLabel {
    double g;
    MeshState::Id parent = MeshState::none;
    int primitive = -1;
    bool expanded = false;
};

struct OpenCell {
    double f, g;
    MeshState::Id state;

    bool operator<(const OpenCell &other) const {
        if (f != other.f) return f > other.f;
        if (g != other.g) return g < other.g;
        return state > other.state;
    }
};

} // namespace

double EndpointAstar::mesh_heuristic(MeshState state, const Vertex &finish) const {
    const auto known = mesh_learned.find(state.key());
    if (known != mesh_learned.end()) return known->second;
    const auto distance = [&](int i, int j) { return mesh_distance(i - finish.i, j - finish.j); };
    if (state.initial()) return distance(state.i, state.j);

    // Internal edges are free. The first cost is paid at one of these endpoints.
    double best = std::numeric_limits<double>::infinity();
    for (const auto &edge : (*mesh)[state.configuration].finals)
        best = std::min(best, edge.cost + distance(state.i + edge.di, state.j + edge.dj));
    return best;
}

bool EndpointAstar::reusable_mesh_suffix(MeshState::Id state, MeshState::Id target,
                                         const Vertex &finish, vector<int> &suffix) {
    suffix.clear();
    for (size_t length = 0; state != target && length < mesh_suffix.size(); ++length) {
        const auto link = mesh_suffix.find(state);
        if (link == mesh_suffix.end()) return false;
        const auto next = MeshState::decode(link->second.next);
        const int id = link->second.primitive;
        const double cost = id < 0 ? 0.0 : controls.cost(id);
        const double h = mesh_heuristic(MeshState::decode(state), finish);
        const double via_next = cost + mesh_heuristic(next, finish);
        if (std::abs(h - via_next) > 1e-10 * std::max({1.0, h, via_next})) return false;
        ++checked_cells;
        if (!map.traversable(next.i, next.j)) {
            mesh_suffix.erase(link);
            return false;
        }
        if (id >= 0) suffix.push_back(id);
        state = next.key();
    }
    return state == target;
}

void EndpointAstar::search_mesh(const Vertex &start, const Vertex &finish) {
    const auto begin = std::chrono::steady_clock::now();
    const MeshState start_cell{start.i, start.j, start.theta};
    const auto target = MeshState{finish.i, finish.j, finish.theta}.key();
    const bool reuse = mode == Mode::Multipath;
    std::priority_queue<OpenCell> open;
    std::unordered_map<MeshState::Id, MeshLabel> labels;
    labels.emplace(start_cell.key(), MeshLabel{0.0});
    open.push({mesh_heuristic(start_cell, finish), 0.0, start_cell.key()});

    vector<int> suffix;
    while (!open.empty()) {
        const auto current = open.top();
        open.pop();
        auto &label = labels.at(current.state);
        if (current.g != label.g) continue;
        ++steps;
        if (current.state == target ||
            (reuse && reusable_mesh_suffix(current.state, target, finish, suffix))) {
            if (current.state == target) suffix.clear();
            else ++suffix_reuses;
            if (mode != Mode::Repeated) {
                for (const auto &entry : labels) {
                    if (!entry.second.expanded) continue;
                    const auto cell = MeshState::decode(entry.first);
                    const double h = mesh_heuristic(cell, finish);
                    mesh_learned[entry.first] = std::max(h, current.f - entry.second.g);
                }
            }
            for (auto state = current.state; state != start_cell.key();) {
                const auto &link = labels.at(state);
                if (link.primitive >= 0) path.push_back(link.primitive);
                if (reuse) mesh_suffix[link.parent] = {state, link.primitive};
                state = link.parent;
            }
            std::reverse(path.begin(), path.end());
            path.insert(path.end(), suffix.begin(), suffix.end());
            cost_path = 0.0;
            for (int id : path) cost_path += controls.cost(id);
            is_solved = true;
            break;
        }

        const auto cell = MeshState::decode(current.state);
        const auto &config = (*mesh)[cell.configuration];
        // Every completion is already reachable at no greater cost.
        if (!cell.initial() && std::all_of(config.finals.begin(), config.finals.end(),
            [&](const MeshGraph::Edge &edge) {
                const auto end = edge.follow(cell);
                if (!map.in_bounds(end.i, end.j)) return true;
                const auto known = labels.find(end.key());
                return known != labels.end() && known->second.g <= current.g + edge.cost;
            })) continue;

        label.expanded = true;
        for (const auto &edge : config.outgoing) {
            const auto next = edge.follow(cell);
            if (!map.in_bounds(next.i, next.j)) {
                ++checked_cells;
                continue;
            }
            const auto state = next.key();
            const double g = current.g + edge.cost;
            const auto previous = labels.find(state);
            if (previous != labels.end()) {
                if (previous->second.g <= g) continue;
                previous->second = {g, current.state, edge.primitive};
            } else {
                ++checked_cells;
                if (!map.traversable(next.i, next.j)) continue;
                labels.emplace(state, MeshLabel{g, current.state, edge.primitive});
            }
            open.push({g + mesh_heuristic(next, finish), g, state});
        }
    }
    total_runtime = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
}
