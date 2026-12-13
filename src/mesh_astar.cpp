#include "mpaa.hpp"

#include <algorithm>
#include <chrono>

namespace {

struct EndpointLabel {
    double g;
    int primitive = -1;
    bool expanded = false;
};

struct OpenCell {
    double f, g;
    MeshState::Id state;
    const EndpointLabel *origin;

    bool operator<(const OpenCell &other) const {
        if (f != other.f) return f > other.f;
        if (g != other.g) return g < other.g;
        return state > other.state;
    }
};

} // namespace

void EndpointAstar::search_mesh(const Vertex &start, const Vertex &finish) {
    const auto begin = std::chrono::steady_clock::now();
    const MeshState start_cell{start.i, start.j, start.theta};
    const int start_key = key(start);
    const bool adaptive = mode != Mode::Repeated;
    const bool reuse = mode == Mode::Multipath;
    const auto endpoint_key = [&](MeshState cell) {
        return key(cell.i, cell.j, cell.configuration);
    };
    const auto endpoint_h = [&](MeshState cell) {
        if (adaptive) {
            const auto known = learned.find(endpoint_key(cell));
            if (known != learned.end()) return known->second;
        }
        return mesh_distance(cell.i - finish.i, cell.j - finish.j);
    };

    // Regular configurations have one prefix and every prefix edge costs zero.
    // They only need an OPEN entry referring to the label at their origin.
    // References to unordered_map elements survive insertions and rehashing.
    std::unordered_map<int, EndpointLabel> labels;
    std::priority_queue<OpenCell> open;
    auto &start_label = labels.emplace(start_key, EndpointLabel{0.0}).first->second;
    open.push({heuristic_weight * endpoint_h(start_cell), 0.0, start_cell.key(), &start_label});

    vector<int> suffix;
    while (!open.empty()) {
        const auto current = open.top();
        open.pop();
        if (current.g != current.origin->g) continue;
        ++steps;
        const auto cell = MeshState::decode(current.state);
        const auto &config = (*mesh)[cell.configuration];

        if (cell.initial()) {
            const int state = endpoint_key(cell);
            if (state == goal || (reuse && reusable_suffix(state, checked_cells, suffix))) {
                if (state == goal) suffix.clear();
                else ++suffix_reuses;
                if (adaptive) {
                    // Lift the learned endpoint heuristic to regular cells on demand.
                    for (const auto &entry : labels) {
                        if (!entry.second.expanded) continue;
                        const double h = heuristic(entry.first);
                        learned[entry.first] = std::max(h, current.f - entry.second.g);
                    }
                }
                for (int id = state; id != start_key;) {
                    const int primitive_id = labels.at(id).primitive;
                    const auto &primitive = *controls.list_all_prims[primitive_id];
                    const auto end = pose(id);
                    id = key(end.i - primitive.goal->i, end.j - primitive.goal->j, primitive.start_theta);
                    path.push_back(primitive_id);
                    if (reuse) next_primitive[id] = primitive_id;
                }
                std::reverse(path.begin(), path.end());
                path.insert(path.end(), suffix.begin(), suffix.end());
                cost_path = 0.0;
                for (int id : path) cost_path += controls.cost(id);
                is_solved = true;
                break;
            }
            labels.at(state).expanded = true;
        } else if (std::all_of(config.finals.begin(), config.finals.end(), [&](const MeshGraph::Edge &edge) {
            const auto end = edge.follow(cell);
            if (!map.in_bounds(end.i, end.j)) return true;
            const auto known = labels.find(endpoint_key(end));
            return known != labels.end() && known->second.g <= current.g + edge.cost;
        })) {
            continue; // Every completion is unavailable or dominated by a known route.
        }

        for (const auto &edge : config.outgoing) {
            const auto next = edge.follow(cell);
            if (!map.in_bounds(next.i, next.j)) {
                ++checked_cells;
                continue;
            }
            if (next.initial()) {
                const int state = endpoint_key(next);
                const double g = current.g + edge.cost;
                auto label = labels.find(state);
                if (label != labels.end()) {
                    if (label->second.g <= g) continue;
                    label->second = {g, edge.primitive};
                } else {
                    ++checked_cells;
                    if (!map.traversable(next.i, next.j)) continue;
                    label = labels.emplace(state, EndpointLabel{g, edge.primitive}).first;
                }
                open.push({g + heuristic_weight * endpoint_h(next), g, next.key(), &label->second});
            } else {
                ++checked_cells;
                if (!map.traversable(next.i, next.j)) continue;
                const auto &finals = (*mesh)[next.configuration].finals;
                double f = current.f;
                // A regular successor can only narrow its parent's completion set.
                if (cell.initial() || finals.size() != config.finals.size()) {
                    double h = std::numeric_limits<double>::infinity();
                    for (const auto &completion : finals) {
                        const auto end = completion.follow(next);
                        if (map.in_bounds(end.i, end.j))
                            h = std::min(h, completion.cost + endpoint_h(end));
                    }
                    if (!std::isfinite(h)) continue;
                    f = current.g + heuristic_weight * h;
                }
                open.push({f, current.g, next.key(), current.origin});
            }
        }
    }
    total_runtime = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
}
