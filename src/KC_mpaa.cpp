#include "KC_mpaa.hpp"
#include "KC_astar.hpp"
#include "KC_search_params.hpp"
#include "common.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace {

Vertex endpoint(const Vertex &from, const Primitive &primitive) {
    return Vertex(from.i + primitive.goal->i, from.j + primitive.goal->j, primitive.goal->theta);
}

const char *planner_name(EndpointAstar::Successors successors, EndpointAstar::Mode mode) {
    const bool mesh = successors == EndpointAstar::Successors::Mesh;
    switch (mode) {
        case EndpointAstar::Mode::Repeated: return mesh ? "Repeated A*-Mesh" : "Repeated A*-Lattice";
        case EndpointAstar::Mode::Adaptive: return mesh ? "Adaptive A*-Mesh" : "Adaptive A*-Lattice";
        case EndpointAstar::Mode::Multipath: return mesh ? "MPAA*-Mesh" : "MPAA*-Lattice";
    }
    return "Endpoint A*";
}

} // namespace

EndpointAstar::EndpointAstar(Map &map, ControlSet &controls, Successors successors,
                             Mode mode, TieBreak tie_break)
    : name(planner_name(successors, mode)), map(map), controls(controls),
      successors(successors), mode(mode), tie_break(tie_break) {
    double scale = std::numeric_limits<double>::infinity();
    for (const Primitive *primitive : controls.list_all_prims) {
        if (!primitive) continue;
        const double displacement = std::hypot(primitive->goal->i, primitive->goal->j);
        if (displacement > 0) scale = std::min(scale, controls.cost(primitive->id) / displacement);
    }
    // Scale distance by the cheapest cost per cell of endpoint displacement
    // so the initial heuristic is consistent with the actual primitive costs.
    if (std::isfinite(scale)) distance_scale = scale;
    if (successors == Successors::Mesh) controls.compile_endpoint_mesh();
}

int EndpointAstar::key(const Vertex &v) const {
    return (v.i * map.width + v.j) * NUM_HEADINGS + v.theta;
}

Vertex EndpointAstar::pose(int state) const {
    const int cell = state / NUM_HEADINGS;
    return Vertex(cell / map.width, cell % map.width, state % NUM_HEADINGS);
}

double EndpointAstar::heuristic(int state) const {
    const auto known = learned.find(state);
    if (known != learned.end()) return known->second;
    const Vertex from = pose(state), to = pose(goal);
    return distance_scale * std::hypot(from.i - to.i, from.j - to.j);
}

bool EndpointAstar::reusable_suffix(int state, StateLatticeParams &params, vector<int> &suffix) {
    suffix.clear();
    // A chain of tight edges is still optimal if it reaches the goal and
    // every primitive is still collision-free on the current planning map.
    while (state != goal && suffix.size() < next_primitive.size()) {
        const auto link = next_primitive.find(state);
        if (link == next_primitive.end()) return false;
        const int id = link->second;
        const Primitive &primitive = *controls.list_all_prims[id];
        const Vertex from = pose(state);
        const int next = key(endpoint(from, primitive));
        const double h = heuristic(state);
        const double via_next = controls.cost(id) + heuristic(next);
        const double tolerance = 1e-10 * std::max({1.0, h, via_next});
        if (std::abs(h - via_next) > tolerance) return false;
        if (!params.motion_is_free(from, primitive)) {
            next_primitive.erase(link);
            return false;
        }
        suffix.push_back(id);
        state = next;
    }
    return state == goal;
}

void EndpointAstar::search(const Vertex *start, const Vertex *finish) {
    const bool reuse = mode == Mode::Multipath;
    const auto queue_order = tie_break == TieBreak::Pose ? OpenTieBreak::Pose : OpenTieBreak::FIFO;
    const auto state_key = [this](ptrVertex vertex) { return key(*vertex.operator->()); };
    StateLatticeParams params(start, finish, &map, &controls, 1.0f, 0.0f, 0,
                              [&](ptrVertex vertex) { return heuristic(state_key(vertex)); },
                              queue_order);
    params.endpoint_mesh = successors == Successors::Mesh;

    vector<int> suffix;
    const auto is_goal = [&](ptrSearchNode node) {
        const int state = state_key(node->vertex);
        if (state == goal) {
            suffix.clear();
            return true;
        }
        return reuse && reusable_suffix(state, params, suffix);
    };

    using Clock = std::chrono::steady_clock;
    const auto begin = Clock::now();
    const auto result = AstarSearch(&params, false, is_goal);
    steps = result.steps;
    checked_cells = params.checked_cells;
    if (result.path_found) {
        const auto terminal = result.final_node;
        if (!suffix.empty()) ++suffix_reuses;

        if (mode != Mode::Repeated) {
            // Adaptive A* updates only states expanded by this search.
            for (auto node : params.ast->expanded_nodes) {
                const int state = state_key(node->vertex);
                learned[state] = std::max(heuristic(state), terminal->f - node->g);
            }
        }

        for (auto node = terminal; !(node->parent == NULL_Node); node = node->parent) {
            path.push_back(node->incoming_primitive);
            if (reuse) next_primitive[state_key(node->parent->vertex)] = node->incoming_primitive;
        }
        std::reverse(path.begin(), path.end());
        path.insert(path.end(), suffix.begin(), suffix.end());
        cost_path = 0.0;
        for (int id : path) cost_path += controls.cost(id);
        is_solved = true;
        // A* returns the terminal without adding it to the owned CLOSED list.
        HEAP->delete_SearchNode(terminal);
    }
    total_runtime = std::chrono::duration<double>(Clock::now() - begin).count();
}

void EndpointAstar::solve(const Vertex *start, const Vertex *finish) {
    path.clear();
    total_runtime = 0.0;
    is_solved = false;
    cost_path = -1.0;
    steps = checked_cells = 0;

    const auto valid_pose = [this](const Vertex &v) {
        return map.in_bounds(v.i, v.j) && v.theta >= 0 && v.theta < NUM_HEADINGS;
    };
    if (start && finish && valid_pose(*start) && valid_pose(*finish)) {
        const int target = key(*finish);
        if (target != goal) {
            goal = target;
            learned.clear();
            next_primitive.clear();
            suffix_reuses = 0;
        }
        if (map.traversable(start->i, start->j) && map.traversable(finish->i, finish->j))
            search(start, finish);
    }
}
