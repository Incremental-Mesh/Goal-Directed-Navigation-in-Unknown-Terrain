#include <utility>

#include "search_params.hpp"

namespace {

bool check_cell(Map &map, int i, int j, int &checked_cells) {
    ++checked_cells;
    return map.in_bounds(i, j) && map.traversable(i, j);
}

} // namespace

bool endpoint_motion_is_free(Map &map, const Vertex &from, const Primitive &primitive, int &checked_cells) {
    for (size_t k = 0; k < primitive.swept_cells_i.size(); ++k) {
        if (!check_cell(map, from.i + primitive.swept_cells_i[k],
                        from.j + primitive.swept_cells_j[k], checked_cells))
            return false;
    }
    return check_cell(map, from.i + primitive.goal->i, from.j + primitive.goal->j, checked_cells);
}

StateLatticeParams::StateLatticeParams(const Vertex &start, Map &map, ControlSet &controls,
                                       bool endpoint_mesh, EndpointHeuristic endpoint_heuristic)
    : start(start), map(map), controls(controls), endpoint_mesh(endpoint_mesh),
      endpoint_heuristic(std::move(endpoint_heuristic)) {}

ptrVertex StateLatticeParams::get_start_vertex() {
    return HEAP->new_Vertex(start.i, start.j, start.theta);
}

void StateLatticeParams::append_successor(ptrSearchNode parent, vector<ptrSearchNode> &list,
                                         int i, int j, int heading, int primitive_id) {
    if (ast.was_expanded(i, j, heading)) return;
    const auto node = HEAP->new_SearchNode(HEAP->new_Vertex(i, j, heading));
    node->parent = parent;
    node->g = parent->g + controls.cost(primitive_id);
    node->f = node->g + heuristic(node);
    node->incoming_primitive = primitive_id;
    list.push_back(node);
}

void StateLatticeParams::get_successors(ptrSearchNode current, vector<ptrSearchNode> &list) {
    const auto v = current->vertex;
    if (endpoint_mesh) {
        const auto &steps = controls.endpoint_mesh[v->theta];
        for (size_t k = 0; k < steps.size();) {
            const auto &step = steps[k];
            const int i = v->i + step.i;
            const int j = v->j + step.j;
            if (step.primitive_id < 0) {
                k = check_cell(map, i, j, checked_cells) ? k + 1 : step.after_subtree;
                continue;
            }

            ++k;
            const int id = step.primitive_id;
            if (check_cell(map, i, j, checked_cells)) {
                const int heading = controls.list_all_prims[id]->goal->theta;
                append_successor(current, list, i, j, heading, id);
            }
        }
        return;
    }

    for (int id : controls.get_prims_by_heading(v->theta)) {
        const auto &primitive = *controls.list_all_prims[id];
        if (!motion_is_free(*v.operator->(), primitive)) continue;
        const auto goal = primitive.goal;
        append_successor(current, list, v->i + goal->i, v->j + goal->j, goal->theta, id);
    }
}

bool StateLatticeParams::motion_is_free(const Vertex &from, const Primitive &primitive) {
    return endpoint_motion_is_free(map, from, primitive, checked_cells);
}

double StateLatticeParams::heuristic(ptrSearchNode node) {
    return endpoint_heuristic(node->vertex);
}
