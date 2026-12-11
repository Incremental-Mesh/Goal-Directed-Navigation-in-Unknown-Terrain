#pragma once

#include "search_params.hpp"

struct ResultSearch {
    bool path_found;
    int steps;
    ptrSearchNode final_node;
};

template <typename GoalCondition>
ResultSearch AstarSearch(StateLatticeParams &params, GoalCondition is_goal) {
    const auto start = HEAP->new_SearchNode(params.get_start_vertex());
    start->f = params.heuristic(start);
    params.ast.add_to_open(start);

    // Reuse storage between searches. The heap and this buffer are single-threaded.
    static vector<ptrSearchNode> successors;
    int steps = 0;
    while (!params.ast.open_is_empty()) {
        ++steps;
        const auto current = params.ast.get_best_node_from_open();
        if (current == NULL_Node) break;
        if (is_goal(current)) return {true, steps, current};

        successors.clear();
        params.get_successors(current, successors);
        for (auto node : successors) params.ast.add_to_open(node);
        params.ast.add_to_closed(current);
    }
    return {false, steps, NULL_Node};
}
