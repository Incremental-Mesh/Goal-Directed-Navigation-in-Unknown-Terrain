#pragma once

#include <functional>

#include "searching.hpp"

bool endpoint_motion_is_free(Map &map, const Vertex &from, const Primitive &primitive, int &checked_cells);

struct StateLatticeParams {
    using EndpointHeuristic = std::function<double(ptrVertex)>;

    StateLatticeParams(const Vertex &start, Map &map, ControlSet &controls,
                       bool endpoint_mesh, EndpointHeuristic endpoint_heuristic);

    ptrVertex get_start_vertex();
    void get_successors(ptrSearchNode current, vector<ptrSearchNode> &list);
    double heuristic(ptrSearchNode node);
    bool motion_is_free(const Vertex &from, const Primitive &primitive);

    SearchTree ast{OpenTieBreak::Pose};
    int checked_cells = 0;

private:
    const Vertex &start;
    Map &map;
    ControlSet &controls;
    const bool endpoint_mesh;
    EndpointHeuristic endpoint_heuristic;
    void append_successor(ptrSearchNode parent, vector<ptrSearchNode> &list,
                          int i, int j, int heading, int primitive_id);
};
