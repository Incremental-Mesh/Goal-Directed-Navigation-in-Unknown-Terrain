#include "mesh_graph.hpp"

#include <algorithm>

#include "structs.hpp"

MeshGraph::MeshGraph(ControlSet &controls) : configurations(NUM_HEADINGS) {
    for (const auto *primitive : controls.list_all_prims) {
        if (!primitive) continue;
        const auto goal = primitive->goal;
        const double cost = controls.cost(primitive->id);
        int configuration = primitive->start_theta;
        int i = 0, j = 0;
        const auto &rows = primitive->swept_cells_i;
        const auto &columns = primitive->swept_cells_j;
        size_t end = rows.size();
        // The lattice checks the declared endpoint even when the trace omits it.
        while (end && rows[end - 1] == goal->i && columns[end - 1] == goal->j) --end;
        for (size_t k = 0; k < end; ++k) {
            const int next_i = rows[k], next_j = columns[k];
            if (next_i == i && next_j == j) continue;
            const int di = next_i - i, dj = next_j - j;
            const auto &outgoing = configurations[configuration].outgoing;
            const auto child = std::find_if(outgoing.begin(), outgoing.end(), [&](const Edge &edge) {
                return edge.primitive < 0 && edge.di == di && edge.dj == dj;
            });
            int next;
            if (child != outgoing.end()) {
                next = child->configuration;
            } else {
                next = static_cast<int>(configurations.size());
                configurations.emplace_back();
                configurations[configuration].outgoing.push_back({di, dj, next, -1, 0.0});
            }
            configuration = next;
            i = next_i;
            j = next_j;
            // A prefix determines all (primitive, trace index) pairs in it.
            configurations[configuration].finals.push_back(
                {goal->i - i, goal->j - j, goal->theta, primitive->id, cost});
        }
        configurations[configuration].outgoing.push_back({goal->i - i, goal->j - j, goal->theta, primitive->id, cost});
    }
}
