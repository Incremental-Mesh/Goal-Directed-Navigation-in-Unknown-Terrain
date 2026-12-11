#include "KC_incremental.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "common.hpp"

IncrementalScenario::IncrementalScenario(const Map &world, const ControlSet &controls,
                                         const PlanningQuery &query, double visibility_radius)
    : world(world), controls(controls), current(query.start), target(query.goal),
      radius(visibility_radius) {
    if (!std::isfinite(radius) || radius < 0)
        throw std::invalid_argument("Visibility radius must be finite and nonnegative");

    // Keep the map optimistic for planning and track visibility separately.
    known_map.empty_map(world.width, world.height);
    if (!known_map.in_bounds(current.i, current.j) || !known_map.in_bounds(target.i, target.j) ||
        current.theta < 0 || current.theta >= NUM_HEADINGS ||
        target.theta < 0 || target.theta >= NUM_HEADINGS)
        throw std::invalid_argument("Scenario poses must be on the map with valid headings");
    if (world.cells[current.i][current.j])
        throw std::invalid_argument("Scenario start is blocked");

    known_map.filename = world.filename + " (observed)";
    observed.assign(world.height, vector<bool>(world.width, false));
}

bool IncrementalScenario::is_observed(int row, int column) const {
    return row >= 0 && row < world.height && column >= 0 && column < world.width &&
           observed[row][column];
}

vector<CellObservation> IncrementalScenario::observe() {
    vector<CellObservation> changes;
    // Scan only the clipped bounding square, then keep cells inside the disk.
    const int extent = static_cast<int>(std::min(radius, double(std::max(world.height, world.width))));
    const double radius_squared = radius * radius;
    for (int row = std::max(0, current.i - extent);
         row <= std::min(world.height - 1, current.i + extent); ++row) {
        for (int column = std::max(0, current.j - extent);
             column <= std::min(world.width - 1, current.j + extent); ++column) {
            const int di = row - current.i;
            const int dj = column - current.j;
            // In a static world each cell needs to be reported only once.
            if (observed[row][column] || di * di + dj * dj > radius_squared) continue;

            const bool blocked = world.cells[row][column];
            changes.push_back({row, column, blocked});
            observed[row][column] = true;
            known_map.cells[row][column] = blocked;
        }
    }
    return changes;
}

MoveResult IncrementalScenario::try_move(int primitive_id) {
    if (primitive_id < 0 || static_cast<size_t>(primitive_id) >= controls.list_all_prims.size())
        return MoveResult::InvalidPrimitive;
    const Primitive *primitive = controls.list_all_prims[primitive_id];
    if (!primitive || primitive->start_theta != current.theta)
        return MoveResult::InvalidPrimitive;

    // Translate primitive-relative offsets from the current pose. Only this
    // execution check uses hidden terrain; planners use the observed map.
    const auto is_free = [this](int di, int dj) {
        const int row = current.i + di;
        const int column = current.j + dj;
        return row >= 0 && row < world.height && column >= 0 && column < world.width &&
               !world.cells[row][column];
    };
    for (size_t k = 0; k < primitive->swept_cells_i.size(); ++k) {
        if (!is_free(primitive->swept_cells_i[k], primitive->swept_cells_j[k]))
            return MoveResult::Blocked;
    }
    const auto endpoint = primitive->goal;
    // Check the endpoint even if it is not explicitly listed in the trace.
    if (!is_free(endpoint->i, endpoint->j)) return MoveResult::Blocked;

    current = Vertex(current.i + endpoint->i, current.j + endpoint->j, endpoint->theta);
    return MoveResult::Moved;
}
