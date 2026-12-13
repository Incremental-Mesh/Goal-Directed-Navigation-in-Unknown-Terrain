#include "incremental.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

#include "common.hpp"

Map add_hidden_obstacles(const Map &base, const PlanningQuery &query, HiddenObstacles settings) {
    if (!std::isfinite(settings.percent) || settings.percent < 0 || settings.percent > 100)
        throw std::invalid_argument("Hidden obstacle percentage must be between 0 and 100");

    Map world = base;
    if (settings.percent == 0) return world;

    const auto index = [&base](const Vertex &pose) {
        if (pose.i < 0 || pose.i >= base.height || pose.j < 0 || pose.j >= base.width)
            throw std::invalid_argument("Scenario poses must be on the map");
        return pose.i * base.width + pose.j;
    };
    const int start = index(query.start);
    const int goal = index(query.goal);
    vector<int> candidates;
    size_t free_count = 0;
    for (int row = 0; row < base.height; ++row) {
        for (int column = 0; column < base.width; ++column) {
            if (base.cells[row][column]) continue;
            ++free_count;
            const int cell = row * base.width + column;
            if (cell != start && cell != goal) candidates.push_back(cell);
        }
    }

    const size_t count = std::min(candidates.size(),
                                  static_cast<size_t>(std::round(settings.percent * free_count / 100)));
    std::seed_seq seed{settings.seed, static_cast<std::uint32_t>(start),
                       static_cast<std::uint32_t>(goal)};
    std::mt19937 rng(seed);
    // Partial Fisher–Yates with a bounded draw independent of library implementations.
    constexpr std::uint64_t rng_range = std::uint64_t{1} << 32;
    for (size_t i = 0; i < count; ++i) {
        const size_t remaining = candidates.size() - i;
        const std::uint64_t limit = rng_range - rng_range % remaining;
        auto draw = rng();
        while (draw >= limit) draw = rng();
        std::swap(candidates[i], candidates[i + draw % remaining]);
        const int cell = candidates[i];
        world.cells[cell / base.width][cell % base.width] = true;
    }
    return world;
}

IncrementalScenario::IncrementalScenario(const Map &world, const ControlSet &controls,
                                         const PlanningQuery &query, double visibility_radius,
                                         const Map *prior_map)
    : world(world), controls(controls), current(query.start), target(query.goal),
      radius(visibility_radius) {
    if (!std::isfinite(radius) || radius < 0)
        throw std::invalid_argument("Visibility radius must be finite and nonnegative");

    if (prior_map) {
        if (prior_map->width != world.width || prior_map->height != world.height)
            throw std::invalid_argument("Prior map dimensions must match the world");
        known_map = *prior_map;
    } else {
        known_map.empty_map(world.width, world.height);
    }
    if (!known_map.in_bounds(current.i, current.j) || !known_map.in_bounds(target.i, target.j) ||
        current.theta < 0 || current.theta >= NUM_HEADINGS ||
        target.theta < 0 || target.theta >= NUM_HEADINGS)
        throw std::invalid_argument("Scenario poses must be on the map with valid headings");
    start_valid = cell_is_free(current.i, current.j);

    known_map.filename = world.filename + (prior_map ? " (known and observed)" : " (observed)");
    observed.assign(world.height, vector<bool>(world.width, false));
}

bool IncrementalScenario::cell_is_free(int row, int column) const {
    return row >= 0 && row < world.height && column >= 0 && column < world.width &&
           !world.cells[row][column];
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

            observed[row][column] = true;
            if (known_map.cells[row][column]) continue;
            const bool blocked = world.cells[row][column];
            known_map.cells[row][column] = blocked;
            changes.push_back({row, column, blocked});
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
    if (!start_valid) return MoveResult::Blocked;

    // Translate primitive-relative offsets from the current pose. Only this
    // execution check uses hidden terrain; planners use the observed map.
    const auto is_free = [this](int di, int dj) {
        return cell_is_free(current.i + di, current.j + dj);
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
