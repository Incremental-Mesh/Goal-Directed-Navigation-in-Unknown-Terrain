#pragma once

#include <cstdint>

#include "common.hpp"
#include "searching.hpp"

// A map-independent pose pair shared by fixed-map and incremental tests.
struct PlanningQuery {
    Vertex start;
    Vertex goal;
};

struct HiddenObstacles {
    double percent;
    std::uint32_t seed;
};

// Sample distinct free cells while preserving the start and goal cells.
Map add_hidden_obstacles(const Map &base, const PlanningQuery &query, HiddenObstacles settings);

// A newly observed cell in the planning map.
struct CellObservation {
    int row, column;
    bool blocked;
};

enum class MoveResult {
    Moved,
    Blocked,
    InvalidPrimitive
};

// One run with a single-cell robot. The world and control set must outlive the scenario.
class IncrementalScenario {
public:
    // The optional prior map describes terrain known before sensing.
    IncrementalScenario(const Map &world, const ControlSet &controls,
                        const PlanningQuery &query, double visibility_radius,
                        const Map *prior_map = nullptr);

    const Vertex &pose() const { return current; }
    const Vertex &goal() const { return target; }
    bool valid_start() const { return start_valid; }

    // Unknown cells are optimistic (free). Use this map for planning only.
    // The mutable reference matches the existing SearchAlgorithm interface.
    Map &planning_map() { return known_map; }
    bool is_observed(int row, int column) const;

    // Reveal terrain in a Euclidean disk.
    // There is no line-of-sight occlusion. Call at the start and after moving.
    vector<CellObservation> observe();

    // Check the whole primitive against the true map before advancing.
    // A failed move changes neither the pose nor the observed map and does not
    // disclose the location of a hidden obstacle.
    MoveResult try_move(int primitive_id);

private:
    const Map &world;
    const ControlSet &controls;
    Vertex current, target;
    double radius;
    bool start_valid;
    bool cell_is_free(int row, int column) const;
    Map known_map;
    vector<vector<bool>> observed;
};
