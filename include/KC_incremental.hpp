#pragma once

#include "KC_searching.hpp"

// A map-independent pose pair shared by fixed-map and incremental tests.
struct PlanningQuery {
    Vertex start;
    Vertex goal;
};

// One newly observed cell. A free observation is distinct from an unknown cell.
struct CellObservation {
    int row, column;
    bool blocked;
};

enum class MoveResult {
    Moved,
    Blocked,
    InvalidPrimitive
};

// One run on a static world. The world and control set must outlive the scenario.
class IncrementalScenario {
public:
    IncrementalScenario(const Map &world, const ControlSet &controls,
                        const PlanningQuery &query, double visibility_radius);

    const Vertex &pose() const { return current; }
    const Vertex &goal() const { return target; }

    // Unknown cells are optimistic (free). Use this map for planning only.
    // The mutable reference matches the existing SearchAlgorithm interface.
    Map &planning_map() { return known_map; }
    bool is_observed(int row, int column) const;

    // Reveal newly seen cells in a Euclidean disk, including free cells.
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
    Map known_map;
    vector<vector<bool>> observed;
};
