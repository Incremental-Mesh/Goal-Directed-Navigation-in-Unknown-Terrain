#pragma once

#include "common.hpp"
#include "searching.hpp"

// A map-independent pose pair shared by fixed-map and incremental tests.
struct PlanningQuery {
    Vertex start;
    Vertex goal;
};

// An observed-free or newly forbidden center cell in the planning map.
struct CellObservation {
    int row, column;
    bool blocked;
};

enum class MoveResult {
    Moved,
    Blocked,
    InvalidPrimitive
};

// Axis-aligned footprint centered on the pose cell.
struct RobotSize {
    int width = 1, height = 1;

    bool valid() const {
        return width > 0 && height > 0 && width % 2 == 1 && height % 2 == 1 &&
               width <= MAX_MAP_WIDTH && height <= MAX_MAP_HEIGHT;
    }
};

// One run on a static world. The world and control set must outlive the scenario.
class IncrementalScenario {
public:
    IncrementalScenario(const Map &world, const ControlSet &controls,
                        const PlanningQuery &query, double visibility_radius, RobotSize robot = {});

    const Vertex &pose() const { return current; }
    const Vertex &goal() const { return target; }
    bool valid_start() const { return start_valid; }

    // Unknown cells are optimistic (free). Use this map for planning only.
    // The mutable reference matches the existing SearchAlgorithm interface.
    Map &planning_map() { return known_map; }
    bool is_observed(int row, int column) const;

    // Reveal terrain in a Euclidean disk and expand obstacles by the footprint.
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
    int half_width, half_height;
    bool start_valid;
    bool footprint_is_free(int row, int column) const;
    Map known_map;
    vector<vector<bool>> observed;
};
