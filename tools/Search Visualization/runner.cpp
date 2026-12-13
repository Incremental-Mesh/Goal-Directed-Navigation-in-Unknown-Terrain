// Reuse the benchmark episode, including its collision checks and stopping rules.
#define main mesh_benchmark_main
#include "../../src/testing.cpp"
#undef main

struct PlanEvent {
    size_t move;
    vector<int> path;
    std::int64_t steps, checks;
    double seconds;
};

void record(EndpointAstar &planner, IncrementalScenario &scenario, ControlSet &controls) {
    vector<PlanEvent> events;
    ostringstream report;
    report << setprecision(12);
    run_repeated_episode(report, scenario, planner, controls, [&](size_t move, const EndpointAstar &result) {
        events.push_back({move, result.path, result.steps, result.checked_cells, result.total_runtime});
    });
    cout << report.str() << setprecision(12);
    for (const auto &event : events) {
        cout << "Plan: " << event.move
             << ' ' << event.steps << ' ' << event.checks << ' ' << event.seconds;
        for (int id : event.path) cout << ' ' << id;
        cout << '\n';
    }
}

int main(int argc, char **argv) {
    try {
        if (argc != 6 && argc != 8)
            throw runtime_error("Expected map, start, goal, radius, variant and optional hidden obstacle percentage and seed");
        MyHEAP heap;
        HEAP = &heap;
        ControlSet controls;
        controls.load_primitives("data/base_control_set.txt");
        Map base;
        base.read_file_to_cells(argv[1]);
        const PlanningQuery query{parse_pose(argv[2]), parse_pose(argv[3])};
        const auto augmented = argc == 8 ? optional{add_hidden_obstacles(base, query,
                                                   parse_hidden_obstacles(argv[6], argv[7]))} : nullopt;
        const Map &world = augmented ? *augmented : base;
        IncrementalScenario scenario(world, controls, query, parse_number(argv[4]), augmented ? &base : nullptr);
        const int variant = stoi(argv[5]);
        if (variant < 0 || static_cast<size_t>(variant) >= planner_count) throw runtime_error("Invalid variant");
        auto planner = make_planner(scenario.planning_map(), controls, variant);
        record(planner, scenario, controls);
        if (augmented) {
            cout << "Hidden obstacles:";
            for (int row = 0; row < world.height; ++row)
                for (int column = 0; column < world.width; ++column)
                    if (world.cells[row][column] && !base.cells[row][column])
                        cout << ' ' << row * world.width + column;
            cout << '\n';
        }
    } catch (const exception &e) {
        cerr << e.what() << '\n';
        return 1;
    }
}

