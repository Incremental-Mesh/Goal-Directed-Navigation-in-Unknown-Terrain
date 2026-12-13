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
        if (argc != 6 && argc != 7)
            throw runtime_error("Expected map, start, goal, radius, variant and optional robot size");
        MyHEAP heap;
        HEAP = &heap;
        ControlSet controls;
        controls.load_primitives("data/base_control_set.txt");
        Map world;
        world.read_file_to_cells(argv[1]);
        const auto robot = argc == 7 ? parse_robot_size(argv[6]) : RobotSize{};
        IncrementalScenario scenario(world, controls, {parse_pose(argv[2]), parse_pose(argv[3])},
                                     stod(argv[4]), robot);
        const int variant = stoi(argv[5]);
        if (variant < 0 || static_cast<size_t>(variant) >= planner_count) throw runtime_error("Invalid variant");
        auto planner = make_planner(scenario.planning_map(), controls, variant);
        record(planner, scenario, controls);
    } catch (const exception &e) {
        cerr << e.what() << '\n';
        return 1;
    }
}

