// Reuse the benchmark episode, including its collision checks and stopping rules.
#define main mesh_benchmark_main
#include "../../src/testing.cpp"
#undef main

struct PlanEvent {
    int move;
    vector<int> path;
    std::int64_t steps, checks;
    double seconds;
};

template<class Planner>
class Recorder : public Planner {
public:
    using Planner::Planner;
    vector<PlanEvent> events;
    int move = -1;

    void solve(const Vertex *start, const Vertex *goal) {
        Planner::solve(start, goal);
        events.push_back({move, this->path, this->steps, this->checked_cells, this->total_runtime});
    }
};

template<>
void notify_obstacles(Recorder<EndpointAstar> &planner, const vector<CellObservation> &) {
    ++planner.move;
}

// The episode's generic notification hook is a no-op for A* only.
template<>
void notify_obstacles(Recorder<DStarExtraLite> &planner, const vector<CellObservation> &cells) {
    ++planner.move;
    notify_obstacles(static_cast<DStarExtraLite &>(planner), cells);
}

template<class Planner>
void record(Planner &planner, IncrementalScenario &scenario, ControlSet &controls) {
    ostringstream report;
    report << setprecision(12);
    run_repeated_episode(report, scenario, planner, controls);
    cout << report.str() << setprecision(12);
    for (const auto &event : planner.events) {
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
        int variant = stoi(argv[5]);
        if (variant < 0 || variant > 7) throw runtime_error("Invalid variant");
        if (variant < 6) {
            using A = EndpointAstar;
            const A::Mode modes[] = {A::Mode::Repeated, A::Mode::Adaptive, A::Mode::Multipath};
            Recorder<A> planner(scenario.planning_map(), controls,
                variant % 2 ? A::Successors::Mesh : A::Successors::Lattice, modes[variant / 2]);
            record(planner, scenario, controls);
        } else {
            using D = DStarExtraLite;
            Recorder<D> planner(scenario.planning_map(), controls,
                variant % 2 ? D::Predecessors::Mesh : D::Predecessors::Lattice);
            record(planner, scenario, controls);
        }
    } catch (const exception &e) {
        cerr << e.what() << '\n';
        return 1;
    }
}

