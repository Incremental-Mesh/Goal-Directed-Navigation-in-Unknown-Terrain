#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

#include "dstar_extra_lite.hpp"
#include "incremental.hpp"
#include "mpaa.hpp"

MyHEAP *HEAP = nullptr;

static bool remaining_plan_is_clear(Map &map, const ControlSet &controls, Vertex pose,
                                    const vector<int> &path, size_t next_primitive) {
    const auto is_free = [&map](int row, int column) {
        return map.in_bounds(row, column) && map.traversable(row, column);
    };
    for (size_t step = next_primitive; step < path.size(); ++step) {
        const int id = path[step];
        if (id < 0 || static_cast<size_t>(id) >= controls.list_all_prims.size()) return false;
        const Primitive *primitive = controls.list_all_prims[id];
        if (!primitive || primitive->start_theta != pose.theta) return false;

        // Swept cells are relative to the start pose of this primitive, not
        // the start pose of the whole path.
        for (size_t k = 0; k < primitive->swept_cells_i.size(); ++k) {
            if (!is_free(pose.i + primitive->swept_cells_i[k], pose.j + primitive->swept_cells_j[k]))
                return false;
        }
        const auto endpoint = primitive->goal;
        pose = Vertex(pose.i + endpoint->i, pose.j + endpoint->j, endpoint->theta);
        if (!is_free(pose.i, pose.j)) return false;
    }
    return true;
}

template <typename Planner>
static void notify_obstacles(Planner &, const vector<CellObservation> &) {}

static void notify_obstacles(DStarExtraLite &planner, const vector<CellObservation> &observations) {
    // Unknown and observed-free cells have the same optimistic cost.
    for (const auto &cell : observations)
        if (cell.blocked) planner.notify_cell_changed(cell.row, cell.column);
}

template <typename Planner>
static void run_repeated_episode(ostream &out, IncrementalScenario &scenario,
                                 Planner &planner, ControlSet &controls) {
    using Clock = chrono::steady_clock;
    Vertex goal = scenario.goal();
    int replans = 0;
    long long search_steps = 0, checked_cells = 0;
    double planning_seconds = 0.0, search_and_reconstruction_seconds = 0.0;
    double executed_cost = 0.0;
    vector<int> executed;
    const char *status = scenario.valid_start() ? "reached" : "invalid_start";
    // The planner owns the path; this cursor skips primitives already executed.
    size_t next_primitive = planner.path.size();

    // Replanning from the same pose on an unchanged map repeats the same
    // decision. Following a cached suffix does not make a new decision.
    set<tuple<int, int, int>> poses_since_map_change;
    const auto episode_start = Clock::now();
    if (scenario.valid_start()) notify_obstacles(planner, scenario.observe());
    while (scenario.valid_start()) {
        Vertex current = scenario.pose();
        if (current.i == goal.i && current.j == goal.j && current.theta == goal.theta) break;
        if (next_primitive == planner.path.size()) {
            if (!poses_since_map_change.emplace(current.i, current.j, current.theta).second) {
                status = "cycle";
                break;
            }

            const auto plan_start = Clock::now();
            planner.solve(&current, &goal);
            planning_seconds += chrono::duration<double>(Clock::now() - plan_start).count();
            ++replans;
            search_and_reconstruction_seconds += planner.total_runtime;
            search_steps += planner.steps;
            checked_cells += planner.checked_cells;

            if (!planner.is_solved) {
                status = "no_path";
                break;
            }
            if (planner.path.empty()) {
                status = "empty_plan";
                break;
            }
            next_primitive = 0;
        }

        const int id = planner.path[next_primitive];
        const auto move = scenario.try_move(id);
        if (move != MoveResult::Moved) {
            // A blocked primitive outside visibility supplies no map update.
            // Replanning from the same pose and map would retry the same move.
            status = move == MoveResult::Blocked ? "blocked" : "invalid_primitive";
            break;
        }

        executed.push_back(id);
        executed_cost += controls.cost(id);
        ++next_primitive;
        const auto observations = scenario.observe();
        notify_obstacles(planner, observations);
        // Unknown and observed-free cells both look free to the planner, so
        // only a newly observed obstacle can invalidate the saved suffix.
        if (any_of(observations.begin(), observations.end(),
                   [](const CellObservation &cell) { return cell.blocked; })) {
            poses_since_map_change.clear();
            if (!remaining_plan_is_clear(scenario.planning_map(), controls, scenario.pose(),
                                         planner.path, next_primitive))
                next_primitive = planner.path.size();
        }
    }
    const double episode_seconds = chrono::duration<double>(Clock::now() - episode_start).count();

    out << "Algorithm: " << planner.name << '\n'
        << "Status: " << status << '\n'
        << "Final pose: " << scenario.pose().i << ' ' << scenario.pose().j << ' '
        << scenario.pose().theta << '\n'
        << "Replans: " << replans << '\n'
        << "Executed moves: " << executed.size() << '\n'
        << "Executed cost: " << executed_cost << '\n'
        << "Search steps: " << search_steps << '\n'
        << "Planner collision checks: " << checked_cells << '\n'
        << "Search + reconstruction (s): " << search_and_reconstruction_seconds << '\n'
        << "Planning wall time (s): " << planning_seconds << '\n'
        << "Episode wall time (s): " << episode_seconds << '\n'
        << "Executed primitive IDs:";
    for (int id : executed) out << ' ' << id;
    out << "\n\n";

    cout << planner.name << ": " << status << " (" << executed.size()
         << " moves, " << replans << " replans)\n";
}


enum class Suite { All, Astar, Repeated, DStarExtraLite };

static void run_variant(ostream &out, const Map &world, ControlSet &controls,
                        const PlanningQuery &query, double radius, size_t variant, RobotSize robot) {
    IncrementalScenario scenario(world, controls, query, radius, robot);
    if (variant < 6) {
        using Mode = EndpointAstar::Mode;
        using Successors = EndpointAstar::Successors;
        const Mode modes[] = {Mode::Repeated, Mode::Adaptive, Mode::Multipath};
        EndpointAstar planner(scenario.planning_map(), controls,
                              variant % 2 == 0 ? Successors::Lattice : Successors::Mesh,
                              modes[variant / 2]);
        run_repeated_episode(out, scenario, planner, controls);
        out << "Cached suffix reuses: " << planner.suffix_reuses << "\n\n";
    } else {
        using Predecessors = DStarExtraLite::Predecessors;
        DStarExtraLite planner(scenario.planning_map(), controls,
                               variant == 6 ? Predecessors::Lattice : Predecessors::Mesh);
        run_repeated_episode(out, scenario, planner, controls);
        out << "Tree nodes cut: " << planner.nodes_cut << '\n'
            << "Frontier seeds reopened: " << planner.seeds_reopened << "\n\n";
    }
}

static void print_poses(ostream &out, const PlanningQuery &query) {
    out << "Start: " << query.start.i << ' ' << query.start.j << ' ' << query.start.theta << '\n'
        << "Goal: " << query.goal.i << ' ' << query.goal.j << ' ' << query.goal.theta << "\n\n";
}

static void run_trial(ostream &out, const Map &world, ControlSet &controls,
                      const PlanningQuery &query, double radius, Suite suite, RobotSize robot,
                      size_t trial_index = 0, const string &header = "") {
    const size_t first = suite == Suite::DStarExtraLite ? 6 : 0;
    const size_t count = suite == Suite::All ? 8 : suite == Suite::Astar ? 6 : 2;
    for (size_t position = 0; position < count; ++position) {
        const size_t variant = first + (trial_index + position) % count;
        if (!header.empty()) {
            out << header << "\nVariant: " << variant << '\n';
            print_poses(out, query);
        }
        run_variant(out, world, controls, query, radius, variant, robot);
        if (!header.empty()) out << "End episode\n\n";
        out.flush();
        if (!out) throw runtime_error("Cannot write benchmark results");
    }
}

static void run_benchmark(ostream &out, ControlSet &controls, const string &query_file,
                          Suite suite, RobotSize robot) {
    ifstream input(query_file);
    if (!input) throw runtime_error("Cannot open query list: " + query_file);
    Map world;
    string loaded_map;
    set<pair<string, unsigned>> seen;
    size_t trial = 0;
    for (string line; getline(input, line);) {
        if (line.empty() || line[0] == '#') continue;
        istringstream fields(line);
        string map, extra;
        unsigned id;
        int si, sj, st, gi, gj, gt;
        if (!(fields >> map >> id >> si >> sj >> st >> gi >> gj >> gt) || (fields >> extra) ||
            !seen.emplace(map, id).second)
            throw runtime_error("Invalid or duplicate benchmark query: " + line);
        if (map != loaded_map) {
            world = Map{};
            world.read_file_to_cells("maps/" + map + ".map");
            loaded_map = map;
        }
        const PlanningQuery query{Vertex(si, sj, st), Vertex(gi, gj, gt)};
        for (int radius : {20, 50}) {
            const string header = "=== " + map + " | long " + to_string(id) +
                                  " | radius " + to_string(radius) + " ===";
            run_trial(out, world, controls, query, radius, suite, robot, trial++, header);
        }
    }
    if (!input.eof() || trial == 0) throw runtime_error("Cannot read any more benchmark queries: " + query_file);
}

static Vertex parse_pose(const string &value) {
    istringstream in(value);
    int i, j, heading;
    string extra;
    if (!(in >> i >> j >> heading) || (in >> extra))
        throw runtime_error("Expected a pose of the form 'row column heading': " + value);
    return Vertex(i, j, heading);
}

static RobotSize parse_robot_size(const string &value) {
    istringstream fields(value);
    RobotSize robot;
    char separator;
    string extra;
    if (!(fields >> robot.width >> separator >> robot.height) || separator != 'x' ||
        (fields >> extra) || !robot.valid())
        throw runtime_error("Expected a robot size with positive odd dimensions, e.g. 3x3: " + value);
    return robot;
}

static void print_help() {
    cout << "mesh_astar --mode benchmark [--queries data/long_queries.txt]\n"
         << "          [--suite all|astar|repeated|dstar] [--out res/benchmark.txt] [--prim file]\n"
         << "          [--robot-size 1x1]\n"
         << "mesh_astar --mode repeated-compare|repeated-dstar-extra-lite\n"
         << "          --map file --start \"row column heading\" --goal \"row column heading\"\n"
         << "          --visibility-radius cells [--prim file] [--out-prefix prefix] [--robot-size 1x1]\n";
}

int main(int argc, char **argv) {
    try {
        if (argc == 1 || (argc == 2 && string(argv[1]) == "--help")) {
            print_help();
            return 0;
        }
        const set<string> common = {"--mode", "--prim", "--robot-size"};
        const set<string> batch = {"--queries", "--suite", "--out"};
        const set<string> single = {"--map", "--start", "--goal", "--visibility-radius", "--out-prefix"};
        map<string, string> options;
        for (int i = 1; i < argc; i += 2) {
            if (i + 1 == argc || !options.emplace(argv[i], argv[i + 1]).second)
                throw runtime_error("Options require one value and may only be specified once");
        }
        const auto option = [&options](const string &name, const string &fallback = "") {
            const auto it = options.find(name);
            return it == options.end() ? fallback : it->second;
        };

        const string mode = option("--mode");
        const bool benchmark = mode == "benchmark";
        if (!benchmark && mode != "repeated-compare" && mode != "repeated-dstar-extra-lite")
            throw runtime_error("Unknown mode: " + mode);
        for (const auto &entry : options)
            if (!common.count(entry.first) && !(benchmark ? batch : single).count(entry.first))
                throw runtime_error("Unknown option for " + mode + ": " + entry.first);
        const auto parse_number = [](const string &value) {
            size_t parsed = 0;
            const double n = stod(value, &parsed);
            if (parsed != value.size() || !isfinite(n)) throw runtime_error("Invalid number: " + value);
            return n;
        };
        const RobotSize robot = parse_robot_size(option("--robot-size", "1x1"));
        MyHEAP heap;
        HEAP = &heap;
        ControlSet controls;
        const auto primitive_file = option("--prim", "data/base_control_set.txt");
        controls.load_primitives(primitive_file);
        if (benchmark) {
            const auto selection = option("--suite", "all");
            const Suite suite = selection == "astar" ? Suite::Astar
                              : selection == "repeated" ? Suite::Repeated
                              : selection == "dstar" ? Suite::DStarExtraLite : Suite::All;
            if (suite == Suite::All && selection != "all") throw runtime_error("Unknown suite: " + selection);
            const auto report = option("--out", "res/benchmark.txt");
            const auto queries = option("--queries", "data/long_queries.txt");
            if (filesystem::exists(report) && filesystem::equivalent(report, queries))
                throw runtime_error("Benchmark output must not overwrite the query list");
            ofstream out(report);
            if (!out) throw runtime_error("Cannot open benchmark output: " + report);
            out << setprecision(9) << "Long incremental benchmark; query list: " << queries
                << "; control set: " << primitive_file << "; suite: " << selection
                << "; robot size: " << robot.width << 'x' << robot.height
                << "; exact goals; weight 1; sequential execution\n\n";
            run_benchmark(out, controls, queries, suite, robot);
        } else {
            const bool dstar = mode == "repeated-dstar-extra-lite";
            const auto suite = dstar ? Suite::DStarExtraLite : Suite::Astar;
            const double radius = parse_number(option("--visibility-radius"));
            if (radius < 0) throw runtime_error("Visibility radius must be nonnegative");
            const PlanningQuery query{parse_pose(option("--start")), parse_pose(option("--goal"))};
            Map world;
            world.read_file_to_cells(option("--map"));
            const auto report = option("--out-prefix", "res/") +
                (dstar ? "result_DStarExtraLite.txt" : "result_EndpointComparison.txt");
            ofstream out(report);
            if (!out) throw runtime_error("Cannot open benchmark output: " + report);
            out << setprecision(9) << "Map: " << world.filename << "\nControl set: " << primitive_file
                << "\nVisibility radius: " << radius << "\nHeuristic weight: 1\n"
                << "Robot size: " << robot.width << 'x' << robot.height << '\n';
            print_poses(out, query);
            run_trial(out, world, controls, query, radius, suite, robot);
        }
        return 0;
    } catch (const exception &e) {
        cerr << "Planning failed: " << e.what() << '\n';
        return 1;
    }
}
