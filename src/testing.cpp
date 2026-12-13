#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>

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

static void run_repeated_episode(ostream &out, IncrementalScenario &scenario,
                                 EndpointAstar &planner, ControlSet &controls,
                                 const std::function<void(size_t, const EndpointAstar &)> &record_plan = {}) {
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
    if (scenario.valid_start()) scenario.observe();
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
            if (record_plan) record_plan(executed.size(), planner);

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


enum class Suite { Astar, Repeated };

static constexpr std::array planner_modes{EndpointAstar::Mode::Repeated, EndpointAstar::Mode::Adaptive,
                                          EndpointAstar::Mode::Multipath};
static constexpr size_t planner_count = 2 * planner_modes.size();

static EndpointAstar make_planner(Map &map, ControlSet &controls, size_t variant) {
    using Successors = EndpointAstar::Successors;
    return EndpointAstar(map, controls, variant % 2 ? Successors::Mesh : Successors::Lattice,
                         planner_modes[variant / 2]);
}

static void run_variant(ostream &out, const Map &world, ControlSet &controls,
                        const PlanningQuery &query, double radius, size_t variant, const Map *prior_map) {
    IncrementalScenario scenario(world, controls, query, radius, prior_map);
    auto planner = make_planner(scenario.planning_map(), controls, variant);
    run_repeated_episode(out, scenario, planner, controls);
    out << "Cached suffix reuses: " << planner.suffix_reuses << "\n\n";
}

static void print_poses(ostream &out, const PlanningQuery &query) {
    out << "Start: " << query.start.i << ' ' << query.start.j << ' ' << query.start.theta << '\n'
        << "Goal: " << query.goal.i << ' ' << query.goal.j << ' ' << query.goal.theta << "\n\n";
}

static void run_trial(ostream &out, const Map &world, ControlSet &controls,
                      const PlanningQuery &query, double radius, Suite suite, const Map *prior_map,
                      size_t trial_index = 0, const string &header = "") {
    const size_t count = suite == Suite::Repeated ? 2 : planner_count;
    for (size_t position = 0; position < count; ++position) {
        const size_t variant = (trial_index + position) % count;
        if (!header.empty()) {
            out << header << "\nVariant: " << variant << '\n';
            print_poses(out, query);
        }
        run_variant(out, world, controls, query, radius, variant, prior_map);
        if (!header.empty()) out << "End episode\n\n";
        out.flush();
        if (!out) throw runtime_error("Cannot write benchmark results");
    }
}

static void run_benchmark(ostream &out, ControlSet &controls, const string &query_file,
                          Suite suite, const optional<HiddenObstacles> &obstacles) {
    ifstream input(query_file);
    if (!input) throw runtime_error("Cannot open query list: " + query_file);
    Map base;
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
            base = Map{};
            base.read_file_to_cells("maps/" + map + ".map");
            loaded_map = map;
        }
        const PlanningQuery query{Vertex(si, sj, st), Vertex(gi, gj, gt)};
        const auto augmented = obstacles ? optional{add_hidden_obstacles(base, query, *obstacles)} : nullopt;
        for (int radius : {20, 50}) {
            const string header = "=== " + map + " | long " + to_string(id) +
                                  " | radius " + to_string(radius) + " ===";
            run_trial(out, augmented ? *augmented : base, controls, query, radius, suite,
                      augmented ? &base : nullptr, trial++, header);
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

static double parse_number(const string &value) {
    size_t parsed = 0;
    const double n = stod(value, &parsed);
    if (parsed != value.size() || !isfinite(n)) throw runtime_error("Invalid number: " + value);
    return n;
}

static HiddenObstacles parse_hidden_obstacles(const string &percent, const string &seed) {
    const double value = parse_number(percent);
    if (value < 0 || value > 100)
        throw runtime_error("Hidden obstacle percentage must be between 0 and 100");
    std::uint32_t parsed_seed;
    const auto end = seed.data() + seed.size();
    const auto parsed = from_chars(seed.data(), end, parsed_seed);
    if (parsed.ec != errc{} || parsed.ptr != end)
        throw runtime_error("Expected a 32-bit unsigned integer for --seed");
    return {value, parsed_seed};
}

static void print_help() {
    cout << "mesh_astar --mode benchmark [--queries data/long_queries.txt]\n"
         << "          [--suite all|astar|repeated] [--out res/benchmark.txt] [--prim file]\n"
         << "          [--hidden-obstacles percent [--seed 42]]\n"
         << "mesh_astar --mode repeated-compare\n"
         << "          --map file --start \"row column heading\" --goal \"row column heading\"\n"
         << "          --visibility-radius cells [--prim file] [--out-prefix prefix]\n"
         << "          [--hidden-obstacles percent [--seed 42]]\n";
}

int main(int argc, char **argv) {
    try {
        if (argc == 1 || (argc == 2 && string(argv[1]) == "--help")) {
            print_help();
            return 0;
        }
        const set<string> common = {"--mode", "--prim", "--hidden-obstacles", "--seed"};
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
        if (!benchmark && mode != "repeated-compare")
            throw runtime_error("Unknown mode: " + mode);
        for (const auto &entry : options)
            if (!common.count(entry.first) && !(benchmark ? batch : single).count(entry.first))
                throw runtime_error("Unknown option for " + mode + ": " + entry.first);
        optional<HiddenObstacles> obstacles;
        if (options.count("--hidden-obstacles"))
            obstacles = parse_hidden_obstacles(option("--hidden-obstacles"), option("--seed", "42"));
        else if (options.count("--seed"))
            throw runtime_error("--seed requires --hidden-obstacles");
        MyHEAP heap;
        HEAP = &heap;
        ControlSet controls;
        const auto primitive_file = option("--prim", "data/base_control_set.txt");
        controls.load_primitives(primitive_file);
        if (benchmark) {
            const auto selection = option("--suite", "all");
            if (selection != "all" && selection != "astar" && selection != "repeated")
                throw runtime_error("Unknown suite: " + selection);
            const auto suite = selection == "repeated" ? Suite::Repeated : Suite::Astar;
            const auto report = option("--out", "res/benchmark.txt");
            const auto queries = option("--queries", "data/long_queries.txt");
            if (filesystem::exists(report) && filesystem::equivalent(report, queries))
                throw runtime_error("Benchmark output must not overwrite the query list");
            ofstream out(report);
            if (!out) throw runtime_error("Cannot open benchmark output: " + report);
            out << setprecision(9) << "Long incremental benchmark; query list: " << queries
                << "; control set: " << primitive_file << "; suite: " << selection
                << "; robot size: 1x1; exact goals; weight 1; sequential execution";
            if (obstacles)
                out << "; known base map; hidden obstacles (%): " << obstacles->percent << "; seed: " << obstacles->seed;
            out << "\n\n";
            run_benchmark(out, controls, queries, suite, obstacles);
        } else {
            const double radius = parse_number(option("--visibility-radius"));
            if (radius < 0) throw runtime_error("Visibility radius must be nonnegative");
            const PlanningQuery query{parse_pose(option("--start")), parse_pose(option("--goal"))};
            Map base;
            base.read_file_to_cells(option("--map"));
            const auto augmented = obstacles ? optional{add_hidden_obstacles(base, query, *obstacles)} : nullopt;
            const auto report = option("--out-prefix", "res/") + "result_EndpointComparison.txt";
            ofstream out(report);
            if (!out) throw runtime_error("Cannot open benchmark output: " + report);
            out << setprecision(9) << "Map: " << base.filename << "\nControl set: " << primitive_file
                << "\nVisibility radius: " << radius << "\nHeuristic weight: 1\n"
                << "Robot size: 1x1\n";
            if (obstacles)
                out << "Prior: known base map\nHidden obstacles (%): " << obstacles->percent
                    << "\nObstacle seed: " << obstacles->seed << '\n';
            print_poses(out, query);
            run_trial(out, augmented ? *augmented : base, controls, query, radius, Suite::Astar,
                      augmented ? &base : nullptr);
        }
        return 0;
    } catch (const exception &e) {
        cerr << "Planning failed: " << e.what() << '\n';
        return 1;
    }
}
