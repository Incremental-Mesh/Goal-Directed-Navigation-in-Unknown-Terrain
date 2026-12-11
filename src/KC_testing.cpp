#include <iostream>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <random>
#include <chrono>
#include <thread>
#include <algorithm>
#include <iomanip>
#include <cmath>
#include <set>

// System headers
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#include <getopt.h> 

#include "KC_heap.hpp"
#include "KC_searching.hpp"
#include "KC_structs.hpp"
#include "KC_astar.hpp"
#include "KC_algorithms.hpp"
#include "KC_incremental.hpp"
#include "KC_mpaa.hpp"
#include "KC_dstar_extra_lite.hpp"
#include "common.hpp"
#include "rassert.hpp"

using namespace std;

// Global memory pool
MyHEAP *HEAP = nullptr;

// =============================================================================
// BENCHMARK CONFIGURATION (HARDCODED FOR FORK MODE)
// =============================================================================

// List of maps to test (files must exist in maps/ directory)
vector<string> maps = {
    "Moscow_0_512", 
    //"Labyrinth", 
    //"Milan_1_256"
};

// Control sets (files must exist in data/ directory)
vector<string> cs = {
    "base_control_set",
};

// Corresponding Mesh Graph information (must match indices of 'cs')
vector<string> meshes = {
    "base_mesh_info",
};

// Heuristic weights to test
vector<float> ww = {1.0,};

// Goal tolerance constants
const float GLOBAL_R = 0.0;
const int GLOBAL_A = 0;


// =============================================================================
// HELPER FUNCTIONS
// =============================================================================

static vector<PlanningQuery> load_scenarios(string scen_file, int samples = 3) {
    /*
     Parses testing scenarios from a standard MovingAI .scen file.
     The file specifies start and goal grid coordinates (i, j). For each entry in the file, 'samples' test
     instances are generated. The start and goal headings for each instance are sampled uniformly and 
     independently from [0, NUM_HEADINGS-1].
     Return pose pairs by value so fixed-map tests and incremental runs can
     use the same inputs without sharing mutable agent state.
    */
    vector<PlanningQuery> queries;
    // Keep headings reproducible across runs and planner modes.
    std::random_device dev;
    std::mt19937 rng(dev());
    rng.seed(12345);
    std::uniform_int_distribution<std::mt19937::result_type> dist_theta(0, NUM_HEADINGS - 1);

    ifstream file(scen_file);
    if (!file.is_open()) {
        cerr << "Warning: Cannot open scenario file " << scen_file << ". Benchmarks might fail." << endl;
        return queries;
    }
    
    string line, temp;
    getline(file, temp); // Skip version header

    while (getline(file, line)) {
        stringstream stream(line);
        int start_i, start_j, goal_i, goal_j;
        // MovingAI format: bucket map width height start_x start_y goal_x goal_y dist
        if (!(stream >> temp >> temp >> temp >> temp >> start_j >> start_i >> goal_j >> goal_i))
            continue;
        
        for (int k = 0; k < samples; k++) {
            int start_theta = dist_theta(rng);
            int goal_theta = dist_theta(rng);
            queries.push_back({Vertex(start_i, start_j, start_theta), Vertex(goal_i, goal_j, goal_theta)});
        }
    }
    file.close();
    return queries;
}

void parse_state_string(string s, int &i, int &j, int &theta) {
    stringstream ss(s);
    ss >> i >> j >> theta;
    if (ss.fail()) {
        throw runtime_error("Invalid state string format. Expected 'i j theta', got: " + s);
    }
}

// =============================================================================
// MODE: SINGLE RUN (Detailed Debug)
// =============================================================================

void solve_single_instance(string map_file, string prim_file, string mesh_file, 
                           string start_str, string goal_str, string out_prefix, float w) {
    
    // 1. Initialize
    cout << "Loading data..." << endl;
    Map *map = new Map();
    map->read_file_to_cells(map_file);
    
    ControlSet *control_set = new ControlSet();
    control_set->load_primitives(prim_file);
    
    MeshInfo *mesh_info = new MeshInfo();
    mesh_info->load(mesh_file);

    // 2. Parse Start/Goal
    int si, sj, st, gi, gj, gt;
    parse_state_string(start_str, si, sj, st);
    parse_state_string(goal_str, gi, gj, gt);
    
    Vertex *start = new Vertex(si, sj, st);
    Vertex *finish = new Vertex(gi, gj, gt);

    cout << "Task: " << si << "," << sj << "," << st << " -> " << gi << "," << gj << "," << gt << endl;
    cout << "Heuristic Weight: " << w << endl;

    // 3. Setup Algorithms.
    vector<SearchAlgorithm*> algos;
    
    // a) LazyLBA* (Lattice + Lazy)
    algos.push_back(new SearchAlgorithm("LazyLBA*", map, control_set, nullptr, true, w, GLOBAL_R, GLOBAL_A, ALGO_LATTICE_ASTAR));
    
    // b) LBA* (Lattice + Check immediately)
    algos.push_back(new SearchAlgorithm("LBA*", map, control_set, nullptr, false, w, GLOBAL_R, GLOBAL_A, ALGO_LATTICE_ASTAR));
    
    // c) MeshA* (Mesh + Check immediately, Lazy makes no sense here)
    algos.push_back(new SearchAlgorithm("MeshA*", map, control_set, mesh_info, false, w, GLOBAL_R, GLOBAL_A, ALGO_MESH_ASTAR));
    algos.push_back(new SearchAlgorithm("RevisedMeshAstar", map, control_set, nullptr, false, w, GLOBAL_R, GLOBAL_A, ALGO_REVISED_MESH_ASTAR));

    // 4. Run and Dump
    for (auto algo : algos) {
        cout << "Running " << algo->name << "..." << flush;
        algo->solve(start, finish);
        cout << " Done. Solved: " << algo->is_solved << ", Time: " << algo->total_runtime << "s" << endl;

        // Generate filename: prefix + result_AlgoName.txt
        // e.g., "res/0_result_MeshA*.txt" (we strip '*' for safety usually, but let's keep it simple)
        string clean_name = algo->name;
        if (clean_name == "MeshA*") clean_name = "MeshAstar";
        if (clean_name == "LazyLBA*") clean_name = "LazyLBAstar";
        if (clean_name == "LBA*") clean_name = "LBAstar";

        string filename = out_prefix + "result_" + clean_name + ".txt";
        algo->dump_result_of_search(filename);
    }

    // 5. Cleanup
    for (auto algo : algos) delete algo;
    delete start;
    delete finish;
    delete mesh_info;
    delete control_set;
    delete map;
}

// =============================================================================
// MODE: REPEATED PLANNING (One query with partial visibility)
// =============================================================================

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
    const char *status = "reached";
    // The planner owns the path; this cursor skips primitives already executed.
    size_t next_primitive = planner.path.size();

    // Replanning from the same pose on an unchanged map repeats the same
    // decision. Following a cached suffix does not make a new decision.
    set<tuple<int, int, int>> poses_since_map_change;
    const auto episode_start = Clock::now();
    notify_obstacles(planner, scenario.observe());
    while (true) {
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

enum class RepeatedSuite { Legacy, MPAA, EndpointComparison, DStarExtraLite };

static void solve_repeated_instance(const string &map_file, const string &prim_file,
                                    const string &mesh_file, const string &start_str,
                                    const string &goal_str, const string &out_prefix,
                                    float w, double visibility_radius, RepeatedSuite suite) {
    Map world;
    world.read_file_to_cells(map_file);
    ControlSet controls;
    controls.load_primitives(prim_file);
    MeshInfo mesh;
    if (suite == RepeatedSuite::Legacy) mesh.load(mesh_file);

    int si, sj, st, gi, gj, gt;
    parse_state_string(start_str, si, sj, st);
    parse_state_string(goal_str, gi, gj, gt);
    const PlanningQuery query{Vertex(si, sj, st), Vertex(gi, gj, gt)};
    const string report_name = suite == RepeatedSuite::EndpointComparison ? "result_EndpointComparison.txt"
                             : suite == RepeatedSuite::DStarExtraLite ? "result_DStarExtraLite.txt"
                             : suite == RepeatedSuite::MPAA ? "result_MPAA.txt"
                             : "result_RepeatedPlanning.txt";
    const string report_file = out_prefix + report_name;
    ofstream out(report_file);
    if (!out) throw runtime_error("Cannot write repeated-planning report: " + report_file);
    out << setprecision(9)
        << "Map: " << map_file << '\n'
        << "Control set: " << prim_file << '\n'
        << "Visibility radius: " << visibility_radius << '\n'
        << "Heuristic weight: " << w << '\n'
        << "Start: " << si << ' ' << sj << ' ' << st << '\n'
        << "Goal: " << gi << ' ' << gj << ' ' << gt << "\n\n";

    struct PlannerConfig { const char *name; bool lazy; int algorithm; };
    const PlannerConfig planners[] = {
        {"LBA*", false, ALGO_LATTICE_ASTAR},
        {"LazyLBA*", true, ALGO_LATTICE_ASTAR},
        {"MeshA*", false, ALGO_MESH_ASTAR},
        {"RevisedMeshAstar", false, ALGO_REVISED_MESH_ASTAR}
    };
    if (suite == RepeatedSuite::DStarExtraLite) {
        using Predecessors = DStarExtraLite::Predecessors;
        for (auto predecessors : {Predecessors::Lattice, Predecessors::Mesh}) {
            IncrementalScenario scenario(world, controls, query, visibility_radius);
            DStarExtraLite planner(scenario.planning_map(), controls, predecessors);
            run_repeated_episode(out, scenario, planner, controls);
            out << "Tree nodes cut: " << planner.nodes_cut << '\n'
                << "Frontier seeds reopened: " << planner.seeds_reopened << "\n\n";
        }
    } else if (suite != RepeatedSuite::Legacy) {
        using Mode = EndpointAstar::Mode;
        using Successors = EndpointAstar::Successors;
        using TieBreak = EndpointAstar::TieBreak;
        const bool comparison = suite == RepeatedSuite::EndpointComparison;
        const auto tie_break = comparison ? TieBreak::Pose : TieBreak::FIFO;
        out << "Tie-break: " << (comparison ? "row, column, heading" : "FIFO") << "\n\n";
        for (auto mode : {Mode::Repeated, Mode::Adaptive, Mode::Multipath}) {
            if (!comparison && mode != Mode::Multipath) continue;
            for (auto successors : {Successors::Lattice, Successors::Mesh}) {
                IncrementalScenario scenario(world, controls, query, visibility_radius);
                EndpointAstar planner(scenario.planning_map(), controls, successors, mode, tie_break);
                run_repeated_episode(out, scenario, planner, controls);
                out << "Cached suffix reuses (" << planner.name << "): " << planner.suffix_reuses << "\n\n";
            }
        }
    } else {
        for (const auto &config : planners) {
            IncrementalScenario scenario(world, controls, query, visibility_radius);
            // Goal tolerance is independent of visibility radius; repeated mode uses exact goals.
            SearchAlgorithm planner(config.name, &scenario.planning_map(), &controls, &mesh,
                                    config.lazy, w, 0.0f, 0, config.algorithm);
            run_repeated_episode(out, scenario, planner, controls);
        }
    }
    out.close();
    if (!out) throw runtime_error("Cannot finish repeated-planning report: " + report_file);
    cout << "Wrote " << report_file << '\n';
}

// =============================================================================
// MODE: BENCHMARK (Mass Testing)
// =============================================================================

void run_test_suite(string map_path, string scen_path, string prim_path, string mesh_path, float w, 
                    string out_file) {
    
    // Load resources
    Map *map = new Map();
    map->read_file_to_cells(map_path);

    ControlSet *control_set = new ControlSet();
    control_set->load_primitives(prim_path);

    MeshInfo *mesh_info = new MeshInfo();
    mesh_info->load(mesh_path);

    auto queries = load_scenarios(scen_path);
    int num_tests = min((int)queries.size(), MAX_TESTS);

    ofstream resfile(out_file);
    if (!resfile.is_open()) {
        cerr << "Error writing to " << out_file << endl;
        exit(1);
    }

    resfile << "TOTAL_TESTS: " << num_tests << endl;
    
    // Define algorithms for the suite
    vector<SearchAlgorithm*> algos = {
        new SearchAlgorithm("MeshA*", map, control_set, mesh_info, false, w, GLOBAL_R, GLOBAL_A, ALGO_MESH_ASTAR),
        new SearchAlgorithm("LBA*", map, control_set, nullptr, false, w, GLOBAL_R, GLOBAL_A, ALGO_LATTICE_ASTAR),
        new SearchAlgorithm("LazyLBA*", map, control_set, nullptr, true, w, GLOBAL_R, GLOBAL_A, ALGO_LATTICE_ASTAR)
    };

    for (int i = 0; i < num_tests; i++) {
        // Every planner gets the same start and goal for this trial.
        auto &query = queries[i];
        resfile << "=== Test " << i << " ===" << endl;
        resfile << "Start: " << query.start.i << " " << query.start.j << " " << query.start.theta << endl;
        resfile << "Goal: " << query.goal.i << " " << query.goal.j << " " << query.goal.theta << endl;
        resfile << "---" << endl;

        for (auto algo : algos) {
            algo->solve(&query.start, &query.goal);

            double len = algo->is_solved ? metric_length(algo->path, control_set) : 0.0;
            double aol = algo->is_solved ? metric_AOL(algo->path, control_set) : 0.0;

            resfile << "Algorithm: " << algo->name << endl;
            resfile << "result (solved, steps, cost): " << (int)algo->is_solved << " " << algo->steps << " " << algo->cost_path << endl;
            resfile << "metrics (length, AOL): " << len << " " << aol << endl;
            resfile << "number of checked cells: " << algo->checked_cells << endl;
            resfile << "time in working: " << algo->total_runtime << endl;
            resfile << "---" << endl;
        }
    }
    resfile.close();

    // Cleanup
    for (auto algo : algos) delete algo;
    delete mesh_info;
    delete control_set;
    delete map;
}

void run_fork_benchmark() {
    string pref_map = "maps/";
    string pref_data = "data/";
    string pref_res = "res/";

    rassert(cs.size() == meshes.size(), "Control sets and Types vectors must have equal length!");

    vector<pid_t> pids;

    for (size_t i = 0; i < maps.size(); i++) {
        for (size_t j = 0; j < cs.size(); j++) {
            for (float w : ww) {
                
                pid_t pid = fork();

                if (pid < 0) {
                    cerr << "Fork failed!" << endl;
                    exit(1);
                }

                if (pid == 0) { // Child Process
                    HEAP = new MyHEAP(); // Own memory pool

                    string map_path = pref_map + maps[i] + ".map";
                    string scen_path = pref_map + maps[i] + ".map.scen";
                    string prim_path = pref_data + cs[j] + ".txt";
                    string mesh_path = pref_data + meshes[j] + ".txt";
                    
                    // Generate Result Filename: res/Map_CS_w_R_A.txt
                    stringstream ss_out;
                    ss_out << pref_res << maps[i] << "_" << meshes[j] << "_" << cs[j]\
                           << "_w" << w << "_R" << GLOBAL_R << "_A" << GLOBAL_A << ".txt";
                    
                    cout << "[Child] Testing: " << maps[i] << " with " << cs[j] << " (w=" << w << ")" << endl;
                    
                    run_test_suite(map_path, scen_path, prim_path, mesh_path, w, 
                                   ss_out.str());

                    delete HEAP;
                    exit(0); // Child exits cleanly
                } else {
                    // Parent
                    pids.push_back(pid);
                }
            }
        }
    }

    cout << "[Parent] All processes launched. Waiting..." << endl;
    int status;
    for (pid_t p : pids) {
        waitpid(p, &status, 0);
    }
    cout << "[Parent] All benchmarks finished." << endl;
}

// =============================================================================
// MAIN & PARSING
// =============================================================================

void print_help() {
    cout << "MeshA* Planner Executable\n";
    cout << "Usage:\n";
    cout << "1. Benchmark Mode (Forked, Hardcoded Config):\n";
    cout << "   ./mesh_astar --mode benchmark\n\n";
    cout << "   Current config (in the start of the file) needs: " << maps.size() * cs.size() * meshes.size() * ww.size() << " processes!\n\n";
    cout << "2. Single Run Mode (Detail Output):\n";
    cout << "   ./mesh_astar --mode single --map <file> --prim <file> --mesh <file> \\\n";
    cout << "                --start \"i j theta\" --goal \"i j theta\" --out-prefix <str> --weight <val>\n";
    cout << "   Example:\n";
    cout << "   ./mesh_astar --mode single --map maps/Moscow.map ... \\\n";
    cout << "                --start \"10 10 0\" --goal \"50 50 4\" --out-prefix \"res/0_\" --weight 1.5\n";
    cout << "3. Repeated Planning Mode (Exact Goal, Partial Visibility):\n";
    cout << "   Use the single-run arguments with --mode repeated --visibility-radius <cells>.\n";
    cout << "4. Multipath Adaptive A* (Lattice and Endpoint Mesh):\n";
    cout << "   Use --mode repeated-mpaa with the same arguments; omit --mesh and use weight 1.\n";
    cout << "5. Endpoint Comparison (Repeated, Adaptive, and Multipath A*):\n";
    cout << "   Use --mode repeated-compare with the same arguments as repeated-mpaa.\n";
    cout << "6. D* Extra Lite (Lattice and Endpoint Mesh):\n";
    cout << "   Use --mode repeated-dstar-extra-lite with the same arguments as repeated-mpaa.\n";
}

int main(int argc, char* argv[]) {
    string mode = "";
    string map_file, prim_file, mesh_file;
    string start_str, goal_str;
    string out_prefix = "res/";
    float w = 1.0;
    string visibility_arg;

    static struct option long_options[] = {
        {"mode",       required_argument, 0, 'm'},
        {"map",        required_argument, 0, 'a'},
        {"prim",       required_argument, 0, 'p'},
        {"mesh",       required_argument, 0, 'c'},
        {"start",      required_argument, 0, 's'},
        {"goal",       required_argument, 0, 'g'},
        {"out-prefix", required_argument, 0, 'o'},
        {"weight",     required_argument, 0, 'w'},
        {"visibility-radius", required_argument, 0, 'v'},
        {"help",       no_argument,       0, 'h'},
        {0, 0, 0, 0}
    };

    int opt_idx = 0;
    while (true) {
        int c = getopt_long(argc, argv, "m:h", long_options, &opt_idx);
        if (c == -1) break;
        switch (c) {
            case 'm': mode = optarg; break;
            case 'a': map_file = optarg; break;
            case 'p': prim_file = optarg; break;
            case 'c': mesh_file = optarg; break;
            case 's': start_str = optarg; break;
            case 'g': goal_str = optarg; break;
            case 'o': out_prefix = optarg; break;
            case 'w': w = stof(optarg); break;
            case 'v': visibility_arg = optarg; break;
            case 'h': print_help(); return 0;
        }
    }

    const RepeatedSuite suite = mode == "repeated-compare" ? RepeatedSuite::EndpointComparison
                              : mode == "repeated-dstar-extra-lite" ? RepeatedSuite::DStarExtraLite
                              : mode == "repeated-mpaa" ? RepeatedSuite::MPAA
                              : RepeatedSuite::Legacy;
    const bool endpoint_suite = suite != RepeatedSuite::Legacy;
    if (mode == "single" || mode == "repeated" || endpoint_suite) {
        if (map_file.empty() || prim_file.empty() || (!endpoint_suite && mesh_file.empty()) ||
            start_str.empty() || goal_str.empty()) {
            cerr << "Error: Missing arguments for " << mode << " mode." << endl;
            print_help();
            return 1;
        }
        if (mode != "single") {
            if (endpoint_suite && w != 1.0f) {
                cerr << "Error: " << mode << " requires --weight 1.\n";
                return 1;
            }
            double visibility_radius;
            try {
                size_t parsed = 0;
                visibility_radius = stod(visibility_arg, &parsed);
                if (parsed != visibility_arg.size() || !isfinite(visibility_radius) || visibility_radius < 0)
                    throw invalid_argument("visibility radius");
            } catch (const exception &) {
                cerr << "Error: --visibility-radius must be a finite, nonnegative number of cells.\n";
                return 1;
            }
            try {
                MyHEAP heap;
                HEAP = &heap;
                solve_repeated_instance(map_file, prim_file, mesh_file, start_str, goal_str,
                                        out_prefix, w, visibility_radius, suite);
            } catch (const exception &error) {
                cerr << "Repeated planning failed: " << error.what() << '\n';
                return 1;
            }
        } else {
            HEAP = new MyHEAP();
            solve_single_instance(map_file, prim_file, mesh_file, start_str, goal_str, out_prefix, w);
            delete HEAP;
        }
    }
    else if (mode == "benchmark") {
        // Run the mass testing with fork
        run_fork_benchmark();
    } 
    else {
        print_help();
    }

    return 0;
}
