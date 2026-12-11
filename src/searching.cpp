#include <fstream>
#include <sstream>
#include <cstring> // For memset
#include <iostream>
#include <algorithm>

#include "searching.hpp"
#include "heap.hpp"
#include "common.hpp"
#include "rassert.hpp"

// Global memory pool
extern MyHEAP* HEAP;

// -----------------------------------------------------------------------------
// Map Implementation
// -----------------------------------------------------------------------------

Map::Map() {
    width = 0;
    height = 0;
}

void Map::read_file_to_cells(string _file, bool obs) {
    /*
     Parses a grid map from a file.
     Supports standard MovingAI benchmark format (.map).
     
     Format structure:
       type octile
       height Y
       width X
       map
       ... (grid rows) ...
     
     Args:
       _file: Path to the map file.
       obs: If true, obstacles are marked as blocked (1). If false, map is treated as empty.
    */

    filename = _file + (obs ? " (with obstacles)" : " (empty)");
    ifstream file(_file);
    rassert(file.is_open(), "Error: Cannot open map file: " + _file);
    
    string line;
    
    // Skip header lines (MovingAI format usually has 4 header lines)
    // We look for the "map" keyword or simply skip fixed lines if standard is guaranteed.
    // Robust parsing strategy:
    while (getline(file, line)) {
        if (line.find("height") != string::npos || 
            line.find("width") != string::npos || 
            line.find("type") != string::npos) {
            continue;
        }
        if (line.find("map") != string::npos) {
            break; // Header ends, data follows
        }
    }

    // Read grid data
    while (getline(file, line)) {
        if (line.empty()) continue;

        vector<bool> cells_row;
        // Pre-allocate to avoid reallocations
        cells_row.reserve(line.length());

        for (char c : line) {
            bool is_blocked = false;
            
            // MovingAI standard characters:
            // . = free
            // G = free (swamp/grass, treated as free here)
            // @ = obstacle (out of bounds)
            // O = obstacle (out of bounds)
            // T = tree (obstacle)
            // S = swamp (obstacle)
            // W = water (obstacle)
            
            // Simplified check based on common formats:
            if (c == '.' || c == 'G' || c == 'S') {
                is_blocked = false;
            } else if (c == '@' || c == 'O' || c == 'T' || c == 'W' || c == '#') {
                is_blocked = true;
            } else if (c == '\r' || c == '\n') {
                continue; // Ignore line endings
            } else {
                // Unknown char, treat as obstacle or throw error? 
                // For safety, assume obstacle if obs=true, else warning.
                 rassert(false, string("Unknown map symbol: ") + c);
            }

            if (!obs) is_blocked = false; // Force empty map mode
            
            cells_row.push_back(is_blocked);
        }

        if (!cells.empty()) {
             // Ensure rectangular map
             rassert(cells.back().size() == cells_row.size(), "Map is not rectangular!");
        }

        cells.push_back(cells_row);
    }
    file.close();

    height = (int)cells.size();
    if (height > 0) width = (int)cells[0].size();

    rassert(height <= MAX_MAP_HEIGHT && width <= MAX_MAP_WIDTH,
            "Map dimensions exceed MAX_MAP_HEIGHT/WIDTH! Increase constants in common.hpp.");
}

void Map::empty_map(int w, int h) {
    /*
     Generates an empty (obstacle-free) map of specified dimensions.
    */
    filename = "<empty map " + to_string(h) + "x" + to_string(w) + ">";
    
    rassert(h <= MAX_MAP_HEIGHT && w <= MAX_MAP_WIDTH, "Map dimensions too large!");
    
    cells.assign(h, vector<bool>(w, false)); // 0 = free
    width = w;
    height = h;
}

bool Map::in_bounds(int i, int j) {
    return (i >= 0 && i < height) && (j >= 0 && j < width);
}

bool Map::traversable(int i, int j) {
    // cells[i][j] == 1 means blocked, so traversable if == 0 (false)
    return !cells[i][j];
}

// -----------------------------------------------------------------------------
// Search Structures Implementation
// -----------------------------------------------------------------------------

SearchNode::SearchNode(ptrVertex v) {
    vertex = v;
    parent = NULL_Node;
    
    // Default: Keep nodes in memory (State Lattice behavior).
    // MeshA* overrides this for intermediate nodes.
}

bool NodeCompare::operator()(ptrSearchNode const (&n1), ptrSearchNode const (&n2)) const {
    if (n1->f != n2->f) return n1->f > n2->f;
    if (tie_break == OpenTieBreak::LowCost && n1->g != n2->g) return n1->g > n2->g;
    const auto a = n1->vertex, b = n2->vertex;
    return tie(a->i, a->j, a->theta) > tie(b->i, b->j, b->theta);
}

SearchTree::SearchTree(OpenTieBreak tie_break, bool track_closed)
    : open(NodeCompare{tie_break}), tie_break(tie_break) {
    constexpr size_t total_states = size_t{MAX_MAP_HEIGHT} * MAX_MAP_WIDTH * NUM_HEADINGS;
    if (track_closed) fast_closed.assign((total_states + 7) / 8, 0);
}

static size_t index_in_closed(int i, int j, int heading) {
    rassert(i >= 0 && i < MAX_MAP_HEIGHT && j >= 0 && j < MAX_MAP_WIDTH &&
            heading >= 0 && heading < NUM_HEADINGS, "State index out of bounds!");
    return (size_t(heading) * MAX_MAP_HEIGHT + i) * MAX_MAP_WIDTH + j;
}

bool SearchTree::open_is_empty() {
    return open.empty();
}

void SearchTree::add_to_open(ptrSearchNode item) {
    const auto v = item->vertex;
    const auto entry = best_open.emplace(index_in_closed(v->i, v->j, v->theta), item);
    if (!entry.second) {
        const auto previous = entry.first->second;
        if (item->g >= previous->g) {
            if (tie_break == OpenTieBreak::Pose && item->g == previous->g &&
                item->parent == previous->parent) {
                // Pick the same primitive for duplicate edges in either successor order.
                previous->incoming_primitive = min(previous->incoming_primitive, item->incoming_primitive);
            }
            HEAP->delete_SearchNode(item);
            return;
        }
        entry.first->second = item;
    }
    open.push(item);
}

void SearchTree::add_to_closed(ptrSearchNode item) {
    const auto v = item->vertex;
    const size_t index = index_in_closed(v->i, v->j, v->theta);
    fast_closed[index / 8] |= 1 << (index % 8);
    expanded_nodes.push_back(item);
}

bool SearchTree::was_expanded(int i, int j, int heading) {
    if (fast_closed.empty()) return false;
    const size_t index = index_in_closed(i, j, heading);
    return (fast_closed[index / 8] & (1 << (index % 8))) != 0;
}

void SearchTree::remove_from_open(int i, int j, int heading) {
    best_open.erase(index_in_closed(i, j, heading));
}

ptrSearchNode SearchTree::peek_best_node_from_open() {
    while (!open_is_empty()) {
        const auto node = open.top();
        const auto v = node->vertex;
        const auto entry = best_open.find(index_in_closed(v->i, v->j, v->theta));
        if (entry != best_open.end() && entry->second == node) {
            if (!was_expanded(v->i, v->j, v->theta)) return node;
            best_open.erase(entry);
        }
        open.pop();
        HEAP->delete_SearchNode(node);
    }
    return NULL_Node;
}

ptrSearchNode SearchTree::get_best_node_from_open() {
    const auto node = peek_best_node_from_open();
    if (!(node == NULL_Node)) {
        const auto v = node->vertex;
        open.pop();
        remove_from_open(v->i, v->j, v->theta);
    }
    return node;
}

SearchTree::~SearchTree() {
    /*
     Destructor: Cleans up all allocated SearchNodes.
    */

    // 1. Drain OPEN list
    while (!open.empty()) {
        ptrSearchNode node = open.top();
        HEAP->delete_SearchNode(node);
        open.pop();
    }
    
    // 2. Clear EXPANDED nodes (CLOSED list contents)
    for (ptrSearchNode node : expanded_nodes) {
        HEAP->delete_SearchNode(node);
    }
    expanded_nodes.clear();

    // 3. Reset bitset (optional, as vector destructor handles memory)
    // fast_closed is a std::vector, so it cleans itself up.
}
