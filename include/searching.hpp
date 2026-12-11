#pragma once

#include <vector>
#include <queue>
#include <cstdint> // For uint8_t
#include <unordered_map>

#include "heap.hpp"
#include "structs.hpp"

using namespace std;

// -----------------------------------------------------------------------------
// Map Representation
// -----------------------------------------------------------------------------

struct Map {
    /*
     Represents the discrete workspace (grid map).
    */

    string filename;
    
    // 2D grid: cells[x][y] is true if occupied (obstacle), false if free.
    vector<vector<bool>> cells; 
    
    int width, height;

    Map();
    void read_file_to_cells(string file_map, bool obs=true);
    void empty_map(int w, int h);
    bool in_bounds(int i, int j);
    bool traversable(int i, int j);
};

// -----------------------------------------------------------------------------
// Search Structures (A* Components)
// -----------------------------------------------------------------------------

struct SearchNode {
    /*
     A wrapper around a graph Vertex containing A* specific metadata:
     g-value, f-value, and parent pointer.
    */

    ptrVertex vertex;        // The underlying state/cell in the graph.
    double g = 0.0, f = 0.0; // Cost-to-come and total estimated cost.
    int incoming_primitive = -1; // Set when the actual primitive ID must be retained.
    ptrSearchNode parent;    // Pointer to the parent node (for path reconstruction).
    SearchNode(ptrVertex v);
};

// Both orders end with a pose tie-break; D* Extra Lite compares g first.
enum class OpenTieBreak { Pose, LowCost };

struct NodeCompare {
    /*
     Comparator for the priority queue (OPEN list).
     Orders nodes such that the node with the lowest f-value is at the top.
    */
    OpenTieBreak tie_break = OpenTieBreak::Pose;
    bool operator() (ptrSearchNode const (&n1), ptrSearchNode const (&n2)) const;
};

struct SearchTree {
    /*
     Manages the core data structures for A*: the OPEN list (priority queue)
     and the CLOSED list.
    */

    // The OPEN list using the custom smart pointers.
    priority_queue<ptrSearchNode, vector<ptrSearchNode>, NodeCompare> open;

    // The CLOSED list implemented as a bit-array for O(1) access.
    // It maps each pose to a visited bit.
    vector<uint8_t> fast_closed; 

    // Keeps track of expanded nodes to facilitate memory cleanup and path reconstruction.
    vector<ptrSearchNode> expanded_nodes;

    // Incremental planners can reuse OPEN while tracking the tree themselves.
    explicit SearchTree(OpenTieBreak tie_break = OpenTieBreak::Pose, bool track_closed = true);
    
    bool open_is_empty();
    void add_to_open(ptrSearchNode item);
    void add_to_closed(ptrSearchNode item);
    
    bool was_expanded(int i, int j, int heading);
    
    ptrSearchNode peek_best_node_from_open();
    ptrSearchNode get_best_node_from_open();
    // Invalidate an entry in an indexed OPEN without freeing a queued handle.
    void remove_from_open(int i, int j, int heading);
    
    ~SearchTree();

private:
    OpenTieBreak tie_break;
    std::unordered_map<size_t, ptrSearchNode> best_open;
};
