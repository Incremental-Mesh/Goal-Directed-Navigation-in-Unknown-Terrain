#pragma once

#include <vector>
#include <string>
#include <tuple>
#include <map>

#include "heap.hpp"

using namespace std;

// Forward declarations
struct Primitive;
struct ControlSet;

// -----------------------------------------------------------------------------
// Data Structures
// -----------------------------------------------------------------------------

struct Vertex {
    int i, j, theta;
    Vertex(int i, int j, int theta);
};

struct Primitive {
    /*
     Represents a motion primitive - a precomputed, kinodynamically feasible trajectory segment.
     Primitives are defined in a local coordinate frame starting at (0, 0) with a specific start heading.
    */

    int start_theta;               // The discrete heading from which this primitive starts.
    ptrVertex goal;                // The relative goal state reached by this primitive.
    
    // The sequence of grid cells swept by the agent's body while executing this primitive.
    // Used for collision checking (collision traces).
    vector<int> swept_cells_i; 
    vector<int> swept_cells_j;
    
    double length = -1.0;          // Length of the sampled trajectory between the lattice endpoints.
    double accumulated_heading_change; // Total change in heading (radians), used for AOL metric.
    
    int id;                        // Unique identifier of the primitive.

    Primitive();
    void add_collision(int i, int j);
    ~Primitive();
};

struct ControlSet {
    /*
     The Motion Primitive Library (Control Set).
     Stores the set of available actions for the agent.
    */

    string filename;
    
    // Maps a start heading (theta) to a list of applicable primitive IDs.
    vector<vector<int>> prims_by_heading; 
    
    // Lookup vector to access a primitive object by its ID.
    vector<Primitive*> list_all_prims;  

    ControlSet();
    void load_primitives(string file);
    vector<int>& get_prims_by_heading(int heading);
    double cost(int id);

    struct MeshStep {
        int i, j;
        int primitive_id; // -1 for a collision check; otherwise emit an endpoint.
        size_t after_subtree;
    };

    void compile_endpoint_mesh();
    vector<vector<MeshStep>> endpoint_mesh;
    
    
    ~ControlSet();
};
