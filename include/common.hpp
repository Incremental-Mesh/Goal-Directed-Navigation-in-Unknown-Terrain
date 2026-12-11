#pragma once

// -----------------------------------------------------------------------------
// Global Constants and Dimensions
// -----------------------------------------------------------------------------

// The number of discrete heading values (theta).
// Motion primitives are defined relative to these discretized start headings.
#define NUM_HEADINGS 16 

// Maximum dimensions of the grid map. 
// The environment is represented as a grid where each cell is either traversable or blocked.
#define MAX_MAP_WIDTH 1200
#define MAX_MAP_HEIGHT 1200

// Maximum ID for a motion primitive.
// Primitives are enumerated sequentially during generation/loading.
#define MAX_PRIM_ID 1000
