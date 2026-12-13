#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "common.hpp"

struct ControlSet;

inline double mesh_distance(double di, double dj) {
    return std::sqrt(di * di + dj * dj);
}

// The first NUM_HEADINGS configurations are initial extended cells.
struct MeshState {
    using Id = std::uint64_t;
    static constexpr Id none = std::numeric_limits<Id>::max();

    int i, j, configuration;

    bool initial() const { return configuration < NUM_HEADINGS; }
    Id key() const {
        return (Id(i) << 48) | (Id(j) << 32) | Id(configuration);
    }
    static MeshState decode(Id id) {
        return {int(id >> 48), int((id >> 32) & 0xffff), int(id & 0xffffffff)};
    }
};

class MeshGraph {
public:
    struct Edge {
        int di, dj, configuration;
        int primitive;
        double cost;

        MeshState follow(MeshState from) const {
            return {from.i + di, from.j + dj, configuration};
        }
    };

    struct Configuration {
        int i = 0, j = 0; // Offset from the common primitive origin.
        std::vector<Edge> outgoing, incoming;
        std::vector<Edge> finals; // From this cell to each possible completion.
    };

    explicit MeshGraph(ControlSet &controls);
    const Configuration &operator[](int id) const { return configurations[id]; }
    int size() const { return static_cast<int>(configurations.size()); }

private:
    std::vector<Configuration> configurations;
    void add_edge(int from, Edge edge);
};
