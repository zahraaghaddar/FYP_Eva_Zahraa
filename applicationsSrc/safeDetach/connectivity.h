#pragma once
#include <algorithm>
#include <functional>
#include <map>
#include <queue>
#include <set>
#include <vector>

namespace SafeDetach {
using Graph = std::map<unsigned, std::set<unsigned>>;

inline bool validGraph(const Graph& g) {
    for (const auto& [u, edges] : g)
        for (unsigned v : edges)
            if (u == v || !g.count(v) || !g.at(v).count(u)) return false;
    return true;
}

// BFS is also an independent oracle for the articulation-point tests.
inline bool connectedWithout(const Graph& g, const std::set<unsigned>& removed = {}) {
    unsigned start = 0;
    size_t remaining = 0;
    for (const auto& [u, edges] : g) {
        if (!removed.count(u)) { start = u; ++remaining; }
    }
    if (!remaining || !validGraph(g)) return false;
    std::set<unsigned> seen{start};
    std::queue<unsigned> pending;
    pending.push(start);
    while (!pending.empty()) {
        unsigned u = pending.front(); pending.pop();
        for (unsigned v : g.at(u))
            if (!removed.count(v) && seen.insert(v).second) pending.push(v);
    }
    return seen.size() == remaining;
}

// Tarjan (1972), undirected DFS lowpoint algorithm. Handles disconnected input
// for diagnostics; the executor separately requires a connected initial graph.
inline std::set<unsigned> articulationPoints(const Graph& g) {
    std::map<unsigned, int> discovery, low;
    std::set<unsigned> cuts;
    int time = 0;
    std::function<void(unsigned, unsigned, bool)> visit =
        [&](unsigned u, unsigned parent, bool root) {
            discovery[u] = low[u] = ++time;
            unsigned children = 0;
            for (unsigned v : g.at(u)) {
                if (!discovery[v]) {
                    ++children;
                    visit(v, u, false);
                    low[u] = std::min(low[u], low[v]);
                    if (!root && low[v] >= discovery[u]) cuts.insert(u);
                } else if (root || v != parent) {
                    low[u] = std::min(low[u], discovery[v]);
                }
            }
            if (root && children > 1) cuts.insert(u);
        };
    if (!validGraph(g)) return cuts;
    for (const auto& [u, edges] : g) if (!discovery[u]) visit(u, u, true);
    return cuts;
}
}
