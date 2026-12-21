#include "../connectivity.h"
#include <cassert>
#include <iostream>
using namespace SafeDetach;
int main() {
    unsigned checked = 0;
    // Exhaust every labelled simple graph through six vertices and compare
    // lowpoint articulation results with removal + independent BFS traversal.
    for (unsigned n = 2; n <= 6; ++n) {
        std::vector<std::pair<unsigned, unsigned>> edges;
        for (unsigned u = 1; u <= n; ++u)
            for (unsigned v = u + 1; v <= n; ++v) edges.emplace_back(u, v);
        for (unsigned mask = 0; mask < (1u << edges.size()); ++mask) {
            Graph g;
            for (unsigned u = 1; u <= n; ++u) g[u];
            for (size_t i = 0; i < edges.size(); ++i) if (mask & (1u << i)) {
                auto [u, v] = edges[i]; g[u].insert(v); g[v].insert(u);
            }
            if (!connectedWithout(g)) continue;
            const auto cuts = articulationPoints(g);
            for (unsigned u = 1; u <= n; ++u)
                assert(bool(cuts.count(u)) == !connectedWithout(g, {u}));
            ++checked;
        }
    }
    assert(!connectedWithout({}));
    assert(connectedWithout({{42, {}}}));
    assert(!connectedWithout({{42, {}}}, {42}));
    assert(!validGraph({{1, {2}}, {2, {}}}));
    assert(!validGraph({{1, {1}}}));
    assert(!connectedWithout({{1, {}}, {2, {}}}));
    std::cout << "PASS connectivity: " << checked << " connected graphs, all removals\n";
}
