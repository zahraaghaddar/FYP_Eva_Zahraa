#pragma once
#include "connectivity.h"
#include <string>

namespace SafeDetach {
// Eva-compatible stable-state policy: multiple components are allowed, but
// each pair stays adjacent and every component contains a ground contact.
inline std::string pairedTopology(const Graph& graph,
        const std::vector<std::pair<unsigned, unsigned>>& pairs,
        const std::set<unsigned>& grounded) {
    if (graph.empty() || !validGraph(graph)) return "INVALID_GRAPH";
    std::set<unsigned> members;
    for (auto [a, b] : pairs) {
        if (a == b || !graph.count(a) || !graph.count(b) ||
            !members.insert(a).second || !members.insert(b).second)
            return "INVALID_PAIR_MEMBERSHIP";
        if (!graph.at(a).count(b)) return "PAIR_SEPARATED";
    }
    if (members.size() != graph.size()) return "UNASSIGNED_MODULE";
    for (unsigned id : grounded) if (!graph.count(id)) return "UNKNOWN_GROUND_CONTACT";
    std::set<unsigned> seen;
    for (const auto& [start, neighbors] : graph) {
        if (!seen.insert(start).second) continue;
        bool supported = false;
        std::queue<unsigned> pending;
        pending.push(start);
        while (!pending.empty()) {
            const auto id = pending.front(); pending.pop();
            supported = supported || grounded.count(id);
            for (unsigned next : graph.at(id))
                if (seen.insert(next).second) pending.push(next);
        }
        if (!supported) return "UNGROUNDED_COMPONENT";
    }
    return "";
}
}
