#include "../pairedSafety.h"
#include <cassert>
#include <iostream>
using namespace SafeDetach;
int main() {
    const Graph separate{{1,{2}}, {2,{1}}, {3,{4}}, {4,{3}}};
    const std::vector<std::pair<unsigned,unsigned>> pairs{{1,2},{3,4}};
    assert(pairedTopology(separate, pairs, {1,3}).empty());
    assert(pairedTopology(separate, pairs, {1}) == "UNGROUNDED_COMPONENT");
    auto connected = separate; connected[2].insert(3); connected[3].insert(2);
    assert(pairedTopology(connected, pairs, {1}).empty());
    assert(pairedTopology(connected, {{1,3},{2,4}}, {1}) == "PAIR_SEPARATED");
    assert(pairedTopology(connected, {{1,2},{2,3}}, {1}) == "INVALID_PAIR_MEMBERSHIP");
    assert(pairedTopology(connected, {{1,2}}, {1}) == "UNASSIGNED_MODULE");
    assert(pairedTopology(connected, pairs, {99}) == "UNKNOWN_GROUND_CONTACT");
    connected[1].clear();
    assert(pairedTopology(connected, pairs, {1}) == "INVALID_GRAPH");
    assert(pairedTopology({}, {}, {}) == "INVALID_GRAPH");
    std::cout << "PASS paired topology: 9 cases (including allowed separate grounded components)\n";
}
