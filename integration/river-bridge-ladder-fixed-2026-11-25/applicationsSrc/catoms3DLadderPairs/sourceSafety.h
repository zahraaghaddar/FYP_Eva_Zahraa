#pragma once
#include <map>
#include <queue>
#include <set>
#include <vector>

namespace SourceSafety {
// Membership is explicit: deployed target components are not source stock.
template<class Poses, class Adjacent>
bool connected(const Poses& poses, const std::vector<typename Poses::key_type>& ids, Adjacent adjacent) {
    using Id = typename Poses::key_type;
    if (ids.empty()) return true;
    std::set<Id> members(ids.begin(),ids.end()), reached;
    if (members.size()!=ids.size()) return false;
    for (Id id:members) if (!poses.count(id)) return false;
    std::queue<Id> frontier; frontier.push(ids.front()); reached.insert(ids.front());
    while (!frontier.empty()) {
        Id id=frontier.front(); frontier.pop();
        for (Id other:members)
            if (!reached.count(other)&&adjacent(poses.at(id),poses.at(other))) {
                reached.insert(other); frontier.push(other);
            }
    }
    return reached.size()==members.size();
}

template<class Poses, class Adjacent>
std::vector<typename Poses::key_type> remainder(const Poses& poses,
        const std::set<typename Poses::key_type>& supply,
        typename Poses::key_type a, typename Poses::key_type b, Adjacent adjacent) {
    using Id=typename Poses::key_type;
    std::set<Id> component; std::queue<Id> frontier;
    if (!supply.count(a)||!supply.count(b)||!poses.count(a)||!poses.count(b)) return {};
    component.insert(a); frontier.push(a);
    while (!frontier.empty()) {
        Id id=frontier.front(); frontier.pop();
        for (Id other:supply)
            if (poses.count(other)&&!component.count(other)&&adjacent(poses.at(id),poses.at(other))) {
                component.insert(other); frontier.push(other);
            }
    }
    component.erase(a); component.erase(b);
    return {component.begin(),component.end()};
}
}
