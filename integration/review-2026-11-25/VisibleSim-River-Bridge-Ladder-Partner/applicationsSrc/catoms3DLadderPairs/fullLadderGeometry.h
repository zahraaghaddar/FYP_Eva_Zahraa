#pragma once

#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <vector>
#include "math/cell3DPosition.h"

namespace FullLadder {
using Cell = Cell3DPosition;
using Pair = std::pair<Cell, Cell>;

inline bool adjacent(const Cell &a, const Cell &b) {
    const int dx=b[0]-a[0], dy=b[1]-a[1], dz=b[2]-a[2];
    if (dz==0) return std::abs(dx)+std::abs(dy)==1;
    if (std::abs(dz)!=1) return false;
    const int low=a[2]%2==0 ? -1 : 0;
    return low<=dx && dx<=low+1 && low<=dy && dy<=low+1;
}

struct Geometry {
    std::array<std::vector<Cell>,2> railCells;
    std::array<std::array<Cell,5>,4> rows;
    std::set<Cell> rails, rungs;
    std::vector<Pair> pairs;
};

inline std::optional<Geometry> generate(const Cell &foot, int height, int direction) {
    if (foot[2]!=0 || height<14 || height%2 || (direction!=1 && direction!=-1)) return std::nullopt;
    Geometry result;
    const std::array<int,4> rungLevels{2,5,height-6,height-3};
    // A rung is one straight row of five FCC neighbors at a single level.
    const std::array<Cell,5> across{Cell(0,0,0),Cell(direction,0,0),Cell(2*direction,0,0),
                                   Cell(3*direction,0,0),Cell(4*direction,0,0)};
    for (int level=0; level<height; ++level) {
        const Cell left=foot+Cell(level/2,level/2,level);
        result.railCells[0].push_back(left);
        result.railCells[1].push_back(left+across.back());
    }
    std::set<Cell> used;
    for (size_t i=0; i<rungLevels.size(); ++i) {
        const Cell left=result.railCells[0][rungLevels[i]];
        for (size_t slot=0; slot<across.size(); ++slot) {
            result.rows[i][slot]=left+across[slot];
            if (slot>0 && slot+1<across.size()) result.rungs.insert(result.rows[i][slot]);
        }
        // Keep the mixed rail/rung pair on the same side at every rung.
        // This leaves the opposite rail available as consecutive climbing
        // pairs rather than changing its assembly pattern halfway upward.
        const auto &row=result.rows[i];
        const Pair mixed(row[4],row[3]);
        const Pair yellow(row[1],row[2]);
        for (const Pair &pair : {mixed,yellow}) {
            result.pairs.push_back(pair);
            used.insert(pair.first);
            used.insert(pair.second);
        }
    }
    for (const auto &rail : result.railCells) {
        result.rails.insert(rail.begin(),rail.end());
        std::vector<Cell> remaining;
        for (const auto &cell : rail) if (!used.count(cell)) remaining.push_back(cell);
        for (size_t i=0; i<remaining.size(); i+=2) {
            if (i+1>=remaining.size() || !adjacent(remaining[i],remaining[i+1])) return std::nullopt;
            result.pairs.emplace_back(remaining[i],remaining[i+1]);
        }
    }
    return result;
}

// The caller supplies observed occupancy (yellow flag) and actual two-ended
// connector evidence. Target coordinates alone cannot complete the ladder.
template<class Connected>
bool verify(const Geometry &geometry, const std::map<Cell,bool> &actual, Connected connected) {
    if (actual.size()!=geometry.rails.size()+geometry.rungs.size()) return false;
    for (const auto &cell : geometry.rails) {
        const auto it=actual.find(cell);
        if (it==actual.end() || it->second) return false;
    }
    for (const auto &cell : geometry.rungs) {
        const auto it=actual.find(cell);
        if (it==actual.end() || !it->second) return false;
    }
    auto linked = [&](const Cell &a, const Cell &b) { return connected(a,b) && connected(b,a); };
    for (const auto &rail : geometry.railCells)
        for (size_t i=1; i<rail.size(); ++i) if (!linked(rail[i-1],rail[i])) return false;
    for (const auto &row : geometry.rows)
        for (size_t i=1; i<row.size(); ++i) if (!linked(row[i-1],row[i])) return false;
    for (const auto &pair : geometry.pairs) if (!linked(pair.first,pair.second)) return false;
    return true;
}
}
