#include <cassert>
#include <map>
#include "fullLadderGeometry.h"

using Cell = Cell3DPosition;

int main() {
    using namespace FullLadder;
    const Cell foot(18, 8, 0);
    assert(!generate(foot, 2, 1));
    const auto ladder = generate(foot, 14, 1);
    assert(ladder && ladder->pairs.size() == 20);
    assert(ladder->rails.size() == 28 && ladder->rungs.size() == 12);

    std::map<Cell, bool> actual;
    for (const auto &cell : ladder->rails) actual.emplace(cell, false);
    for (const auto &cell : ladder->rungs) actual.emplace(cell, true);
    const auto physicallyLinked = [](const Cell &a, const Cell &b) { return adjacent(a, b); };
    assert(verify(*ladder, actual, physicallyLinked));
    assert(actual.at(Cell(19, 9, 2)) == false);
    assert(actual.at(Cell(20, 9, 2)) == true);
    assert(actual.at(Cell(21, 9, 2)) == true);
    assert(actual.at(Cell(22, 9, 2)) == true);
    assert(actual.at(Cell(23, 9, 2)) == false);
    for (int height : {14, 16, 18}) {
        for (int direction : {-1, 1}) {
            const auto geometry = generate(foot, height, direction);
            assert(geometry);
            assert(geometry->pairs.size() == static_cast<size_t>(height + 6));
            for (const auto &row : geometry->rows)
                for (size_t i = 1; i < row.size(); ++i)
                    assert(row[i] == row[0] + Cell(static_cast<int>(i) * direction, 0, 0));
        }
    }

    auto missingRung = actual;
    missingRung.erase(Cell(20, 9, 2));
    assert(!verify(*ladder, missingRung, physicallyLinked));
    auto extraBetweenRungs = actual;
    extraBetweenRungs.emplace(Cell(20, 9, 3), true);
    assert(!verify(*ladder, extraBetweenRungs, physicallyLinked));
    auto wrongColor = actual;
    wrongColor.at(Cell(20, 9, 2)) = false;
    assert(!verify(*ladder, wrongColor, physicallyLinked));
    assert(!verify(*ladder, actual, [&](const Cell &a, const Cell &b) {
        return physicallyLinked(a, b) && !(a == Cell(20, 9, 2) && b == Cell(19, 9, 2));
    }));
}
