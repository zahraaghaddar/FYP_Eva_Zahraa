#include "missionHistory.h"

#include <array>
#include <cassert>
#include <iostream>
#include <vector>

namespace {
struct Motion {
    unsigned moving=0, pivot=0;
    std::array<int,3> source{}, dest{};
    int tx=0, pair=-1, destinationOrientation=-1, sourceOrientation=-1;
    std::vector<unsigned> sourceRemainder;
};
struct Assignment { unsigned a, b; };
}

int main() {
    using namespace MissionHistory;
    const Motion forward{3, 4, {5,6,0}, {6,6,1}, 10, 0, 17, 9, {5,6}};
    const std::vector<Assignment> reordered{{1,2},{3,4}};
    const int currentPair = pairIndexFor(reordered, forward.moving);
    assert(currentPair == 1);
    const auto inverse = exactInverseMotion(forward, currentPair, 25);
    assert(inverse && inverse->pair == 1 && inverse->tx == 25);
    assert(inverse->source == forward.dest && inverse->dest == forward.source);
    assert(inverse->sourceOrientation == 17 && inverse->destinationOrientation == 9);
    assert(inverse->sourceRemainder == forward.sourceRemainder);
    assert(matchingRecordedInverse(forward, *inverse));

    // Double inversion recovers the complete pose transition, not merely cells.
    const auto replay = exactInverseMotion(*inverse, 1, 26);
    assert(replay && replay->source == forward.source && replay->dest == forward.dest);
    assert(replay->sourceOrientation == 9 && replay->destinationOrientation == 17);

    // A position-only match must never commit/pop the original movement.
    auto wrong = *inverse;
    wrong.destinationOrientation = 0;
    assert(!matchingRecordedInverse(forward, wrong));
    wrong = *inverse; wrong.pivot = 1;
    assert(!matchingRecordedInverse(forward, wrong));
    wrong = *inverse; wrong.moving = 2;
    assert(!matchingRecordedInverse(forward, wrong));
    wrong = *inverse; wrong.dest[0]++;
    assert(!matchingRecordedInverse(forward, wrong));

    auto incomplete = forward;
    incomplete.sourceOrientation = -1;
    assert(!exactInverseMotion(incomplete, 1, 27));
    incomplete = forward; incomplete.destinationOrientation = 24;
    assert(!exactInverseMotion(incomplete, 1, 27));
    assert(!exactInverseMotion(forward, -1, 27));
    assert(pairIndexFor(reordered, 99u) == -1);
    assert(pairIndexFor(std::vector<Assignment>{{1,3},{3,4}}, 3u) == -1);

    // A ladder stage starts after six city movements. Reuse stops at six;
    // the final mission return can subsequently consume the earlier six.
    std::vector<Motion> journal(9, forward);
    const std::size_t stageBase = 6;
    while (canUndoTo(journal.size(), stageBase)) journal.pop_back();
    assert(reachedBoundary(journal.size(), stageBase) && journal.size() == 6);
    assert(!canUndoTo(journal.size(), stageBase));
    assert(!canUndoTo(journal.size(), 7));
    while (canUndoTo(journal.size(), 0)) journal.pop_back();
    assert(reachedBoundary(journal.size(), 0));
    std::cout << "PASS mission history: exact nonzero orientations, stable identities, "
                 "invalid inverses, stage-local reuse and whole-mission boundaries\n";
}
