#pragma once

#include <cstddef>
#include <optional>
#include <utility>

// History contains stable module identities, not stable assignment indices.
// A construction stage may reorder assignments without changing its teams.
namespace MissionHistory {

template<class Assignments, class Id>
int pairIndexFor(const Assignments &assignments, Id moving) {
    int found = -1;
    for (std::size_t index = 0; index < assignments.size(); ++index) {
        const auto &pair = assignments[index];
        if (pair.a != moving && pair.b != moving) continue;
        if (found >= 0) return -1; // Ambiguous membership cannot authorize return.
        found = static_cast<int>(index);
    }
    return found;
}

template<class Motion>
std::optional<Motion> exactInverseMotion(const Motion &forward,
                                        int currentPair, int transaction) {
    if (currentPair < 0 || forward.moving == 0 || forward.pivot == 0 ||
        forward.moving == forward.pivot || forward.source == forward.dest ||
        forward.sourceOrientation < 0 || forward.sourceOrientation >= 24 ||
        forward.destinationOrientation < 0 || forward.destinationOrientation >= 24)
        return std::nullopt;
    auto inverse = forward;
    using std::swap;
    swap(inverse.source, inverse.dest);
    swap(inverse.sourceOrientation, inverse.destinationOrientation);
    inverse.pair = currentPair;
    inverse.tx = transaction;
    return inverse;
}

template<class Motion>
bool matchingRecordedInverse(const Motion &forward, const Motion &inverse) {
    return forward.moving == inverse.moving && forward.pivot == inverse.pivot &&
        forward.source == inverse.dest && forward.dest == inverse.source &&
        forward.sourceOrientation >= 0 && forward.sourceOrientation < 24 &&
        forward.destinationOrientation >= 0 && forward.destinationOrientation < 24 &&
        forward.sourceOrientation == inverse.destinationOrientation &&
        forward.destinationOrientation == inverse.sourceOrientation;
}

// Stage-local reuse/backtracking must not consume earlier mission movements.
inline bool canUndoTo(std::size_t historySize, std::size_t boundary) {
    return boundary <= historySize && historySize > boundary;
}

inline bool reachedBoundary(std::size_t historySize, std::size_t boundary) {
    return historySize == boundary;
}

} // namespace MissionHistory
