#include "liveSafety.h"

#include <cassert>
#include <iostream>
#include <thread>

namespace {
using namespace LiveSafety;

const Row &row(const View &view, Check check) {
    return view.rows.at(static_cast<std::size_t>(check));
}

void transactionEvidence() {
    Monitor monitor;
    assert(!monitor.snapshot().active);
    const Key first{1, 8};
    assert(first == (Key{1, 8}));
    assert(first != (Key{2, 8}));
    monitor.begin(first, 3, 4, 5, 1, {6, 7});
    auto view = monitor.snapshot();
    assert(view.active && !view.stopped && view.key == first);
    assert(view.moving == 3 && view.partner == 4 && view.pivot == 5);
    assert((view.sourceMembers == std::vector<unsigned>{6, 7}));
    for (const auto &check : view.rows) assert(check.state == State::Wait);
    monitor.set(first, Check::Collision, State::Pass, "Native stencil clear");
    monitor.set(first, Check::Source, State::Pass, "BFS reached all source modules");
    // No support/partner ACK has arrived: other successful checks cannot turn
    // missing approvals or post-motion attachment into PASS.
    view = monitor.snapshot();
    assert(row(view, Check::Collision).state == State::Pass);
    assert(row(view, Check::Pivot).state == State::Wait);
    assert(row(view, Check::Partner).state == State::Wait);
    assert(row(view, Check::Attachment).state == State::Wait);
    monitor.begin(first, 99, 99, 99, 9, {});
    view = monitor.snapshot();
    assert(view.moving == 3 && row(view, Check::Collision).state == State::Pass);
}

void staleEventsAndBoundedArrows() {
    Monitor monitor;
    const Key current{2, 10};
    monitor.begin(current, 1, 2, 3, 0, {4, 5});
    monitor.set({1, 10}, Check::Partner, State::Pass, "Stale epoch");
    monitor.set({2, 9}, Check::Partner, State::Pass, "Stale transaction");
    monitor.stage({2, 9}, "Old stage");
    monitor.message({2, 9}, 2, 1, "Old ACK", true, 1);
    monitor.stop({2, 9}, "Old failure");
    auto view = monitor.snapshot();
    assert(!view.stopped && row(view, Check::Partner).state == State::Wait);
    assert(view.arrows.empty() && view.stage == "Awaiting safety validation");
    for (std::uint64_t i = 0; i < 12; ++i)
        monitor.message(current, 1, 2, "PARTNER_REQUEST", true, i);
    view = monitor.snapshot();
    assert(view.arrows.size() == 8);
    assert(view.arrows.front().time == 4 && view.arrows.back().time == 11);
    monitor.begin({1, 999}, 99, 98, 97, 9, {});
    monitor.begin({2, 8}, 99, 98, 97, 9, {});
    assert(monitor.snapshot().key == current);
    monitor.begin({2, 11}, 5, 6, 7, 2, {1, 2});
    view = monitor.snapshot();
    assert(view.key == (Key{2, 11}) && view.arrows.empty());
    for (const auto &check : view.rows) assert(check.state == State::Wait);
    // A new epoch may restart its transaction counter.
    monitor.begin({3, 1}, 7, 8, 9, 3, {});
    assert(monitor.snapshot().key == (Key{3, 1}));
}

void stopLatchAndReset() {
    Monitor monitor;
    const Key current{1, 1};
    monitor.begin(current, 1, 2, 3, 0, {});
    monitor.set(current, Check::Collision, State::Pass, "Clear before dispatch");
    monitor.set(current, Check::Pivot, State::Blocked, "Missing support ACK");
    monitor.stop(current, "Support timeout");
    monitor.set(current, Check::Pivot, State::Pass, "Late ACK");
    monitor.stage(current, "Late success");
    monitor.message(current, 3, 1, "Late ACK", true, 10);
    monitor.stop("Later unrelated reason");
    monitor.begin({2, 1}, 9, 10, 11, 4, {});
    auto view = monitor.snapshot();
    assert(view.stopped && view.stopReason == "Support timeout");
    assert(view.key == current && view.stage == "Movement blocked");
    assert(row(view, Check::Collision).state == State::Pass);
    assert(row(view, Check::Pivot).state == State::Blocked);
    assert(row(view, Check::Partner).state == State::Wait);
    assert(view.arrows.empty());
    monitor.reset();
    view = monitor.snapshot();
    assert(!view.active && !view.stopped && view.stopReason.empty());
    monitor.begin({0, 0}, 4, 5, 6, 1, {});
    assert(monitor.snapshot().active);
    monitor.reset();
    monitor.stop("Failure before first movement");
    view = monitor.snapshot();
    assert(!view.active && view.stopped);
}

void coherentConcurrentSnapshots() {
    Monitor monitor;
    monitor.begin({0, 0}, 1, 2, 3, 0, {});
    std::thread writer([&] {
        for (int tx = 1; tx <= 1000; ++tx) {
            monitor.begin({0, tx}, unsigned(tx), unsigned(tx + 1),
                          unsigned(tx + 2), tx, {});
            monitor.message({0, tx}, unsigned(tx), unsigned(tx + 1), "ACK", true, tx);
        }
    });
    for (int i = 0; i < 1000; ++i) {
        const auto view = monitor.snapshot();
        if (view.key.tx == 0) continue;
        assert(view.moving == unsigned(view.key.tx));
        assert(view.partner == view.moving + 1 && view.pivot == view.moving + 2);
        for (const auto &arrow : view.arrows) assert(arrow.from == view.moving);
    }
    writer.join();
    assert(monitor.snapshot().key.tx == 1000);
}
} // namespace

int main() {
    transactionEvidence();
    staleEventsAndBoundedArrows();
    stopLatchAndReset();
    coherentConcurrentSnapshots();
    std::cout << "PASS live safety: transaction evidence, missing approvals, stale events, "
                 "bounded arrows, failure latch, reset and coherent snapshots\n";
}
