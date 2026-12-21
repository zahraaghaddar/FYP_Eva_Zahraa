#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

// Presentation-only evidence. The movement controller writes observations here;
// no authorization, motion or planning decision reads this monitor.
namespace LiveSafety {

enum class State { Pass, Wait, Blocked };
enum class Check { Collision, Source, Pivot, Partner, Attachment };

struct Key {
    int epoch = -1;
    int tx = -1;
    bool operator==(const Key &other) const {
        return epoch == other.epoch && tx == other.tx;
    }
    bool operator!=(const Key &other) const { return !(*this == other); }
};

inline const char *stateName(State state) {
    switch (state) {
        case State::Pass: return "PASS";
        case State::Wait: return "WAIT";
        case State::Blocked: return "BLOCKED";
    }
    return "WAIT";
}

inline const char *checkName(Check check) {
    switch (check) {
        case Check::Collision: return "Collision clearance";
        case Check::Source: return "Remaining-source connectivity";
        case Check::Pivot: return "Pivot support";
        case Check::Partner: return "Partner approval";
        case Check::Attachment: return "Attachment confirmation";
    }
    return "Unknown check";
}

struct Row {
    State state = State::Wait;
    std::string detail = "Waiting for a movement";
};

struct Arrow {
    unsigned from = 0;
    unsigned to = 0;
    std::string label;
    bool physical = true;
    std::uint64_t time = 0;
};

struct View {
    bool active = false;
    bool stopped = false;
    Key key;
    unsigned moving = 0, partner = 0, pivot = 0;
    int pair = -1;
    std::array<Row, 5> rows;
    std::vector<unsigned> sourceMembers;
    std::deque<Arrow> arrows;
    std::string stage = "Waiting for a movement";
    std::string stopReason;
};

class Monitor {
public:
    void reset() {
        const std::lock_guard<std::mutex> lock(mutex_);
        view_ = View{};
    }

    void begin(Key key, unsigned moving, unsigned partner, unsigned pivot,
               int pair, const std::vector<unsigned> &sourceMembers) {
        const std::lock_guard<std::mutex> lock(mutex_);
        // A failed run stays failed until an explicit reset. Starting the same
        // transaction twice must not erase approvals already observed.
        if (view_.stopped || (view_.active && key == view_.key)) return;
        if (view_.active && (key.epoch < view_.key.epoch ||
            (key.epoch == view_.key.epoch && key.tx < view_.key.tx))) return;
        view_ = View{};
        view_.active = true;
        view_.key = key;
        view_.moving = moving;
        view_.partner = partner;
        view_.pivot = pivot;
        view_.pair = pair;
        view_.sourceMembers = sourceMembers;
        view_.stage = "Awaiting safety validation";
        view_.rows = {{
            {State::Wait, "Waiting for native clearance checks"},
            {State::Wait, "Waiting for source connectivity check"},
            {State::Wait, "Waiting for support approval"},
            {State::Wait, "Waiting for partner approval"},
            {State::Wait, "Waiting for arrival and attachment acknowledgement"}
        }};
    }

    void set(Key key, Check check, State state, const std::string &detail) {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (!accepts(key)) return;
        view_.rows.at(static_cast<std::size_t>(check)) = {state, detail};
    }

    void stage(Key key, const std::string &text) {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (accepts(key)) view_.stage = text;
    }

    void message(Key key, unsigned from, unsigned to, const std::string &label,
                 bool physical, std::uint64_t time) {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (!accepts(key)) return;
        view_.arrows.push_back({from, to, label, physical, time});
        while (view_.arrows.size() > 8) view_.arrows.pop_front();
    }

    void stop(Key key, const std::string &reason) {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (accepts(key)) stopLocked(reason);
    }

    void stop(const std::string &reason) {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (!view_.stopped) stopLocked(reason);
    }

    View snapshot() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return view_;
    }

private:
    bool accepts(Key key) const {
        return view_.active && !view_.stopped && key == view_.key;
    }

    void stopLocked(const std::string &reason) {
        view_.stopped = true;
        view_.stopReason = reason;
        view_.stage = "Movement blocked";
        // Preserve per-check evidence: a timeout does not prove a collision,
        // and successful checks must not be recolored as failed checks.
    }

    mutable std::mutex mutex_;
    View view_;
};

} // namespace LiveSafety
