#include "safeDetach.h"
#include "pairedSafety.h"
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <mutex>

namespace SafeDetach {
Controller controller;
namespace {
constexpr int REQUEST = 7401, ACK = 7402;
constexpr Time TIMEOUT = 5000000;
std::set<unsigned> fixedModules;
std::vector<std::pair<unsigned, Cell3DPosition>> script;
size_t scriptIndex = 0;
bool initialized = false, automaticDemo = true, externalDriver = false, auditKinematics = false;
bool detachmentOnly = true;
bool continuousDetach = false;
bool sequentialDetach = false;
bool pairedDetach = false;
std::vector<std::pair<unsigned, unsigned>> pairs;
std::set<unsigned> releaseMembers;
std::map<unsigned, unsigned> lastPairMover;
std::atomic<size_t> visibleStep{0};
bool departureCommunication = false, showChecks = false;
constexpr Time PREPARE_TIMEOUT = 2000000, MESSAGE_DELAY = 250000;
std::mutex displayMutex;
std::string displayReport = "Checks pending. Press lowercase r to run; i opens communication.";
std::string communicationReport;
unsigned lastMoved = 0, continuousLimit = 0;
unsigned demoMoves = 2;
std::atomic<int> exampleStatus{0};

Catoms3DBlock* block(unsigned id) {
    return static_cast<Catoms3DBlock*>(Catoms3D::getWorld()->getBlockById(id));
}
void log(const std::string& text) {
    std::cout << "[SAFE_DETACH] t=" << getScheduler()->now() << " " << text << std::endl;
}
bool check(std::vector<SafetyCheck>* checks, const std::string& name, bool passed) {
    if (checks) checks->push_back({name, passed});
    return passed;
}
void display(const std::string& text) {
    std::lock_guard<std::mutex> lock(displayMutex);
    displayReport = text;
}
void communicationDisplay(const std::string& text) {
    std::lock_guard<std::mutex> lock(displayMutex);
    communicationReport = text;
}
void report(unsigned id, const std::vector<SafetyCheck>& checks, const std::string& result) {
    if (!showChecks) return;
    std::ostringstream out;
    out << "DETACHMENT CHECKS - Catom " << id << "\n";
    for (const auto& c : checks) {
        const std::string line = std::string(c.passed ? "PASS " : "FAIL ") + c.name;
        out << line << "\n";
        getScheduler()->trace(line, id);
        log("CHECK " + line);
    }
    out << result << "\nLater checks are not evaluated after a failure.\n"
        << "Collision checks use VisibleSim motion rules.\n"
        << "r: run   i: communication sidebar";
    display(out.str());
}
class Callback : public Event {
    std::function<void()> action;
public:
    Callback(Time time, std::function<void()> fn) : Event(time), action(std::move(fn)) {}
    void consume() override { action(); }
    const std::string getEventName() override { return "SafeDetachCallback"; }
};
void later(Time delay, std::function<void()> fn) {
    getScheduler()->schedule(new Callback(getScheduler()->now() + delay, std::move(fn)));
}

unsigned partnerOf(unsigned id) {
    for (auto [a, b] : pairs) {
        if (a == id) return b;
        if (b == id) return a;
    }
    return 0;
}
std::string pairSceneCheck(const Scene& scene) {
    Graph predicted;
    std::set<unsigned> grounded;
    auto* lattice = Catoms3D::getWorld()->lattice;
    for (const auto& [id, pose] : scene) {
        predicted[id];
        if (pose.position[2] == 0) grounded.insert(id);
        for (const auto& [other, otherPose] : scene)
            if (id != other && lattice->cellsAreAdjacent(pose.position, otherPose.position))
                predicted[id].insert(other);
    }
    return pairedTopology(predicted, pairs, grounded);
}
bool finishPairs() {
    const auto graph = controller.graph();
    for (unsigned id : releaseMembers)
        for (unsigned neighbor : graph.at(id))
            if (neighbor != partnerOf(id)) {
                controller.fail("PAIR_STILL_ATTACHED_TO_SOURCE"); return false;
            }
    if (!connectedWithout(graph, releaseMembers)) {
        controller.fail("SOURCE_REMAINDER_DISCONNECTED"); return false;
    }
    log("PASS PAIRS_RELEASED members=" + std::to_string(releaseMembers.size()) +
        " source_remainder_connected=1 grounded_components=1 ladder_formation=0");
    return true;
}

void drive() {
    if (!controller.ready()) return;
    if (controller.returning) { controller.requestReturn(); return; }
    if (externalDriver) {
        if (controller.onReady) controller.onReady();
        return;
    }
    if (sequentialDetach) {
        if (scriptIndex == script.size()) {
            controller.phase = Controller::Phase::Complete;
            log("PASS SEQUENCE_COMPLETE steps=" + std::to_string(scriptIndex));
            return;
        }
        visibleStep.store(scriptIndex);
        const auto [id, destination] = script[scriptIndex];
        log("SEQUENCE_STEP index=" + std::to_string(scriptIndex + 1) +
            " total=" + std::to_string(script.size()) + " module=" + std::to_string(id));
        if (!controller.requestMove(id, destination)) controller.fail("SEQUENCE_STEP_REJECTED");
        return;
    }
    if (detachmentOnly && !continuousDetach && !script.empty()) {
        auto [id, destination] = script.front();
        if (!controller.requestMove(id, destination)) controller.fail("REQUESTED_DEPARTURE_REJECTED");
        return;
    }
    if (!automaticDemo) {
        if (scriptIndex == script.size()) { controller.requestReturn(); return; }
        auto [id, target] = script[scriptIndex++];
        if (!controller.requestMove(id, target)) controller.fail("SCRIPT_MOVE_REJECTED");
        return;
    }
    if (!detachmentOnly && controller.history.size() >= demoMoves) { controller.requestReturn(); return; }
    std::vector<unsigned> candidates;
    for (const auto& [id, pose] : controller.snapshot()) candidates.push_back(id);
    if (continuousDetach) {
        auto next = std::upper_bound(candidates.begin(), candidates.end(), lastMoved);
        std::rotate(candidates.begin(), next, candidates.end());
    }
    for (unsigned id : candidates) {
        if (fixedModules.count(id)) continue;
        for (auto candidate : Catoms3DMotionEngine::getAllRotationsForModule(block(id))) {
            ReversibleRotation r(candidate.second);
            r.prepare(block(id)->getGlBlock()->mat);
            Cell3DPosition target; short orientation;
            r.getFinalPositionAndOrientation(target, orientation);
            if (controller.evaluate(id, target)) {
                lastMoved = id;
                controller.requestMove(id, target); return;
            }
        }
    }
    if (continuousDetach && controller.completed) {
        controller.phase = Controller::Phase::Complete;
        log("STOP NO_SAFE_DEPARTURE_AVAILABLE");
    } else controller.fail("NO_SAFE_DEMO_MOVE");
}
}

Scene Controller::snapshot() const {
    Scene scene;
    for (const auto& [id, b] : Catoms3D::getWorld()->getMap())
        scene.emplace(id, Pose{b->position, b->orientationCode});
    return scene;
}

Graph Controller::graph() const {
    Graph g;
    for (const auto& [id, b] : Catoms3D::getWorld()->getMap()) {
        auto& edges = g[id];
        for (auto* interface : b->getP2PNetworkInterfaces())
            if (interface->connectedInterface)
                edges.insert(interface->connectedInterface->hostBlock->blockId);
    }
    return g;
}

void Controller::fail(const std::string& reason) {
    exampleStatus.store(3);
    if (phase == Phase::Failed) return;
    phase = Phase::Failed; failure = reason;
    log("FAIL " + reason + " (motion queue stopped)");
    if (showChecks) {
        getScheduler()->trace("STOP: " + reason, active ? active->module : 0);
        std::lock_guard<std::mutex> lock(displayMutex);
        displayReport += "\nSTOP: " + reason;
    }
}

bool Controller::initialize() {
    initial = snapshot();
    if (initial.size() < 2) { fail("INITIAL_REQUIRES_AT_LEAST_TWO_MODULES"); return false; }
    if (!connectedWithout(graph())) { fail("INITIAL_DISCONNECTED"); return false; }
    for (const auto& [id, pose] : initial) {
        const auto error = commonChecks(id);
        // Articulation points and fixed modules are valid in the initial scene.
        if (error != "" && error != "DISCONNECTS_REMAINDER" && error != "FIXED_MODULE" &&
            !(pairedDetach && error == "PAIR_NOT_REQUESTED")) {
            fail(error); return false;
        }
    }
    log("INITIAL_VALID modules=" + std::to_string(initial.size()));
    if (auditKinematics) {
        unsigned checked = 0;
        for (const auto& [id, pose] : initial)
            for (auto candidate : Catoms3DMotionEngine::getAllRotationsForModule(block(id))) {
                ReversibleRotation f(candidate.second);
                f.prepare(block(id)->getGlBlock()->mat);
                auto r = f.inverse();
                std::vector<Matrix> path{block(id)->getGlBlock()->mat};
                Matrix matrix;
                bool done = false;
                for (int i = 0; i < 2 * Catoms3DRotation::nbRotationSteps; ++i) {
                    done = f.nextStep(matrix); path.push_back(matrix);
                }
                if (!done) { fail("KINEMATICS_FORWARD_LENGTH"); return false; }
                for (int i = 1; i <= 2 * Catoms3DRotation::nbRotationSteps; ++i) {
                    done = r.nextStep(matrix);
                    const auto& expected = path[path.size() - 1 - i];
                    for (int j = 0; j < 16; ++j)
                        if (std::abs(matrix.m[j] - expected.m[j]) > 0.001) {
                            fail("KINEMATICS_REVERSE_PATH_MISMATCH"); return false;
                        }
                }
                if (!done) { fail("KINEMATICS_REVERSE_LENGTH"); return false; }
                ++checked;
            }
        if (!checked) { fail("KINEMATICS_NO_ROTATIONS"); return false; }
        log("PASS KINEMATICS_RETRACE rotations=" + std::to_string(checked));
    }
    if (!pairedDetach) for (auto id : articulationPoints(graph()))
        log("DETACH_REJECT module=" + std::to_string(id) + " reason=DISCONNECTS_REMAINDER");
    return true;
}

std::string Controller::commonChecks(unsigned id, std::vector<SafetyCheck>* checks) const {
    auto scene = snapshot();
    if (!check(checks, "Module exists", scene.count(id))) return "UNKNOWN_MODULE";
    auto* lattice = Catoms3D::getWorld()->lattice;
    for (const auto& [other, pose] : scene) {
        if (block(other)->getState() != BuildingBlock::ALIVE) {
            check(checks, "All modules idle", false); return "WORLD_NOT_IDLE";
        }
        if (!lattice->isInGrid(pose.position) || lattice->getBlock(pose.position) != block(other))
            { check(checks, "Valid lattice occupancy", false); return "INVALID_LATTICE_OCCUPANCY"; }
        if (pose.orientation >= 24) {
            check(checks, "Valid orientation", false); return "INVALID_ORIENTATION";
        }
    }
    check(checks, "Idle modules / valid occupancy / orientations", true);
    const Graph g = graph();
    if (!check(checks, "Reciprocal neighbor graph / topology policy", validGraph(g) && (pairedDetach || connectedWithout(g))))
        return "DISCONNECTED_OR_INVALID_GRAPH";
    // Verify physical adjacency agrees with the actual communication graph.
    for (const auto& [u, pose] : scene) {
        std::set<unsigned> expected;
        for (const auto& p : lattice->getActiveNeighborCells(pose.position))
            expected.insert(lattice->getBlock(p)->blockId);
        if (expected != g.at(u)) { check(checks, "Connections match lattice neighbors", false); return "NEIGHBOR_GRAPH_MISMATCH"; }
    }
    check(checks, "Connections match lattice neighbors", true);
    if (pairedDetach) {
        const auto reason = pairSceneCheck(scene);
        if (!check(checks, "Pair adjacency and grounded components (BFS)", reason.empty())) return reason;
        if (!check(checks, "Mover belongs to requested departure pair", releaseMembers.count(id))) return "PAIR_NOT_REQUESTED";
    }
    if (!check(checks, "Mover is not fixed", !fixedModules.count(id))) return "FIXED_MODULE";
    if (!check(checks, "Pivot neighbor available", g.size() >= 2 && !g.at(id).empty())) return "NO_PIVOT_SUPPORT";
    if (!pairedDetach && !check(checks, "Remainder connected (Tarjan + BFS)",
               !articulationPoints(g).count(id) && connectedWithout(g, {id})))
        return "DISCONNECTS_REMAINDER";
    return "";
}

Decision Controller::evaluate(unsigned id, const Cell3DPosition& target, std::vector<SafetyCheck>* checks) const {
    if (phase != Phase::Ready) return {"BUSY_OR_STOPPED", {}};
    const auto error = commonChecks(id, checks);
    if (!error.empty()) return {error, {}};
    if (pairedDetach) {
        const unsigned pairKey = std::min(id, partnerOf(id));
        const auto previous = lastPairMover.find(pairKey);
        if (!check(checks, "Alternating pair member turn", previous == lastPairMover.end() || previous->second != id))
            return {"PAIR_TURN_REPEAT", {}};
    }
    Scene before = snapshot();
    if (!check(checks, "Scene unchanged", before == (history.empty() ? initial : history.back().after)))
        return {"STALE_SCENE", {}};
    auto* lattice = Catoms3D::getWorld()->lattice;
    if (!check(checks, "Target inside grid", lattice->isInGrid(target))) return {"TARGET_OUT_OF_BOUNDS", {}};
    if (!check(checks, "Target cell empty", lattice->isFree(target))) return {"TARGET_OCCUPIED", {}};
    if (pairedDetach) {
        Scene predicted = before;
        predicted.at(id).position = target;
        const auto reason = pairSceneCheck(predicted);
        if (!check(checks, "Predicted pair adjacency and grounded components", reason.empty())) return {reason, {}};
        if (!check(checks, "Stationary source remains connected", connectedWithout(graph(), releaseMembers)))
            return {"SOURCE_REMAINDER_DISCONNECTED", {}};
    }
    auto* mobile = block(id);
    for (auto candidate : Catoms3DMotionEngine::getAllRotationsForModule(mobile)) {
        ReversibleRotation forward(candidate.second);
        forward.prepare(mobile->getGlBlock()->mat);
        Cell3DPosition destination; short orientation;
        forward.getFinalPositionAndOrientation(destination, orientation);
        if (destination != target) continue;
        const auto* pivot = forward.pivot;
        if (pairedDetach && (!pivot || pivot->blockId != partnerOf(id))) continue;
        if (!pivot || !graph().at(id).count(pivot->blockId)) continue;
        if (!lattice->cellsAreAdjacent(target, pivot->position)) continue;
        // Explicitly enforce the rule's blocking-cell stencil in addition to
        // engine pivot-face clearance and second-neighborhood locking checks.
        bool clear = true;
        for (const auto& p : candidate.first->getBlockingCellsList(mobile))
            if (lattice->isInGrid(p) && !lattice->isFree(p)) clear = false;
        if (!clear) continue;
        forward.conFromP = pivot->getConnectorId(mobile->position);
        forward.conToP = pivot->getConnectorId(target);
        if (forward.conFromP >= 12 || forward.conToP >= 12) continue;
        auto backward = forward.inverse();
        Cell3DPosition restored; short restoredOrientation;
        backward.getFinalPositionAndOrientation(restored, restoredOrientation);
        if (restored != mobile->position || restoredOrientation != mobile->orientationCode)
            continue;
        Scene after = before;
        check(checks, "Supported rotation + native collision clearance", true);
        check(checks, "Inverse endpoint recovers position / orientation", true);
        after.at(id) = Pose{target, static_cast<uint8_t>(orientation)};
        return {"APPROVED", Certificate(id, pivot->blockId, before, after, forward, backward)};
    }
    check(checks, "Legal supported, clear, reversible rotation", false);
    return {"NO_LEGAL_REVERSIBLE_ROTATION", {}};
}

void Controller::queue() {
    phase = Phase::Scheduled;
    const unsigned token = ++sequence;
    later(1, [token] { controller.dispatch(token); });
    later(TIMEOUT, [token] {
        if (controller.sequence == token && controller.phase != Phase::Ready &&
            controller.phase != Phase::Complete && controller.phase != Phase::Failed)
            controller.fail("MOTION_OR_ACK_TIMEOUT");
    });
}

bool Controller::requestMove(unsigned id, const Cell3DPosition& target) {
    if (returning) { log("REJECT RETURN_IN_PROGRESS"); ++rejected; return false; }
    std::vector<SafetyCheck> checks;
    auto decision = evaluate(id, target, &checks);
    report(id, checks, decision.reason);
    if (!decision) {
        ++rejected;
        log("REJECT module=" + std::to_string(id) + " reason=" + decision.reason);
        return false;
    }
    active = std::move(decision.certificate);
    if (departureCommunication) {
        phase = Phase::Preparing;
        const unsigned token = ++sequence;
        auto* interface = block(id)->getP2PNetworkInterfaceByDestBlockId(active->pivot);
        if (!interface || !interface->connectedInterface) { fail("PREPARE_INTERFACE_MISSING"); return false; }
        log("COMM_SEND DETACH_PREPARE module=" + std::to_string(id) + " pivot=" + std::to_string(active->pivot));
        communicationDisplay("WAIT: DETACH_PREPARE sent; waiting for pivot readiness");
        block(id)->blockCode->sendMessage("DETACH_PREPARE", new MessageOf<DepartureMessage>(DETACH_PREPARE,
            DepartureMessage{token, id, active->pivot}), interface, MESSAGE_DELAY, 0);
        later(PREPARE_TIMEOUT, [token] {
            if (controller.phase == Phase::Preparing && controller.sequence == token)
                controller.fail("PIVOT_READY_TIMEOUT");
        });
        return true;
    }
    queue();
    return true;
}

void Controller::pivotReady(const DepartureMessage& data, unsigned sender) {
    if (phase != Phase::Preparing || !active || data.sequence != sequence ||
        data.mobile != active->module || data.pivot != active->pivot || sender != active->pivot) return;
    if (snapshot() != active->before) { fail("STALE_SCENE_DURING_PREPARE"); return; }
    const auto error = commonChecks(active->module);
    if (!error.empty()) { fail(error); return; }
    log("COMM_RECEIVE PIVOT_READY module=" + std::to_string(data.mobile));
    communicationDisplay("PASS: DETACH_PREPARE / PIVOT_READY delivered before motion");
    getScheduler()->trace("RECEIVED PIVOT_READY; revalidate before departure", data.mobile);
    queue();
}

bool Controller::requestReturn() {
    if (detachmentOnly) { log("REJECT RETURN_OUTSIDE_DETACHMENT_SCOPE"); return false; }
    if (!ready()) return false;
    returning = true;
    if (history.empty()) {
        if (snapshot() != initial || !connectedWithout(graph())) { fail("RETURN_MISMATCH"); return false; }
        phase = Phase::Complete;
        log("PASS RETURN_COMPLETE exact_positions_and_orientations=1 motions=" +
            std::to_string(completed));
        return true;
    }
    active = history.back();
    queue(); return true;
}

void Controller::dispatch(unsigned token) {
    if (phase != Phase::Scheduled || token != sequence || !active) return;
    if (snapshot() != (returning ? active->after : active->before)) {
        fail("STALE_SCENE_AT_DISPATCH"); return;
    }
    const auto error = commonChecks(active->module);
    if (!error.empty()) { fail(error); return; }
    if (!returning) {
        phase = Phase::Ready;
        auto fresh = evaluate(active->module, active->after.at(active->module).position);
        if (!fresh) { fail("REVALIDATION_" + fresh.reason); return; }
        active = std::move(fresh.certificate);
    }
    // Exact LIFO replay restores each certificate's complete obstacle scene.
    // Its inverse traverses the same pivot-supported trajectory backwards.
    ReversibleRotation rotation = returning ? active->backward : active->forward;
    rotation.prepare(block(active->module)->getGlBlock()->mat);
    const Pose expected = (returning ? active->before : active->after).at(active->module);
    Cell3DPosition destination; short orientation;
    rotation.getFinalPositionAndOrientation(destination, orientation);
    auto* lattice = Catoms3D::getWorld()->lattice;
    if (destination != expected.position || orientation != expected.orientation ||
        !lattice->isFree(destination) ||
        !graph().at(active->module).count(active->pivot)) {
        fail("RETURN_OR_FORWARD_CERTIFICATE_INVALID"); return;
    }
    phase = Phase::Moving;
    exampleStatus.store(1);
    if (continuousDetach || sequentialDetach) {
        for (const auto& [id, pose] : snapshot()) block(id)->setColor(Color(90,170,230));
        block(active->pivot)->setColor(Color(245,190,40));
        block(active->module)->setColor(Color(240,70,60));
    }
    std::ostringstream detail;
    detail << (returning ? "RETURN_START" : "DETACH_APPROVED")
           << " module=" << active->module << " pivot=" << active->pivot
           << " from=" << block(active->module)->position << " to=" << expected.position
           << " orientation=" << unsigned(expected.orientation);
    log(detail.str());
    if (showChecks) getScheduler()->trace("START: revalidated supported departure", active->module);
    // Execute immediately inside the checked scheduler callback: no unchecked
    // gap between approval and the native event's disconnect operation.
    Catoms3DRotationStartEvent event(getScheduler()->now(), block(active->module), rotation);
    event.consume();
}

void Controller::arrived(unsigned id) {
    if (phase != Phase::Moving || !active || active->module != id) return;
    const Scene& expected = returning ? active->before : active->after;
    if (snapshot() != expected || (pairedDetach ? !pairSceneCheck(snapshot()).empty() : !connectedWithout(graph())) ||
        !graph().at(id).count(active->pivot)) { fail("ARRIVAL_OR_ATTACHMENT_INVALID"); return; }
    if (detachmentOnly) {
        ++completed;
        if (pairedDetach) lastPairMover[std::min(id, partnerOf(id))] = id;
        exampleStatus.store(2);
        if (showChecks) {
            getScheduler()->trace("ARRIVED: exact target / topology policy / pivot PASS", id);
            std::lock_guard<std::mutex> lock(displayMutex);
            displayReport += "\nPASS exact arrival / connectivity / pivot support";
        }
        if (continuousDetach || sequentialDetach) {
            // Only retain the latest scene for stale-state checks. No return
            // history or attachment workflow is needed in this mode.
            history.clear(); history.push_back(*active);
        }
        active.reset();
        log(std::string("PASS DETACHMENT_COMPLETE ") + (pairedDetach ? "grounded_components=1 pair_adjacent=1 " : "remainder_connected=1 ") + "pivot_supported=1 motions=" +
            std::to_string(completed));
        if (sequentialDetach) {
            ++scriptIndex;
            log("SEQUENCE_STEP_COMPLETE index=" + std::to_string(scriptIndex) + " module=" + std::to_string(id));
            if (scriptIndex == script.size()) {
                if (pairedDetach && !finishPairs()) return;
                phase = Phase::Complete;
                log("PASS SEQUENCE_COMPLETE steps=" + std::to_string(scriptIndex));
                std::lock_guard<std::mutex> lock(displayMutex);
                displayReport += "\nSEQUENCE COMPLETE: all requested departures verified";
                if (pairedDetach) displayReport += "\nPAIR RELEASED: adjacent partners, source separated\nSource connected; grounded paths checked. Stopped.";
            } else {
                phase = Phase::Ready;
                later(1500000, drive);
            }
        } else if (continuousDetach && (!continuousLimit || completed < continuousLimit)) {
            phase = Phase::Ready;
            later(750000, drive);
        } else phase = Phase::Complete;
        return;
    }
    phase = Phase::AwaitingAck;
    log("TARGET_REACHED module=" + std::to_string(id));
    auto* interface = block(id)->getP2PNetworkInterfaceByDestBlockId(active->pivot);
    if (!interface) { fail("ATTACHMENT_INTERFACE_MISSING"); return; }
    log("ATTACH_REQUEST module=" + std::to_string(id));
    block(id)->blockCode->sendMessage("attachment request", new MessageOf<Handshake>(REQUEST,
        Handshake{sequence, id, active->pivot}), interface, 1000, 0);
}

void Controller::confirmed(unsigned token, unsigned sender) {
    if (phase != Phase::AwaitingAck || !active || token != sequence || sender != active->pivot) return;
    if (snapshot() != (returning ? active->before : active->after) ||
        !connectedWithout(graph()) || !graph().at(active->module).count(sender)) {
        fail("SCENE_CHANGED_DURING_ACK"); return;
    }
    log("ATTACH_CONFIRMED module=" + std::to_string(active->module));
    ++completed;
    if (returning) history.pop_back(); else history.push_back(*active);
    active.reset(); phase = Phase::Ready;
    later(1, drive);
}

SafeDetachCode::SafeDetachCode(Catoms3DBlock* host) : Catoms3DBlockCode(host) {
    if (!host) return;
    addMessageEventFunc2(REQUEST, std::bind(&SafeDetachCode::receiveRequest, this,
        std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(ACK, std::bind(&SafeDetachCode::receiveAck, this,
        std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(DETACH_PREPARE, std::bind(&SafeDetachCode::receivePrepare, this,
        std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(PIVOT_READY, std::bind(&SafeDetachCode::receivePivotReady, this,
        std::placeholders::_1, std::placeholders::_2));
}

void SafeDetachCode::startup() {
    if (initialized) return;
    initialized = true;
    later(1000, [] { if (controller.initialize()) drive(); });
}

void SafeDetachCode::onMotionEnd() {
    // Allow native pivot-end events at the same timestamp to complete first.
    const unsigned id = getId();
    later(1, [id] { controller.arrived(id); });
}

void SafeDetachCode::onGlDraw() {
    if (!detachmentOnly || continuousDetach || script.empty()) return;
    const auto index = sequentialDetach ? visibleStep.load() : 0;
    const auto p = Catoms3D::getWorld()->lattice->gridToWorldPosition(script.at(index).second);
    glPushAttrib(GL_ENABLE_BIT | GL_CURRENT_BIT | GL_LINE_BIT);
    glDisable(GL_LIGHTING);
    glColor3f(0.15f, 1.0f, 0.25f);
    glLineWidth(2.5f);
    glPushMatrix();
    glTranslatef(p[0], p[1], p[2]);
    glutWireSphere(Catoms3D::getWorld()->lattice->gridScale[0] * 0.55, 16, 10);
    glPopMatrix();
    glPopAttrib();
}

std::string SafeDetachCode::onInterfaceDraw() {
    if (showChecks) {
        std::lock_guard<std::mutex> lock(displayMutex);
        const std::string progress = sequentialDetach ? "ORDERED DEPARTURE " + std::to_string(visibleStep.load() + 1) +
            " / " + std::to_string(script.size()) + " - red mover / yellow pivot\n" : "";
        return (pairedDetach ? "ZAHRAA: PAIRED DETACHMENT ONLY - no ladder\n" : "") + progress + displayReport + (communicationReport.empty() ? "" : "\n" + communicationReport);
    }
    if (!detachmentOnly || continuousDetach || script.empty()) return "Safe detachment demonstration";
    std::ostringstream text;
    text << "ONE DEPARTURE: red Catom " << script.front().first
         << " -> green destination " << script.front().second
         << "\nYellow = supporting pivot. Blue = stationary structure.\n";
    switch (exampleStatus.load()) {
        case 0: text << "Press lowercase r to start the slow movement."; break;
        case 1: text << "Moving to the specified destination with pivot support."; break;
        case 2: text << "DONE: destination reached; remaining structure connected. Stopped."; break;
        default: text << "REJECTED: departure did not pass the safety checks.";
    }
    return text.str();
}

void SafeDetachCode::receivePrepare(std::shared_ptr<Message> message, P2PNetworkInterface* sender) {
    auto* typed = dynamic_cast<MessageOf<DepartureMessage>*>(message.get());
    if (!typed || !sender || !sender->connectedInterface || !controller.active ||
        controller.phase != Controller::Phase::Preparing) return;
    const auto data = *typed->getData();
    if (data.sequence != controller.sequence || data.mobile != controller.active->module ||
        data.pivot != controller.active->pivot || data.pivot != getId() ||
        static_cast<unsigned>(sender->getConnectedBlockId()) != data.mobile) return;
    if (controller.snapshot() != controller.active->before) { controller.fail("STALE_SCENE_DURING_PREPARE"); return; }
    if (hostBlock->getState() != BuildingBlock::ALIVE) { controller.fail("PIVOT_NOT_READY"); return; }
    log("COMM_RECEIVE DETACH_PREPARE pivot=" + std::to_string(getId()));
    if (pairedDetach) scheduler->trace("PARTNER + SUPPORT: same stationary Catom authorizes departure", getId());
    scheduler->trace("RECEIVED DETACH_PREPARE; stationary pivot ready", getId());
    log("COMM_SEND PIVOT_READY pivot=" + std::to_string(getId()));
    sendMessage("PIVOT_READY", new MessageOf<DepartureMessage>(PIVOT_READY, data), sender, MESSAGE_DELAY, 0);
}

void SafeDetachCode::receivePivotReady(std::shared_ptr<Message> message, P2PNetworkInterface* sender) {
    auto* typed = dynamic_cast<MessageOf<DepartureMessage>*>(message.get());
    if (!typed || !sender || !sender->connectedInterface) return;
    const auto data = *typed->getData();
    if (data.mobile != getId()) return;
    controller.pivotReady(data, sender->getConnectedBlockId());
}

void SafeDetachCode::receiveRequest(std::shared_ptr<Message> message, P2PNetworkInterface* sender) {
    auto* typed = dynamic_cast<MessageOf<Handshake>*>(message.get());
    if (!typed || !sender || !sender->connectedInterface) return;
    const Handshake data = *typed->getData();
    if (!controller.active || controller.phase != Controller::Phase::AwaitingAck ||
        data.sequence != controller.sequence || data.pivot != getId() ||
        data.mobile != controller.active->module ||
        sender->connectedInterface->hostBlock->blockId != data.mobile) return;
    if (controller.snapshot() != (controller.returning ? controller.active->before : controller.active->after)) {
        controller.fail("ATTACH_REQUEST_STALE_SCENE"); return;
    }
    sendMessage("attachment ack", new MessageOf<Handshake>(ACK, data), sender, 1000, 0);
}

void SafeDetachCode::receiveAck(std::shared_ptr<Message> message, P2PNetworkInterface* sender) {
    auto* typed = dynamic_cast<MessageOf<Handshake>*>(message.get());
    if (!typed || !sender || !sender->connectedInterface) return;
    const Handshake data = *typed->getData();
    if (data.mobile != getId() || sender->connectedInterface->hostBlock->blockId != data.pivot) return;
    controller.confirmed(data.sequence, data.pivot);
}

void SafeDetachCode::parseUserBlockElements(TiXmlElement* element) {
    const char* value = element->Attribute("fixed");
    if (value && std::string(value) == "true") fixedModules.insert(getId());
}

void SafeDetachCode::parseUserElements(TiXmlDocument* document) {
    auto* world = document->FirstChildElement("world");
    auto* settings = world ? world->FirstChildElement("safeDetach") : nullptr;
    if (!settings) return;
    if (const char* group = settings->Attribute("group"))
        throw std::runtime_error(std::string("Group detachment is unsupported: ") + group);
    const char* mode = settings->Attribute("mode");
    continuousDetach = mode && std::string(mode) == "continuous";
    pairedDetach = mode && std::string(mode) == "paired";
    sequentialDetach = pairedDetach || (mode && std::string(mode) == "sequential");
    detachmentOnly = !mode || std::string(mode) == "detach" || continuousDetach || sequentialDetach;
    for (const char* name : {"communication", "showChecks"}) {
        if (const char* value = settings->Attribute(name)) {
            if (std::string(value) != "true" && std::string(value) != "false")
                throw std::runtime_error(std::string(name) + " must be true or false");
            (std::string(name) == "communication" ? departureCommunication : showChecks) = std::string(value) == "true";
        }
    }
    if (departureCommunication && !detachmentOnly)
        throw std::runtime_error("Departure communication requires detach, continuous or sequential mode");
    if (pairedDetach) {
        departureCommunication = true;
        showChecks = true;
        for (auto* pair = settings->FirstChildElement("pair"); pair; pair = pair->NextSiblingElement("pair")) {
            int a = 0, b = 0;
            if (pair->QueryIntAttribute("a", &a) || pair->QueryIntAttribute("b", &b) || a <= 0 || b <= 0)
                throw std::runtime_error("Pair requires positive a and b IDs");
            pairs.emplace_back(a, b);
            if (const char* release = pair->Attribute("release")) {
                if (std::string(release) != "true" && std::string(release) != "false")
                    throw std::runtime_error("release must be true or false");
                if (std::string(release) == "true") { releaseMembers.insert(a); releaseMembers.insert(b); }
            }
        }
        if (releaseMembers.empty()) throw std::runtime_error("Paired detachment requires a requested release pair");
    }
    if (settings->Attribute("maxMoves")) {
        int limit = 0;
        if (settings->QueryIntAttribute("maxMoves", &limit) || limit < 0)
            throw std::runtime_error("maxMoves must be a nonnegative integer");
        continuousLimit = static_cast<unsigned>(limit);
    }
    externalDriver = mode && std::string(mode) == "external";
    automaticDemo = detachmentOnly || std::string(mode) == "demo";
    const char* audit = settings->Attribute("auditKinematics");
    auditKinematics = audit && std::string(audit) == "true";
    if (!automaticDemo && !externalDriver && std::string(mode) != "script")
        throw std::runtime_error("Invalid safeDetach mode");
    for (auto* move = settings->FirstChildElement("move"); move; move = move->NextSiblingElement("move")) {
        int id = 0, x = 0, y = 0, z = 0;
        if (move->QueryIntAttribute("module", &id) || move->QueryIntAttribute("x", &x) ||
            move->QueryIntAttribute("y", &y) || move->QueryIntAttribute("z", &z) || id <= 0 ||
            x < -32768 || x > 32767 || y < -32768 || y > 32767 || z < -32768 || z > 32767)
            throw std::runtime_error("Each move requires module > 0 and short integer x, y, z");
        script.emplace_back(id, Cell3DPosition(x, y, z));
    }
    if (!automaticDemo && !externalDriver && script.empty()) throw std::runtime_error("Empty safeDetach script");
    if (sequentialDetach && script.empty()) throw std::runtime_error("Sequential detachment requires at least one move");
    if (detachmentOnly && !continuousDetach && !sequentialDetach && script.size() > 1)
        throw std::runtime_error("Detachment example accepts exactly one explicit move");
}
}
