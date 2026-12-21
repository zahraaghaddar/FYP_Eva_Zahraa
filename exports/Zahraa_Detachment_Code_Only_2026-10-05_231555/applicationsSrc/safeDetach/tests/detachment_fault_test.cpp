#include "../safeDetach.h"
#include <cstdlib>
#include <iostream>
#include <stdexcept>
using namespace SafeDetach;
namespace {
std::string scenario;
const Cell3DPosition destination(3,5,5);
void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}
BuildingBlock* module(unsigned id) { return Catoms3D::getWorld()->getBlockById(id); }
class Action : public Event {
    std::function<void()> fn;
public:
    Action(Time at, std::function<void()> action) : Event(at), fn(std::move(action)) {}
    void consume() override { fn(); }
};
void later(Time delay, std::function<void()> fn) {
    getScheduler()->schedule(new Action(getScheduler()->now() + delay, std::move(fn)));
}
void expect(const std::string& reason) {
    const auto result = controller.evaluate(1, destination);
    require(!result && result.reason == reason, "Expected " + reason + ", got " + result.reason);
    std::cout << "CHECK_REJECT " << reason << std::endl;
}
void exercise() {
    require(controller.initialize(), "Invalid fixture");
    require(bool(controller.evaluate(1, destination)), "Baseline move must be valid");
    require(!controller.requestReturn(), "Detach mode accepted a return command");
    if (scenario == "pivot_moving" || scenario == "pivot_actuating" || scenario == "module_stopped") {
        const unsigned id = scenario == "module_stopped" ? 1 : 2;
        module(id)->setState(scenario == "pivot_moving" ? BuildingBlock::MOVING :
            scenario == "pivot_actuating" ? BuildingBlock::ACTUATING : BuildingBlock::STOPPED);
        expect("WORLD_NOT_IDLE"); module(id)->setState(BuildingBlock::ALIVE);
    } else if (scenario == "invalid_orientation") {
        module(1)->orientationCode = 24; expect("INVALID_ORIENTATION"); module(1)->orientationCode = 0;
    } else if (scenario == "occupancy_mismatch") {
        const auto position = module(1)->position;
        module(1)->position = Cell3DPosition(10,10,10);
        expect("INVALID_LATTICE_OCCUPANCY"); module(1)->position = position;
    } else if (scenario == "asymmetric_interface" || scenario == "disconnected_interfaces") {
        auto* a = module(2)->getP2PNetworkInterfaceByDestBlockId(3);
        auto* b = a->connectedInterface;
        a->connectedInterface = nullptr;
        if (scenario == "disconnected_interfaces") b->connectedInterface = nullptr;
        expect("DISCONNECTED_OR_INVALID_GRAPH");
        a->connectedInterface = b; b->connectedInterface = a;
    } else if (scenario == "false_neighbor") {
        P2PNetworkInterface *a = nullptr, *b = nullptr;
        for (auto* p : module(1)->getP2PNetworkInterfaces()) if (!p->connectedInterface) a = p;
        for (auto* p : module(5)->getP2PNetworkInterfaces()) if (!p->connectedInterface) b = p;
        require(a && b, "Need unused interfaces");
        a->connectedInterface = b; b->connectedInterface = a;
        expect("NEIGHBOR_GRAPH_MISMATCH");
        a->connectedInterface = nullptr; b->connectedInterface = nullptr;
    } else if (scenario == "stale_evaluation") {
        module(5)->orientationCode = 1;
        expect("STALE_SCENE"); module(5)->orientationCode = 0;
    } else if (scenario == "stopped_controller") {
        controller.fail("TEST_STOP"); expect("BUSY_OR_STOPPED"); return;
    }
    require(controller.requestMove(1, destination), "Baseline departure rejected after restoration");
    if (scenario == "busy_preparing" || scenario == "forged_ready") {
        require(controller.phase == Controller::Phase::Preparing, "Expected preparation phase");
        if (scenario == "busy_preparing") {
            require(!controller.requestMove(1, destination), "Concurrent prepare accepted");
        } else {
            const auto token = controller.sequence;
            controller.pivotReady({token + 1, 1, 2}, 2);
            controller.pivotReady({token, 1, 2}, 3);
            controller.pivotReady({token, 5, 2}, 2);
            require(controller.phase == Controller::Phase::Preparing, "Forged ready authorized motion");
        }
    } else if (scenario == "stale_prepare") {
        module(5)->orientationCode = 1;
    } else if (scenario == "pivot_not_ready") {
        module(2)->setState(BuildingBlock::ACTUATING);
    }
    if (scenario == "stale_dispatch") {
        module(5)->orientationCode = 1;
    } else if (scenario == "busy_scheduled") {
        expect("BUSY_OR_STOPPED");
        require(!controller.requestMove(1, destination), "Concurrent request accepted");
    } else if (scenario == "busy_moving" || scenario == "wrong_completion") {
        later(10000, [] {
            require(controller.phase == Controller::Phase::Moving, "Motion not active");
            if (scenario == "busy_moving") {
                expect("BUSY_OR_STOPPED");
                require(!controller.requestMove(1, destination), "Overlapping motion accepted");
            } else {
                controller.arrived(2);
                require(controller.phase == Controller::Phase::Moving, "Wrong module completed the move");
            }
        });
    } else if (scenario == "arrival_mismatch") {
        later(10000, [] { controller.active->after.at(1).position = Cell3DPosition(10,10,10); });
    }
}
class TestCode : public SafeDetachCode {
public:
    explicit TestCode(Catoms3DBlock* host) : SafeDetachCode(host) {}
    void startup() override {
        if (getId() == 1) later(1000, exercise);
    }
    void onMotionEnd() override {
        if (scenario != "motion_timeout") {
            SafeDetachCode::onMotionEnd();
            later(2, [] {
                require(!controller.requestMove(1, destination), "Finished/stopped demo accepted another move");
            });
        }
    }
    void receivePrepare(std::shared_ptr<Message> message, P2PNetworkInterface* sender) override {
        if (scenario != "prepare_timeout") SafeDetachCode::receivePrepare(message, sender);
    }
    void receivePivotReady(std::shared_ptr<Message> message, P2PNetworkInterface* sender) override {
        if (scenario != "ready_timeout" && scenario != "late_ready") SafeDetachCode::receivePivotReady(message, sender);
        if (scenario == "duplicate_ready") SafeDetachCode::receivePivotReady(message, sender);
        if (scenario == "stale_after_ready") module(5)->orientationCode = 1;
        if (scenario == "late_ready") {
            const auto data = *dynamic_cast<MessageOf<DepartureMessage>*>(message.get())->getData();
            later(3000000, [data] {
                controller.pivotReady(data, data.pivot);
                require(controller.phase == Controller::Phase::Failed, "Late ready restarted failed controller");
            });
        }
    }
    static BlockCode* build(BuildingBlock* host) { return new TestCode(static_cast<Catoms3DBlock*>(host)); }
};
}
int main(int argc, char** argv) {
    try {
        const char* value = std::getenv("SAFE_DETACH_CASE");
        require(value != nullptr, "Missing test name"); scenario = value;
        Catoms3D::createSimulator(argc, argv, TestCode::build);
        std::string expectedFailure;
        if (scenario == "stale_dispatch") expectedFailure = "STALE_SCENE_AT_DISPATCH";
        if (scenario == "arrival_mismatch") expectedFailure = "ARRIVAL_OR_ATTACHMENT_INVALID";
        if (scenario == "motion_timeout") expectedFailure = "MOTION_OR_ACK_TIMEOUT";
        if (scenario == "stopped_controller") expectedFailure = "TEST_STOP";
        if (scenario == "prepare_timeout" || scenario == "ready_timeout" || scenario == "late_ready") expectedFailure = "PIVOT_READY_TIMEOUT";
        if (scenario == "stale_prepare") expectedFailure = "STALE_SCENE_DURING_PREPARE";
        if (scenario == "pivot_not_ready") expectedFailure = "PIVOT_NOT_READY";
        if (scenario == "stale_after_ready") expectedFailure = "STALE_SCENE_AT_DISPATCH";
        if (!expectedFailure.empty()) {
            require(controller.phase == Controller::Phase::Failed, "Expected stopped controller");
            require(controller.failure == expectedFailure, "Unexpected failure: " + controller.failure);
            require(controller.completed == 0, "Failed operation counted as completed");
        } else {
            require(controller.phase == Controller::Phase::Complete && controller.completed == 1,
                    "Expected exactly one completed departure");
        }
        BaseSimulator::deleteSimulator();
        std::cout << "PASS FAULT " << scenario << std::endl;
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL TEST " << error.what() << std::endl;
        return 1;
    }
}
