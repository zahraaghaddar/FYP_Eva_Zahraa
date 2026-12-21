#include "../safeDetach.h"
#include <cassert>
#include <cstdlib>
#include <iostream>
using namespace SafeDetach;

// Fault injection belongs only to this test executable, never the application.
int main(int argc, char** argv) {
    const std::string test = std::getenv("SAFE_DETACH_CASE");
    unsigned callbacks = 0;
    controller.onReady = [&] {
        if (++callbacks > 1) { controller.requestReturn(); return; }
        Decision chosen;
        for (auto candidate : Catoms3DMotionEngine::getAllRotationsForModule(
                static_cast<Catoms3DBlock*>(Catoms3D::getWorld()->getBlockById(1)))) {
            ReversibleRotation rotation(candidate.second);
            rotation.prepare(candidate.second.mobile->getGlBlock()->mat);
            Cell3DPosition target; short orientation;
            rotation.getFinalPositionAndOrientation(target, orientation);
            chosen = controller.evaluate(1, target);
            if (chosen) break;
        }
        assert(chosen);
        const auto target = chosen.certificate->after.at(1).position;
        if (test == "not_idle") {
            Catoms3D::getWorld()->getBlockById(2)->setState(BuildingBlock::MOVING);
            assert(controller.evaluate(1, target).reason == "WORLD_NOT_IDLE");
            Catoms3D::getWorld()->getBlockById(2)->setState(BuildingBlock::ALIVE);
        }
        assert(controller.requestMove(1, target));
        if (test == "busy") {
            assert(!controller.requestMove(1, target));
            assert(!controller.requestReturn());
        } else if (test == "stale") {
            auto* other = Catoms3D::getWorld()->getBlockById(5);
            other->orientationCode = (other->orientationCode + 1) % 24;
        } else if (test == "timeout") {
            for (auto& [id, b] : Catoms3D::getWorld()->getMap())
                b->blockCode->eventFuncMap2.clear();
        } else if (test == "early_ack") {
            controller.confirmed(controller.sequence, chosen.certificate->pivot);
            assert(controller.phase == Controller::Phase::Scheduled);
            controller.confirmed(controller.sequence - 1, chosen.certificate->pivot);
            assert(controller.phase == Controller::Phase::Scheduled);
            assert(controller.history.empty());
        }
    };
    Catoms3D::createSimulator(argc, argv, SafeDetachCode::buildNewBlockCode);
    if (test == "stale") {
        assert(controller.phase == Controller::Phase::Failed);
        assert(controller.failure == "STALE_SCENE_AT_DISPATCH");
        assert(controller.completed == 0);
    } else if (test == "timeout") {
        assert(controller.phase == Controller::Phase::Failed);
        assert(controller.failure == "MOTION_OR_ACK_TIMEOUT");
        assert(controller.completed == 0);
    } else {
        assert(controller.phase == Controller::Phase::Complete);
        assert(controller.completed == 2);
    }
    BaseSimulator::deleteSimulator();
    std::cout << "PASS controller " << test << std::endl;
}
