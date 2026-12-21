#include <cassert>
#include <iostream>
#include <memory>
#include "robots/catoms3D/catoms3DBlockCode.h"
#include "robots/catoms3D/catoms3DMotionEngine.h"
#include "robots/catoms3D/catoms3DSimulator.h"

using namespace BaseSimulator;
using namespace Catoms3D;

namespace {
constexpr int ProbeType = 23003;
class ProbePacket final : public Message {
public:
    int payload;
    explicit ProbePacket(int value) : payload(value) { type = ProbeType; }
    Message *clone() const override { return new ProbePacket(payload); }
    unsigned int size() const override { return 64; }
};

class ProbeController final : public Catoms3DBlockCode {
    Catoms3DBlock *self;
    P2PNetworkInterface *firstRadio = nullptr;
    int received = 0;
    void printMechanicalState(const char *event) const {
        int connectedFaces = 0;
        for (int face = 0; face < 12; ++face) {
            if (self->getInterface(face)->connectedInterface) ++connectedFaces;
        }
        std::cout << "PROBE " << event << " id=" << self->blockId
                  << " faces=" << self->getNbInterfaces()
                  << " physical=" << connectedFaces
                  << " pivots=" << Catoms3DMotionEngine::getAllRotationsForModule(self).size()
                  << '\n';
    }
public:
    explicit ProbeController(Catoms3DBlock *block) : Catoms3DBlockCode(block), self(block) {
        addMessageEventFunc2(ProbeType, [this](std::shared_ptr<Message> message, P2PNetworkInterface *radio) {
            const auto packet = std::dynamic_pointer_cast<ProbePacket>(message);
            assert(packet && radio && radio->getConnectedBlockId() == 1);
            assert(self->blockId == 2 && received < 2);
            assert(packet->payload == 7101 + received);
            if (received == 0) firstRadio = radio;
            else assert(firstRadio == radio);
            ++received;
            std::cout << "PROBE RECEIVE id=" << self->blockId << " sender=1 payload=" << packet->payload
                      << " time=" << scheduler->now() << " sameInterface=" << (radio == firstRadio) << '\n';
            printMechanicalState("AFTER");
        });
    }
    void startup() override {
        printMechanicalState("BEFORE");
        if (self->blockId != 1) return;
        for (int payload : {7101, 7102}) {
            ProbePacket packet(payload);
            std::cout << "PROBE SEND id=1 payload=" << payload << " time=" << scheduler->now() << '\n';
            if (sendWirelessMessage(&packet, 2, 1000, 0) != 0) std::abort();
        }
    }
    static BlockCode *build(BuildingBlock *block) {
        return new ProbeController(static_cast<Catoms3DBlock *>(block));
    }
};
}

int main(int argc, char **argv) {
    createSimulator(argc, argv, ProbeController::build);
    deleteSimulator();
}
