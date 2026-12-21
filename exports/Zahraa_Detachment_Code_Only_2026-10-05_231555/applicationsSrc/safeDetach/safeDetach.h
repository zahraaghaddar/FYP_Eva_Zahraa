#pragma once
#include "connectivity.h"
#include "robots/catoms3D/catoms3DSimulator.h"
#include "robots/catoms3D/catoms3DMotionEngine.h"
#include <optional>

namespace SafeDetach {
using namespace Catoms3D;

struct Pose {
    Cell3DPosition position;
    uint8_t orientation;
    bool operator==(const Pose& b) const {
        return position == b.position && orientation == b.orientation;
    }
};
using Scene = std::map<unsigned, Pose>;

// Reverses the simulator's two-phase rotation exactly, without teleportation.
// Only used with the unchanged post-move scene saved in its certificate.
class ReversibleRotation : public Catoms3DRotation {
public:
    explicit ReversibleRotation(const Catoms3DRotation& r) : Catoms3DRotation(r) {
        // Native rule enumeration does not initialize these tracing fields.
        // Dispatch fills them with the checked pivot's connector IDs.
        conFromP = conToP = -1;
    }
    void prepare(const Matrix& m) {
        firstRotation = true; step = 0;
        initialMatrix = m; finalMatrixCatom = m * finalMatrixLocal;
    }
    ReversibleRotation inverse() const {
        ReversibleRotation r(*this);
        finalMatrixLocal.inverse(r.finalMatrixLocal);
        std::swap(r.A0C0, r.A1C1); std::swap(r.A0D0, r.A1D1);
        std::swap(r.axe1, r.axe2);
        // Negate axes, preserving the face angle used by native replay codes.
        r.axe1 = -r.axe1; r.axe2 = -r.axe2;
        r.angle1 = angle2; r.angle2 = angle1;
        std::swap(r.conFromP, r.conToP);
        r.prepare(finalMatrixCatom);
        return r;
    }
};

struct Certificate {
    unsigned module, pivot;
    Scene before, after;
    ReversibleRotation forward, backward;
    Certificate(unsigned m, unsigned p, Scene a, Scene b,
                ReversibleRotation f, ReversibleRotation r)
        : module(m), pivot(p), before(std::move(a)), after(std::move(b)),
          forward(f), backward(r) {}
};

struct Decision {
    std::string reason;
    std::optional<Certificate> certificate;
    explicit operator bool() const { return certificate.has_value(); }
};

struct SafetyCheck { std::string name; bool passed; };
// Real neighbor messages for departure authorization (not ladder attachment).
constexpr int DETACH_PREPARE = 7411, PIVOT_READY = 7412;
struct DepartureMessage { unsigned sequence, mobile, pivot; };

class Controller {
public:
    enum class Phase { Ready, Preparing, Scheduled, Moving, AwaitingAck, Failed, Complete };
    Scene initial;
    std::vector<Certificate> history;
    std::optional<Certificate> active;
    Phase phase = Phase::Ready;
    bool returning = false;
    unsigned sequence = 0;
    unsigned completed = 0;
    unsigned rejected = 0;
    std::string failure;
    // Set by Eva's planner before startup in external mode. Called only after
    // initialization or a validated attachment acknowledgement.
    std::function<void()> onReady;

    Scene snapshot() const;
    Graph graph() const;
    bool initialize();
    Decision evaluate(unsigned id, const Cell3DPosition& target,
                      std::vector<SafetyCheck>* checks = nullptr) const;
    // Eva's integration entry point: proposals are revalidated at dispatch.
    bool requestMove(unsigned id, const Cell3DPosition& target);
    bool requestReturn();
    void dispatch(unsigned token);
    void arrived(unsigned id);
    void confirmed(unsigned token, unsigned sender);
    void pivotReady(const DepartureMessage& data, unsigned sender);
    void fail(const std::string& reason);
    bool ready() const { return phase == Phase::Ready; }
private:
    std::string commonChecks(unsigned id, std::vector<SafetyCheck>* checks = nullptr) const;
    void queue();
};

extern Controller controller;
struct Handshake { unsigned sequence, mobile, pivot; };

class SafeDetachCode : public Catoms3DBlockCode {
public:
    explicit SafeDetachCode(Catoms3DBlock* host);
    void startup() override;
    void onMotionEnd() override;
    void onGlDraw() override;
    std::string onInterfaceDraw() override;
    void onBlockSelected() override {} // avoid matrix-export UI side effects
    void parseUserElements(TiXmlDocument* config) override;
    void parseUserBlockElements(TiXmlElement* block) override;
    void receiveRequest(std::shared_ptr<Message>, P2PNetworkInterface*);
    void receiveAck(std::shared_ptr<Message>, P2PNetworkInterface*);
    virtual void receivePrepare(std::shared_ptr<Message>, P2PNetworkInterface*);
    virtual void receivePivotReady(std::shared_ptr<Message>, P2PNetworkInterface*);
    static BlockCode* buildNewBlockCode(BuildingBlock* host) {
        return new SafeDetachCode(static_cast<Catoms3DBlock*>(host));
    }
};
}
