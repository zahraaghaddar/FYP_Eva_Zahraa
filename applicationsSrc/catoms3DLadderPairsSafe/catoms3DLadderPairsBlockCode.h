#pragma once

#include <array>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "events/events.h"
#include "robots/catoms3D/catoms3DBlockCode.h"
#include "robots/catoms3D/catoms3DMotionEngine.h"

using namespace Catoms3D;

/**
 * Presentation controller for eighteen permanent two-Catom teams.
 *
 * Every position change is performed by Catoms3DRotationStartEvent after a
 * physical-neighbor support handshake.  No application-level interpolation
 * or direct lattice relocation is used after configuration loading.
 */
class Catoms3DLadderPairsBlockCode : public Catoms3DBlockCode {
public:
    enum class Phase {
        SUPPLY, RELEASE, TRANSPORT, BASE, LOWER_RAIL, MIDDLE, UPPER,
        WAVE5, WAVE6,
        COMPLETE, DETACH, RETURNED, INVALID
    };

    struct PairState {
        int pairId = 0;
        bID aId = 0;
        bID bId = 0;
        Cell3DPosition initialA;
        Cell3DPosition initialB;
        Cell3DPosition currentA;
        Cell3DPosition currentB;
        Cell3DPosition targetA;
        Cell3DPosition targetB;
        std::string role;
        int wave = 0;
        bool arrived = false;
        Color travelColor;
    };

    struct PairMove {
        int pairIndex = 0;
        Cell3DPosition sourceA;
        Cell3DPosition sourceB;
        Cell3DPosition destinationA;
        Cell3DPosition destinationB;
        int arcAxis = -1;
        int arcSign = 0;
    };

    struct BarrierRecord {
        int macroStep = 0;
        Phase phase = Phase::SUPPLY;
        std::vector<PairMove> moves;
    };

    struct PrimitiveRecord {
        int pairIndex = 0;
        bID movingId = 0;
        bID pivotId = 0;
        Cell3DPosition source;
        Cell3DPosition destination;
        short sourceOrientation = 0;
        short destinationOrientation = 0;
        int authorizationId = 0;
        int macroStep = 0;
        Phase phase = Phase::SUPPLY;
    };

private:
    Catoms3DBlock *module;

    static bool initialized;
    static bool eventPending;
    static bool manualStep;
    static bool reversing;
    static bool autoCamera;
    static Phase phase;
    static FCCLattice *lattice;
    static std::array<PairState, 18> pairs;
    static std::vector<PairMove> activeMoves;
    static std::vector<BarrierRecord> history;
    static std::vector<PrimitiveRecord> primitiveHistory;
    static PrimitiveRecord activeReversePrimitive;
    static bool reversePrimitivePending;
    static int macroStep;
    static int transportStep;
    static int transportPairIndex;
    static int arrivedPairs;
    static int movingPairs;
    static int completedBase;
    static int completedRails;
    static int completedRungs;
    static int maxConcurrentPairs;
    static int collisionRejections;
    static int unsupportedPivotRejections;
    static int connectivityCandidateRejections;
    static int globalConnectivityChecks;
    static int maxCheckpointComponents;
    static int initialComponents;
    static int adjacencyChecks;
    static int nativeRotationCandidates;
    static int communicationRound;
    static int communicationMessages;
    static int prepareAckCount;
    static int heartbeatAckCount;
    static int swarmExpectedAcks;
    static int swarmAckCount;
    static int completedNativePairs;
    static bool animationAuthorized;
    static int constructionSubstage;
    static int protocolWave;
    static int supportReadyCount;
    static int supportAckCount;
    static bool supportReadyLeft;
    static bool supportReadyRight;
    static bool supportAckLeft;
    static bool supportAckRight;
    static bool protocolPending;
    static int detachWave;
    static bool detachGatePassed;
    static std::array<bool, 18> prepareAcks;
    static std::array<bool, 18> heartbeatAcks;
    static std::array<int, 18> nativePivotStage;
    static std::array<bool, 18> nativeSinglePivot;
    static std::array<int, 18> pendingAuthorization;
    static std::array<int, 18> pendingPartnerRequest;
    static std::array<int, 18> pendingSupportRequest;
    static std::array<int, 18> pendingPivotRequest;
    static std::array<int, 18> pendingPrimitiveStage;
    static std::array<bID, 18> pendingMovingId;
    static std::array<bID, 18> pendingPivotId;
    static std::array<Cell3DPosition, 18> pendingDestination;
    static std::array<Cell3DPosition, 18> pendingSource;
    static std::array<short, 18> pendingSourceOrientation;
    static std::array<std::shared_ptr<Catoms3DRotation>, 18> pendingRotation;
    static int nextProtocolMessageId;
    static std::array<std::set<std::array<int, 8>>, 18> visitedPairStates;
    static std::array<std::set<std::array<int, 12>>, 18> triedFirstPivots;
    static std::set<std::pair<bID,bID>> swarmAckEdges;

    static Catoms3DBlock *catom(bID id);
    static bool adjacent(const Cell3DPosition &a, const Cell3DPosition &b);
    static int predictedConnectedComponents(
        bID movingId, const Cell3DPosition &destination);
    static bool predictedGroundedSupport(
        bID movingId, const Cell3DPosition &destination);
    static int predictedBarrierConnectedComponents();
    static std::string anchorClass(int pairIndex, bID pivotId);
    static bool validateStableCheckpoint(const char *where);
    static bool finalTargetMatched();
    static int finalConnectedComponents();
    static void initializeController();
    static void setPhase(Phase p);
    static void planAndScheduleBarrier(Time delay);
    static void startCommunicationBarrier();
    static void tryAuthorizeMotion();
    static void startNativeFirstPivots();
    static void startNativeSecondPivot(int pairIndex);
    static void requestNativePivot(int pairIndex, int primitiveStage,
                                   Catoms3DBlock *moving,
                                   const Catoms3DRotation &rotation,
                                   const Cell3DPosition &destination);
    static void completeAuthorizedPivot(int pairIndex, int primitiveStage);
    static void startSupportProtocol(int wave);
    static void startDetachProtocol(int wave);
    static bool planForwardBarrier(std::vector<PairMove> &moves);
    static bool planReverseBarrier(std::vector<PairMove> &moves);
    static void commitActiveBarrier();
    static void finishForwardBarrier();
    static void finishReverseBarrier();
    static void scheduleHoldEvent();
    static void updatePresentationCamera(double alpha);
    static void resetToInitialFormation();
    static void updateCompletionColors();
    static void writeSummary();
    static void fail(const std::string &reason);
    static const char *phaseName(Phase p);

public:
    explicit Catoms3DLadderPairsBlockCode(Catoms3DBlock *host);
    void startup() override;
    void onDimerPrepare(std::shared_ptr<Message> message,
                        P2PNetworkInterface *sender);
    void onDimerPrepareAck(std::shared_ptr<Message> message,
                           P2PNetworkInterface *sender);
    void onDimerHeartbeat(std::shared_ptr<Message> message,
                          P2PNetworkInterface *sender);
    void onDimerHeartbeatAck(std::shared_ptr<Message> message,
                             P2PNetworkInterface *sender);
    void onSwarmSync(std::shared_ptr<Message> message,
                     P2PNetworkInterface *sender);
    void onSwarmSyncAck(std::shared_ptr<Message> message,
                        P2PNetworkInterface *sender);
    void onDimerTurn(std::shared_ptr<Message> message,
                     P2PNetworkInterface *sender);
    void onDimerStepDone(std::shared_ptr<Message> message,
                         P2PNetworkInterface *sender);
    void onPartnerRequest(std::shared_ptr<Message> message,
                          P2PNetworkInterface *sender);
    void onPartnerAck(std::shared_ptr<Message> message,
                      P2PNetworkInterface *sender);
    void onSupportRequest(std::shared_ptr<Message> message,
                          P2PNetworkInterface *sender);
    void onSupportAck(std::shared_ptr<Message> message,
                      P2PNetworkInterface *sender);
    void onPivotRequest(std::shared_ptr<Message> message,
                        P2PNetworkInterface *sender);
    void onPivotAck(std::shared_ptr<Message> message,
                    P2PNetworkInterface *sender);
    void onPivotComplete(std::shared_ptr<Message> message,
                         P2PNetworkInterface *sender);
    void onMotionEnd() override;
    void onUserKeyPressed(unsigned char c, int x, int y) override;
    void onGlDraw() override;
    std::string onInterfaceDraw() override;

    // Entry points consumed by the application-local control events.
    static void consumeHandshakeStart();
    // Zahraa's guard is the final authority before the native start event.
    static void consumeGuardedPivot(int pairIndex, int authorization);
    static std::string checkDeparture(int pairIndex, bool dispatch);
    static void consumeGuardTimeout(int pairIndex, int authorization);
    static bool runSucceeded() { return phase == Phase::COMPLETE || phase == Phase::RETURNED; }
    static void consumeCompletionHold();
    static void consumeProtocolMessage(int kind, int wave,
                                       bID senderId, bID receiverId);

    static BlockCode *buildNewBlockCode(BuildingBlock *host) {
        return new Catoms3DLadderPairsBlockCode(
            static_cast<Catoms3DBlock *>(host));
    }
};
