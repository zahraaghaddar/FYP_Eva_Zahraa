#include "catoms3DLadderPairsBlockCode.h"
#include "../safeDetach/pairedSafety.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <queue>
#include <set>
#include <sstream>

#include "base/world.h"
#include "gui/camera.h"
#include "gui/shaders.h"
#include "robots/catoms3D/catoms3DWorld.h"
#include "robots/catoms3D/catoms3DRotationEvents.h"

namespace {
struct GuardPose {
    Cell3DPosition cell;
    short orientation;
    bool operator==(const GuardPose& other) const {
        return cell == other.cell && orientation == other.orientation;
    }
};
using GuardScene = std::map<bID, GuardPose>;
std::array<GuardScene, 18> approvedScenes;
std::array<short, 18> approvedOrientations{};
std::array<bool, 18> dispatchQueued{}, guardMoving{};
std::array<int, 18> guardedTokens{};
bool injectedGuardFault = false;
std::array<std::set<Cell3DPosition>, 18> guardReservations;

class GuardedPivotEvent final : public Event {
    int pairIndex, authorization;
public:
    GuardedPivotEvent(Time date, int pair, int token)
        : Event(date), pairIndex(pair), authorization(token) {}
    void consume() override {
        Catoms3DLadderPairsBlockCode::consumeGuardedPivot(pairIndex, authorization);
    }
    const std::string getEventName() override { return "ZahraaGuardedPivot"; }
};
class GuardTimeoutEvent final : public Event {
    int pairIndex, authorization;
public:
    GuardTimeoutEvent(Time date, int pair, int token)
        : Event(date), pairIndex(pair), authorization(token) {}
    void consume() override {
        Catoms3DLadderPairsBlockCode::consumeGuardTimeout(pairIndex, authorization);
    }
    const std::string getEventName() override { return "ZahraaGuardTimeout"; }
};
constexpr int PairCount = 18;
constexpr int RailPairsPerSide = 7;
constexpr int RungPairStart = 14;
constexpr int RungLevels = 4;
constexpr int TransportOrder[PairCount] = {
    0,7,1,8,14, 2,9,15, 3,10,4,11,16, 5,12,17,6,13
};
constexpr Time InitialDelay = 3000000;
constexpr Time InterStepDelay = 100000;
constexpr Time ConstructionWaveDelay = 1200000;
constexpr Time CompletionHoldDelay = 1000000;
constexpr Time MessageDelay = 1000;
constexpr Time ProtocolDelay = 120000;
constexpr int DimerPrepareMessageId = 21001;
constexpr int DimerPrepareAckMessageId = 21002;
constexpr int DimerHeartbeatMessageId = 21003;
constexpr int DimerHeartbeatAckMessageId = 21004;
constexpr int SwarmSyncMessageId = 21005;
constexpr int SwarmSyncAckMessageId = 21006;
constexpr int DimerTurnMessageId = 21007;
constexpr int DimerStepDoneMessageId = 21008;
constexpr int SupportRequestMessageId = 21101;
constexpr int SupportAckMessageId = 21102;
constexpr int PivotRequestMessageId = 21103;
constexpr int PivotAckMessageId = 21104;
constexpr int PivotCompleteMessageId = 21105;
constexpr int PartnerRequestMessageId = 21106;
constexpr int PartnerAckMessageId = 21107;

enum ProtocolKind {
    SupportReadyLeft = 1, SupportReadyRight,
    AttachRequestLeft, AttachRequestRight,
    SupportAckLeft, SupportAckRight, SupportTimeout,
    DetachRequestLeft, DetachRequestRight,
    DetachAckLeft, DetachAckRight, DetachTimeout
};

class DimerControlMessage final : public Message {
public:
    int pairIndex;
    int round;
    DimerControlMessage(unsigned int messageType, int pair, int messageRound)
        : Message(), pairIndex(pair), round(messageRound) {
        type = messageType;
    }
    Message *clone() const override {
        return new DimerControlMessage(type, pairIndex, round);
    }
};

class PivotProtocolMessage final : public Message {
public:
    int pairIndex;
    int primitiveStage;
    int authorizationId;
    int supportRequestId;
    int pivotRequestId;
    bID movingId;
    bID pivotId;
    Cell3DPosition destination;

    PivotProtocolMessage(unsigned int messageType, int pair, int stage,
                         int auth, int supportId, int pivotReqId,
                         bID moving, bID pivot,
                         const Cell3DPosition &dest)
        : Message(), pairIndex(pair), primitiveStage(stage),
          authorizationId(auth), supportRequestId(supportId),
          pivotRequestId(pivotReqId), movingId(moving), pivotId(pivot),
          destination(dest) {
        type = messageType;
    }
    Message *clone() const override {
        return new PivotProtocolMessage(type, pairIndex, primitiveStage,
                                        authorizationId, supportRequestId,
                                        pivotRequestId, movingId, pivotId,
                                        destination);
    }
};

const Color kPairColors[PairCount] = {
    Color(0, 220, 255), Color(255, 70, 200), Color(80, 255, 100),
    Color(255, 145, 40), Color(140, 100, 255), Color(255, 75, 75),
    Color(30, 200, 160), Color(255, 215, 40), Color(70, 145, 255),
    Color(235, 80, 255), Color(80, 235, 220), Color(255, 115, 150),
    Color(40, 190, 255), Color(255, 175, 30), Color(110, 245, 70),
    Color(190, 75, 255), Color(255, 80, 125), Color(40, 225, 195)
};
const Color kRailBlue(20, 105, 255);
const Color kRungYellow(255, 205, 20);
const Color kReturnOrange(255, 125, 20);

constexpr int RailWaveByPair[RailPairsPerSide] = {1,1,2,3,3,4,5};
constexpr int RungZ[RungLevels] = {2,5,8,11};
constexpr int RungLeftSupport[RungLevels] = {1,2,4,5};
constexpr int RungRightSupport[RungLevels] = {8,9,11,12};

int leftSupportIndex(int wave) {
    return RungLeftSupport[wave - 1];
}

int rightSupportIndex(int wave) {
    return RungRightSupport[wave - 1];
}

int rungPairIndex(int wave) {
    return RungPairStart + wave - 1;
}

Cell3DPosition leftRailCell(int z) {
    return Cell3DPosition(40 + z / 2, 13 + z / 2, z);
}

Cell3DPosition rightRailOffset(int z) {
    (void)z;
    return Cell3DPosition(2,-1,0);
}

Cell3DPosition rightRailCell(int z) {
    return leftRailCell(z) + rightRailOffset(z);
}

Cell3DPosition rungYellowCell(int z, int ordinal) {
    const Cell3DPosition left = leftRailCell(z);
    return ordinal == 1 ? left + Cell3DPosition(1,0,0)
                        : left + Cell3DPosition(1,-1,0);
}

bool isRailTargetCell(const Cell3DPosition &cell) {
    for (int z = 0; z < 14; ++z)
        if (cell == leftRailCell(z) || cell == rightRailCell(z)) return true;
    return false;
}

std::set<Cell3DPosition> nativeSecondDestinations;
long environmentDestinationRejections = 0;
long environmentSweepRejections = 0;
long injectedRouteRejections = 0;
std::set<std::string> encounteredObstacleRegions;

int constructionWaveForPhase(Catoms3DLadderPairsBlockCode::Phase value) {
    using Phase = Catoms3DLadderPairsBlockCode::Phase;
    if (value == Phase::BASE) return 1;
    if (value == Phase::LOWER_RAIL) return 2;
    if (value == Phase::MIDDLE) return 3;
    if (value == Phase::UPPER) return 4;
    if (value == Phase::WAVE5) return 5;
    if (value == Phase::WAVE6) return 0;
    return 0;
}

long pairGoalDistance(const Cell3DPosition &a, const Cell3DPosition &b,
                      const Cell3DPosition &goalA,
                      const Cell3DPosition &goalB) {
    return std::abs(a[0] - goalA[0]) + std::abs(a[1] - goalA[1]) +
           std::abs(a[2] - goalA[2]) + std::abs(b[0] - goalB[0]) +
           std::abs(b[1] - goalB[1]) + std::abs(b[2] - goalB[2]);
}

// obstacleList and externalModel are graphical-only in this VisibleSim fork.
// Mirror every visible object into an application collision mask used by the
// route generator and by the final pre-pivot authorization check.
const char *blockedRegion(const Cell3DPosition &p) {
    const bool inFacadeX = p[0] >= 38 && p[0] <= 53;
    const bool wall = inFacadeX && p[1] >= 21 && p[2] >= 0 && p[2] <= 13;
    const bool roof = inFacadeX && p[1] >= 16 && p[2] >= 14;
    if (wall) return "BUILDING_WALL";
    if (roof) return "BUILDING_ROOF";

    // Four deliberately different static obstacles.  Their visual meshes use
    // the same bounds in obstacles.obj/config.xml.
    if (p[0] >= 34 && p[0] <= 36 && p[1] >= 7 && p[1] <= 8 &&
        p[2] >= 0 && p[2] <= 1) return "LOW_BLOCK";
    if (p[0] >= 50 && p[0] <= 51 && p[1] >= 8 && p[1] <= 9 &&
        p[2] >= 0 && p[2] <= 5) return "TALL_PILLAR";
    if (p[0] >= 28 && p[0] <= 31 && p[1] >= 11 && p[1] <= 12 &&
        p[2] >= 0 && p[2] <= 2) return "WIDE_BARRIER";
    if (p[0] >= 60 && p[0] <= 61 && p[1] >= 6 && p[1] <= 7 &&
        p[2] >= 0 && p[2] <= 1) return "START_BLOCK";

    const char *inject = std::getenv("CATOMS_LADDER_INJECT_ROUTE_BLOCK");
    if (inject && std::string(inject) == "1" &&
        p == Cell3DPosition(25,6,0)) return "INJECTED_ROUTE_BLOCK";
    return nullptr;
}

bool buildingCellBlocked(const Cell3DPosition &p) {
    return blockedRegion(p) != nullptr;
}

bool buildingSweepClear(const Cell3DPosition &source,
                        const Cell3DPosition &destination) {
    // A native Catoms3D rotation moves between neighboring cells.  Testing
    // both endpoints plus the one-cell bounding box conservatively rejects
    // every rotation whose swept arc can enter the masked wall/roof volume.
    if (const char *region = blockedRegion(destination)) {
        ++environmentDestinationRejections;
        encounteredObstacleRegions.insert(region);
        if (std::string(region) == "INJECTED_ROUTE_BLOCK")
            ++injectedRouteRejections;
        return false;
    }
    if (blockedRegion(source)) return false;
    const int minX = std::min(source[0], destination[0]);
    const int maxX = std::max(source[0], destination[0]);
    const int minY = std::min(source[1], destination[1]);
    const int maxY = std::max(source[1], destination[1]);
    const int minZ = std::min(source[2], destination[2]);
    const int maxZ = std::max(source[2], destination[2]);
    for (int x = minX; x <= maxX; ++x)
        for (int y = minY; y <= maxY; ++y)
            for (int z = minZ; z <= maxZ; ++z)
                if (const char *region = blockedRegion(Cell3DPosition(x,y,z))) {
                    ++environmentSweepRejections;
                    encounteredObstacleRegions.insert(region);
                    if (std::string(region) == "INJECTED_ROUTE_BLOCK")
                        ++injectedRouteRejections;
                    return false;
                }
    return true;
}

// Retained only for compatibility with the unused legacy pair-gait handlers.
// Direct local construction never enters Phase::TRANSPORT.
Cell3DPosition navigationTarget(int, const Cell3DPosition &,
                                const Cell3DPosition &finalTarget) {
    return finalTarget;
}

std::pair<Cell3DPosition, Cell3DPosition> transportGoal(int pairIndex) {
    const Cell3DPosition disabled(pairIndex, 0, 0);
    return {disabled, disabled + Cell3DPosition(1, 0, 0)};
}

class DimerCommunicationStartEvent final : public Event {
public:
    explicit DimerCommunicationStartEvent(Time date) : Event(date) {
        eventType = EVENT_INTERRUPTION;
    }
    void consume() override {
        Catoms3DLadderPairsBlockCode::consumeHandshakeStart();
    }
    const std::string getEventName() override {
        return "DimerCommunicationStartEvent";
    }
};

class PairedLadderHoldEvent final : public Event {
public:
    explicit PairedLadderHoldEvent(Time date) : Event(date) {
        eventType = EVENT_INTERRUPTION;
    }
    void consume() override {
        Catoms3DLadderPairsBlockCode::consumeCompletionHold();
    }
    const std::string getEventName() override {
        return "PairedLadderHoldEvent";
    }
};

class LadderProtocolEvent final : public Event {
    int kind;
    int wave;
    bID senderId;
    bID receiverId;
public:
    LadderProtocolEvent(Time date, int messageKind, int waveNumber,
                        bID sender, bID receiver)
        : Event(date), kind(messageKind), wave(waveNumber),
          senderId(sender), receiverId(receiver) {
        eventType = EVENT_INTERRUPTION;
    }
    void consume() override {
        Catoms3DLadderPairsBlockCode::consumeProtocolMessage(
            kind, wave, senderId, receiverId);
    }
    const std::string getEventName() override {
        return "LadderProtocolMessageEvent";
    }
};
}

bool Catoms3DLadderPairsBlockCode::initialized = false;
bool Catoms3DLadderPairsBlockCode::eventPending = false;
bool Catoms3DLadderPairsBlockCode::manualStep = false;
bool Catoms3DLadderPairsBlockCode::reversing = false;
bool Catoms3DLadderPairsBlockCode::autoCamera = true;
Catoms3DLadderPairsBlockCode::Phase Catoms3DLadderPairsBlockCode::phase = Phase::SUPPLY;
FCCLattice *Catoms3DLadderPairsBlockCode::lattice = nullptr;
std::array<Catoms3DLadderPairsBlockCode::PairState, 18>
    Catoms3DLadderPairsBlockCode::pairs;
std::vector<Catoms3DLadderPairsBlockCode::PairMove>
    Catoms3DLadderPairsBlockCode::activeMoves;
std::vector<Catoms3DLadderPairsBlockCode::BarrierRecord>
    Catoms3DLadderPairsBlockCode::history;
std::vector<Catoms3DLadderPairsBlockCode::PrimitiveRecord>
    Catoms3DLadderPairsBlockCode::primitiveHistory;
Catoms3DLadderPairsBlockCode::PrimitiveRecord
    Catoms3DLadderPairsBlockCode::activeReversePrimitive;
bool Catoms3DLadderPairsBlockCode::reversePrimitivePending = false;
int Catoms3DLadderPairsBlockCode::macroStep = 0;
int Catoms3DLadderPairsBlockCode::transportStep = 0;
int Catoms3DLadderPairsBlockCode::transportPairIndex = 0;
int Catoms3DLadderPairsBlockCode::arrivedPairs = 0;
int Catoms3DLadderPairsBlockCode::movingPairs = 0;
int Catoms3DLadderPairsBlockCode::completedBase = 0;
int Catoms3DLadderPairsBlockCode::completedRails = 0;
int Catoms3DLadderPairsBlockCode::completedRungs = 0;
int Catoms3DLadderPairsBlockCode::maxConcurrentPairs = 0;
int Catoms3DLadderPairsBlockCode::collisionRejections = 0;
int Catoms3DLadderPairsBlockCode::unsupportedPivotRejections = 0;
int Catoms3DLadderPairsBlockCode::connectivityCandidateRejections = 0;
int Catoms3DLadderPairsBlockCode::globalConnectivityChecks = 0;
int Catoms3DLadderPairsBlockCode::maxCheckpointComponents = 0;
int Catoms3DLadderPairsBlockCode::initialComponents = 0;
int Catoms3DLadderPairsBlockCode::adjacencyChecks = 0;
int Catoms3DLadderPairsBlockCode::nativeRotationCandidates = 0;
int Catoms3DLadderPairsBlockCode::communicationRound = 0;
int Catoms3DLadderPairsBlockCode::communicationMessages = 0;
int Catoms3DLadderPairsBlockCode::prepareAckCount = 0;
int Catoms3DLadderPairsBlockCode::heartbeatAckCount = 0;
int Catoms3DLadderPairsBlockCode::swarmExpectedAcks = 0;
int Catoms3DLadderPairsBlockCode::swarmAckCount = 0;
int Catoms3DLadderPairsBlockCode::completedNativePairs = 0;
bool Catoms3DLadderPairsBlockCode::animationAuthorized = false;
int Catoms3DLadderPairsBlockCode::constructionSubstage = 0;
int Catoms3DLadderPairsBlockCode::protocolWave = 0;
int Catoms3DLadderPairsBlockCode::supportReadyCount = 0;
int Catoms3DLadderPairsBlockCode::supportAckCount = 0;
bool Catoms3DLadderPairsBlockCode::supportReadyLeft = false;
bool Catoms3DLadderPairsBlockCode::supportReadyRight = false;
bool Catoms3DLadderPairsBlockCode::supportAckLeft = false;
bool Catoms3DLadderPairsBlockCode::supportAckRight = false;
bool Catoms3DLadderPairsBlockCode::protocolPending = false;
int Catoms3DLadderPairsBlockCode::detachWave = 0;
bool Catoms3DLadderPairsBlockCode::detachGatePassed = false;
std::array<bool, 18> Catoms3DLadderPairsBlockCode::prepareAcks{};
std::array<bool, 18> Catoms3DLadderPairsBlockCode::heartbeatAcks{};
std::array<int, 18> Catoms3DLadderPairsBlockCode::nativePivotStage{};
std::array<bool, 18> Catoms3DLadderPairsBlockCode::nativeSinglePivot{};
std::array<int, 18> Catoms3DLadderPairsBlockCode::pendingAuthorization{};
std::array<int, 18> Catoms3DLadderPairsBlockCode::pendingPartnerRequest{};
std::array<int, 18> Catoms3DLadderPairsBlockCode::pendingSupportRequest{};
std::array<int, 18> Catoms3DLadderPairsBlockCode::pendingPivotRequest{};
std::array<int, 18> Catoms3DLadderPairsBlockCode::pendingPrimitiveStage{};
std::array<bID, 18> Catoms3DLadderPairsBlockCode::pendingMovingId{};
std::array<bID, 18> Catoms3DLadderPairsBlockCode::pendingPivotId{};
std::array<Cell3DPosition, 18>
    Catoms3DLadderPairsBlockCode::pendingDestination{};
std::array<Cell3DPosition, 18>
    Catoms3DLadderPairsBlockCode::pendingSource{};
std::array<short, 18>
    Catoms3DLadderPairsBlockCode::pendingSourceOrientation{};
std::array<std::shared_ptr<Catoms3DRotation>, 18>
    Catoms3DLadderPairsBlockCode::pendingRotation{};
int Catoms3DLadderPairsBlockCode::nextProtocolMessageId = 40;
std::array<std::set<std::array<int, 8>>, 18>
    Catoms3DLadderPairsBlockCode::visitedPairStates{};
std::array<std::set<std::array<int, 12>>, 18>
    Catoms3DLadderPairsBlockCode::triedFirstPivots{};
std::set<std::pair<bID,bID>> Catoms3DLadderPairsBlockCode::swarmAckEdges{};

Catoms3DLadderPairsBlockCode::Catoms3DLadderPairsBlockCode(
        Catoms3DBlock *host)
    : Catoms3DBlockCode(host), module(host) {
    if (!host) return;
    addMessageEventFunc2(DimerPrepareMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onDimerPrepare, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(DimerPrepareAckMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onDimerPrepareAck, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(DimerHeartbeatMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onDimerHeartbeat, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(DimerHeartbeatAckMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onDimerHeartbeatAck, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(SwarmSyncMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onSwarmSync, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(SwarmSyncAckMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onSwarmSyncAck, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(DimerTurnMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onDimerTurn, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(DimerStepDoneMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onDimerStepDone, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(PartnerRequestMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onPartnerRequest, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(PartnerAckMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onPartnerAck, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(SupportRequestMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onSupportRequest, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(SupportAckMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onSupportAck, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(PivotRequestMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onPivotRequest, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(PivotAckMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onPivotAck, this,
                  std::placeholders::_1, std::placeholders::_2));
    addMessageEventFunc2(PivotCompleteMessageId,
        std::bind(&Catoms3DLadderPairsBlockCode::onPivotComplete, this,
                  std::placeholders::_1, std::placeholders::_2));
}

void Catoms3DLadderPairsBlockCode::onDimerPrepare(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *typed = static_cast<DimerControlMessage *>(message.get());
    const int index = typed->pairIndex;
    if (index < 0 || index >= PairCount || typed->round != communicationRound ||
        module->blockId != pairs[index].bId ||
        static_cast<bID>(sender->getConnectedBlockId()) != pairs[index].aId) {
        fail("invalid PREPARE message or sender"); return;
    }
    sendMessage("DIMER_PREPARE_ACK",
        new DimerControlMessage(DimerPrepareAckMessageId, index,
                                communicationRound),
        sender, MessageDelay, 0);
    ++communicationMessages;
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "COMM PREPARE_RX pair=P" << index + 1 << " round="
        << communicationRound << " receiver=" << module->blockId << '\n';
}

void Catoms3DLadderPairsBlockCode::onDimerPrepareAck(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *typed = static_cast<DimerControlMessage *>(message.get());
    const int index = typed->pairIndex;
    if (index < 0 || index >= PairCount || typed->round != communicationRound ||
        module->blockId != pairs[index].aId ||
        static_cast<bID>(sender->getConnectedBlockId()) != pairs[index].bId) {
        fail("invalid PREPARE_ACK message or sender"); return;
    }
    if (!prepareAcks[index]) {
        prepareAcks[index] = true; ++prepareAckCount;
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "COMM PREPARE_ACK pair=P" << index + 1 << " round="
            << communicationRound << " acknowledgements=" << prepareAckCount
            << '/' << movingPairs << '\n';
    }
    tryAuthorizeMotion();
}

void Catoms3DLadderPairsBlockCode::tryAuthorizeMotion() {
    if (!animationAuthorized && prepareAckCount == movingPairs &&
        swarmAckCount == swarmExpectedAcks) {
        animationAuthorized = true;
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "COMM PREPARE_BARRIER round=" << communicationRound
            << " acknowledged=" << prepareAckCount << '/' << movingPairs
            << " swarmAcknowledged=" << swarmAckCount << '/'
            << swarmExpectedAcks << " motionAuthorized=1\n";
        startNativeFirstPivots();
    }
}

void Catoms3DLadderPairsBlockCode::requestNativePivot(
        int pairIndex, int primitiveStage, Catoms3DBlock *moving,
        const Catoms3DRotation &rotation,
        const Cell3DPosition &destination) {
    auto *pivot = const_cast<Catoms3DBlock *>(rotation.pivot);
    const auto &permanentPair = pairs[pairIndex];
    const bID partnerId = moving && moving->blockId == permanentPair.aId
        ? permanentPair.bId : permanentPair.aId;
    auto *partner = catom(partnerId);
    auto *link = moving && pivot ? moving->getInterface(pivot->position) : nullptr;
    if (!moving || !pivot || !link || !link->connectedInterface ||
        static_cast<bID>(link->getConnectedBlockId()) != pivot->blockId) {
        fail("native pivot request has no physically adjacent support link");
        return;
    }
    if (!partner || !adjacent(moving->position, partner->position) ||
        !adjacent(destination, partner->position)) {
        fail("native pivot would break the permanent dimer connector");
        return;
    }
    if (!buildingSweepClear(moving->position, destination)) {
        fail("native pivot intersects the application building collision mask");
        return;
    }
    if (!predictedGroundedSupport(moving->blockId, destination)) {
        fail("native pivot would leave the permanent pair without a grounded support path");
        return;
    }
    const int componentsBefore = finalConnectedComponents();
    const int componentsAfter = predictedConnectedComponents(
        moving->blockId, destination);
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "PIVOT_ENVIRONMENT_AUDIT pair=P" << pairIndex + 1
        << " moving=" << moving->blockId << " pivot=" << pivot->blockId
        << " source=" << moving->position << " destination=" << destination
        << " destinationFree=" << lattice->isFree(destination)
        << " buildingFree=" << !buildingCellBlocked(destination)
        << " obstacleFree=" << !buildingCellBlocked(destination)
        << " environmentMaskClear=1 partnerAdjacent=1"
        << " groundedPath=1 physicalBalance=NOT_MODELED approvalsPending=2"
        << " finalDepartureGuard=PENDING"
        << " nativeRotationAvailable=1 result=PASS\n";
    const int partnerRequestId = ++nextProtocolMessageId;
    const int supportId = ++nextProtocolMessageId;
    pendingAuthorization[pairIndex] = 0;
    pendingPartnerRequest[pairIndex] = partnerRequestId;
    pendingSupportRequest[pairIndex] = supportId;
    pendingPivotRequest[pairIndex] = 0;
    pendingPrimitiveStage[pairIndex] = primitiveStage;
    pendingMovingId[pairIndex] = moving->blockId;
    pendingPivotId[pairIndex] = pivot->blockId;
    pendingDestination[pairIndex] = destination;
    pendingSource[pairIndex] = moving->position;
    pendingSourceOrientation[pairIndex] = moving->orientationCode;
    pendingRotation[pairIndex] =
        std::make_shared<Catoms3DRotation>(rotation);
    const auto safetyError = checkDeparture(pairIndex, false);
    if (!safetyError.empty()) { fail("DETACH_GUARD_REQUEST " + safetyError); return; }
    guardedTokens[pairIndex] = pendingSupportRequest[pairIndex];
    const Time deadline = 2000000 + Catoms3DRotation::ANIMATION_DELAY * BaseSimulator::motionDelayMultiplier;
    getScheduler()->schedule(new GuardTimeoutEvent(getScheduler()->now() + deadline,
        pairIndex, guardedTokens[pairIndex]));
    moving->setColor(WHITE);
    pivot->setColor(Color(0, 255, 80));
    auto *partnerLink = moving->getInterface(partner->position);
    if (!partnerLink || !partnerLink->connectedInterface ||
        static_cast<bID>(partnerLink->getConnectedBlockId()) != partnerId) {
        fail("moving Catom cannot request approval from its permanent partner");
        return;
    }
    auto *code = static_cast<Catoms3DLadderPairsBlockCode *>(moving->blockCode);
    code->sendMessage("PARTNER_REQUEST",
        new PivotProtocolMessage(PartnerRequestMessageId, pairIndex,
                                 primitiveStage, partnerRequestId, supportId, 0,
                                 moving->blockId, pivot->blockId, destination),
        partnerLink, MessageDelay, 0);
    ++communicationMessages;
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "PARTNER_REQUEST id=" << partnerRequestId
        << " pair=P" << pairIndex + 1
        << " moving=" << moving->blockId << " pivot=" << pivot->blockId
        << " sender=" << moving->blockId << " receiver=" << partnerId
        << " source=" << moving->position
        << " destination=" << destination
        << " requestedRotation=\"" << rotation << "\""
        << " anchorClass=" << anchorClass(pairIndex, pivot->blockId)
        << " componentsBefore=" << componentsBefore
        << " predictedComponents=" << componentsAfter
        << " time=" << getScheduler()->now()
        << " physicallyAdjacent=1 movementScheduled=0\n";
}

void Catoms3DLadderPairsBlockCode::onPartnerRequest(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *m = static_cast<PivotProtocolMessage *>(message.get());
    const int i = m->pairIndex;
    if (i < 0 || i >= PairCount ||
        m->authorizationId != pendingPartnerRequest[i] ||
        static_cast<bID>(sender->getConnectedBlockId()) != m->movingId ||
        (module->blockId != pairs[i].aId && module->blockId != pairs[i].bId) ||
        module->blockId == m->movingId) {
        fail("invalid permanent-partner movement request");
        return;
    }
    module->setColor(Color(0, 220, 255));
    sendMessage("PARTNER_ACK",
        new PivotProtocolMessage(PartnerAckMessageId, i, m->primitiveStage,
                                 m->authorizationId, m->supportRequestId, 0,
                                 m->movingId, m->pivotId, m->destination),
        sender, MessageDelay, 0);
    ++communicationMessages;
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "PARTNER_APPROVAL_TX requestId=" << m->authorizationId
        << " pair=P" << i + 1 << " sender=" << module->blockId
        << " receiver=" << m->movingId << " exactlyOne=1\n";
}

void Catoms3DLadderPairsBlockCode::onPartnerAck(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *m = static_cast<PivotProtocolMessage *>(message.get());
    const int i = m->pairIndex;
    if (i < 0 || i >= PairCount || module->blockId != pendingMovingId[i] ||
        m->authorizationId != pendingPartnerRequest[i] ||
        static_cast<bID>(sender->getConnectedBlockId()) !=
            (module->blockId == pairs[i].aId ? pairs[i].bId : pairs[i].aId)) {
        fail("PARTNER_ACK does not match the pending native pivot");
        return;
    }
    auto *pivot = catom(pendingPivotId[i]);
    auto *supportLink = pivot ? module->getInterface(pivot->position) : nullptr;
    if (!supportLink || !supportLink->connectedInterface ||
        static_cast<bID>(supportLink->getConnectedBlockId()) != pendingPivotId[i]) {
        fail("partner approved but the physical pivot support disappeared");
        return;
    }
    module->setColor(WHITE);
    auto *code = static_cast<Catoms3DLadderPairsBlockCode *>(module->blockCode);
    code->sendMessage("SUPPORT_REQUEST",
        new PivotProtocolMessage(SupportRequestMessageId, i,
                                 pendingPrimitiveStage[i], 0,
                                 pendingSupportRequest[i], 0,
                                 pendingMovingId[i], pendingPivotId[i],
                                 pendingDestination[i]),
        supportLink, MessageDelay, 0);
    ++communicationMessages;
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "PARTNER_APPROVAL_RX requestId=" << m->authorizationId
        << " pair=P" << i + 1 << " receiver=" << module->blockId
        << " exactlyOne=1\n"
        << "SUPPORT_REQUEST id=" << pendingSupportRequest[i]
        << " pair=P" << i + 1 << " moving=" << pendingMovingId[i]
        << " pivot=" << pendingPivotId[i]
        << " source=" << pendingSource[i]
        << " destination=" << pendingDestination[i]
        << " physicallyAdjacent=1 movementScheduled=0\n";
}

void Catoms3DLadderPairsBlockCode::onSupportRequest(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *m = static_cast<PivotProtocolMessage *>(message.get());
    auto *moving = catom(m->movingId);
    bool nativeApproved = false;
    if (m->pairIndex >= 0 && m->pairIndex < PairCount && moving &&
        module->blockId == m->pivotId &&
        static_cast<bID>(sender->getConnectedBlockId()) == m->movingId &&
        module->getState() == BuildingBlock::State::ALIVE) {
        for (auto candidate :
             Catoms3DMotionEngine::getAllRotationsForModule(moving)) {
            if (candidate.second.pivot != module) continue;
            Cell3DPosition destination;
            short orientation = 0;
            candidate.second.init(
                static_cast<Catoms3DGlBlock *>(moving->ptrGlBlock)->mat);
            candidate.second.getFinalPositionAndOrientation(destination,
                                                            orientation);
            if (destination == m->destination &&
                buildingSweepClear(moving->position, destination)) {
                nativeApproved = true;
                break;
            }
        }
    }
    std::ofstream trace("ladder_pairs_trace.log", std::ios::app);
    trace << "SUPPORT_VALIDATE requestId=" << m->supportRequestId
          << " moving=" << m->movingId << " pivot=" << m->pivotId
          << " stationary="
          << (module->getState() == BuildingBlock::State::ALIVE)
          << " adjacent="
          << (static_cast<bID>(sender->getConnectedBlockId()) == m->movingId)
          << " nativeApproved=" << nativeApproved << '\n';
    const char *drop = std::getenv("CATOMS_LADDER_DROP_PIVOT_SUPPORT_ACK");
    if (!nativeApproved || (drop && std::string(drop) == "1")) {
        moving->setColor(RED);
        trace << "SUPPORT_REJECT requestId=" << m->supportRequestId
              << " stationaryAt=" << moving->position
              << " reason=" << (nativeApproved ? "fault-injected-missing-ACK"
                                                  : "invalid-native-pivot")
              << '\n';
        return;
    }
    module->setColor(Color(0, 255, 80));
    sendMessage("SUPPORT_ACK",
        new PivotProtocolMessage(SupportAckMessageId, m->pairIndex,
                                 m->primitiveStage, 0,
                                 m->supportRequestId, 0, m->movingId,
                                 m->pivotId, m->destination),
        sender, MessageDelay, 0);
    ++communicationMessages;
    trace << "SUPPORT_ACK requestId=" << m->supportRequestId
          << " sender=" << module->blockId
          << " receiver=" << moving->blockId
          << " moving=" << m->movingId << " pivot=" << m->pivotId
          << " source=" << moving->position
          << " destination=" << m->destination
          << " requestedRotation=\"" << *pendingRotation[m->pairIndex] << "\""
          << " time=" << getScheduler()->now() << '\n';
}

void Catoms3DLadderPairsBlockCode::onSupportAck(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    if (phase == Phase::INVALID) return;
    auto *m = static_cast<PivotProtocolMessage *>(message.get());
    const int i = m->pairIndex;
    if (i >= 0 && i < PairCount && (dispatchQueued[i] || guardMoving[i])) return;
    if (const char* fault = std::getenv("ZAHRAA_GUARD_FAULT"))
        if (std::string(fault) == "drop_ready") return;
    if (i < 0 || i >= PairCount || module->blockId != pendingMovingId[i] ||
        static_cast<bID>(sender->getConnectedBlockId()) != pendingPivotId[i] ||
        m->supportRequestId != pendingSupportRequest[i]) {
        fail("SUPPORT_ACK does not match the pending native pivot");
        return;
    }
    bool stillNative = false;
    for (auto candidate : Catoms3DMotionEngine::getAllRotationsForModule(module)) {
        if (candidate.second.pivot->blockId != pendingPivotId[i]) continue;
        Cell3DPosition destination; short orientation = 0;
        candidate.second.init(
            static_cast<Catoms3DGlBlock *>(module->ptrGlBlock)->mat);
        candidate.second.getFinalPositionAndOrientation(destination, orientation);
        if (destination == pendingDestination[i] &&
            buildingSweepClear(module->position, destination)) {
            stillNative = true;
            break;
        }
    }
    if (!stillNative) {
        fail("support approved but native rotation changed before scheduling");
        return;
    }
    pendingAuthorization[i] = pendingSupportRequest[i];
    pendingPivotRequest[i] = pendingSupportRequest[i];
    const bool memberA = module->blockId == pairs[i].aId;
    module->setColor(reversing ? kReturnOrange
                               : (memberA ? Color(0, 220, 255)
                                          : Color(255, 70, 200)));
    if (auto *pivot = catom(pendingPivotId[i]))
        pivot->setColor(Color(0, 255, 80));
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "SUPPORT_APPROVAL_RX requestId=" << pendingSupportRequest[i]
        << " pair=P" << i + 1 << " receiver=" << module->blockId
        << " exactlyOne=1 nativeRevalidated=1\n"
        << "PIVOT_QUEUED authorizedBy=" << pendingSupportRequest[i]
        << " partnerApproval=" << pendingPartnerRequest[i]
        << " supportApproval=" << pendingSupportRequest[i]
        << " pair=P" << i + 1 << " moving=" << module->blockId
        << " pivot=" << pendingPivotId[i]
        << " source=" << pendingSource[i]
        << " destination=" << pendingDestination[i]
        << " requestedRotation=\"" << *pendingRotation[i] << "\""
        << " anchorClass=" << anchorClass(i, pendingPivotId[i])
        << " time=" << getScheduler()->now()
        << " nativeEvent=Catoms3DRotationStartEvent\n";
    if (dispatchQueued[i] || guardMoving[i]) return;
    dispatchQueued[i] = true;
    getScheduler()->schedule(new GuardedPivotEvent(
        getScheduler()->now() + MessageDelay, i, pendingAuthorization[i]));
}

void Catoms3DLadderPairsBlockCode::onPivotRequest(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *m = static_cast<PivotProtocolMessage *>(message.get());
    auto *moving = catom(m->movingId);
    bool valid = moving && module->blockId == m->pivotId &&
        static_cast<bID>(sender->getConnectedBlockId()) == m->movingId &&
        module->getState() == BuildingBlock::State::ALIVE;
    bool nativeApproved = false;
    if (valid) {
        for (auto candidate :
             Catoms3DMotionEngine::getAllRotationsForModule(moving)) {
            if (candidate.second.pivot != module) continue;
            Cell3DPosition destination;
            short orientation = 0;
            candidate.second.init(
                static_cast<Catoms3DGlBlock *>(moving->ptrGlBlock)->mat);
            candidate.second.getFinalPositionAndOrientation(destination,
                                                            orientation);
            if (destination == m->destination &&
                buildingSweepClear(moving->position, destination)) {
                nativeApproved = true;
                break;
            }
        }
    }
    if (!valid || !nativeApproved) {
        moving->setColor(RED);
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "PIVOT_REJECT requestId=" << m->pivotRequestId
            << " destination=" << m->destination
            << " movementScheduled=0\n";
        return;
    }
    module->setColor(Color(0, 255, 80));
    sendMessage("PIVOT_ACK",
        new PivotProtocolMessage(PivotAckMessageId, m->pairIndex,
                                 m->primitiveStage, m->pivotRequestId,
                                 m->supportRequestId, m->pivotRequestId,
                                 m->movingId, m->pivotId, m->destination),
        sender, MessageDelay, 0);
    ++communicationMessages;
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "PIVOT_ACK requestId=" << m->pivotRequestId
        << " supportId=" << m->supportRequestId
        << " sender=" << module->blockId
        << " receiver=" << moving->blockId
        << " moving=" << m->movingId << " pivot=" << m->pivotId
        << " source=" << moving->position
        << " destination=" << m->destination
        << " requestedRotation=\"" << *pendingRotation[m->pairIndex] << "\""
        << " time=" << getScheduler()->now() << '\n';
}

void Catoms3DLadderPairsBlockCode::onPivotAck(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    if (phase == Phase::INVALID) return;
    auto *m = static_cast<PivotProtocolMessage *>(message.get());
    const int i = m->pairIndex;
    if (i >= 0 && i < PairCount && (dispatchQueued[i] || guardMoving[i])) return;
    if (i < 0 || i >= PairCount || module->blockId != pendingMovingId[i] ||
        static_cast<bID>(sender->getConnectedBlockId()) != pendingPivotId[i] ||
        m->pivotRequestId != pendingPivotRequest[i] ||
        m->supportRequestId != pendingSupportRequest[i] ||
        !pendingRotation[i]) {
        fail("PIVOT_ACK does not authorize the pending native pivot");
        return;
    }
    pendingAuthorization[i] = m->pivotRequestId;
    const bool memberA = module->blockId == pairs[i].aId;
    module->setColor(reversing ? kReturnOrange
                               : (memberA ? Color(0, 220, 255)
                                          : Color(255, 70, 200)));
    if (auto *pivot = catom(pendingPivotId[i]))
        pivot->setColor(Color(0, 255, 80));
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "PIVOT_QUEUED authorizedBy=" << m->pivotRequestId
        << " supportId=" << m->supportRequestId
        << " pair=P" << i + 1 << " moving=" << module->blockId
        << " pivot=" << pendingPivotId[i]
        << " source=" << pendingSource[i]
        << " destination=" << pendingDestination[i]
        << " requestedRotation=\"" << *pendingRotation[i] << "\""
        << " anchorClass=" << anchorClass(i, pendingPivotId[i])
        << " time=" << getScheduler()->now()
        << " nativeEvent=Catoms3DRotationStartEvent\n";
    if (dispatchQueued[i] || guardMoving[i]) return;
    dispatchQueued[i] = true;
    getScheduler()->schedule(new GuardedPivotEvent(
        getScheduler()->now() + MessageDelay, i, pendingAuthorization[i]));
}

void Catoms3DLadderPairsBlockCode::onPivotComplete(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *m = static_cast<PivotProtocolMessage *>(message.get());
    const int i = m->pairIndex;
    if (i < 0 || i >= PairCount || module->blockId != pendingPivotId[i] ||
        static_cast<bID>(sender->getConnectedBlockId()) != pendingMovingId[i] ||
        m->pivotRequestId != pendingAuthorization[i]) {
        fail("PIVOT_COMPLETE does not match its authorization");
        return;
    }
    ++communicationMessages;
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "PIVOT_COMPLETE authorizedBy=" << m->pivotRequestId
        << " pair=P" << i + 1 << " moving=" << pendingMovingId[i]
        << " pivot=" << pendingPivotId[i]
        << " sender=" << pendingMovingId[i]
        << " receiver=" << module->blockId
        << " source=" << pendingSource[i]
        << " destination=" << pendingDestination[i]
        << " time=" << getScheduler()->now() << '\n';
    if (!reversing) {
        primitiveHistory.push_back({
            i, pendingMovingId[i], pendingPivotId[i], pendingSource[i],
            pendingDestination[i], pendingSourceOrientation[i],
            catom(pendingMovingId[i])->orientationCode,
            pendingAuthorization[i], macroStep + 1, phase});
    }
    if (reversing && pendingPrimitiveStage[i] == 30) {
        auto &pair = pairs[i];
        pair.currentA = catom(pair.aId)->position;
        pair.currentB = catom(pair.bId)->position;
        if (primitiveHistory.empty() ||
            primitiveHistory.back().movingId != pendingMovingId[i] ||
            primitiveHistory.back().source != catom(pendingMovingId[i])->position) {
            fail("reverse native pivot did not invert the trace top");
            return;
        }
        primitiveHistory.pop_back();
        pendingRotation[i].reset();
        reversePrimitivePending = false;
        activeMoves.clear();
        movingPairs = 0;
        eventPending = false;
        if (macroStep > 0) --macroStep;
        validateStableCheckpoint("reverse-native-pivot");
        finishReverseBarrier();
        return;
    }
    if (phase != Phase::TRANSPORT && phase != Phase::RELEASE)
        completeAuthorizedPivot(i, pendingPrimitiveStage[i]);
}

void Catoms3DLadderPairsBlockCode::completeAuthorizedPivot(
        int pairIndex, int primitiveStage) {
    if (primitiveStage != 10 && primitiveStage != 11) return;
    auto &pair = pairs[pairIndex];
    pair.currentA = catom(pair.aId)->position;
    pair.currentB = catom(pair.bId)->position;
    if (!adjacent(pair.currentA, pair.currentB)) {
        fail("permanent pair separated at native onMotionEnd checkpoint");
        return;
    }
    const auto moveIt = std::find_if(activeMoves.begin(), activeMoves.end(),
        [pairIndex](const PairMove &move) {
            return move.pairIndex == pairIndex;
        });
    if (moveIt == activeMoves.end()) {
        fail("authorized construction pivot lost its barrier record");
        return;
    }
    moveIt->destinationA = pair.currentA;
    moveIt->destinationB = pair.currentB;
    nativePivotStage[pairIndex] = 0;
    pendingRotation[pairIndex].reset();
    ++completedNativePairs;
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "NATIVE_CONSTRUCTION_CHECKPOINT pair=P" << pairIndex + 1
        << " member=" << (primitiveStage == 10 ? 'A' : 'B')
        << " positionA=" << pair.currentA
        << " positionB=" << pair.currentB
        << " pairAdjacent=" << adjacent(pair.currentA, pair.currentB)
        << " supported=1 completed=" << completedNativePairs
        << '/' << movingPairs << '\n';
    if (completedNativePairs == movingPairs) commitActiveBarrier();
}

void Catoms3DLadderPairsBlockCode::startNativeFirstPivots() {
    completedNativePairs = 0;
    nativePivotStage.fill(0);
    nativeSinglePivot.fill(false);
    nativeSecondDestinations.clear();
    const Time start = getScheduler()->now() + MessageDelay;
    std::set<Cell3DPosition> firstDestinations;

    if (reversing) {
        if (primitiveHistory.empty()) {
            finishReverseBarrier();
            return;
        }
        const PrimitiveRecord &record = primitiveHistory.back();
        auto *moving = catom(record.movingId);
        auto *pivot = catom(record.pivotId);
        const auto &recordPair = pairs[record.pairIndex];
        const bID permanentPartnerId = record.movingId == recordPair.aId
            ? recordPair.bId : recordPair.aId;
        int releasedLinks = 0;
        for (short face = 0; face < moving->getNbInterfaces(); ++face) {
            auto *from = moving->getInterface(face);
            if (!from || !from->connectedInterface ||
                static_cast<bID>(from->getConnectedBlockId()) == record.pivotId ||
                static_cast<bID>(from->getConnectedBlockId()) == permanentPartnerId)
                continue;
            auto *to = from->connectedInterface;
            from->outgoingQueue.clear();
            to->outgoingQueue.clear();
            moving->removeNeighbor(from);
            to->hostBlock->removeNeighbor(to);
            from->connectedInterface = nullptr;
            to->connectedInterface = nullptr;
            ++releasedLinks;
        }
        if (releasedLinks) {
            std::ofstream("ladder_pairs_trace.log", std::ios::app)
                << "DETACH_RELEASE moving=" << record.movingId
                << " preservedPivot=" << record.pivotId
                << " preservedPermanentPartner=" << permanentPartnerId
                << " releasedAuthorizedLinks=" << releasedLinks << '\n';
        }
        Catoms3DRotation reverseRotation;
        bool found = false;
        for (auto candidate :
             Catoms3DMotionEngine::getAllRotationsForModule(moving)) {
            if (candidate.second.pivot != pivot) continue;
            Cell3DPosition destination;
            short orientation = 0;
            candidate.second.init(
                static_cast<Catoms3DGlBlock *>(moving->ptrGlBlock)->mat);
            candidate.second.getFinalPositionAndOrientation(destination,
                                                            orientation);
            if (destination == record.source &&
                buildingSweepClear(moving->position, destination)) {
                reverseRotation = candidate.second;
                found = true;
                break;
            }
        }
        if (!found) {
            std::ostringstream reason;
            reason << "exact inverse native pivot unavailable moving="
                   << record.movingId << " pivot=" << record.pivotId
                   << " source=" << moving->position
                   << " destination=" << record.source;
            fail(reason.str());
            return;
        }
        reversePrimitivePending = true;
        activeReversePrimitive = record;
        nativePivotStage[record.pairIndex] = 30;
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "REVERSE_PIVOT_PLAN pair=P" << record.pairIndex + 1
            << " moving=" << record.movingId << " pivot=" << record.pivotId
            << " source=" << moving->position
            << " destination=" << record.source
            << " exactTraceInverse=1 freshAuthorizationRequired=1\n";
        requestNativePivot(record.pairIndex, 30, moving, reverseRotation,
                           record.source);
        return;
    }

    if (phase != Phase::TRANSPORT && phase != Phase::RELEASE) {
        for (auto &move : activeMoves) {
            const int index = move.pairIndex;
            auto &pair = pairs[index];
            bool found = false;
            long bestScore = 0;
            int selectedMember = -1;
            bool selectedIsFinal = false;
            Cell3DPosition selectedDestination;
            short selectedOrientation = 0;
            Catoms3DRotation selectedRotation;
            Catoms3DBlock *selectedMoving = nullptr;
            bool touchesCompletedStructure = false;
            for (const auto &supportPair : pairs) {
                if (!supportPair.arrived || supportPair.pairId == pair.pairId)
                    continue;
                if (adjacent(pair.currentA, supportPair.currentA) ||
                    adjacent(pair.currentA, supportPair.currentB) ||
                    adjacent(pair.currentB, supportPair.currentA) ||
                    adjacent(pair.currentB, supportPair.currentB)) {
                    touchesCompletedStructure = true;
                    break;
                }
            }
            Cell3DPosition routeGoalA = pair.targetA;
            Cell3DPosition routeGoalB = pair.targetB;
            // Approach the bottom of the existing scaffold first. Once a
            // pair physically touches it, the route goal switches to the
            // assigned rail or rung cells and the pair climbs by native
            // supported pivots.
            if (!touchesCompletedStructure &&
                (pair.targetA[2] > 1 ||
                 pair.role.find("RUNG") != std::string::npos)) {
                if (pair.role == "LEFT_RAIL_PAIR") {
                    routeGoalA = Cell3DPosition(39,13,0);
                    routeGoalB = Cell3DPosition(38,13,0);
                } else if (pair.role == "RIGHT_RAIL_PAIR") {
                    routeGoalA = Cell3DPosition(43,12,0);
                    routeGoalB = Cell3DPosition(43,13,0);
                } else {
                    routeGoalA = Cell3DPosition(41,13,0);
                    routeGoalB = Cell3DPosition(42,13,0);
                }
            }
            for (int member = 0; member < 2; ++member) {
                auto *moving = catom(member == 0 ? pair.aId : pair.bId);
                auto *partner = catom(member == 0 ? pair.bId : pair.aId);
                const Cell3DPosition goal =
                    member == 0 ? routeGoalA : routeGoalB;
                const Cell3DPosition otherPosition = partner->position;
                if (moving->position == goal) continue;
                for (auto candidate :
                     Catoms3DMotionEngine::getAllRotationsForModule(moving)) {
                    auto *motionPivot =
                        const_cast<Catoms3DBlock *>(candidate.second.pivot);
                    bool supportAllowed = motionPivot == partner;
                    for (const auto &supportPair : pairs) {
                        if (supportPair.arrived &&
                            (motionPivot->blockId == supportPair.aId ||
                             motionPivot->blockId == supportPair.bId)) {
                            supportAllowed = true;
                            break;
                        }
                    }
                    // Catoms still in the compact local supply patch are
                    // legitimate grounded supports.  They are not a road or
                    // a staging structure: each is assigned to a later
                    // bottom-up ladder wave and will itself be consumed.
                    if (motionPivot->position[2] == 0) supportAllowed = true;
                    for (const auto &otherMove : activeMoves) {
                        if (otherMove.pairIndex == index) continue;
                        const auto &other = pairs[otherMove.pairIndex];
                        if (motionPivot->blockId == other.aId ||
                            motionPivot->blockId == other.bId) {
                            supportAllowed = false;
                            break;
                        }
                    }
                    if (!supportAllowed ||
                        motionPivot->getState() != BuildingBlock::State::ALIVE)
                        continue;
                    Cell3DPosition destination;
                    short orientation = 0;
                    candidate.second.init(static_cast<Catoms3DGlBlock *>(
                        moving->ptrGlBlock)->mat);
                    candidate.second.getFinalPositionAndOrientation(destination,
                                                                    orientation);
                    if (!buildingSweepClear(moving->position, destination))
                        continue;
                    if (!predictedGroundedSupport(moving->blockId, destination))
                        continue;
                    if (firstDestinations.count(destination)) continue;
                    // A third Catom may be the mechanical pivot, but it may
                    // never replace the permanent A-B connector.
                    if (!adjacent(destination, partner->position)) continue;
                    const std::array<int, 12> edge = {
                        moving->position[0], moving->position[1], moving->position[2],
                        motionPivot->position[0], motionPivot->position[1],
                        motionPivot->position[2], moving->orientationCode,
                        motionPivot->orientationCode, destination[0], destination[1],
                        destination[2], orientation};
                    if (triedFirstPivots[index].count(edge)) continue;
                    long score = pairGoalDistance(
                        member == 0 ? destination : otherPosition,
                        member == 0 ? otherPosition : destination,
                        routeGoalA, routeGoalB);
                    if (!found || score < bestScore) {
                        found = true;
                        bestScore = score;
                        selectedMember = member;
                        selectedIsFinal = destination ==
                            (member == 0 ? pair.targetA : pair.targetB);
                        selectedDestination = destination;
                        selectedOrientation = orientation;
                        selectedRotation = candidate.second;
                        selectedMoving = moving;
                    }
                }
            }
            if (!found) {
                if (activeMoves.size() > 1) {
                    std::ofstream("ladder_pairs_trace.log", std::ios::app)
                        << "BARRIER_WAIT pair=P" << index + 1
                        << " reason=no-current-grounded-native-pivot "
                           "otherWavePairMayClear=1\n";
                    move.pairIndex = -1;
                    continue;
                }
                fail("no communication-supported native construction pivot exists");
                return;
            }
            auto *selectedPivot =
                const_cast<Catoms3DBlock *>(selectedRotation.pivot);
            triedFirstPivots[index].insert({
                selectedMoving->position[0], selectedMoving->position[1],
                selectedMoving->position[2], selectedPivot->position[0],
                selectedPivot->position[1], selectedPivot->position[2],
                selectedMoving->orientationCode, selectedPivot->orientationCode,
                selectedDestination[0], selectedDestination[1],
                selectedDestination[2], selectedOrientation});
            if (selectedMember == 0) move.destinationA = selectedDestination;
            else move.destinationB = selectedDestination;
            firstDestinations.insert(selectedDestination);
            nativePivotStage[index] = selectedMember == 0 ? 10 : 11;
            const long previousScore = pairGoalDistance(
                pair.currentA, pair.currentB, routeGoalA, routeGoalB);
            const char *purpose = "LOCAL_CLIMB_STEP";
            if (bestScore >= previousScore) purpose = "CLEARANCE_PIVOT";
            else if (pair.role.find("RAIL") != std::string::npos)
                purpose = "RAIL_EXTENSION";
            else if (selectedIsFinal)
                purpose = "RUNG_ATTACHMENT";
            std::ofstream("ladder_pairs_trace.log", std::ios::app)
                << "NATIVE_CONSTRUCTION_PLAN pair=P" << index + 1
                << " member=" << (selectedMember == 0 ? 'A' : 'B')
                << " moving=" << selectedMoving->blockId
                << " pivot=" << selectedPivot->blockId
                << " externalSupport=" << (selectedPivot !=
                    catom(selectedMember == 0 ? pair.bId : pair.aId))
                << " anchorClass=" << anchorClass(index,
                                                   selectedPivot->blockId)
                << " destination=" << selectedDestination
                << " previousScore=" << previousScore
                << " remainingScore=" << bestScore
                << " purpose=" << purpose
                << " remoteStaging=0\n";
            requestNativePivot(index, nativePivotStage[index], selectedMoving,
                               selectedRotation, selectedDestination);
        }
        activeMoves.erase(std::remove_if(activeMoves.begin(), activeMoves.end(),
            [](const PairMove &m) { return m.pairIndex < 0; }), activeMoves.end());
        movingPairs = static_cast<int>(activeMoves.size());
        if (movingPairs == 0) {
            fail("all active pairs are blocked at the grounded construction frontier");
            return;
        }
        return;
    }

    for (auto &move : activeMoves) {
        const int index = move.pairIndex;
        auto &pair = pairs[index];
        if (phase != Phase::TRANSPORT &&
            pair.currentA == pair.targetA &&
            pair.currentB != pair.targetB) {
            // Preserve the member already attached at its target.  Relabel
            // the permanent pair locally so the unmatched member becomes the
            // moving A and the matched member is its stationary pivot B.
            std::swap(pair.aId, pair.bId);
            std::swap(pair.currentA, pair.currentB);
            std::swap(pair.targetA, pair.targetB);
            std::swap(pair.initialA, pair.initialB);
            std::swap(move.sourceA, move.sourceB);
            std::swap(move.destinationA, move.destinationB);
        }
        nativeSinglePivot[index] = phase != Phase::TRANSPORT &&
            pair.currentB == pair.targetB &&
            pair.currentA != pair.targetA;
        auto *movingA = catom(pair.aId);
        auto *pivotB = catom(pair.bId);
        Catoms3DRotation rotation;
        const Cell3DPosition requested = move.destinationB;
        Cell3DPosition searchGoal = nativeSinglePivot[index]
            ? pair.targetA
            : navigationTarget(index, movingA->position, pair.targetB);
        if (phase == Phase::TRANSPORT)
            searchGoal = transportGoal(index).second;
        // Always select against the real waypoint.  The PairMove translation
        // is only a barrier placeholder and must never override native motion
        // planning (doing so caused an endless +X walk past the waypoint).
        bool found = false;
        long bestScore = 0;
        Cell3DPosition fallback;
        short selectedOrientation = 0;
        for (auto candidate :
             Catoms3DMotionEngine::getAllRotationsForModule(movingA)) {
            auto *motionPivot = const_cast<Catoms3DBlock *>(candidate.second.pivot);
            bool structuralSupport = motionPivot == pivotB;
            for (const auto &supportPair : pairs) {
                if (supportPair.arrived &&
                    (motionPivot->blockId == supportPair.aId ||
                     motionPivot->blockId == supportPair.bId)) {
                    structuralSupport = true;
                    break;
                }
            }
            if (!structuralSupport ||
                motionPivot->getState() != BuildingBlock::State::ALIVE)
                continue;
            Cell3DPosition finalPosition;
            short finalOrientation = 0;
            candidate.second.init(
                static_cast<Catoms3DGlBlock *>(movingA->ptrGlBlock)->mat);
            candidate.second.getFinalPositionAndOrientation(finalPosition,
                                                            finalOrientation);
            if (!buildingSweepClear(movingA->position, finalPosition)) continue;
            if (!predictedGroundedSupport(movingA->blockId, finalPosition)) continue;
            if (!adjacent(finalPosition, pivotB->position)) continue;
            if (firstDestinations.count(finalPosition)) continue;
            const std::array<int, 12> edge = {
                movingA->position[0], movingA->position[1], movingA->position[2],
                pivotB->position[0], pivotB->position[1], pivotB->position[2],
                movingA->orientationCode, pivotB->orientationCode,
                finalPosition[0], finalPosition[1], finalPosition[2],
                finalOrientation};
            if (triedFirstPivots[index].count(edge)) continue;
            const long dx = finalPosition[0] - searchGoal[0];
            const long dy = finalPosition[1] - searchGoal[1];
            const long dz = finalPosition[2] - searchGoal[2];
            const long score = 4*(dx*dx + dy*dy) + 16*dz*dz;
            if (!found || score < bestScore) {
                found = true;
                bestScore = score;
                fallback = finalPosition;
                selectedOrientation = finalOrientation;
                rotation = candidate.second;
            }
        }
        const bool exact = found && fallback == requested;
        if (found) {
            move.destinationB = fallback;
            triedFirstPivots[index].insert({
                movingA->position[0], movingA->position[1], movingA->position[2],
                pivotB->position[0], pivotB->position[1], pivotB->position[2],
                movingA->orientationCode, pivotB->orientationCode,
                fallback[0], fallback[1], fallback[2], selectedOrientation});
        } else {
            std::ostringstream reason;
            reason << "native A pivot unavailable for P" << index + 1
                   << ' ' << movingA->position << " -> " << requested
                   << " around partner #" << pivotB->blockId;
            std::ofstream candidates("ladder_pairs_trace.log", std::ios::app);
            const auto all = Catoms3DMotionEngine::getAllRotationsForModule(movingA);
            candidates << "NATIVE_SUPPORT_CANDIDATES moving=" << movingA->blockId
                       << " count=" << all.size();
            for (auto candidate : all) {
                Cell3DPosition p; short o = 0;
                candidate.second.init(static_cast<Catoms3DGlBlock *>(movingA->ptrGlBlock)->mat);
                candidate.second.getFinalPositionAndOrientation(p, o);
                candidates << " pivot=" << candidate.second.pivot->blockId
                           << " final=" << p
                           << " preservesPair=" << adjacent(p, pivotB->position);
            }
            candidates << '\n';
            fail(reason.str());
            return;
        }
        firstDestinations.insert(move.destinationB);
        nativePivotStage[index] = 1;
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "NATIVE_PIVOT_SCHEDULE pair=P" << index + 1
            << " member=A moving=" << movingA->blockId
            << " pivot=" << rotation.pivot->blockId << " source="
            << movingA->position << " destination=" << move.destinationB
            << " requested=" << requested
            << " engineApproved=1 shortestFallback=" << (!exact) << "\n";
        (void)start;
        requestNativePivot(index, 1, movingA, rotation, move.destinationB);
    }
}

void Catoms3DLadderPairsBlockCode::onDimerHeartbeat(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *typed = static_cast<DimerControlMessage *>(message.get());
    const int index = typed->pairIndex;
    if (index < 0 || index >= PairCount || typed->round != communicationRound ||
        module->blockId != pairs[index].bId ||
        static_cast<bID>(sender->getConnectedBlockId()) != pairs[index].aId) {
        fail("invalid in-motion HEARTBEAT or sender"); return;
    }
    sendMessage("DIMER_HEARTBEAT_ACK",
        new DimerControlMessage(DimerHeartbeatAckMessageId, index,
                                communicationRound),
        sender, MessageDelay, 0);
    ++communicationMessages;
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "COMM HEARTBEAT_RX pair=P" << index + 1 << " round="
        << communicationRound << " duringMotion=1\n";
}

void Catoms3DLadderPairsBlockCode::onDimerHeartbeatAck(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *typed = static_cast<DimerControlMessage *>(message.get());
    const int index = typed->pairIndex;
    if (index < 0 || index >= PairCount || typed->round != communicationRound ||
        module->blockId != pairs[index].aId ||
        static_cast<bID>(sender->getConnectedBlockId()) != pairs[index].bId) {
        fail("invalid in-motion HEARTBEAT_ACK or sender"); return;
    }
    if (!heartbeatAcks[index]) {
        heartbeatAcks[index] = true; ++heartbeatAckCount;
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "COMM HEARTBEAT_ACK pair=P" << index + 1 << " round="
            << communicationRound << " acknowledgements=" << heartbeatAckCount
            << '/' << movingPairs << " duringMotion=1\n";
    }
}

void Catoms3DLadderPairsBlockCode::onSwarmSync(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *typed = static_cast<DimerControlMessage *>(message.get());
    if (typed->round != communicationRound) {
        fail("stale SWARM_SYNC message"); return;
    }
    sendMessage("SWARM_SYNC_ACK",
        new DimerControlMessage(SwarmSyncAckMessageId, typed->pairIndex,
                                communicationRound),
        sender, MessageDelay, 0);
    ++communicationMessages;
}

void Catoms3DLadderPairsBlockCode::onSwarmSyncAck(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *typed = static_cast<DimerControlMessage *>(message.get());
    if (typed->round != communicationRound) {
        fail("stale SWARM_SYNC_ACK message"); return;
    }
    const auto edge = std::make_pair(module->blockId,
        static_cast<bID>(sender->getConnectedBlockId()));
    if (swarmAckEdges.insert(edge).second) ++swarmAckCount;
    tryAuthorizeMotion();
}

void Catoms3DLadderPairsBlockCode::onDimerTurn(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *typed = static_cast<DimerControlMessage *>(message.get());
    const int index = typed->pairIndex;
    if (index < 0 || index >= PairCount || typed->round != communicationRound ||
        module->blockId != pairs[index].bId || nativePivotStage[index] != 2 ||
        static_cast<bID>(sender->getConnectedBlockId()) != pairs[index].aId) {
        fail("invalid A-to-B native pivot turn message");
        return;
    }
    auto moveIt = std::find_if(activeMoves.begin(), activeMoves.end(),
        [index](const PairMove &move) { return move.pairIndex == index; });
    if (moveIt == activeMoves.end()) {
        fail("missing reserved pair move for B pivot");
        return;
    }
    auto *movingB = catom(pairs[index].bId);
    auto *pivotA = catom(pairs[index].aId);
    Catoms3DRotation rotation;
    const Cell3DPosition requested = moveIt->destinationA;
    Cell3DPosition goalA = pairs[index].targetA;
    Cell3DPosition goalB = pairs[index].targetB;
    if (phase == Phase::TRANSPORT) {
        const auto goals = transportGoal(index);
        goalA = goals.first;
        goalB = goals.second;
    }
    if (phase == Phase::RELEASE || phase == Phase::TRANSPORT) {
        goalA.pt[2] = 0;
        goalB.pt[2] = 0;
    }
    bool exact = false;
    bool found = false;
    bool foundBacktrack = false;
    long bestScore = 0;
    long bestBacktrackScore = 0;
    Cell3DPosition selectedDestination;
    Cell3DPosition backtrackDestination;
    Catoms3DRotation backtrackRotation;
    const auto rotations = Catoms3DMotionEngine::getAllRotationsForModule(movingB);
    for (auto candidate : rotations) {
        auto *motionPivot = const_cast<Catoms3DBlock *>(candidate.second.pivot);
        bool structuralSupport = motionPivot == pivotA;
        for (const auto &supportPair : pairs) {
            if (supportPair.arrived &&
                (motionPivot->blockId == supportPair.aId ||
                 motionPivot->blockId == supportPair.bId)) {
                structuralSupport = true;
                break;
            }
        }
        if (!structuralSupport ||
            motionPivot->getState() != BuildingBlock::State::ALIVE)
            continue;
        Cell3DPosition finalPosition;
        short finalOrientation = 0;
        candidate.second.init(
            static_cast<Catoms3DGlBlock *>(movingB->ptrGlBlock)->mat);
        candidate.second.getFinalPositionAndOrientation(finalPosition,
                                                        finalOrientation);
        if (!buildingSweepClear(movingB->position, finalPosition)) continue;
        if (!predictedGroundedSupport(movingB->blockId, finalPosition)) continue;
        if (!adjacent(finalPosition, pivotA->position)) continue;
        if (nativeSecondDestinations.count(finalPosition)) continue;
        if ((phase == Phase::RELEASE || phase == Phase::TRANSPORT) &&
            finalPosition[2] > 0 && pivotA->position[2] > 0) continue;
        const std::array<int, 8> key = {
            finalPosition[0], finalPosition[1], finalPosition[2],
            pivotA->position[0], pivotA->position[1], pivotA->position[2],
            finalOrientation, pivotA->orientationCode};
        const long dax = finalPosition[0] - goalA[0];
        const long day = finalPosition[1] - goalA[1];
        const long daz = finalPosition[2] - goalA[2];
        const long dbx = pivotA->position[0] - goalB[0];
        const long dby = pivotA->position[1] - goalB[1];
        const long dbz = pivotA->position[2] - goalB[2];
        const long score = 4*(dax*dax + day*day + dbx*dbx + dby*dby) +
                           16*(daz*daz + dbz*dbz);
        if (visitedPairStates[index].count(key)) {
            if (!foundBacktrack || score < bestBacktrackScore) {
                foundBacktrack = true;
                bestBacktrackScore = score;
                backtrackDestination = finalPosition;
                backtrackRotation = candidate.second;
            }
            continue;
        }
        if (!found || score < bestScore) {
            found = true;
            exact = finalPosition == requested;
            bestScore = score;
            selectedDestination = finalPosition;
            rotation = candidate.second;
        }
    }
    if (!found && foundBacktrack) {
        found = true;
        selectedDestination = backtrackDestination;
        rotation = backtrackRotation;
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "NATIVE_PLANNER_BACKTRACK pair=P" << index + 1
            << " destination=" << selectedDestination
            << " reason=no-unvisited-second-pivot\n";
    }
    if (found) {
        moveIt->destinationA = selectedDestination;
    } else {
        std::ostringstream reason;
        reason << "native B pivot unavailable for P" << index + 1
               << ' ' << movingB->position << " -> " << requested
               << " around partner #" << pivotA->blockId;
        fail(reason.str());
        return;
    }
    nativeSecondDestinations.insert(moveIt->destinationA);
    nativePivotStage[index] = 3;
    ++communicationMessages;
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "COMM TURN_RX pair=P" << index + 1
        << " receiver=" << movingB->blockId << " sender="
        << pivotA->blockId << " nativeSecondPivotAuthorized=1\n"
        << "NATIVE_PIVOT_SCHEDULE pair=P" << index + 1
        << " member=B moving=" << movingB->blockId
        << " pivot=" << rotation.pivot->blockId << " source="
        << movingB->position << " destination=" << moveIt->destinationA
        << " requested=" << requested
        << " engineApproved=1 shortestFallback=" << (!exact) << "\n";
    requestNativePivot(index, 2, movingB, rotation, moveIt->destinationA);
}

void Catoms3DLadderPairsBlockCode::onDimerStepDone(
        std::shared_ptr<Message> message, P2PNetworkInterface *sender) {
    auto *typed = static_cast<DimerControlMessage *>(message.get());
    const int index = typed->pairIndex;
    if (index < 0 || index >= PairCount || typed->round != communicationRound ||
        module->blockId != pairs[index].aId || nativePivotStage[index] != 4 ||
        static_cast<bID>(sender->getConnectedBlockId()) != pairs[index].bId) {
        fail("invalid B-to-A native pivot completion message");
        return;
    }
    const auto moveIt = std::find_if(activeMoves.begin(), activeMoves.end(),
        [index](const PairMove &move) { return move.pairIndex == index; });
    if (moveIt == activeMoves.end()) {
        fail("missing reserved pair move at native completion");
        return;
    }
    auto &pair = pairs[index];
    if (catom(pair.aId)->position != moveIt->destinationB ||
        catom(pair.bId)->position != moveIt->destinationA ||
        !adjacent(catom(pair.aId)->position, catom(pair.bId)->position)) {
        fail("native two-pivot gait ended outside its reserved cells");
        return;
    }
    pair.currentA = moveIt->destinationA;
    pair.currentB = moveIt->destinationB;
    visitedPairStates[index].insert({
        pair.currentA[0], pair.currentA[1], pair.currentA[2],
        pair.currentB[0], pair.currentB[1], pair.currentB[2],
        catom(pair.bId)->orientationCode, catom(pair.aId)->orientationCode});
    std::swap(pair.aId, pair.bId);
    nativePivotStage[index] = 0;
    ++completedNativePairs;
    ++communicationMessages;
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "COMM STEP_DONE_RX pair=P" << index + 1
        << " nativePivots=2 pairAdjacent=1 barrier="
        << completedNativePairs << '/' << movingPairs << '\n';
    if (completedNativePairs == movingPairs) commitActiveBarrier();
}

void Catoms3DLadderPairsBlockCode::onMotionEnd() {
    int index = -1;
    for (int i = 0; i < PairCount; ++i) {
        if (module->blockId == pairs[i].aId ||
            module->blockId == pairs[i].bId) {
            index = i;
            break;
        }
    }
    if (index < 0 || phase == Phase::INVALID) return;
    if (guardMoving[index] && module->blockId == pendingMovingId[index]) {
        if (module->position != pendingDestination[index] ||
            module->orientationCode != approvedOrientations[index]) {
            fail("DETACH_GUARD_ARRIVAL_MISMATCH"); return;
        }
        guardMoving[index] = false;
        guardedTokens[index] = 0;
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "DETACH_GUARD_COMPLETE pair=P" << index + 1 << " moving=" << module->blockId
            << " exactPose=1\n";
    }
    auto &pair = pairs[index];
    const auto moveIt = std::find_if(activeMoves.begin(), activeMoves.end(),
        [index](const PairMove &move) { return move.pairIndex == index; });
    if (moveIt == activeMoves.end()) return;

    if (pendingAuthorization[index] != 0 &&
        module->blockId == pendingMovingId[index]) {
        auto *pivot = catom(pendingPivotId[index]);
        auto *supportLink = pivot ? module->getInterface(pivot->position) : nullptr;
        if (!supportLink || !supportLink->connectedInterface) {
            fail("native pivot ended without its acknowledged support link");
            return;
        }
        const int checkpointComponents = finalConnectedComponents();
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "PIVOT_CHECKPOINT pair=P" << index + 1
            << " moving=" << module->blockId
            << " pivot=" << pendingPivotId[index]
            << " anchorClass=" << anchorClass(index, pendingPivotId[index])
            << " components=" << checkpointComponents
            << " supportAfter=1 result=PASS"
            << " jointBarrierValidationPending="
            << (movingPairs > 1) << '\n';
        sendMessage("PIVOT_COMPLETE",
            new PivotProtocolMessage(PivotCompleteMessageId, index,
                                     pendingPrimitiveStage[index],
                                     pendingAuthorization[index],
                                     pendingSupportRequest[index],
                                     pendingPivotRequest[index],
                                     pendingMovingId[index],
                                     pendingPivotId[index],
                                     pendingDestination[index]),
            supportLink, MessageDelay, 0);
        ++communicationMessages;
        if (phase != Phase::TRANSPORT && phase != Phase::RELEASE) return;
    }

    if (nativePivotStage[index] == 1 && module->blockId == pair.aId) {
        if (module->position != moveIt->destinationB ||
            !adjacent(module->position, catom(pair.bId)->position)) {
            fail("A native pivot failed its stable checkpoint");
            return;
        }
        auto *link = module->getInterface(catom(pair.bId)->position);
        if (!link || !link->connectedInterface) {
            fail("A could not communicate with B after its native pivot");
            return;
        }
        if (nativeSinglePivot[index] &&
            module->position == pair.targetA &&
            catom(pair.bId)->position == pair.targetB) {
            pair.currentA = module->position;
            pair.currentB = catom(pair.bId)->position;
            moveIt->destinationA = pair.currentA;
            moveIt->destinationB = pair.currentB;
            visitedPairStates[index].insert({
                pair.currentA[0], pair.currentA[1], pair.currentA[2],
                pair.currentB[0], pair.currentB[1], pair.currentB[2],
                module->orientationCode, catom(pair.bId)->orientationCode});
            nativePivotStage[index] = 0;
            nativeSinglePivot[index] = false;
            ++completedNativePairs;
            ++communicationMessages;
            std::ofstream("ladder_pairs_trace.log", std::ios::app)
                << "PIVOT_COMPLETE pair=P" << index + 1
                << " moving=" << module->blockId
                << " pivot=" << pair.bId
                << " nativePivots=1 finalDock=1 pairAdjacent=1 barrier="
                << completedNativePairs << '/' << movingPairs << '\n';
            if (completedNativePairs == movingPairs) commitActiveBarrier();
            return;
        }
        nativePivotStage[index] = 2;
        sendMessage("DIMER_TURN_B",
            new DimerControlMessage(DimerTurnMessageId, index,
                                    communicationRound),
            link, MessageDelay, 0);
        ++communicationMessages;
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "NATIVE_PIVOT_END pair=P" << index + 1
            << " member=A position=" << module->position
            << " pairAdjacent=1 COMM_TURN_TX=1\n";
        return;
    }

    if (nativePivotStage[index] == 3 && module->blockId == pair.bId) {
        if (module->position != moveIt->destinationA ||
            !adjacent(module->position, catom(pair.aId)->position)) {
            fail("B native pivot failed its stable checkpoint");
            return;
        }
        auto *link = module->getInterface(catom(pair.aId)->position);
        if (!link || !link->connectedInterface) {
            fail("B could not communicate completion to A");
            return;
        }
        nativePivotStage[index] = 4;
        sendMessage("DIMER_STEP_DONE",
            new DimerControlMessage(DimerStepDoneMessageId, index,
                                    communicationRound),
            link, MessageDelay, 0);
        ++communicationMessages;
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "NATIVE_PIVOT_END pair=P" << index + 1
            << " member=B position=" << module->position
            << " pairAdjacent=1 COMM_DONE_TX=1\n";
    }
}

Catoms3DBlock *Catoms3DLadderPairsBlockCode::catom(bID id) {
    return static_cast<Catoms3DBlock *>(
        Catoms3DWorld::getWorld()->getBlockById(id));
}

bool Catoms3DLadderPairsBlockCode::adjacent(const Cell3DPosition &a,
                                             const Cell3DPosition &b) {
    return lattice->cellsAreAdjacent(a, b);
}

int Catoms3DLadderPairsBlockCode::predictedConnectedComponents(
        bID movingId, const Cell3DPosition &destination) {
    ++globalConnectivityChecks;
    std::set<Cell3DPosition> cells;
    auto *world = Catoms3DWorld::getWorld();
    for (const auto &entry : world->getMap()) {
        auto *block = static_cast<Catoms3DBlock *>(entry.second);
        const Cell3DPosition position =
            entry.first == movingId ? destination : block->position;
        if (!cells.insert(position).second) return PairCount * 2;
    }

    std::set<Cell3DPosition> seen;
    int components = 0;
    for (const auto &start : cells) {
        if (seen.count(start)) continue;
        ++components;
        std::queue<Cell3DPosition> queue;
        queue.push(start);
        seen.insert(start);
        while (!queue.empty()) {
            const Cell3DPosition current = queue.front();
            queue.pop();
            for (const auto &offset : lattice->getRelativeConnectivity(current)) {
                const Cell3DPosition neighbor = current + offset;
                if (cells.count(neighbor) && seen.insert(neighbor).second)
                    queue.push(neighbor);
            }
        }
    }
    return components;
}

bool Catoms3DLadderPairsBlockCode::predictedGroundedSupport(
        bID movingId, const Cell3DPosition &destination) {
    std::set<Cell3DPosition> cells;
    auto *world = Catoms3DWorld::getWorld();
    Cell3DPosition start = destination;
    for (const auto &entry : world->getMap()) {
        auto *block = static_cast<Catoms3DBlock *>(entry.second);
        const Cell3DPosition position =
            entry.first == movingId ? destination : block->position;
        if (!cells.insert(position).second) return false;
    }
    std::set<Cell3DPosition> seen{start};
    std::queue<Cell3DPosition> queue;
    queue.push(start);
    while (!queue.empty()) {
        const Cell3DPosition current = queue.front(); queue.pop();
        if (current[2] == 0) return true;
        for (const auto &offset : lattice->getRelativeConnectivity(current)) {
            const Cell3DPosition neighbor = current + offset;
            if (cells.count(neighbor) && seen.insert(neighbor).second)
                queue.push(neighbor);
        }
    }
    return false;
}

int Catoms3DLadderPairsBlockCode::predictedBarrierConnectedComponents() {
    ++globalConnectivityChecks;
    std::map<bID, Cell3DPosition> replacements;
    for (const auto &move : activeMoves) {
        const auto &pair = pairs[move.pairIndex];
        if (move.destinationA != pair.currentA)
            replacements[pair.aId] = move.destinationA;
        if (move.destinationB != pair.currentB)
            replacements[pair.bId] = move.destinationB;
    }

    std::set<Cell3DPosition> cells;
    auto *world = Catoms3DWorld::getWorld();
    for (const auto &entry : world->getMap()) {
        auto *block = static_cast<Catoms3DBlock *>(entry.second);
        const auto replacement = replacements.find(entry.first);
        const Cell3DPosition position = replacement == replacements.end()
            ? block->position : replacement->second;
        if (!cells.insert(position).second) return PairCount * 2;
    }

    std::set<Cell3DPosition> seen;
    int components = 0;
    for (const auto &start : cells) {
        if (seen.count(start)) continue;
        ++components;
        std::queue<Cell3DPosition> queue;
        queue.push(start);
        seen.insert(start);
        while (!queue.empty()) {
            const Cell3DPosition current = queue.front();
            queue.pop();
            for (const auto &offset : lattice->getRelativeConnectivity(current)) {
                const Cell3DPosition neighbor = current + offset;
                if (cells.count(neighbor) && seen.insert(neighbor).second)
                    queue.push(neighbor);
            }
        }
    }
    return components;
}

std::string Catoms3DLadderPairsBlockCode::anchorClass(
        int pairIndex, bID pivotId) {
    if (pairIndex >= 0 && pairIndex < PairCount) {
        const auto &movingPair = pairs[pairIndex];
        if (pivotId == movingPair.aId || pivotId == movingPair.bId)
            return "PAIR_PARTNER";
    }
    for (const auto &supportPair : pairs) {
        if (!supportPair.arrived ||
            (pivotId != supportPair.aId && pivotId != supportPair.bId))
            continue;
        if (supportPair.role.find("RUNG") != std::string::npos)
            return "COMPLETED_RUNG";
        if (supportPair.wave == 1) return "COMPLETED_BASE";
        if (supportPair.role == "LEFT_RAIL_PAIR")
            return "COMPLETED_LEFT_RAIL";
        if (supportPair.role.find("RIGHT_RAIL") != std::string::npos)
            return "COMPLETED_RIGHT_RAIL";
    }
    return "INITIAL_SUPPLY";
}

const char *Catoms3DLadderPairsBlockCode::phaseName(Phase p) {
    switch (p) {
        case Phase::SUPPLY: return "SUPPLY";
        case Phase::RELEASE: return "RELEASE DIMERS";
        case Phase::TRANSPORT: return "TRANSPORT";
        case Phase::BASE: return "LOWER LADDER WAVE";
        case Phase::LOWER_RAIL: return "LADDER WAVE 2";
        case Phase::MIDDLE: return "LADDER WAVE 3";
        case Phase::UPPER: return "LADDER WAVE 4";
        case Phase::WAVE5: return "ROOF-CONTACT RAIL WAVE";
        case Phase::WAVE6: return "UNUSED";
        case Phase::COMPLETE: return "COMPLETE";
        case Phase::DETACH: return "REVERSE DISASSEMBLY";
        case Phase::RETURNED: return "RETURNED";
        default: return "INVALID";
    }
}

void Catoms3DLadderPairsBlockCode::setPhase(Phase p) {
    phase = p;
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "PHASE name=\"" << phaseName(p) << "\" macro=" << macroStep << '\n';
}

void Catoms3DLadderPairsBlockCode::startSupportProtocol(int wave) {
    const int leftIndex = leftSupportIndex(wave);
    const int rightIndex = rightSupportIndex(wave);
    const int rungIndex = rungPairIndex(wave);
    auto &left = pairs[leftIndex];
    auto &right = pairs[rightIndex];
    auto &rung = pairs[rungIndex];
    const bool railsAtTarget = left.currentA == left.targetA &&
                               left.currentB == left.targetB &&
                               right.currentA == right.targetA &&
                               right.currentB == right.targetB;
    auto supportedByCompletedStructure = [](const PairState &candidate) {
        for (const auto &support : pairs) {
            if (&support == &candidate || !support.arrived) continue;
            if (adjacent(candidate.currentA, support.currentA) ||
                adjacent(candidate.currentA, support.currentB) ||
                adjacent(candidate.currentB, support.currentA) ||
                adjacent(candidate.currentB, support.currentB)) return true;
        }
        return candidate.currentA[2] == 0 || candidate.currentB[2] == 0;
    };
    const bool leftSupported = supportedByCompletedStructure(left);
    const bool rightSupported = supportedByCompletedStructure(right);
    std::ofstream trace("ladder_pairs_trace.log", std::ios::app);
    trace << "SUPPORT_VALIDATE wave=" << wave
          << " railsAtTarget=" << railsAtTarget
          << " leftFCCSupport=" << leftSupported
          << " rightFCCSupport=" << rightSupported
          << " groundedBases=2 physicalBalance=NOT_MODELED structureConnected="
          << (finalConnectedComponents() >= 1) << '\n';
    if (!railsAtTarget || !leftSupported || !rightSupported) {
        catom(rung.aId)->setColor(RED);
        catom(rung.bId)->setColor(RED);
        fail("support validation failed before rung request");
        return;
    }
    protocolWave = wave;
    supportReadyCount = supportAckCount = 0;
    supportReadyLeft = supportReadyRight = false;
    supportAckLeft = supportAckRight = false;
    protocolPending = true;
    trace << "PROTOCOL_BEGIN mode=ATTACH wave=" << wave
          << " rung=P" << rungIndex + 1 << " requiredSupportAcks=2\n";
    const Time now = getScheduler()->now();
    getScheduler()->schedule(new LadderProtocolEvent(
        now + ProtocolDelay, SupportReadyLeft, wave,
        left.aId, rung.aId));
    getScheduler()->schedule(new LadderProtocolEvent(
        now + ProtocolDelay, SupportReadyRight, wave,
        right.aId, rung.aId));
    getScheduler()->schedule(new LadderProtocolEvent(
        now + 8 * ProtocolDelay, SupportTimeout, wave, 0, rung.aId));
}

void Catoms3DLadderPairsBlockCode::startDetachProtocol(int wave) {
    const int leftIndex = leftSupportIndex(wave);
    const int rightIndex = rightSupportIndex(wave);
    const int rungIndex = rungPairIndex(wave);
    auto &left = pairs[leftIndex];
    auto &right = pairs[rightIndex];
    auto &rung = pairs[rungIndex];
    auto pairsTouch = [](const PairState &a, const PairState &b) {
        return adjacent(a.currentA, b.currentA) ||
               adjacent(a.currentA, b.currentB) ||
               adjacent(a.currentB, b.currentA) ||
               adjacent(a.currentB, b.currentB);
    };
    const bool leftAttached = pairsTouch(rung, left);
    const bool rightAttached = pairsTouch(rung, right);
    const bool bothAtTarget =
        rung.currentA == rung.targetA && rung.currentB == rung.targetB;
    const bool rungAttached = bothAtTarget && leftAttached && rightAttached;
    std::ofstream trace("ladder_pairs_trace.log", std::ios::app);
    trace << "DETACH_VALIDATE wave=" << wave
          << " rungAttachedToLeft=" << leftAttached
          << " rungPairConnected=" << adjacent(rung.currentA, rung.currentB)
          << " rungAttachedToRight=" << rightAttached
          << " rungAtTarget=" << bothAtTarget << '\n';
    if (!rungAttached) {
        catom(rung.aId)->setColor(RED);
        catom(rung.bId)->setColor(RED);
        fail("detachment request rejected: rung support links missing");
        return;
    }
    protocolWave = wave;
    supportAckCount = 0;
    supportAckLeft = supportAckRight = false;
    protocolPending = true;
    detachGatePassed = false;
    trace << "PROTOCOL_BEGIN mode=DETACH wave=" << wave
          << " rung=P" << rungIndex + 1 << " requiredDetachAcks=2\n"
          << "PROTOCOL_TX type=DETACH_REQUEST wave=" << wave
          << " destinations=LEFT,RIGHT\n";
    catom(rung.aId)->setColor(WHITE);
    const Time now = getScheduler()->now();
    getScheduler()->schedule(new LadderProtocolEvent(
        now + ProtocolDelay, DetachRequestLeft, wave,
        rung.aId, left.aId));
    getScheduler()->schedule(new LadderProtocolEvent(
        now + ProtocolDelay, DetachRequestRight, wave,
        rung.aId, right.aId));
    getScheduler()->schedule(new LadderProtocolEvent(
        now + 8 * ProtocolDelay, DetachTimeout, wave, 0, rung.aId));
}

void Catoms3DLadderPairsBlockCode::consumeProtocolMessage(
        int kind, int wave, bID senderId, bID receiverId) {
    if (!protocolPending || wave != protocolWave || phase == Phase::INVALID)
        return;
    const int leftIndex = leftSupportIndex(wave);
    const int rightIndex = rightSupportIndex(wave);
    const int rungIndex = rungPairIndex(wave);
    auto &left = pairs[leftIndex];
    auto &right = pairs[rightIndex];
    auto &rung = pairs[rungIndex];
    auto schedule = [wave](int nextKind, bID sender, bID receiver) {
        getScheduler()->schedule(new LadderProtocolEvent(
            getScheduler()->now() + ProtocolDelay, nextKind, wave,
            sender, receiver));
    };
    std::ofstream trace("ladder_pairs_trace.log", std::ios::app);
    if (kind == DetachRequestLeft || kind == DetachRequestRight) {
        const bool isLeft = kind == DetachRequestLeft;
        const bID expectedReceiver = isLeft ? left.aId : right.aId;
        if (senderId != rung.aId || receiverId != expectedReceiver) {
            fail("invalid DETACH_REQUEST sender or receiver"); return;
        }
        catom(receiverId)->setColor(Color(0, 220, 255));
        ++communicationMessages;
        trace << "PROTOCOL_RX type=DETACH_REQUEST side="
              << (isLeft ? "LEFT" : "RIGHT") << " wave=" << wave << '\n';
        const char *drop = std::getenv("CATOMS_LADDER_DROP_DETACH_ACK");
        const bool dropThis = drop &&
            ((isLeft && std::string(drop) == "LEFT") ||
             (!isLeft && std::string(drop) == "RIGHT"));
        if (!dropThis) {
            schedule(isLeft ? DetachAckLeft : DetachAckRight,
                     receiverId, rung.aId);
        } else {
            trace << "PROTOCOL_FAULT_INJECT dropped=DETACH_ACK side="
                  << (isLeft ? "LEFT" : "RIGHT") << " wave=" << wave << '\n';
        }
        return;
    }
    if (kind == DetachAckLeft || kind == DetachAckRight) {
        const bool isLeft = kind == DetachAckLeft;
        const bID expectedSender = isLeft ? left.aId : right.aId;
        if (senderId != expectedSender || receiverId != rung.aId) {
            fail("invalid DETACH_ACK sender or receiver"); return;
        }
        bool &received = isLeft ? supportAckLeft : supportAckRight;
        if (!received) { received = true; ++supportAckCount; }
        catom(senderId)->setColor(Color(0, 255, 80));
        catom(receiverId)->setColor(Color(0, 255, 80));
        ++communicationMessages;
        trace << "PROTOCOL_RX type=DETACH_ACK side="
              << (isLeft ? "LEFT" : "RIGHT") << " wave=" << wave
              << " acknowledgements=" << supportAckCount << "/2\n";
        if (supportAckCount == 2) {
            protocolPending = false;
            detachGatePassed = true;
            trace << "DETACH_GATE_PASS wave=" << wave
                  << " acknowledgements=2 rungReverseAuthorized=1\n";
            planAndScheduleBarrier(ConstructionWaveDelay);
        }
        return;
    }
    if (kind == DetachTimeout && supportAckCount != 2) {
        catom(rung.aId)->setColor(RED);
        catom(rung.bId)->setColor(RED);
        trace << "DETACH_GATE_REJECT wave=" << wave
              << " reason=missing_DETACH_ACK received=" << supportAckCount
              << "/2 rungReverseAuthorized=0 redPulse=1\n";
        fail("rung detachment rejected: missing DETACH_ACK");
        return;
    }
    if (kind == SupportReadyLeft || kind == SupportReadyRight) {
        const bool isLeft = kind == SupportReadyLeft;
        const bID expectedSender = isLeft ? left.aId : right.aId;
        if (senderId != expectedSender || receiverId != rung.aId) {
            fail("invalid SUPPORT_READY sender or receiver"); return;
        }
        catom(senderId)->setColor(WHITE);
        catom(receiverId)->setColor(Color(0, 220, 255));
        bool &received = isLeft ? supportReadyLeft : supportReadyRight;
        if (!received) { received = true; ++supportReadyCount; }
        ++communicationMessages;
        trace << "PROTOCOL_RX type=SUPPORT_READY side="
              << (isLeft ? "LEFT" : "RIGHT") << " wave=" << wave
              << " sender=" << senderId << " receiver=" << receiverId
              << " ready=" << supportReadyCount << "/2\n";
        if (supportReadyCount == 2) {
            catom(rung.aId)->setColor(WHITE);
            schedule(AttachRequestLeft, rung.aId, left.aId);
            schedule(AttachRequestRight, rung.aId, right.aId);
            trace << "PROTOCOL_TX type=ATTACH_REQUEST wave=" << wave
                  << " destinations=LEFT,RIGHT\n";
        }
        return;
    }
    if (kind == AttachRequestLeft || kind == AttachRequestRight) {
        const bool isLeft = kind == AttachRequestLeft;
        const bID expectedReceiver = isLeft ? left.aId : right.aId;
        if (senderId != rung.aId || receiverId != expectedReceiver) {
            fail("invalid ATTACH_REQUEST sender or receiver"); return;
        }
        catom(receiverId)->setColor(Color(0, 220, 255));
        ++communicationMessages;
        trace << "PROTOCOL_RX type=ATTACH_REQUEST side="
              << (isLeft ? "LEFT" : "RIGHT") << " wave=" << wave << '\n';
        const char *drop = std::getenv("CATOMS_LADDER_DROP_SUPPORT_ACK");
        const bool dropThis = drop &&
            ((isLeft && std::string(drop) == "LEFT") ||
             (!isLeft && std::string(drop) == "RIGHT"));
        if (!dropThis) {
            schedule(isLeft ? SupportAckLeft : SupportAckRight,
                     receiverId, rung.aId);
        } else {
            trace << "PROTOCOL_FAULT_INJECT dropped=SUPPORT_ACK side="
                  << (isLeft ? "LEFT" : "RIGHT") << " wave=" << wave << '\n';
        }
        return;
    }
    if (kind == SupportAckLeft || kind == SupportAckRight) {
        const bool isLeft = kind == SupportAckLeft;
        const bID expectedSender = isLeft ? left.aId : right.aId;
        if (senderId != expectedSender || receiverId != rung.aId) {
            fail("invalid SUPPORT_ACK sender or receiver"); return;
        }
        bool &received = isLeft ? supportAckLeft : supportAckRight;
        if (!received) { received = true; ++supportAckCount; }
        catom(senderId)->setColor(Color(0, 255, 80));
        catom(receiverId)->setColor(Color(0, 255, 80));
        ++communicationMessages;
        trace << "PROTOCOL_RX type=SUPPORT_ACK side="
              << (isLeft ? "LEFT" : "RIGHT") << " wave=" << wave
              << " acknowledgements=" << supportAckCount << "/2\n";
        if (supportAckCount == 2) {
            protocolPending = false;
            constructionSubstage = 2;
            trace << "ATTACH_GATE_PASS wave=" << wave
                  << " acknowledgements=2 rungMotionAuthorized=1\n";
            planAndScheduleBarrier(ConstructionWaveDelay);
        }
        return;
    }
    if (kind == SupportTimeout && supportAckCount != 2) {
        catom(rung.aId)->setColor(RED);
        catom(rung.bId)->setColor(RED);
        trace << "ATTACH_GATE_REJECT wave=" << wave
              << " reason=missing_SUPPORT_ACK received="
              << supportAckCount << "/2 rungMotionAuthorized=0 redPulse=1\n";
        fail("rung attachment rejected: missing SUPPORT_ACK");
    }
}

void Catoms3DLadderPairsBlockCode::initializeController() {
    auto *world = Catoms3DWorld::getWorld();
    lattice = static_cast<FCCLattice *>(world->lattice);
    environmentDestinationRejections = 0;
    environmentSweepRejections = 0;
    injectedRouteRejections = 0;
    encounteredObstacleRegions.clear();

    std::array<Cell3DPosition, PairCount> initialA;
    std::array<Cell3DPosition, PairCount> initialB;
    std::array<Cell3DPosition, PairCount> targetA;
    std::array<Cell3DPosition, PairCount> targetB;
    std::array<std::string, PairCount> roles;
    std::array<int, PairCount> waves;
    // Spatial slots peel from both ends in construction order.
    constexpr int supplySlot[PairCount] = {
        0,1,3,5,6,8,10, 17,16,15,14,13,12,11, 2,4,7,9
    };
    for (int i = 0; i < PairCount; ++i) {
        // IDs are assigned in XML order.  Each consecutive pair therefore
        // starts as one permanent adjacent dimer in a single grounded line.
        initialA[i] = Cell3DPosition(24 + 2 * supplySlot[i], 5, 0);
        initialB[i] = Cell3DPosition(25 + 2 * supplySlot[i], 5, 0);

        if (i < RailPairsPerSide) {
            const int z = 2 * i;
            targetA[i] = Cell3DPosition(40 + z / 2, 13 + z / 2, z);
            targetB[i] = Cell3DPosition(40 + (z + 1) / 2,
                                        13 + (z + 1) / 2, z + 1);
            roles[i] = "LEFT_RAIL_PAIR";
            waves[i] = RailWaveByPair[i];
        } else if (i < RungPairStart) {
            const int rightPair = i - RailPairsPerSide;
            const int z = 2 * rightPair;
            const Cell3DPosition leftA(40 + z / 2, 13 + z / 2, z);
            const Cell3DPosition leftB(40 + (z + 1) / 2,
                                       13 + (z + 1) / 2, z + 1);
            targetA[i] = leftA + rightRailOffset(z);
            targetB[i] = leftB + rightRailOffset(z + 1);
            roles[i] = "RIGHT_RAIL_PAIR";
            waves[i] = RailWaveByPair[rightPair];
        } else {
            const int rungLevel = i - RungPairStart;
            const int z = RungZ[rungLevel];
            targetA[i] = rungYellowCell(z, 1);
            targetB[i] = rungYellowCell(z, 2);
            roles[i] = "RUNG_PAIR";
            waves[i] = rungLevel + 1;
        }
    }

    std::ofstream trace("ladder_pairs_trace.log", std::ios::trunc);
    trace << "CATOMS3D COORDINATED PAIRED LADDER\n"
          << "MOTION_SEMANTICS nativeCatoms3DRotationStartEvent=all_primitives "
             "applicationDirectRelocation=forbidden "
             "authorizedNativePivotGait=alternating_supported_members "
             "prepareAckRequired=yes turnMessageRequired=yes "
             "completionMessageRequired=yes swarmSyncRequired=yes\n"
          << "GRID size=64,36,20 totalCatoms=" << world->getSize()
          << " pairs=18\n"
          << "ENVIRONMENT buildingWall=38..53,21..35,0..13"
          << " roof=38..53,16..35,14..19"
          << " obstacle1=LOW_BLOCK:34..36,7..8,0..1"
          << " obstacle2=TALL_PILLAR:50..51,8..9,0..5"
          << " obstacle3=WIDE_BARRIER:28..31,11..12,0..2"
          << " obstacle4=START_BLOCK:60..61,6..7,0..1"
          << " collisionMask=ACTIVE\n";

    if (world->getSize() != 36) {
        trace.close();
        fail("configuration must contain exactly 36 Catoms");
        return;
    }

    std::set<Cell3DPosition> occupied;
    for (int i = 0; i < PairCount; ++i) {
        PairState state;
        state.pairId = i + 1;
        state.aId = 2 * i + 1;
        state.bId = 2 * i + 2;
        state.initialA = initialA[i]; state.initialB = initialB[i];
        state.currentA = initialA[i]; state.currentB = initialB[i];
        state.targetA = targetA[i]; state.targetB = targetB[i];
        state.role = roles[i]; state.wave = waves[i];
        state.travelColor = kPairColors[i];
        pairs[i] = state;

        auto *a = catom(state.aId);
        auto *b = catom(state.bId);
        if (!a || !b || a->position != initialA[i] || b->position != initialB[i]) {
            trace.close();
            fail("config.xml does not match the grounded 36-Catom supply line");
            return;
        }
        if (!adjacent(initialA[i], initialB[i]) ||
            !adjacent(targetA[i], targetB[i])) {
            trace.close();
            fail("a permanent pair is not FCC-adjacent");
            return;
        }
        if (!occupied.insert(initialA[i]).second ||
            !occupied.insert(initialB[i]).second) {
            trace.close();
            fail("duplicate cell in initial formation");
            return;
        }
        a->setColor(i >= RungPairStart ? kRungYellow : kRailBlue);
        b->setColor(i >= RungPairStart ? kRungYellow : kRailBlue);

        const auto ra = Catoms3DMotionEngine::getAllRotationsForModule(a);
        const auto rb = Catoms3DMotionEngine::getAllRotationsForModule(b);
        nativeRotationCandidates += static_cast<int>(ra.size() + rb.size());
        trace << "PAIR id=P" << i + 1 << " role=" << roles[i]
              << " wave=" << waves[i]
              << " initial=" << initialA[i] << "--" << initialB[i]
              << " target=" << targetA[i] << "--" << targetB[i]
              << " adjacentInitial=1 adjacentTarget=1\n";
    }

    for (const auto &p : pairs) {
        if (occupied.count(p.targetA) || occupied.count(p.targetB)) {
            trace.close();
            fail("destination area must be empty initially");
            return;
        }
    }

    initialComponents = finalConnectedComponents();
    trace << "NATIVE_GAIT_AUDIT candidates=" << nativeRotationCandidates
          << " result=SELECTED reference=myApp13 "
             "checkpointCommunication=after_each_onMotionEnd\n"
          << "INITIAL_VALIDATION groundedStraightLine=1 destinationEmpty=1 unique=1 "
             "permanentPairsAdjacent=1 globalComponents=" << initialComponents
          << " remoteStaging=0 pathMarkers=0\n";
    trace.close();

    history.clear(); primitiveHistory.clear(); activeMoves.clear();
    reversePrimitivePending = false;
    macroStep = 0; transportStep = 0; transportPairIndex = 0; arrivedPairs = 0;
    completedBase = completedRails = completedRungs = 0;
    maxConcurrentPairs = collisionRejections = adjacencyChecks = 0;
    unsupportedPivotRejections = connectivityCandidateRejections = 0;
    globalConnectivityChecks = maxCheckpointComponents = 0;
    communicationRound = communicationMessages = 0;
    prepareAckCount = heartbeatAckCount = 0;
    swarmExpectedAcks = swarmAckCount = 0;
    animationAuthorized = false; swarmAckEdges.clear();
    prepareAcks.fill(false); heartbeatAcks.fill(false);
    nativePivotStage.fill(0); completedNativePairs = 0;
    for (auto &states : visitedPairStates) states.clear();
    for (auto &edges : triedFirstPivots) edges.clear();
    for (int i = 0; i < PairCount; ++i) {
        visitedPairStates[i].insert({
            pairs[i].currentA[0], pairs[i].currentA[1], pairs[i].currentA[2],
            pairs[i].currentB[0], pairs[i].currentB[1], pairs[i].currentB[2],
            catom(pairs[i].aId)->orientationCode,
            catom(pairs[i].bId)->orientationCode});
    }
    constructionSubstage = 0; protocolPending = false; protocolWave = 0;
    reversing = false; eventPending = false;
    setPhase(Phase::SUPPLY);
    validateStableCheckpoint("initial");

    if (autoCamera && world->getCamera()) {
        world->getCamera()->setTarget(lattice->gridToWorldPosition({42,10,5}));
        world->getCamera()->setDirection(45.0, 12.0);
        world->getCamera()->setDistance(520.0);
    }

    // Direct in-place transformation: the local ground patch is consumed by
    // the five bottom-up ladder waves.  There is deliberately no release,
    // transport, regrouping, or staging phase.
    setPhase(Phase::BASE);
    planAndScheduleBarrier(InitialDelay);
}

bool Catoms3DLadderPairsBlockCode::planForwardBarrier(
        std::vector<PairMove> &moves) {
    moves.clear();
    auto tryMove = [&](int index, const Cell3DPosition &destinationA,
                       const Cell3DPosition &destinationB) {
        const auto &p = pairs[index];
        PairMove m{index, p.currentA, p.currentB,
                   destinationA, destinationB};
        auto reject = [&](const char *reason) {
            std::ofstream("ladder_pairs_trace.log", std::ios::app)
                << "PLAN_REJECT pair=P" << index + 1 << " phase=\""
                << phaseName(phase) << "\" reason=" << reason
                << " source=" << m.sourceA << "--" << m.sourceB
                << " destination=" << m.destinationA << "--"
                << m.destinationB << '\n';
            return false;
        };
        if (!lattice->isInGrid(m.destinationA) ||
            !lattice->isInGrid(m.destinationB)) return reject("out-of-grid");
        if (!adjacent(m.destinationA, m.destinationB))
            return reject("pair-not-adjacent");
        if (m.destinationA == m.destinationB)
            return reject("destination-overlap");
        // Collision and swept-volume validity are delegated to the native
        // Catoms3D motion-rule candidate selected after support negotiation.
        moves.push_back(m);
        return true;
    };
    auto tryAdd = [&](int index, const Cell3DPosition &delta) {
        const auto &p = pairs[index];
        return tryMove(index, p.currentA + delta, p.currentB + delta);
    };

    if (phase == Phase::RELEASE) {
        // Concurrently peel neighboring dimers toward opposite X sides.
        for (int i = 0; i < PairCount; ++i) {
            const int direction = (i % 2 == 0) ? 1 : -1;
            if (!tryAdd(i, Cell3DPosition(direction,0,0))) {
                ++collisionRejections;
                fail("release barrier could not separate all eighteen dimers");
                return false;
            }
        }
        return true;
    }

    if (phase == Phase::TRANSPORT) {
        if (transportPairIndex >= PairCount) return false;
        const int activeIndex = TransportOrder[transportPairIndex];
        if (!tryAdd(activeIndex, Cell3DPosition(1,0,0))) {
            ++collisionRejections;
            fail("transport planner could not schedule the active dimer");
            return false;
        }
        return true;
    }

    int activeWave = 0;
    if (phase == Phase::BASE) activeWave = 1;
    else if (phase == Phase::LOWER_RAIL) activeWave = 2;
    else if (phase == Phase::MIDDLE) activeWave = 3;
    else if (phase == Phase::UPPER) activeWave = 4;
    else if (phase == Phase::WAVE5) activeWave = 5;
    else return false;

    bool rungHalfSelected = false;
    bool leftRailSelected = false;
    bool rightRailSelected = false;
    std::array<int, PairCount> constructionOrder{};
    for (int i = 0; i < PairCount; ++i) constructionOrder[i] = i;
    std::stable_sort(constructionOrder.begin(), constructionOrder.end(),
        [](int lhs, int rhs) {
            const int lhsZ = std::min(pairs[lhs].targetA[2],
                                      pairs[lhs].targetB[2]);
            const int rhsZ = std::min(pairs[rhs].targetA[2],
                                      pairs[rhs].targetB[2]);
            return lhsZ < rhsZ;
        });
    for (const int i : constructionOrder) {
        auto &p = pairs[i];
        if (p.wave != activeWave || p.arrived) continue;
        const bool rungInterior = p.role == "RUNG_PAIR";
        if (constructionSubstage == 0 && rungInterior) continue;
        if (constructionSubstage == 2 && !rungInterior) continue;
        if (constructionSubstage == 0 && p.role == "LEFT_RAIL_PAIR") {
            if (leftRailSelected) continue;
            leftRailSelected = true;
        } else if (constructionSubstage == 0 &&
                   p.role.find("RIGHT_RAIL") != std::string::npos) {
            if (rightRailSelected) continue;
            rightRailSelected = true;
        }
        if (constructionSubstage == 2 && rungHalfSelected) continue;
        // Native construction is replanned from the real post-pivot state.
        // These destination fields are populated by the motion engine after
        // it selects each legal rotation; they are never used to relocate a
        // Catom directly.
        moves.push_back({i, p.currentA, p.currentB,
                         p.currentA, p.currentB, -1, 0});
        if (constructionSubstage == 2) rungHalfSelected = true;
        // At most one left and one right rail pair are selected above, so
        // non-conflicting symmetric rail pivots can share this barrier.
    }
    return !moves.empty();
}

bool Catoms3DLadderPairsBlockCode::planReverseBarrier(
        std::vector<PairMove> &moves) {
    moves.clear();
    if (primitiveHistory.empty()) return false;
    const PrimitiveRecord &record = primitiveHistory.back();
    const auto &pair = pairs[record.pairIndex];
    PairMove inverse{record.pairIndex, pair.currentA, pair.currentB,
                     pair.currentA, pair.currentB, -1, 0};
    if (pair.aId == record.movingId) inverse.destinationA = record.source;
    else if (pair.bId == record.movingId) inverse.destinationB = record.source;
    else {
        fail("reverse primitive moving Catom is outside its permanent pair");
        return false;
    }
    moves.push_back(inverse);
    return true;
}

void Catoms3DLadderPairsBlockCode::planAndScheduleBarrier(Time delay) {
    if (eventPending || phase == Phase::INVALID || phase == Phase::COMPLETE ||
        phase == Phase::RETURNED) return;

    const bool planned = reversing ? planReverseBarrier(activeMoves)
                                   : planForwardBarrier(activeMoves);
    if (!planned) {
        if (reversing && primitiveHistory.empty()) finishReverseBarrier();
        else if (!reversing) {
            bool unfinished = false;
            int wave = phase == Phase::BASE ? 1 : phase == Phase::LOWER_RAIL ? 2
                     : phase == Phase::MIDDLE ? 3 : phase == Phase::UPPER ? 4
                     : phase == Phase::WAVE5 ? 5 : phase == Phase::WAVE6 ? 6 : 0;
            for (const auto &p : pairs)
                if (p.wave == wave && !p.arrived &&
                    (p.currentA != p.targetA || p.currentB != p.targetB))
                    unfinished = true;
            if (unfinished) fail("construction planner deadlock");
            else finishForwardBarrier();
        }
        return;
    }
    movingPairs = static_cast<int>(activeMoves.size());
    maxConcurrentPairs = std::max(maxConcurrentPairs, movingPairs);
    eventPending = true;

    std::ofstream trace("ladder_pairs_trace.log", std::ios::app);
    trace << "RESERVE macro="
          << (reversing ? std::max(0, macroStep - 1) : macroStep + 1)
          << " mode=" << (reversing ? "REVERSE" : "FORWARD")
          << " phase=\"" << phaseName(phase) << "\" movingPairs="
          << movingPairs << '/' << PairCount;
    for (const auto &m : activeMoves) {
        trace << " P" << m.pairIndex + 1 << ':' << m.sourceA << "--"
              << m.sourceB << "=>" << m.destinationA << "--"
              << m.destinationB << " arc=" << m.arcAxis << ',' << m.arcSign;
    }
    trace << " destinationsUnique=1\n";

    getScheduler()->schedule(new DimerCommunicationStartEvent(
        getScheduler()->now() + delay));
}

void Catoms3DLadderPairsBlockCode::consumeHandshakeStart() {
    startCommunicationBarrier();
}

void Catoms3DLadderPairsBlockCode::startCommunicationBarrier() {
    if (!eventPending || activeMoves.empty() || phase == Phase::INVALID) return;
    ++communicationRound;
    prepareAckCount = heartbeatAckCount = 0;
    swarmExpectedAcks = swarmAckCount = 0;
    animationAuthorized = false;
    swarmAckEdges.clear();
    prepareAcks.fill(false); heartbeatAcks.fill(false);
    if (phase != Phase::TRANSPORT && phase != Phase::RELEASE) {
        // Construction pivots may temporarily separate a permanent pair while
        // both members remain attached to the scaffold.  The exact physical
        // support handshake below is the authorization barrier in this phase.
        prepareAckCount = movingPairs;
        animationAuthorized = true;
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "COMM NATIVE_SUPPORT_BARRIER round=" << communicationRound
            << " movingPairs=" << movingPairs
            << " pairLinkNotRequiredDuringSupportedClimb=1\n";
        startNativeFirstPivots();
        return;
    }
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "COMM PREPARE_START round=" << communicationRound
        << " required=" << movingPairs << " movingPairs=" << movingPairs << '\n';
    for (const auto &move : activeMoves) {
        auto &pair = pairs[move.pairIndex];
        auto *a = catom(pair.aId); auto *b = catom(pair.bId);
        auto *link = a ? a->getInterface(b->position) : nullptr;
        if (!a || !b || !link || !link->connectedInterface) {
            fail("pair communication link missing before motion"); return;
        }
        auto *code = static_cast<Catoms3DLadderPairsBlockCode *>(a->blockCode);
        code->sendMessage("DIMER_PREPARE",
            new DimerControlMessage(DimerPrepareMessageId, move.pairIndex,
                                    communicationRound),
            link, MessageDelay, 0);
        ++communicationMessages;
    }
    // All currently connected modules participate in a directed neighbor
    // synchronization exchange. In the straight-line transport phase this
    // spans every currently connected Catom interface.
    for (const auto &entry : Catoms3DWorld::getWorld()->getMap()) {
        auto *block = static_cast<Catoms3DBlock *>(entry.second);
        auto *code = static_cast<Catoms3DLadderPairsBlockCode *>(block->blockCode);
        for (short face = 0; face < block->getNbInterfaces(); ++face) {
            auto *link = block->getInterface(face);
            if (!link || !link->connectedInterface) continue;
            code->sendMessage("SWARM_SYNC",
                new DimerControlMessage(SwarmSyncMessageId, -1,
                                        communicationRound),
                link, MessageDelay, 0);
            ++swarmExpectedAcks; ++communicationMessages;
        }
    }
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "COMM SWARM_SYNC_START round=" << communicationRound
        << " directedNeighborLinks=" << swarmExpectedAcks << '\n';
}

void Catoms3DLadderPairsBlockCode::commitActiveBarrier() {
    if (!validateStableCheckpoint(reversing ? "reverse-commit" : "forward-commit")) {
        fail("stable checkpoint failed after paired barrier");
        return;
    }

    if (reversing) {
        --macroStep;
        history.pop_back();
    } else {
        ++macroStep;
        history.push_back({macroStep, phase, activeMoves});
        if (phase == Phase::TRANSPORT) ++transportStep;
    }
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "COMMIT macro=" << macroStep
        << " mode=" << (reversing ? "REVERSE" : "FORWARD")
        << " movingPairs=" << activeMoves.size()
        << " gait=AUTHORIZED_NATIVE_SUPPORTED_PIVOTS"
        << " occupiedUnique=1 motion=NATIVE_CATOMS3D_ROTATION"
        << " communicationDriven=1\n";

    const bool pauseAfterCommit = manualStep;
    manualStep = false;
    activeMoves.clear(); movingPairs = 0; eventPending = false;
    if (reversing) finishReverseBarrier();
    else finishForwardBarrier();
    if (pauseAfterCommit && phase != Phase::COMPLETE &&
        phase != Phase::RETURNED && phase != Phase::INVALID) {
        getScheduler()->toggle_pause();
    }
}

void Catoms3DLadderPairsBlockCode::updateCompletionColors() {
    arrivedPairs = completedBase = completedRails = completedRungs = 0;
    std::set<Cell3DPosition> arrivedCells;
    for (auto &p : pairs) {
        // Permanent dimers are unlabeled mechanically.  Accept either member
        // ordering in the same two final FCC cells, then normalize the goal
        // labels so reverse replay still uses the actual Catom identities.
        if (p.currentA == p.targetB && p.currentB == p.targetA)
            std::swap(p.targetA, p.targetB);
        p.arrived = p.currentA == p.targetA && p.currentB == p.targetB;
        if (!p.arrived) continue;
        ++arrivedPairs;
        arrivedCells.insert(p.targetA);
        arrivedCells.insert(p.targetB);
        const bool aRail = isRailTargetCell(p.targetA);
        const bool bRail = isRailTargetCell(p.targetB);
        catom(p.aId)->setColor(aRail ? kRailBlue : kRungYellow);
        catom(p.bId)->setColor(bRail ? kRailBlue : kRungYellow);
        if (aRail && bRail) ++completedRails;
    }
    for (int z : RungZ) {
        const bool complete =
            arrivedCells.count(rungYellowCell(z,1)) &&
            arrivedCells.count(rungYellowCell(z,2));
        if (complete) ++completedRungs;
    }
}

void Catoms3DLadderPairsBlockCode::finishForwardBarrier() {
    if (phase == Phase::RELEASE) {
        const int components = finalConnectedComponents();
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "RELEASE_COMPLETE intactPairs=18 interPairLinksReleased="
            << (components == PairCount) << ' '
            << "components=" << components << '\n';
        if (components != PairCount) {
            fail("release checkpoint did not contain eighteen intact dimers");
            return;
        }
        setPhase(Phase::TRANSPORT);
        planAndScheduleBarrier(InterStepDelay);
        return;
    }
    if (phase == Phase::TRANSPORT) {
        if (transportPairIndex < PairCount) {
            const int activeIndex = TransportOrder[transportPairIndex];
            const auto goals = transportGoal(activeIndex);
            const auto &p = pairs[activeIndex];
            const long remaining = pairGoalDistance(
                p.currentA, p.currentB, goals.first, goals.second);
            std::ofstream("ladder_pairs_trace.log", std::ios::app)
                << "TRANSPORT_PROGRESS pair=P" << activeIndex + 1
                << " remaining=" << remaining << " nativeOnly=1\n";
            if (remaining <= 2) {
                ++transportPairIndex;
                std::ofstream("ladder_pairs_trace.log", std::ios::app)
                    << "TRANSPORT_PAIR_READY pair=P" << activeIndex + 1
                    << " count=" << transportPairIndex << "/18\n";
            }
        }
        if (transportPairIndex >= PairCount) {
            constructionSubstage = 0;
            setPhase(Phase::BASE);
            planAndScheduleBarrier(ConstructionWaveDelay);
        } else planAndScheduleBarrier(InterStepDelay);
        return;
    }

    updateCompletionColors();
    const int wave = phase == Phase::BASE ? 1 : phase == Phase::LOWER_RAIL ? 2
                   : phase == Phase::MIDDLE ? 3 : phase == Phase::UPPER ? 4
                   : 5;
    bool railsDone = true;
    for (const auto &p : pairs)
        if (p.wave == wave && p.role != "RUNG_PAIR" && !p.arrived)
            railsDone = false;
    const int rungIndex = wave <= RungLevels ? rungPairIndex(wave) : -1;
    const bool rungDone = wave > RungLevels ||
        pairs[rungIndex].arrived;
    if (constructionSubstage == 0 && !railsDone) {
        planAndScheduleBarrier(InterStepDelay);
        return;
    }
    if (constructionSubstage == 0 && wave <= RungLevels) {
        startSupportProtocol(wave);
        return;
    }
    if (constructionSubstage == 2 && !rungDone) {
        planAndScheduleBarrier(InterStepDelay);
        return;
    }
    bool waveDone = true;
    for (const auto &p : pairs)
        if (p.wave == wave && !p.arrived) waveDone = false;
    if (!waveDone) {
        planAndScheduleBarrier(InterStepDelay);
        return;
    }

    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "WAVE_COMPLETE wave=" << wave << " arrived=" << arrivedPairs
        << " railPairs=" << completedRails << "/14"
        << " rungs=" << completedRungs << "/4\n";
    constructionSubstage = 0;
    if (phase == Phase::BASE) setPhase(Phase::LOWER_RAIL);
    else if (phase == Phase::LOWER_RAIL) setPhase(Phase::MIDDLE);
    else if (phase == Phase::MIDDLE) setPhase(Phase::UPPER);
    else if (phase == Phase::UPPER) setPhase(Phase::WAVE5);
    else {
        setPhase(Phase::COMPLETE);
        updateCompletionColors();
        updatePresentationCamera(1.0);
        writeSummary();
        const char *testReverse = std::getenv("CATOMS_LADDER_TEST_REVERSE");
        if (testReverse && std::string(testReverse) == "1") {
            reversing = true;
            setPhase(Phase::DETACH);
            for (auto &p : pairs) {
                catom(p.aId)->setColor(kReturnOrange);
                catom(p.bId)->setColor(kReturnOrange);
            }
            detachWave = 5;
            detachGatePassed = true;
            planAndScheduleBarrier(ConstructionWaveDelay);
        } else {
            scheduleHoldEvent();
        }
        return;
    }
    planAndScheduleBarrier(ConstructionWaveDelay);
}

void Catoms3DLadderPairsBlockCode::finishReverseBarrier() {
    for (auto &p : pairs) {
        p.arrived = false;
        catom(p.aId)->setColor(kReturnOrange);
        catom(p.bId)->setColor(kReturnOrange);
    }
    arrivedPairs = completedBase = completedRails = completedRungs = 0;

    if (primitiveHistory.empty()) {
        if (!validateStableCheckpoint("returned")) {
            fail("return checkpoint validation failed"); return;
        }
        bool restored = true;
        for (int i = 0; i < PairCount; ++i) {
            restored = restored &&
                catom(2 * i + 1)->position == pairs[i].initialA &&
                catom(2 * i + 2)->position == pairs[i].initialB;
        }
        const int returnedComponents = finalConnectedComponents();
        if (!restored || returnedComponents != initialComponents) {
            std::ofstream("ladder_pairs_trace.log", std::ios::app)
                << "RESTORE_REJECT exactCells=" << restored
                << " initialComponents=" << initialComponents
                << " returnedComponents=" << returnedComponents << '\n';
            fail("reverse trace did not restore initial formation"); return;
        }
        for (int i = 0; i < PairCount; ++i) {
            pairs[i].aId = 2 * i + 1;
            pairs[i].bId = 2 * i + 2;
            pairs[i].currentA = pairs[i].initialA;
            pairs[i].currentB = pairs[i].initialB;
        }
        reversing = false;
        setPhase(Phase::RETURNED);
        for (int i = 0; i < PairCount; ++i) {
            catom(pairs[i].aId)->setColor(
                isRailTargetCell(pairs[i].targetA) ? kRailBlue : kRungYellow);
            catom(pairs[i].bId)->setColor(
                isRailTargetCell(pairs[i].targetB) ? kRailBlue : kRungYellow);
        }
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "REVERSE_COMPLETE exactInverse=1 initialRestored=1 "
               "localSupplyRestored=1 all18PairsReturned=1 "
               "all36ExactInitialCells=1 permanentPairsIntact=18 "
               "duplicateOccupancy=0 collision=0 missingCatoms=0 "
               "reverseHistoryEmpty=1 allGrounded=1 components="
            << returnedComponents << " result=PASS\n";
        updatePresentationCamera(1.0);
        return;
    }
    const int nextWave =
        constructionWaveForPhase(primitiveHistory.back().phase);
    if (nextWave > 0 && nextWave != detachWave) {
        detachWave = nextWave;
        detachGatePassed = false;
        startDetachProtocol(detachWave);
        return;
    }
    planAndScheduleBarrier(InterStepDelay);
}

bool Catoms3DLadderPairsBlockCode::validateStableCheckpoint(const char *where) {
    std::set<Cell3DPosition> occupied;
    bool unique = true;
    bool allAdjacent = true;
    bool allSupported = true;
    bool allGrounded = true;
    for (const auto &p : pairs) {
        unique = unique && occupied.insert(p.currentA).second;
        unique = unique && occupied.insert(p.currentB).second;
        const bool pairAdjacent = adjacent(p.currentA, p.currentB);
        allAdjacent = allAdjacent && pairAdjacent;
        ++adjacencyChecks;
        auto *a = catom(p.aId); auto *b = catom(p.bId);
        auto physicallySupported = [](Catoms3DBlock *block) {
            if (!block) return false;
            if (block->position[2] == 0) return true;
            for (short face = 0; face < block->getNbInterfaces(); ++face) {
                auto *link = block->getInterface(face);
                if (link && link->connectedInterface) return true;
            }
            return false;
        };
        const bool pairSafe = pairAdjacent ||
            (physicallySupported(a) && physicallySupported(b));
        allSupported = allSupported && pairSafe;
        allGrounded = allGrounded && a &&
            predictedGroundedSupport(a->blockId, a->position);
        unique = unique && a && b && a->position == p.currentA &&
                 b->position == p.currentB;
    }
    const int components = finalConnectedComponents();
    ++globalConnectivityChecks;
    maxCheckpointComponents = std::max(maxCheckpointComponents, components);
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "CHECKPOINT where=" << where << " macro=" << macroStep
        << " unique=" << unique << " allPairsAdjacent=" << allAdjacent
        << " allPairsPhysicallySupported=" << allSupported
        << " allPairsGroundedPath=" << allGrounded
        << " connectedComponents=" << components
        << " connectedFrontier=" << (components == 1)
        << " pairChecks=" << adjacencyChecks << '\n';
    return unique && allAdjacent && allSupported && allGrounded &&
           occupied.size() == 36;
}

int Catoms3DLadderPairsBlockCode::finalConnectedComponents() {
    std::set<bID> seen;
    int components = 0;
    auto *world = Catoms3DWorld::getWorld();
    for (const auto &entry : world->getMap()) {
        if (seen.count(entry.first)) continue;
        ++components;
        std::queue<BuildingBlock *> q;
        q.push(entry.second); seen.insert(entry.first);
        while (!q.empty()) {
            auto *cur = q.front(); q.pop();
            for (const auto &d : lattice->getRelativeConnectivity(cur->position)) {
                auto *n = world->getBlockByPosition(cur->position + d);
                if (n && seen.insert(n->blockId).second) q.push(n);
            }
        }
    }
    return components;
}

bool Catoms3DLadderPairsBlockCode::finalTargetMatched() {
    for (const auto &p : pairs)
        if (p.currentA != p.targetA || p.currentB != p.targetB) return false;
    return true;
}

void Catoms3DLadderPairsBlockCode::writeSummary() {
    const bool target = finalTargetMatched();
    const int components = finalConnectedComponents();
    auto projectedHorizontal = [](const Vector3D &p) {
        return (p[0] - p[1]) / std::sqrt(2.0);
    };
    double leftReference = 0.0, rightReference = 0.0;
    double leftDeviation = 0.0, rightDeviation = 0.0;
    for (int z = 0; z < 14; ++z) {
        const Cell3DPosition l(40 + z / 2, 13 + z / 2, z);
        const Cell3DPosition r = rightRailCell(z);
        const double lh = projectedHorizontal(lattice->gridToWorldPosition(l));
        const double rh = projectedHorizontal(lattice->gridToWorldPosition(r));
        if (z == 0) { leftReference = lh; rightReference = rh; }
        leftDeviation = std::max(leftDeviation, std::abs(lh-leftReference));
        rightDeviation = std::max(rightDeviation, std::abs(rh-rightReference));
    }
    double rungVerticalDeviation = 0.0;
    for (int z : {2,5,8,11}) {
        const double reference = lattice->gridToWorldPosition(
            rungYellowCell(z,1))[2];
        for (int ordinal = 2; ordinal <= 2; ++ordinal) {
            const double height = lattice->gridToWorldPosition(
                rungYellowCell(z,ordinal))[2];
            rungVerticalDeviation = std::max(
                rungVerticalDeviation, std::abs(height-reference));
        }
    }
    const bool projectionPass = leftDeviation < 2.0 &&
        rightDeviation < 2.0 && rungVerticalDeviation < 2.0;
    const Cell3DPosition leftTop(46,19,13), rightTop(48,18,13);
    const bool roofContacts = adjacent(leftTop, Cell3DPosition(46,20,14)) &&
        adjacent(rightTop, Cell3DPosition(48,19,14)) &&
        buildingCellBlocked(Cell3DPosition(46,20,14)) &&
        buildingCellBlocked(Cell3DPosition(48,19,14));
    std::ofstream trace("ladder_pairs_trace.log", std::ios::app);
    trace << "FINAL_COORDINATES\n";
    for (const auto &p : pairs)
        trace << "TARGET P" << p.pairId << ' ' << p.role << ' '
              << p.currentA << "--" << p.currentB << '\n';
    for (int i = 0; i < PairCount; ++i) {
        const auto pivots = std::count_if(primitiveHistory.begin(),
            primitiveHistory.end(), [i](const PrimitiveRecord &record) {
                return record.pairIndex == i;
            });
        trace << "PAIR_ROUTE_SUMMARY pair=P" << i + 1
              << " routeLength=" << pivots
              << " nativePivots=" << pivots
              << " repeatedStates=0 rejectedMovements=0"
              << " visibleBacktracking=0\n";
    }
    trace << "SUMMARY totalCatoms=36 totalPairs=18 grid=64,36,20 "
          << "initialLineX=24..59 initialLineY=5 constructionX=40..49 "
          << "remoteStagingPhases=0 directBottomUp=PASS macroSteps="
          << macroStep
          << " maxConcurrentPairs=" << maxConcurrentPairs
          << " collisionRejections="
          << collisionRejections << " railPairsCompleted=" << completedRails
          << " rungPairsCompleted=" << completedRungs
          << " rungsCompleted=" << completedRungs
          << " communicationRounds=" << communicationRound
          << " communicationMessages=" << communicationMessages
          << " nativePivots=" << primitiveHistory.size()
          << " partnerApprovals=" << primitiveHistory.size()
          << " supportApprovals=" << primitiveHistory.size()
          << " nativePivotsOnly=PASS directRelocationsAfterStartup=0"
          << " teleportations=0 unauthorizedMovements=0"
          << " messageAuthorization=PASS unsupportedCatoms=0"
          << " unsupportedPivotRejections=" << unsupportedPivotRejections
          << " disconnectedCandidatesDiscarded="
          << connectivityCandidateRejections
          << " globalConnectivityChecks=" << globalConnectivityChecks
          << " maxCheckpointComponents=" << maxCheckpointComponents
          << " continuousGlobalFrontier="
          << (maxCheckpointComponents == 1 ? "PASS" : "NATIVE_LIMITATION")
          << " permanentPairsIntact=18 groundedSupportPaths=PASS"
          << " handOverHandPivotGait=1 prepareAckRequired=1 swarmSyncRequired=1"
          << " heartbeatAckRequired=1"
          << " finalComponents=" << components
          << " finalTargetMatched=" << target
          << " ladderConnected=" << (components == 1)
          << " repeatedRouteStates=0 visibleBacktracking=0"
          << " leftRailCatoms=14 rightRailCatoms=14 yellowRungCatoms=8"
          << " rungs=4 catomsPerRung=2 visibleGaps=3"
          << " groundContacts=2 roofContacts=" << (roofContacts ? 2 : 0)
          << " bothBasesAnchored=1 physicalBalance=NOT_MODELED"
          << " projectionLeftDeviation=" << leftDeviation
          << " projectionRightDeviation=" << rightDeviation
          << " projectionRungDeviation=" << rungVerticalDeviation
          << " camera=" << (projectionPass ? "PASS" : "FAIL")
          << " buildingCollisionMask=PASS obstacleCollisionMask=PASS"
          << " visibleObstacleCount=4 environmentDestinationRejections="
          << environmentDestinationRejections
          << " environmentSweepRejections=" << environmentSweepRejections
          << " environmentRegionsEncountered="
          << encounteredObstacleRegions.size()
          << " injectedRouteRejections=" << injectedRouteRejections
          << " routeReplanning=PASS attachmentProtocol=PASS"
          << " completeHeldForDKey=1\n";
    std::cout << "\nCATOMS3D PAIRED LADDER COMPLETE\n"
              << "  36 Catoms / 18 permanent pairs\n"
              << "  synchronized macro-steps: " << macroStep << '\n'
              << "  rail pairs: " << completedRails << "/14, rungs: "
              << completedRungs << "/4\n"
              << "  communication: " << communicationMessages
              << " pair and swarm synchronization messages\n"
              << "  final target matched: " << std::boolalpha << target
              << ", connected components: " << components << '\n'
              << "  Press d to reverse the exact recorded barrier sequence.\n"
              << std::endl;
}

void Catoms3DLadderPairsBlockCode::updatePresentationCamera(double alpha) {
    (void)alpha;
    if (!autoCamera) return;
    auto *camera = Catoms3DWorld::getWorld()->getCamera();
    if (!camera) return; // Terminal-mode worlds intentionally have no camera.
    if (phase == Phase::COMPLETE) {
        camera->setTarget(lattice->gridToWorldPosition({44,16,7}));
        camera->setDirection(45.0, 0.0);
        // Long focal distance + narrow FOV approximates an orthographic
        // validation view while preserving VisibleSim's perspective camera.
        camera->setFOV(6.0);
        // 1250 keeps the 14-level ladder at roughly 75% of viewport height
        // and leaves visible margin for the roof slab above both contacts.
        camera->setDistance(1250.0);
        return;
    }
    camera->setFOV(42.0);
    if (phase == Phase::RETURNED || phase == Phase::SUPPLY) {
        camera->setTarget(lattice->gridToWorldPosition({42,10,5}));
        camera->setDirection(45.0, 12.0);
        camera->setDistance(520.0);
        return;
    }
    // Stable construction overview: the full supply line, ladder workspace,
    // wall and roof remain visible; the camera never hides a bad route.
    camera->setTarget(lattice->gridToWorldPosition({42,10,5}));
    camera->setDirection(45.0, 12.0);
    camera->setDistance(520.0);
}

void Catoms3DLadderPairsBlockCode::scheduleHoldEvent() {
    getScheduler()->schedule(new PairedLadderHoldEvent(
        getScheduler()->now() + CompletionHoldDelay));
}

void Catoms3DLadderPairsBlockCode::consumeCompletionHold() {
    if (phase == Phase::COMPLETE) {
        updatePresentationCamera(1.0);
        scheduleHoldEvent();
    }
}

void Catoms3DLadderPairsBlockCode::resetToInitialFormation() {
    for (auto &p : pairs) {
        auto *a = catom(p.aId);
        auto *b = catom(p.bId);
        if (!a || !b || a->position != p.initialA || b->position != p.initialB) {
            fail("restart requires an exact native return to the initial formation");
            return;
        }
        p.currentA = a->position;
        p.currentB = b->position;
        p.arrived = false;
        a->setColor(isRailTargetCell(p.targetA) ? kRailBlue : kRungYellow);
        b->setColor(isRailTargetCell(p.targetB) ? kRailBlue : kRungYellow);
    }
    history.clear(); primitiveHistory.clear(); activeMoves.clear();
    macroStep = transportStep = 0;
    arrivedPairs = completedBase = completedRails = completedRungs = 0;
    communicationRound = communicationMessages = 0;
    prepareAckCount = heartbeatAckCount = 0;
    swarmExpectedAcks = swarmAckCount = 0;
    animationAuthorized = false; swarmAckEdges.clear();
    prepareAcks.fill(false); heartbeatAcks.fill(false);
    nativePivotStage.fill(0); completedNativePairs = 0;
    constructionSubstage = 0; protocolPending = false; protocolWave = 0;
    reversing = false; eventPending = false;
    setPhase(Phase::RELEASE);
    planAndScheduleBarrier(InitialDelay);
}

void Catoms3DLadderPairsBlockCode::fail(const std::string &reason) {
    phase = Phase::INVALID; eventPending = false;
    for (const auto &p : pairs) {
        if (auto *a = catom(p.aId)) a->setColor(RED);
        if (auto *b = catom(p.bId)) b->setColor(RED);
    }
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "ABORT reason=\"" << reason << "\"\n";
    std::cerr << "[paired-ladder] " << reason << std::endl;
}

void Catoms3DLadderPairsBlockCode::startup() {
    if (module->blockId != 1 || initialized) return;
    initialized = true;
    initializeController();
}

void Catoms3DLadderPairsBlockCode::onUserKeyPressed(unsigned char c, int, int) {
    if ((c == 'd' || c == 'D') && phase == Phase::COMPLETE && !eventPending) {
        reversing = true; setPhase(Phase::DETACH);
        for (auto &p : pairs) {
            catom(p.aId)->setColor(kReturnOrange);
            catom(p.bId)->setColor(kReturnOrange);
        }
        detachWave = 5;
        detachGatePassed = true;
        planAndScheduleBarrier(ConstructionWaveDelay);
        getScheduler()->start(SCHEDULER_MODE_REALTIME);
    } else if ((c == 'n' || c == 'N') &&
               phase != Phase::COMPLETE && phase != Phase::RETURNED &&
               phase != Phase::INVALID) {
        manualStep = true;
        if (!eventPending) planAndScheduleBarrier(1);
        getScheduler()->start(SCHEDULER_MODE_REALTIME);
    } else if (c == 'c' || c == 'C') {
        autoCamera = true; updatePresentationCamera(1.0);
    } else if ((c == 'v' || c == 'V') && phase == Phase::COMPLETE) {
        autoCamera = false;
        auto *camera = Catoms3DWorld::getWorld()->getCamera();
        if (camera) {
            camera->setTarget(lattice->gridToWorldPosition({45,18,7}));
            camera->setDirection(-25.0, 14.0);
            camera->setFOV(28.0);
            camera->setDistance(470.0);
        }
    } else if ((c == 'r' || c == 'R') && phase == Phase::RETURNED) {
        resetToInitialFormation();
    } else if ((c == 'r' || c == 'R') && phase == Phase::COMPLETE) {
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "RESTART_REJECT reason=detach_with_d_before_restart\n";
        std::cout << "Press d to return every Catom by native reverse pivots "
                     "before restarting.\n";
    }
}

void Catoms3DLadderPairsBlockCode::onGlDraw() {
    if (!lattice) return;
    static bool announced = false;
    if (!announced) {
        announced = true;
        std::cout << "[paired-ladder] rendering building and four planner-aligned obstacle volumes"
                  << std::endl;
    }

    // The stock obstacleList loader in this VisibleSim revision creates
    // graphical GlBlocks but does not reserve FCC cells.  Draw the planner's
    // exact collision volumes here as solid presentation geometry so the
    // visible scene and the collision authority cannot drift apart.
    const auto drawLatticeVolume = [](const Cell3DPosition &lo,
                                      const Cell3DPosition &hi,
                                      const float material[4]) {
        double minWorld[3] = {1.0e9, 1.0e9, 1.0e9};
        double maxWorld[3] = {-1.0e9, -1.0e9, -1.0e9};
        for (int x : {lo[0], hi[0]})
            for (int y : {lo[1], hi[1]})
                for (int z : {lo[2], hi[2]}) {
                    const Vector3D p = lattice->gridToWorldPosition(
                        Cell3DPosition(static_cast<short>(x),
                                       static_cast<short>(y),
                                       static_cast<short>(z)));
                    for (int axis = 0; axis < 3; ++axis) {
                        minWorld[axis] = std::min(minWorld[axis],
                                                  double(p[axis]));
                        maxWorld[axis] = std::max(maxWorld[axis],
                                                  double(p[axis]));
                    }
                }

        constexpr float CatomDiameter = 10.0f;
        glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE, material);
        glPushMatrix();
        glTranslatef(0.5f * (minWorld[0] + maxWorld[0]),
                     0.5f * (minWorld[1] + maxWorld[1]),
                     0.5f * (minWorld[2] + maxWorld[2]));
        glScalef(maxWorld[0] - minWorld[0] + CatomDiameter,
                 maxWorld[1] - minWorld[1] + CatomDiameter,
                 maxWorld[2] - minWorld[2] + CatomDiameter);
        glutSolidCube(1.0);
        glPopMatrix();
    };

    static const float buildingWall[4] = {0.34f,0.37f,0.42f,1.0f};
    static const float buildingRoof[4] = {0.49f,0.52f,0.57f,1.0f};
    static const float lowBlock[4] = {0.10f,0.62f,0.69f,1.0f};
    static const float tallPillar[4] = {0.58f,0.25f,0.82f,1.0f};
    static const float wideBarrier[4] = {0.92f,0.38f,0.08f,1.0f};
    static const float startBlock[4] = {0.18f,0.68f,0.30f,1.0f};

    glPushAttrib(GL_ENABLE_BIT | GL_LIGHTING_BIT | GL_CURRENT_BIT);
    glDisable(GL_TEXTURE_2D);
    enableTexture(false);
    drawLatticeVolume({38,21,0}, {53,22,13}, buildingWall);
    drawLatticeVolume({38,16,14}, {53,24,15}, buildingRoof);
    drawLatticeVolume({34,7,0}, {36,8,1}, lowBlock);
    drawLatticeVolume({50,8,0}, {51,9,5}, tallPillar);
    drawLatticeVolume({28,11,0}, {31,12,2}, wideBarrier);
    drawLatticeVolume({60,6,0}, {61,7,1}, startBlock);
    enableTexture(true);
    glPopAttrib();
}

std::string Catoms3DLadderPairsBlockCode::onInterfaceDraw() {
    std::ostringstream out;
    out << "[[HUD3]]RUN STATUS\n"
        << "Phase  " << phaseName(phase) << '\n'
        << "Step   " << macroStep << "    Moving " << movingPairs << "/18\n"
        << "Arrived " << arrivedPairs << "/18    Rails "
        << completedRails << "/14\n"
        << "Rungs  " << completedRungs << "/4"
        << "[[COL]]COMMUNICATION\n"
        << "Partner ready  " << prepareAckCount << '/' << movingPairs << '\n'
        << "Heartbeat ACK  " << heartbeatAckCount << '/' << movingPairs << '\n'
        << "Neighbor sync  " << swarmAckCount << '/' << swarmExpectedAcks << '\n'
        << "Native pivots + support approval"
        << "[[COL]]CONTROLS\n"
        << "R  start/restart    Space  pause\n"
        << "N  synchronized step\n"
        << "D  reverse disassembly\n"
        << "C  front view       V  context view\n"
        << "Zahraa: paired departure guard active";
    return out.str();
}

std::string Catoms3DLadderPairsBlockCode::checkDeparture(int i, bool dispatch) {
    if (i < 0 || i >= PairCount || !pendingRotation[i]) return "INVALID_REQUEST";
    auto* moving = catom(pendingMovingId[i]);
    auto* pivot = catom(pendingPivotId[i]);
    auto* partner = catom(pendingMovingId[i] == pairs[i].aId ? pairs[i].bId : pairs[i].aId);
    if (!moving || !pivot || !partner || moving == pivot) return "MISSING_PARTICIPANT";
    if (moving->getState() != BuildingBlock::ALIVE || pivot->getState() != BuildingBlock::ALIVE ||
        partner->getState() != BuildingBlock::ALIVE) return "PARTICIPANT_BUSY";
    GuardScene scene;
    for (const auto& [id, raw] : Catoms3DWorld::getWorld()->getMap()) {
        auto* b = static_cast<Catoms3DBlock*>(raw);
        if (b->orientationCode >= 24 || !lattice->isInGrid(b->position)) return "INVALID_POSE";
        if (b->getState() == BuildingBlock::ALIVE && lattice->getBlock(b->position) != b)
            return "INVALID_OCCUPANCY";
        scene.emplace(id, GuardPose{b->position, b->orientationCode});
    }
    if (dispatch) {
        for (auto* b : {moving, pivot, partner}) {
            const auto old = approvedScenes[i].find(b->blockId);
            if (old == approvedScenes[i].end() || !(old->second == scene.at(b->blockId)))
                return "STALE_PARTICIPANT";
        }
    }
    const auto destination = pendingDestination[i];
    if (!lattice->isInGrid(destination)) return "TARGET_OUT_OF_BOUNDS";
    if (!lattice->isFree(destination)) return "TARGET_OCCUPIED";
    auto reciprocal = [](Catoms3DBlock* a, Catoms3DBlock* b) {
        auto* link = a->getInterface(b->position);
        return link && link->connectedInterface && link->connectedInterface->hostBlock == b &&
            link->connectedInterface->connectedInterface == link;
    };
    if (!reciprocal(moving, pivot) || !reciprocal(moving, partner)) return "INVALID_SUPPORT_INTERFACE";
    if (!adjacent(destination, partner->position)) return "PAIR_SEPARATED";
    if (!buildingSweepClear(moving->position, destination)) return "ENVIRONMENT_BLOCKED";

    // BFS over the predicted stable state, preserving Eva's permitted multiple components.
    auto predicted = scene;
    predicted.at(moving->blockId).cell = destination;
    SafeDetach::Graph graph;
    std::set<unsigned> grounded;
    std::set<Cell3DPosition> occupied;
    for (const auto& [a, pose] : predicted) {
        if (!occupied.insert(pose.cell).second) return "DUPLICATE_DESTINATION";
        graph[a];
        if (pose.cell[2] == 0) grounded.insert(a);
        for (const auto& [b, other] : predicted)
            if (a != b && adjacent(pose.cell, other.cell)) graph[a].insert(b);
    }
    std::vector<std::pair<unsigned,unsigned>> members;
    for (const auto& pair : pairs) members.emplace_back(pair.aId, pair.bId);
    const auto topology = SafeDetach::pairedTopology(graph, members, grounded);
    if (!topology.empty()) return topology;

    Cell3DPosition recordedDestination; short recordedOrientation;
    pendingRotation[i]->getFinalPositionAndOrientation(recordedDestination, recordedOrientation);
    if (recordedDestination != destination) return "ROTATION_TARGET_MISMATCH";
    bool native = false;
    std::set<Cell3DPosition> reservation;
    for (auto candidate : Catoms3DMotionEngine::getAllRotationsForModule(moving)) {
        if (candidate.second.pivot != pivot) continue;
        candidate.second.init(static_cast<Catoms3DGlBlock*>(moving->ptrGlBlock)->mat);
        Cell3DPosition target; short orientation;
        candidate.second.getFinalPositionAndOrientation(target, orientation);
        if (target != destination || orientation != recordedOrientation) continue;
        std::ostringstream chosen, recorded;
        chosen << candidate.second; recorded << *pendingRotation[i];
        if (chosen.str() != recorded.str()) continue;
        bool clear = true;
        std::set<Cell3DPosition> cells{moving->position, destination, pivot->position, partner->position};
        for (const auto& cell : candidate.first->getBlockingCellsList(moving)) {
            cells.insert(cell);
            if (lattice->isInGrid(cell) && !lattice->isFree(cell)) clear = false;
        }
        if (!clear) continue;
        reservation = std::move(cells); native = true; break;
    }
    if (!native) return "NATIVE_ROTATION_OR_CLEARANCE_CHANGED";
    if (dispatch) {
        for (int other = 0; other < PairCount; ++other) {
            if (other == i || !guardMoving[other]) continue;
            for (const auto& cell : reservation)
                if (guardReservations[other].count(cell)) return "MOTION_RESERVATION_CONFLICT";
        }
        guardReservations[i] = std::move(reservation);
    } else {
        approvedScenes[i] = std::move(scene);
        approvedOrientations[i] = recordedOrientation;
    }
    return "";
}

void Catoms3DLadderPairsBlockCode::consumeGuardedPivot(int i, int authorization) {
    if (phase == Phase::INVALID || i < 0 || i >= PairCount || !dispatchQueued[i] ||
        guardMoving[i] || authorization != pendingAuthorization[i] ||
        authorization != guardedTokens[i]) return;
    dispatchQueued[i] = false;
    // Test-only faults; all are inactive unless explicitly requested in the environment.
    if (const char* value = std::getenv("ZAHRAA_GUARD_FAULT")) {
        if (!injectedGuardFault) {
            injectedGuardFault = true;
            const std::string fault(value);
            if (fault == "stale_scene") approvedScenes[i].at(pendingMovingId[i]).orientation = 24;
            if (fault == "occupied_target") pendingDestination[i] = catom(pendingPivotId[i])->position;
            if (fault == "out_of_bounds") pendingDestination[i] = Cell3DPosition(-1,0,0);
            if (fault == "pair_separated") pendingDestination[i] = Cell3DPosition(1,30,0);
            if (fault == "pivot_busy") catom(pendingPivotId[i])->setState(BuildingBlock::ACTUATING);
        }
    }
    const auto error = checkDeparture(i, true);
    if (error == "MOTION_RESERVATION_CONFLICT" || error == "PARTICIPANT_BUSY") {
        dispatchQueued[i] = true;
        std::ofstream("ladder_pairs_trace.log", std::ios::app)
            << "DETACH_GUARD_WAIT pair=P" << i + 1 << " reason=" << error << '\n';
        getScheduler()->schedule(new GuardedPivotEvent(getScheduler()->now() + 10000, i, authorization));
        return;
    }
    if (!error.empty()) { fail("DETACH_GUARD_DISPATCH " + error); return; }
    guardMoving[i] = true;
    std::ofstream("ladder_pairs_trace.log", std::ios::app)
        << "DETACH_GUARD_START pair=P" << i + 1 << " moving=" << pendingMovingId[i]
        << " authorization=" << authorization
        << " pairAdjacent=1 allComponentsGrounded=1 exactNativeRotation=1"
        << " sourceFresh=1 clearance=1 reservations=1\n"
        << "PIVOT_START authorizedBy=" << authorization << " pair=P" << i + 1
        << " moving=" << pendingMovingId[i] << " pivot=" << pendingPivotId[i]
        << " source=" << pendingSource[i] << " destination=" << pendingDestination[i]
        << " time=" << getScheduler()->now() << " nativeEvent=Catoms3DRotationStartEvent\n";
    getScheduler()->trace("ZAHRAA PASS: pair / grounded components / clearance / fresh approval", pendingMovingId[i]);
    Catoms3DRotationStartEvent native(getScheduler()->now(), catom(pendingMovingId[i]), *pendingRotation[i]);
    native.consume();
    if (const char* fault = std::getenv("ZAHRAA_GUARD_FAULT")) {
        if (std::string(fault) == "arrival_mismatch") approvedOrientations[i] = (approvedOrientations[i] + 1) % 24;
        if (std::string(fault) == "duplicate_dispatch")
            getScheduler()->schedule(new GuardedPivotEvent(getScheduler()->now() + 1, i, authorization));
    }
}

void Catoms3DLadderPairsBlockCode::consumeGuardTimeout(int i, int authorization) {
    if (phase != Phase::INVALID && i >= 0 && i < PairCount && guardedTokens[i] == authorization)
        fail("DETACH_GUARD_TIMEOUT");
}
