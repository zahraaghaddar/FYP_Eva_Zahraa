#pragma once
#include <atomic>
#include <map>
#include <set>
#include <memory>
#include <mutex>
#include <vector>
#include <tuple>
#include "robots/catoms3D/catoms3DBlockCode.h"
#include "robots/catoms3D/catoms3DRotationEvents.h"
#include "fullLadderGeometry.h"

// Application controller. Environment ground truth is confined to SceneAdapter
// in the .cpp. No world singleton or remote-controller pointer is used here.
class AutonomousAssembly : public Catoms3D::Catoms3DBlockCode {
public:
    using Cell = Cell3DPosition;
    struct Site { Cell cell; bool operator<(const Site &o) const { return cell < o.cell; } };
    struct Snapshot {
        bID observer = 0;
        Time time = 0;
        Cell position;
        int orientation = 0;
        Color color;
        std::map<Cell, bool> measured; // present=false: measured empty scenery
        int obstacleRevision = -1;
        std::set<Cell> unsupportedFloor;
        std::vector<Site> sites;
        std::map<bID, Cell> neighbours;
    };
    struct Assignment {
        bID a=0,b=0;
        Cell ga,gb;
        std::string role;
        std::set<int> deps;
        bool yellowA=false,yellowB=false;
    };
    using PoseMap=std::map<bID,std::pair<Cell,int>>;
    struct Motion { bID moving=0,pivot=0; Cell source,dest; int tx=0,pair=-1; int destinationOrientation=-1, sourceOrientation=-1; std::vector<bID> sourceRemainder; std::shared_ptr<const Catoms3D::Catoms3DRotation> inverseRotation; std::shared_ptr<const PoseMap> postScene; bool replay=false; std::vector<Cell> clearanceCells; };
    explicit AutonomousAssembly(Catoms3D::Catoms3DBlock *host);
    static BaseSimulator::BlockCode *buildNewBlockCode(BaseSimulator::BuildingBlock *host);
    void parseUserElements(TiXmlDocument *document) override;
    void startup() override;
    void onMotionEnd() override;
    void onUserKeyPressed(unsigned char c,int,int) override;
    std::string onInterfaceDraw() override;
    void onGlDraw() override;
    void tick(int kind,int epoch);
    static int exitStatus();
private:
    Catoms3D::Catoms3DBlock *self;
    std::map<bID, Snapshot> reports;
    std::map<Cell,bool> known;
    std::set<Cell> knownGaps;
    std::set<Cell> sites, completedSites;
    std::map<bID,Cell> initial;
    std::map<bID,int> initialOrientations;
    std::map<bID,std::set<bID>> initialLinks;
    std::map<bID,Snapshot> stageInitial;
    std::set<bID> sourceSupply;
    std::map<bID,std::vector<bID>> sourceCohorts;
    size_t stageBase=0,reverseUntil=0;
    bool fullReturn=false, dispatchQueued=false;
    std::map<bID,std::pair<Cell,int>> approvedParticipants;
    std::vector<Assignment> assignments;
    std::optional<FullLadder::Geometry> ladderGeometry;
    std::vector<Motion> history;
    std::vector<Motion> nativeRoute;
    std::set<std::string> attemptedNativePlans;
    std::size_t installedHistorySize=0, recoveryHistorySize=0;
    std::set<int> installedPairs;
    int recoveryAttempts=0;
    int lastInstallationPivot=0;
    bool recovering=false;
    std::set<std::string> seenMessages, visited;
    std::set<bID> pendingDetach;
    std::set<int> completedTransactions;
    std::set<int> committedTransactions;
    std::set<int> confirmedTransactions;
    std::set<std::tuple<int,bID,int>> consentReplies;
    std::vector<std::pair<P2PNetworkInterface*,P2PNetworkInterface*>> releasedConnections;
    bool nativeStarted=false;
    Time verificationAfter=0;
    std::vector<Motion> offers;
    std::shared_ptr<Catoms3D::Catoms3DRotation> pendingRotation;
    Motion pending;
    bID partner=0;
    int sequence=0, epoch=0, transaction=0, activePair=-1, pivotCount=0;
    int offerRound=0;
    int routeGeneration=0, routeDistance=0;
    bID routeParent=0;
    std::map<int,std::shared_ptr<Message>> radioAwaitingAck;
    std::set<std::pair<bID,int>> radioDelivered;
    Time routeUpdated=0;
    bool routeMissionPacket(Message &,P2PNetworkInterface *);
    void advertiseRoute();
    bool partnerAck=false,supportAck=false,inFlight=false,reverse=false;
    int detachPending=0;
    std::string phase="OBSERVE",strategy="UNDECIDED",reason="collecting bounded reports";
    Cell activeSite;
    void sense(bool obstacleOnly=false);
    void mergeTerrain(const Snapshot &snapshot);
    struct ObstacleReading { int revision=-1; bool occupied=false; };
    std::map<Cell,ObstacleReading> obstacleTerrain;
    std::optional<Motion> heldForObstacle;
    Time obstacleObservationDeadline=0;
    bool holdForObstacle(const Motion &move);
    void advanceObstacle();
    void rerouteAroundObstacle(const Motion &cancelled);
    void receive(std::shared_ptr<Message>,P2PNetworkInterface*);
    void radio(int kind,bID target,const Motion &motion,int number=0);
    void select(bool previewOnly=false);
    void reassess();
    void verifyTravelerAccess();
    void completePurpose(const std::string &source);
    void verifyConstruction();
    void updateAssignmentColor();
    void nextAction();
    void setLadderCamera(bool context);
    std::recursive_mutex stateMutex;
    std::atomic<int> planningPair{-1};
    int captureStage=0,captureWait=0;
    bool capturedInitial=false,capturedBridge=false,capturedFarBank=false;
    bool planNativeRoute(int pair);
    bool searchNativeRoute(int pair,const Assignment &,const std::map<bID,Snapshot> &,
                           std::vector<Motion> &,bool groundedSweep,const std::vector<bID> *source=nullptr);
    void planCityCrossing();
    bool tryCityCrossingRow(int row,const std::vector<bID> &line);
    void advanceCityCrossing();
    std::vector<Motion> cityRoute;
    size_t cityNext=0, cityBridgeEnd=0, cityRecoveryStart=0;
    int cityNearBank=0,cityFarBank=0,cityPreferredRow=0,cityCrossingRow=0;
    int bridgeCameraFrames=0;
    Vector3D overviewTarget,overviewDirection;
    double overviewAngle=0;
    bool cityCrossed=false, cityBuildingReached=false;
    void collectOffer(int pair,int round);
    void grant(const Motion &move);
    void beginApproval(const Motion &move);
    void dispatchApproved(int transaction);
    void beginStage();
    void rebuildSupply();
    std::vector<bID> sourceMembers(const Motion &,const std::map<bID,Snapshot> &) const;
    bool sourceSafe(const Motion &) const;
    void prepareRotation();
    bool findRotation(const Motion &move);
    void physical(int kind,bID target);
    void blocked(const std::string &why);
    void schedule(int kind,Time delay,int generation=-1);
    bool pairComplete(int pair) const;
    bool modelSafe(const Motion &move) const;
    bool detachGraphSafe(const Motion &move) const;
    int routeScore(const Motion &move,int pair,std::map<Cell,std::map<Cell,int>> &floorDistances) const;
    bool sweepKnown(const Cell &source,const Cell &dest) const;
    bool nativeTerrainClear(Catoms3D::Catoms3DRotation rotation, const Cell &source, const Cell &dest) const;
    std::string jointKey(const Motion &motion,bool includeOrientation=true) const;
    std::map<std::string,int> positionVisits;
    void publishPlan();
    bool prepareLadderCheckpoint(const std::vector<FullLadder::Pair> &goals,const std::vector<std::string> &roles);
    void checkLadderTeam();
    void logAssignment(int index) const;
    int remainingRail=-1;
    bool motorDisabled=false;
    std::map<bID,bool> motorStatus;
    bID replacement=0;
};
