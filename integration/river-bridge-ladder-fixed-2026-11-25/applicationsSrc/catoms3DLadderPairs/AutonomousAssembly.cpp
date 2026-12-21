#include "AutonomousAssembly.h"
#include "sourceSafety.h"
#include "missionHistory.h"
#include "exactRotation.h"
#include "liveSafety.h"
#include "liveSafetyRender.h"
#include "robots/catoms3D/catoms3DMotionEngine.h"
#include "robots/catoms3D/catoms3DWorld.h"
#include "deps/TinyXML/tinyxml.h"
#include "gui/camera.h"
#include "gui/openglViewer.h"
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <fstream>
#include <queue>
#include <sstream>
#include <cmath>
#include <unistd.h>
#include <sys/wait.h>
#include <fcntl.h>
using namespace BaseSimulator;
using namespace Catoms3D;
namespace {
constexpr int WireId=23001, PhysicalId=23002;
enum Kind { REPORT=1, PLAN, QUERY, OFFER, GRANT, DONE, STATUS,
            PARTNER_REQUEST, PARTNER_ACK, SUPPORT_REQUEST, SUPPORT_ACK, COMPLETE_REQUEST, COMPLETE_ACK,
            DETACH_REQUEST, DETACH_ACK, FAILURE, ROUTE_BEACON, ROUTE_ACK, POSE_UPDATE, MOTOR_REPORT };
enum Tick { SENSE=1, DECIDE, CHOOSE, WATCHDOG, NEXT, EXTERNAL_COMPLETE, LISTEN_FOR_USER, REASSESS_TASK, EXTERNAL_RESTORE, VERIFY_CONSTRUCTION, TRAVELER_PROBE, ROUTE_ADVERTISE, ROUTE_RETRY, GUARDED_START, VERIFY_RETURN, SENSE_OBSTACLE, OBSTACLE_TICK, CHECK_MOTOR, CHECK_TEAM };
std::atomic<int> runOutcome{3}; // 0 verified outcome, 2 blocked, 3 unfinished
void updateOutcome(int status){
    if(status==2){runOutcome.store(2);return;}
    int previous=runOutcome.load();
    while(previous!=2&&!runOutcome.compare_exchange_weak(previous,status)){}
}
int sensorRange=3,radioRange=4;
int expectedSites=1,expectedModules=0;
bool requireFullLadder=false;
bool verifyTravelerRoute=false;
bool rootedRadio=false;
bool cityMission=false;
bool ladderRepair=false;
int faultModule=0;
// Presentation reads these events independently of the selected module.
std::atomic<unsigned> displayedFailure{0},displayedSpare{0};
std::atomic<bool> displayedRepairComplete{false},displayedRepairReturn{false};
constexpr Time RouteInterval=500000;
constexpr Time FullCollectionWindow=6000000;
const Color RailBlue(20,130,255),RungYellow(255,210,20),BridgeOrange(255,125,30);
std::string objective="ACCESS_DISCOVERED_SITES";
Time stepDelay=400000;
bID coordinator=1; // capability/input; not a role or target mapping
Cell3DPosition taskEntry;
bool explicitEntry=false;
// Presentation-only event sink. Controllers publish evidence; planning never
// reads this monitor and no additional robot messages are generated for it.
LiveSafety::Monitor liveSafety;
std::atomic<bool> liveSafetyVisible{true};
struct Box { Cell3DPosition lo,hi; };
enum class ObstacleResponse { Wait, Stop, Reroute };
struct MovingObstacleConfig {
    Cell3DPosition parked, blocking;
    int afterPivots=0, travelMs=1400, holdMs=2600;
    bool guided=false;
    ObstacleResponse response=ObstacleResponse::Wait;
    bool persistent() const { return response!=ObstacleResponse::Wait; }
};
enum class ObstaclePhase { Parked, Entering, ObserveBlocked, Holding, Retracting, ObserveClear, Finished, Detour };
struct ObstacleState {
    ObstaclePhase phase=ObstaclePhase::Parked;
    int frame=0, revision=0;
    // Pair midpoints from the new plan are for display only.
    std::vector<Vector3D> detour;
    bool returning=false, restored=false;

    bool travelling() const {
        return phase==ObstaclePhase::Entering||phase==ObstaclePhase::Retracting;
    }
    bool inRoute() const {
        return phase==ObstaclePhase::ObserveBlocked||phase==ObstaclePhase::Holding||phase==ObstaclePhase::Detour;
    }
};
constexpr int ObstacleFrames=20;
struct SceneAdapter {
    static std::vector<Box> solids;
    static std::vector<Box> gaps;
    static std::vector<AutonomousAssembly::Site> accessSites;
    static std::optional<MovingObstacleConfig> obstacle;
    static bool invalidObstacleConfig;
    static std::mutex obstacleMutex;
    static ObstacleState obstacleState;
    static std::atomic<bool> obstacleReleaseRequested;

    static bool guidedObstacle() {
        return obstacle&&obstacle->guided&&GlutContext::GUIisEnabled;
    }

    static ObstacleState readObstacle() {
        std::lock_guard<std::mutex> lock(obstacleMutex);
        return obstacleState;
    }
    static void writeObstacle(ObstacleState state) {
        std::lock_guard<std::mutex> lock(obstacleMutex);
        obstacleState=state;
    }
    static bool obstacleWaypoint(const Cell3DPosition &cell) {
        return obstacle&&(cell==obstacle->parked||cell==obstacle->blocking);
    }
    static bool obstacleSweepClear(const Cell3DPosition &from,const Cell3DPosition &to) {
        // The environment actor must not intersect stationary Catoms or scenery.
        // Its sweep is checked in world coordinates using the FCC sphere model.
        auto *world=Catoms3DWorld::getWorld();
        const auto &grid=*world->lattice;
        if(!grid.isInGrid(from)||!grid.isInGrid(to))return false;
        const auto start=grid.gridToWorldPosition(from);
        const auto segment=grid.gridToWorldPosition(to)-start;
        const double length=segment.norme2();
        const double diameter=grid.gridScale[0];
        const double minimum=diameter*diameter*(1.0-1e-5);
        const auto clear=[&](const Cell3DPosition &cell) {
            const auto offset=grid.gridToWorldPosition(cell)-start;
            const double fraction=length>0?std::clamp((offset*segment)/length,0.0,1.0):0.0;
            return (offset-fraction*segment).norme2()>=minimum;
        };
        for(const auto &entry:world->getMap())
            if(!clear(entry.second->position))return false;
        for(const auto &box:solids)
            for(int x=box.lo[0];x<=box.hi[0];++x)
                for(int y=box.lo[1];y<=box.hi[1];++y)
                    for(int z=box.lo[2];z<=box.hi[2];++z)
                        if(!clear(Cell3DPosition(x,y,z)))return false;
        return true;
    }
    static void drawObstacle(const Lattice &grid) {
        if(!obstacle||!grid.isInGrid(obstacle->parked)||!grid.isInGrid(obstacle->blocking))return;
        const auto state=readObstacle();
        const auto parked=grid.gridToWorldPosition(obstacle->parked);
        const auto blocking=grid.gridToWorldPosition(obstacle->blocking);
        const double radius=grid.gridScale[0]/2.0;
        double fraction=state.inRoute()?1.0:0.0;
        if(state.travelling()){
            fraction=double(state.frame)/ObstacleFrames;
            if(state.phase==ObstaclePhase::Retracting)fraction=1.0-fraction;
        }
        if(guidedObstacle())LiveSafetyRender::drawBarrierTrack(parked,blocking,radius,obstacle->persistent());
        if(!state.detour.empty()&&!state.restored)
            LiveSafetyRender::drawDetour(state.detour,radius,state.returning);
        LiveSafetyRender::drawObstacle(parked+fraction*(blocking-parked),radius,obstacle->persistent());
    }
    static std::pair<Vector3D,Vector3D> buildingBounds(const Box &box,const Lattice &grid) {
        auto lower=grid.gridToWorldPosition(box.lo);
        auto upper=grid.gridToWorldPosition(box.hi);
        const double radius=grid.gridScale[0]/2.0;
        lower.set(0,lower[0]-radius);
        lower.set(2,0.0);
        upper.set(0,upper[0]+radius);
        upper.set(1,upper[1]+radius);
        upper.set(2,(grid.gridToWorldPosition(box.hi+Cell3DPosition(0,0,1))[2]+upper[2])/2.0);
        return {lower,upper};
    }
    static bool solid(const Cell3DPosition &p) {
        for(const auto &b:solids)
            if(p[0]>=b.lo[0]&&p[0]<=b.hi[0]&&p[1]>=b.lo[1]&&p[1]<=b.hi[1]&&p[2]>=b.lo[2]&&p[2]<=b.hi[2]) return true;
        return false;
    }
    static AutonomousAssembly::Snapshot measure(Catoms3DBlock *self,Time time,bool obstacleOnly) {
        AutonomousAssembly::Snapshot s;
        s.observer=self->blockId;s.time=time;s.position=self->position;s.orientation=self->orientationCode;s.color=self->color;
        auto *lattice=Catoms3DWorld::getWorld()->lattice;
        const auto barrier=obstacle?readObstacle():ObstacleState{};
        if(obstacle)s.obstacleRevision=barrier.revision;
        const auto measureCell=[&](const Cell3DPosition &p) {
            // Observations of the two changing cells describe settled poses.
            // During travel the coordinator holds the next grant.
            const bool waypoint=obstacleWaypoint(p);
            if(waypoint&&barrier.travelling())return;
            const bool occupied=waypoint&&p==(barrier.inRoute()?obstacle->blocking:obstacle->parked);
            s.measured[p]=solid(p)||occupied;
        };
        if(obstacleOnly&&obstacle){
            for(const auto &p:{obstacle->parked,obstacle->blocking}){
                const auto d=p-self->position;
                if(lattice->isInGrid(p)&&std::max({std::abs(d[0]),std::abs(d[1]),std::abs(d[2])})<=sensorRange)
                    measureCell(p);
            }
        }
        if(!obstacleOnly)for(int x=-sensorRange;x<=sensorRange;++x)
            for(int y=-sensorRange;y<=sensorRange;++y)
                for(int z=-sensorRange;z<=sensorRange;++z) {
                    Cell3DPosition p=self->position+Cell3DPosition(x,y,z);
                    if(lattice->isInGrid(p)){
                        measureCell(p);
                        if(p[2]==0)for(const auto &gap:gaps)
                            if(p[0]>=gap.lo[0]&&p[0]<=gap.hi[0]&&p[1]>=gap.lo[1]&&p[1]<=gap.hi[1])s.unsupportedFloor.insert(p);
                    }
                }
        if(!obstacleOnly)for(const auto &site:accessSites) {
            auto d=site.cell-self->position;
            if(std::max({std::abs(d[0]),std::abs(d[1]),std::abs(d[2])})<=sensorRange)s.sites.push_back(site);
        }
        for(int f=0;f<12;++f) {
            auto *it=self->getInterface(f);
            if(it&&it->connectedInterface)s.neighbours[it->getConnectedBlockId()]=it->connectedInterface->hostBlock->position;
        }
        return s;
    }
};
std::vector<Box> SceneAdapter::solids;
std::vector<Box> SceneAdapter::gaps;
std::vector<AutonomousAssembly::Site> SceneAdapter::accessSites;
std::optional<MovingObstacleConfig> SceneAdapter::obstacle;
bool SceneAdapter::invalidObstacleConfig=false;
std::mutex SceneAdapter::obstacleMutex;
ObstacleState SceneAdapter::obstacleState;
std::atomic<bool> SceneAdapter::obstacleReleaseRequested{false};
struct LadderFrontView {
    Vector3D target;
    Vector3D outward;
    double distance;
    double fov;
};

LadderFrontView ladderFrontView(const FullLadder::Geometry &geometry,const Lattice &grid){
    const auto lowerLeft=grid.gridToWorldPosition(geometry.railCells[0].front());
    const auto lowerRight=grid.gridToWorldPosition(geometry.railCells[1].front());
    const auto upperLeft=grid.gridToWorldPosition(geometry.railCells[0].back());
    const auto upperRight=grid.gridToWorldPosition(geometry.railCells[1].back());
    const auto rail=upperLeft-lowerLeft;
    const auto outward=Vector3D(-rail[0],-rail[1],0).normer();
    constexpr double fov=4.0;
    const double diameter=grid.gridScale[0];
    return {0.25*(lowerLeft+lowerRight+upperLeft+upperRight),outward,
        (rail[2]+diameter)/(2.0*std::tan(fov*M_PI/360.0)*0.70),fov};
}

Cell3DPosition parseCell(const char *value) {
    int x=0,y=0,z=0;if(value)std::sscanf(value,"%d,%d,%d",&x,&y,&z);
    return Cell3DPosition(x,y,z);
}
bool readObstacleCell(const char *value,Cell3DPosition &cell) {
    int x=0,y=0,z=0;
    char trailing;
    if(!value||std::sscanf(value,"%d,%d,%d %c",&x,&y,&z,&trailing)!=3)return false;
    if(std::min({x,y,z})<0||std::max({x,y,z})>std::numeric_limits<short>::max())return false;
    cell=Cell3DPosition(x,y,z);
    return true;
}
void log(const std::string &text) {
    // Avoid reopening the trace for every wireless hop on Windows-mounted paths.
    static std::mutex traceMutex;
    const std::lock_guard<std::mutex> lock(traceMutex);
    static std::ofstream trace("autonomous_trace.log",std::ios::app);
    trace<<getScheduler()->now()<<' '<<text<<std::endl;
}
LiveSafety::Key displayKey(int epoch,const AutonomousAssembly::Motion &motion){return {epoch,motion.tx};}
void displayCheck(int epoch,const AutonomousAssembly::Motion &motion,LiveSafety::Check check,
                  LiveSafety::State state,const std::string &detail){
    const auto key=displayKey(epoch,motion);
    const auto before=liveSafety.snapshot();
    liveSafety.set(key,check,state,detail);
    if(before.active&&!before.stopped&&before.key==key){
        static const char *names[]={"collision","source","pivot","partner","attachment"};
        log("SAFETY_DISPLAY tx="+std::to_string(motion.tx)+" epoch="+std::to_string(epoch)+
            " check="+names[static_cast<size_t>(check)]+" state="+LiveSafety::stateName(state)+" evidence="+detail);
    }
}
void displayMessage(int epoch,const AutonomousAssembly::Motion &motion,bID from,bID to,
                    const std::string &label,bool physical,Time time){
    liveSafety.message(displayKey(epoch,motion),from,to,label,physical,time);
}
std::map<unsigned,Vector3D> displayPositions(){
    // Render access only: follow the animated GL pose, not the discrete cell.
    // These positions are never exposed to robot planning or safety decisions.
    std::map<unsigned,Vector3D> positions;
    auto *world=Catoms3DWorld::getWorld();
    world->lock();
    for(const auto &[id,block]:world->getMap())
        if(block->ptrGlBlock)positions[id]=static_cast<Catoms3DGlBlock*>(block->ptrGlBlock)->getPosition();
    world->unlock();
    return positions;
}
int distance(const Cell3DPosition&a,const Cell3DPosition&b) {return std::abs(a[0]-b[0])+std::abs(a[1]-b[1])+std::abs(a[2]-b[2]);}
std::string cellText(const Cell3DPosition&p){std::ostringstream s;s<<p;return s.str();}
// FCC adjacency is geometry-only, with no occupancy/remote-world queries.
bool adjacent(const Cell3DPosition&a,const Cell3DPosition&b) {
    int dx=b[0]-a[0],dy=b[1]-a[1],dz=b[2]-a[2];
    if(dz==0)return (std::abs(dx)==1&&dy==0)||(std::abs(dy)==1&&dx==0);
    if(std::abs(dz)!=1)return false;
    int low=a[2]%2==0?-1:0, high=low+1;
    return dx>=low&&dx<=high&&dy>=low&&dy<=high;
}
class LocalTick final:public Event {
    AutonomousAssembly *owner;int kind,generation;
public:
    LocalTick(Time t,AutonomousAssembly *o,int k,int e):Event(t),owner(o),kind(k),generation(e){eventType=EVENT_INTERRUPTION;}
    void consume()override{owner->tick(kind,generation);}
    const std::string getEventName()override{return "AutonomousLocalTick";}
};
class Packet final:public Message {
public:
    int kind=0,seq=0,epoch=0,number=0;
    bID origin=0,target=0;
    Time sent=0;
    bID nextHop=0;
    int radioAttempt=0;
    bool downstream=false;
    std::vector<bID> radioPath;
    AutonomousAssembly::Motion motion;
    std::shared_ptr<const AutonomousAssembly::Snapshot> snapshot;
    std::shared_ptr<const std::vector<AutonomousAssembly::Assignment>> plan;
    std::shared_ptr<const std::vector<int>> eligiblePairs;
    struct PoseReport { bID id; Cell3DPosition cell; int orientation; Time time; };
    std::shared_ptr<const std::vector<PoseReport>> poses;
    std::string strategy,phase,reason;
    Cell3DPosition site;
    explicit Packet(int k):kind(k){type=k>=PARTNER_REQUEST&&k<=DETACH_ACK?PhysicalId:WireId;}
    Message*clone()const override{
        // Construct a fresh Message base so native IDs/lifetime counters remain
        // correct; copying the base would duplicate IDs and underflow counters.
        auto *copy=new Packet(kind);
        copy->seq=seq;copy->epoch=epoch;copy->number=number;
        copy->origin=origin;copy->target=target;copy->sent=sent;
        copy->nextHop=nextHop;copy->radioAttempt=radioAttempt;copy->downstream=downstream;copy->radioPath=radioPath;
        copy->motion=motion;copy->snapshot=snapshot;copy->plan=plan;copy->eligiblePairs=eligiblePairs;copy->poses=poses;
        copy->strategy=strategy;copy->phase=phase;copy->reason=reason;copy->site=site;
        return copy;
    }
    unsigned int size()const override{
        // The full-size profile models a clipped rectangular voxel report
        // as a two-bit terrain mask plus metadata, not a list of coordinates.
        const size_t measured=snapshot?snapshot->measured.size():0;
        const size_t observation=!snapshot?0:requireFullLadder?
            (measured+3)/4+8*snapshot->neighbours.size()+6*snapshot->sites.size():7*measured;
        return unsigned(64+motion.clearanceCells.size()*6+(motion.inverseRotation?sizeof(Catoms3DRotation):0)+(motion.postScene?motion.postScene->size()*20:0)+motion.sourceRemainder.size()*sizeof(bID)+radioPath.size()*sizeof(bID)+(poses?poses->size()*20:0)+observation+(plan?plan->size()*40:0)+
                        (eligiblePairs?eligiblePairs->size()*sizeof(int):0));
    }
};
}

AutonomousAssembly::AutonomousAssembly(Catoms3DBlock*host):Catoms3DBlockCode(host),self(host) {
    addMessageEventFunc2(WireId,std::bind(&AutonomousAssembly::receive,this,std::placeholders::_1,std::placeholders::_2));
    addMessageEventFunc2(PhysicalId,std::bind(&AutonomousAssembly::receive,this,std::placeholders::_1,std::placeholders::_2));
}
BlockCode*AutonomousAssembly::buildNewBlockCode(BuildingBlock*host){return new AutonomousAssembly(static_cast<Catoms3DBlock*>(host));}
void AutonomousAssembly::parseUserElements(TiXmlDocument*doc) {
    auto *root=doc->RootElement();auto *task=root->FirstChildElement("task");
    if(task){task->QueryIntAttribute("sensorRange",&sensorRange);task->QueryIntAttribute("wirelessRange",&radioRange);task->QueryIntAttribute("expectedSites",&expectedSites);task->QueryIntAttribute("availableModules",&expectedModules);if(task->Attribute("objective"))objective=task->Attribute("objective");}
    if(task&&task->Attribute("entry")){taskEntry=parseCell(task->Attribute("entry"));explicitEntry=true;}
    requireFullLadder=task&&task->Attribute("ladderProfile")&&std::string(task->Attribute("ladderProfile"))=="full";
    verifyTravelerRoute=task&&task->Attribute("traveler")&&std::string(task->Attribute("traveler"))=="routeProbe";
    rootedRadio=task&&task->Attribute("radioRouting")&&std::string(task->Attribute("radioRouting"))=="coordinatorTree";
    cityMission=task&&task->Attribute("mission")&&std::string(task->Attribute("mission"))=="cityRiver";
    ladderRepair=task&&task->Attribute("mission")&&std::string(task->Attribute("mission"))=="ladderRepair";
    auto *environment=root->FirstChildElement("environment");
    if(environment) {
        if(ladderRepair){
            if(auto *fault=environment->FirstChildElement("motorFailure")){
                if(fault->QueryIntAttribute("module",&faultModule)!=TIXML_SUCCESS||faultModule<=0)
                    faultModule=-1;
            }
        }
        for(auto *b=environment->FirstChildElement("solid");b;b=b->NextSiblingElement("solid"))
            SceneAdapter::solids.push_back({parseCell(b->Attribute("min")),parseCell(b->Attribute("max"))});
        for(auto *b=environment->FirstChildElement("gap");b;b=b->NextSiblingElement("gap"))
            SceneAdapter::gaps.push_back({parseCell(b->Attribute("min")),parseCell(b->Attribute("max"))});
        for(auto *s=environment->FirstChildElement("accessSite");s;s=s->NextSiblingElement("accessSite"))
            SceneAdapter::accessSites.push_back({parseCell(s->Attribute("position"))});
        if(auto *element=environment->FirstChildElement("movingObstacle")){
            MovingObstacleConfig config;
            const std::string response=element->Attribute("response")?element->Attribute("response"):"wait";
            if(response=="reroute")config.response=ObstacleResponse::Reroute;
            else if(response=="stop")config.response=ObstacleResponse::Stop;
            if(const auto *guided=element->Attribute("guided"))config.guided=std::string(guided)=="true";
            const bool parsed=readObstacleCell(element->Attribute("parked"),config.parked)&&
                readObstacleCell(element->Attribute("blocking"),config.blocking)&&
                element->QueryIntAttribute("afterPivots",&config.afterPivots)!=TIXML_WRONG_TYPE&&
                element->QueryIntAttribute("travelMs",&config.travelMs)!=TIXML_WRONG_TYPE&&
                element->QueryIntAttribute("holdMs",&config.holdMs)!=TIXML_WRONG_TYPE;
            SceneAdapter::invalidObstacleConfig=!parsed||(response!="wait"&&!config.persistent())||
                config.parked==config.blocking||
                config.afterPivots<0||config.travelMs<100||config.travelMs>60000||
                config.holdMs<1||config.holdMs>60000;
            if(!SceneAdapter::invalidObstacleConfig)SceneAdapter::obstacle=config;
        }
    }
    sensorRange=std::max(1,std::min(sensorRange,cityMission?24:20));radioRange=std::max(0,std::min(radioRange,32));
}
void AutonomousAssembly::schedule(int kind,Time delay,int generation){scheduler->schedule(new LocalTick(scheduler->now()+delay,this,kind,generation<0?epoch:generation));}
void AutonomousAssembly::startup(){
    const std::lock_guard<std::recursive_mutex> lock(stateMutex);
    if(self->blockId==coordinator){
        liveSafety.reset();
        liveSafetyVisible.store(!SceneAdapter::guidedObstacle());
    }
    if(self->blockId==coordinator){
        std::ofstream("autonomous_trace.log",std::ios::trunc)<<"OBJECTIVE provide access to all locally discovered access sites; purpose completion source="<<(verifyTravelerRoute?"TRAVELER_ROUTE_PROBE":"OPERATOR")<<"\n";
        if(ladderRepair&&(!requireFullLadder||!rootedRadio||faultModule<0||faultModule>expectedModules)){
            blocked("invalid_ladder_repair_configuration");
            return;
        }
        if(SceneAdapter::invalidObstacleConfig||
           (SceneAdapter::obstacle&&(!lattice->isInGrid(SceneAdapter::obstacle->blocking)||
            !SceneAdapter::obstacleSweepClear(SceneAdapter::obstacle->parked,SceneAdapter::obstacle->parked)))){
            blocked("moving_obstacle_configuration_invalid");
            return;
        }
        schedule(DECIDE,(requireFullLadder||rootedRadio)?FullCollectionWindow:2000000);
    }
    if(rootedRadio&&self->blockId==coordinator)schedule(ROUTE_ADVERTISE,1000);
    self->setColor(Color(30,150,240));schedule(SENSE,100000);
}
void AutonomousAssembly::sense(bool obstacleOnly){
    auto snapshot=std::make_shared<Snapshot>(SceneAdapter::measure(self,scheduler->now(),obstacleOnly));
    // The sensing Catom applies its own obstacle readings before uploading them.
    // Its next grant does not depend on receiving a forwarded copy of the report.
    if(obstacleOnly)mergeTerrain(*snapshot);
    log("OBSERVATION observer="+std::to_string(self->blockId)+" time="+std::to_string(snapshot->time)+" position="+cellText(snapshot->position)+
        " measuredCells="+std::to_string(snapshot->measured.size())+" gapCells="+std::to_string(snapshot->unsupportedFloor.size())+
        " accessSites="+std::to_string(snapshot->sites.size())+" sensor=NONOCCLUDING_CUBE range="+std::to_string(sensorRange));
    auto p=std::make_shared<Packet>(REPORT);p->origin=self->blockId;p->seq=++sequence;p->sent=scheduler->now();p->snapshot=snapshot;
    receive(p,nullptr);
}
void AutonomousAssembly::mergeTerrain(const Snapshot &snapshot){
    for(const auto &[cell,occupied]:snapshot.measured){
        if(SceneAdapter::obstacleWaypoint(cell)){
            auto &reading=obstacleTerrain[cell];
            if(snapshot.obstacleRevision<reading.revision)continue;
            reading={snapshot.obstacleRevision,occupied};
        }
        known[cell]=occupied;
    }
}
void AutonomousAssembly::radio(int kind,bID target,const Motion &motion,int number){
    auto p=std::make_shared<Packet>(kind);p->origin=self->blockId;p->target=target;p->seq=++sequence;p->sent=scheduler->now();
    p->epoch=epoch;p->motion=motion;p->number=number;
    p->phase=phase;p->reason=reason;p->strategy=strategy;
    if(kind==DONE){auto pose=std::make_shared<Snapshot>();pose->observer=self->blockId;pose->time=scheduler->now();pose->position=self->position;pose->orientation=self->orientationCode;p->snapshot=pose;}
    if((cityMission||ladderRepair)&&kind==GRANT){
        auto poses=std::make_shared<std::vector<Packet::PoseReport>>();
        for(const auto &[id,report]:reports)poses->push_back({id,report.position,report.orientation,report.time});
        p->poses=poses;
    }
    if(kind==GRANT&&SceneAdapter::obstacle){
        // A moving Catom may miss a broadcast. Deliver the observations with
        // the grant so the native check uses the latest settled barrier pose.
        const auto parked=obstacleTerrain.find(SceneAdapter::obstacle->parked);
        const auto blocking=obstacleTerrain.find(SceneAdapter::obstacle->blocking);
        if(parked!=obstacleTerrain.end()&&blocking!=obstacleTerrain.end()&&
           blocking->second.revision>0&&parked->second.revision==blocking->second.revision){
            auto terrain=std::make_shared<Snapshot>();
            terrain->obstacleRevision=blocking->second.revision;
            terrain->measured.emplace(parked->first,parked->second.occupied);
            terrain->measured.emplace(blocking->first,blocking->second.occupied);
            p->snapshot=terrain;
        }
    }
    receive(p,nullptr);
}
void AutonomousAssembly::publishPlan(){
    auto p=std::make_shared<Packet>(PLAN);p->origin=self->blockId;p->seq=++sequence;p->sent=scheduler->now();p->epoch=epoch;
    p->number=int(replacement);
    p->plan=std::make_shared<const std::vector<Assignment>>(assignments);p->strategy=strategy;p->site=activeSite;
    if(cityMission||ladderRepair){
        auto observation=std::make_shared<Snapshot>();
        observation->measured=known;observation->unsupportedFloor=knownGaps;
        p->snapshot=observation;
    }
    receive(p,nullptr);
}
static bool requiresRadioAck(int kind){
    return kind==REPORT||kind==GRANT||kind==DONE||kind==MOTOR_REPORT;
}
void AutonomousAssembly::advertiseRoute(){
    Packet beacon(ROUTE_BEACON);
    beacon.origin=coordinator;
    beacon.seq=++routeGeneration;
    beacon.sent=scheduler->now();
    beacon.radioPath.push_back(coordinator);
    sendWirelessMessage(&beacon,radioRange,1000,0);
}
bool AutonomousAssembly::routeMissionPacket(Message &message,P2PNetworkInterface *sender){
    auto &packet=static_cast<Packet&>(message);
    const bID here=self->blockId;
    const Time now=scheduler->now();
    const bID via=sender?sender->getConnectedBlockId():0;
    // Test-only receive filter for one bidirectional wireless link. It runs
    // before routing so beacons, retries and mission packets see the same loss.
    static const bool testRelayFault=std::getenv("CATOMS_TEST_CITY_RELAY_FAULT")!=nullptr;
    if(testRelayFault&&cityMission&&sender){
        struct RelayFault {
            bID receiver=0,relay=0;
            int tx=0;
            Time start=0,end=0;
            bool delivered=false;
        };
        static RelayFault fault;
        if(!fault.receiver&&packet.kind==GRANT&&packet.downstream&&packet.origin==coordinator&&
           packet.strategy=="BRIDGE"&&packet.number>=2&&packet.target==here&&
           via==routeParent&&via!=coordinator&&now-routeUpdated<=RouteInterval){
            fault={here,via,packet.motion.tx,now,now+1050000,false};
            log("RELAY_FAULT_START receiver="+std::to_string(here)+" relay="+std::to_string(via)+
                " tx="+std::to_string(fault.tx)+" seq="+std::to_string(packet.seq)+
                " lastBeacon="+std::to_string(routeUpdated)+" end="+std::to_string(fault.end));
        }
        const bool affectedLink=(here==fault.receiver&&via==fault.relay)||
            (here==fault.relay&&via==fault.receiver);
        if(affectedLink&&now<fault.end){
            log("RELAY_FAULT_DROP receiver="+std::to_string(here)+" via="+std::to_string(via)+
                " kind="+std::to_string(packet.kind)+" seq="+std::to_string(packet.seq));
            return false;
        }
        if(!fault.delivered&&fault.receiver==here&&packet.kind==GRANT&&
           packet.downstream&&packet.origin==coordinator&&packet.motion.tx==fault.tx&&
           packet.target==here&&via==routeParent&&now-routeUpdated<=3*RouteInterval){
            fault.delivered=true;
            log("RELAY_FAULT_GRANT_RESTORED tx="+std::to_string(fault.tx)+" via="+std::to_string(via)+
                " elapsed="+std::to_string(now-fault.start)+" retry="+std::to_string(packet.radioAttempt));
        }
    }
    if(packet.kind==ROUTE_BEACON){
        if(!sender||here==coordinator||packet.origin!=coordinator||packet.radioPath.empty()||
           packet.radioPath.back()!=via||
           std::find(packet.radioPath.begin(),packet.radioPath.end(),here)!=packet.radioPath.end())return false;
        const int distance=int(packet.radioPath.size());
        if(packet.seq<routeGeneration||(packet.seq==routeGeneration&&distance>=routeDistance))return false;
        if(routeParent&&via!=routeParent&&distance>=routeDistance&&now-routeUpdated<=2*RouteInterval)
            return false;
        if(routeParent!=via)
            log("RADIO_PARENT module="+std::to_string(here)+" via="+std::to_string(via)+
                " hops="+std::to_string(distance)+" generation="+std::to_string(packet.seq));
        routeParent=via;
        routeGeneration=packet.seq;
        routeDistance=distance;
        routeUpdated=now;
        std::unique_ptr<Packet> forwarded(static_cast<Packet*>(packet.clone()));
        forwarded->radioPath.push_back(here);
        sendWirelessMessage(forwarded.get(),radioRange,1000,0);
        return false;
    }
    const bool down=packet.downstream||(!sender&&here==coordinator);
    if(sender&&down&&(here==coordinator||via!=routeParent||now-routeUpdated>3*RouteInterval))return false;
    if(sender&&!down&&packet.nextHop!=here)return false;
    const std::string key=std::to_string(packet.origin)+":"+std::to_string(packet.seq)+(down?":down:":":up:")+std::to_string(packet.radioAttempt);
    if(!seenMessages.insert(key).second)return false;
    if(now<packet.sent||now-packet.sent>3*FullCollectionWindow)return false;
    std::unique_ptr<Packet> forwarded(static_cast<Packet*>(packet.clone()));
    if(down){
        if(sender&&(packet.kind==GRANT||packet.kind==DONE))
            displayMessage(packet.epoch,packet.motion,via,here,packet.kind==GRANT?"GRANT hop":"DONE hop",false,now);
        forwarded->downstream=true;
        sendWirelessMessage(forwarded.get(),radioRange,1000,0);
        return true;
    }
    if(std::find(packet.radioPath.begin(),packet.radioPath.end(),here)!=packet.radioPath.end())return false;
    if(sender&&(packet.kind==GRANT||packet.kind==DONE))
        displayMessage(packet.epoch,packet.motion,via,here,packet.kind==GRANT?"GRANT hop":"DONE hop",false,now);
    forwarded->radioPath.push_back(here);
    if(here==coordinator){
        if(packet.kind==REPORT){
            std::string path;
            for(const auto id:forwarded->radioPath)path+=(path.empty()?"":"-")+std::to_string(id);
            log("RADIO_REPORT_ROUTE source="+std::to_string(packet.origin)+" path="+path+
                " hops="+std::to_string(forwarded->radioPath.size()-1));
            forwarded->downstream=true;
            sendWirelessMessage(forwarded.get(),radioRange,1000,0);
        }
        return true;
    }
    if(!routeParent||now-routeUpdated>3*RouteInterval){
        log("RADIO_ROUTE_UNAVAILABLE module="+std::to_string(here)+" origin="+std::to_string(packet.origin));
        return false;
    }
    forwarded->nextHop=routeParent;
    sendWirelessMessage(forwarded.get(),radioRange,1000,0);
    return false;
}
void AutonomousAssembly::blocked(const std::string &why){
    if(phase=="BLOCKED")return;
    if(!nativeStarted)for(const auto&edge:releasedConnections){
        if(!edge.first->connectedInterface&&!edge.second->connectedInterface){edge.first->connect(edge.second);log("EXTERNAL_RELEASE_ROLLBACK tx="+std::to_string(pending.tx));}
    }
    releasedConnections.clear();dispatchQueued=false;pendingRotation.reset();
    updateOutcome(2);
    phase="BLOCKED";reason=why;inFlight=false;self->setColor(RED);
    if(self->blockId==coordinator)liveSafety.stop(why);
    else liveSafety.stop(displayKey(epoch,pending),why);
    log("BLOCKED robot="+std::to_string(self->blockId)+" reason="+why);
    radio(self->blockId==coordinator?STATUS:FAILURE,coordinator,pending);
}
int AutonomousAssembly::exitStatus(){return runOutcome.load();}
void AutonomousAssembly::beginStage(){
    stageBase=history.size();stageInitial=reports;sourceSupply.clear();sourceCohorts.clear();
    for(const auto &[id,report]:reports)sourceSupply.insert(id);
    installedHistorySize=stageBase;fullReturn=false;updateOutcome(3);
    log("STAGE_BEGIN historyBase="+std::to_string(stageBase));
    for(const auto &[id,report]:reports)
        log("STAGE_POSE robot="+std::to_string(id)+" position="+cellText(report.position)+" orientation="+std::to_string(report.orientation));
}
std::vector<bID> AutonomousAssembly::sourceMembers(const Motion&m,const std::map<bID,Snapshot>&poses)const{
    if(m.pair<0||m.pair>=int(assignments.size()))return {};
    const auto &team=assignments[m.pair];const bID key=std::min(team.a,team.b);
    const auto cohort=sourceCohorts.find(key);
    if(cohort!=sourceCohorts.end()){
        std::vector<bID> result;
        for(bID id:cohort->second)if(sourceSupply.count(id))result.push_back(id);
        return result;
    }
    std::map<bID,Cell> cells;for(const auto &[id,pose]:poses)cells[id]=pose.position;
    return SourceSafety::remainder(cells,sourceSupply,team.a,team.b,adjacent);
}
bool AutonomousAssembly::sourceSafe(const Motion&m)const{
    std::map<bID,Cell> cells;for(const auto &[id,report]:reports)cells[id]=report.position;
    if(m.pair<0||m.pair>=int(assignments.size()))return false;
    const auto &team=assignments[m.pair];
    if(m.moving!=team.a&&m.moving!=team.b)return false;
    for(bID id:m.sourceRemainder)if(id==team.a||id==team.b)return false;
    return SourceSafety::connected(cells,m.sourceRemainder,adjacent);
}
void AutonomousAssembly::rebuildSupply(){
    sourceSupply.clear();sourceCohorts.clear();
    for(const auto &[id,report]:stageInitial)sourceSupply.insert(id);
    for(size_t i=stageBase;i<history.size();++i){
        const auto &move=history[i];int pair=MissionHistory::pairIndexFor(assignments,move.moving);
        if(pair<0)continue;
        const auto &team=assignments[pair];const bID key=std::min(team.a,team.b);
        sourceCohorts.emplace(key,move.sourceRemainder);
        sourceSupply.erase(team.a);sourceSupply.erase(team.b);
    }
}
bool AutonomousAssembly::sweepKnown(const Cell&a,const Cell&b)const{
    if(!lattice->isInGrid(a)||!lattice->isInGrid(b))return false;
    for(int x=std::min(a[0],b[0])-1;x<=std::max(a[0],b[0])+1;++x)
        for(int y=std::min(a[1],b[1])-1;y<=std::max(a[1],b[1])+1;++y)
            for(int z=std::max(0,std::min(a[2],b[2])-1);z<=std::max(a[2],b[2])+1;++z) {
                const Cell cell(x,y,z);
                // Sensors and native preflight only model in-grid terrain.
                // Padding around a legal boundary cell must follow that same rule.
                if(!lattice->isInGrid(cell))continue;
                auto it=known.find(cell);
                if(it==known.end())return false;
                if(!it->second)continue;
                // A settled barrier is an FCC sphere. A neighbouring cell may
                // touch it, but the full swept trajectory must still clear it.
                if(cell==a||cell==b||(!requireFullLadder&&!SceneAdapter::obstacleWaypoint(cell)))return false;
            }
    return true;
}
bool AutonomousAssembly::nativeTerrainClear(Catoms3DRotation rotation,const Cell &source,const Cell &dest)const{
    if(!sweepKnown(source,dest))return false;
    if(!requireFullLadder&&!SceneAdapter::obstacle)return true;
    // Full profile terrain occupies FCC sites. Test the native sampled
    // center trajectory and its segments against equal-size occupied sites.
    // Exact contact is allowed; overlap is rejected. This is a sampled FCC
    // collision model, not a continuous mesh or structural-load calculation.
    const auto start=lattice->gridToWorldPosition(source);
    const double diameter=(lattice->gridToWorldPosition(source+Cell(1,0,0))-start).norme();
    const double minimum=diameter*diameter*(1.0-1e-5);
    std::vector<Vector3D> solidCenters;
    for(int x=std::min(source[0],dest[0])-2;x<=std::max(source[0],dest[0])+2;++x)
        for(int y=std::min(source[1],dest[1])-2;y<=std::max(source[1],dest[1])+2;++y)
            for(int z=std::max(0,std::min(source[2],dest[2])-2);z<=std::max(source[2],dest[2])+2;++z){
                const Cell p(x,y,z);
                if(!lattice->isInGrid(p))continue;
                const auto cell=known.find(p);
                if(cell==known.end())return false;
                if(cell->second)solidCenters.push_back(lattice->gridToWorldPosition(p));
            }
    if(solidCenters.empty())return true;
    Vector3D previous=start;
    Matrix pose;
    bool end;
    do {
        end=rotation.nextStep(pose);
        const auto next=pose*Vector3D(0,0,0,1);
        const auto segment=next-previous;
        const double lengthSquared=segment.norme2();
        for(const auto &solid:solidCenters){
            const auto offset=solid-previous;
            const double fraction=lengthSquared>0?std::clamp((offset*segment)/lengthSquared,0.0,1.0):0.0;
            if((offset-fraction*segment).norme2()<minimum)return false;
        }
        previous=next;
    }while(!end);
    return true;
}
bool AutonomousAssembly::modelSafe(const Motion&m)const {
    if(!sourceSafe(m)||!lattice->isInGrid(m.dest))return false;
    std::map<bID,Cell> p;for(const auto &r:reports)p[r.first]=r.first==m.moving?m.dest:r.second.position;
    std::set<Cell> unique;for(const auto &r:p)if(!unique.insert(r.second).second)return false;
    for(const auto &a:assignments)if(!adjacent(p[a.a],p[a.b]))return false;
    // Graph grounding, explicitly not a mechanical stability certificate.
    std::set<bID> grounded;std::queue<bID> q;
    for(const auto &r:p)if(r.second[2]==0&&!knownGaps.count(r.second)){q.push(r.first);grounded.insert(r.first);}
    while(!q.empty()){bID id=q.front();q.pop();for(const auto&r:p)if(!grounded.count(r.first)&&adjacent(p[id],r.second)){grounded.insert(r.first);q.push(r.first);}}
    return grounded.size()==p.size();
}
bool AutonomousAssembly::pairComplete(int i)const{
    auto a=reports.find(assignments[i].a),b=reports.find(assignments[i].b);
    return a!=reports.end()&&b!=reports.end()&&
        ((a->second.position==assignments[i].ga&&b->second.position==assignments[i].gb)||
         (a->second.position==assignments[i].gb&&b->second.position==assignments[i].ga));
}
bool AutonomousAssembly::detachGraphSafe(const Motion&m)const{
    if(!sourceSafe(m))return false;
    bID mate=0;
    for(const auto&a:assignments)if(a.a==m.moving||a.b==m.moving)mate=a.a==m.moving?a.b:a.a;
    if(!mate)return false;
    std::set<bID> reached;std::queue<bID> queue;
    // Native animation removes the moving module's connectors. Prove that
    // every stationary module, including the pivot and partner, retains a
    // grounded path WITHOUT using the moving module as its sole support.
    for(const auto&r:reports)if(r.first!=m.moving&&r.second.position[2]==0&&!knownGaps.count(r.second.position)){reached.insert(r.first);queue.push(r.first);}
    while(!queue.empty()){
        bID current=queue.front();queue.pop();
        for(const auto&r:reports){
            if(r.first==m.moving||reached.count(r.first)||!adjacent(reports.at(current).position,r.second.position))continue;
            bID other=current==m.moving?r.first:r.first==m.moving?current:0;
            if(other&&other!=mate&&other!=m.pivot)continue;
            reached.insert(r.first);queue.push(r.first);
        }
    }
    return reached.size()+1==reports.size();
}
std::string AutonomousAssembly::jointKey(const Motion &motion,bool includeOrientation)const{
    const auto moving=motion.moving;const auto pair=motion.pair;const auto dest=motion.dest;const auto orientation=motion.destinationOrientation;
    const auto&a=assignments[pair];
    const Cell first=moving==a.a?dest:reports.at(a.a).position;
    const Cell second=moving==a.b?dest:reports.at(a.b).position;
    auto key=std::to_string(pair)+":"+cellText(first)+":"+cellText(second);
    if(requireFullLadder&&includeOrientation) {
        key+=":"+std::to_string(moving==a.a?orientation:reports.at(a.a).orientation);
        key+=":"+std::to_string(moving==a.b?orientation:reports.at(a.b).orientation);
        if(recoveryAttempts>0){
            // During recovery, the same pair pose can open a new route
            // when another team changes its immediate support or clearance.
            for(const auto &[id,report]:reports){
                if(id==a.a||id==a.b)continue;
                if(adjacent(first,report.position)||adjacent(second,report.position))
                    key+=":"+std::to_string(id)+"@"+cellText(report.position);
            }
        }
    }
    return key;
}
int AutonomousAssembly::routeScore(const Motion&m,int index,std::map<Cell,std::map<Cell,int>>&floorDistances)const{
    const auto&a=assignments[index];
    Cell pa=m.moving==a.a?m.dest:reports.at(a.a).position;
    Cell pb=m.moving==a.b?m.dest:reports.at(a.b).position;
    int finalCost=std::min(distance(pa,a.ga)+distance(pb,a.gb),distance(pa,a.gb)+distance(pb,a.ga));
    Cell projected(a.ga[0],a.ga[1],0),waypoint;int best=99999;
    // For a spanning team, approach its supported bank endpoint first.
    // The nearest arbitrary floor cell beside a gap is not an anchor plan.
    for(const Cell&goal:{a.ga,a.gb})if(goal[2]==0&&!knownGaps.count(goal)&&known.count(goal)&&!known.at(goal)){projected=goal;break;}
    for(const auto&cell:known){
        if(cell.first[2]!=0||cell.second||knownGaps.count(cell.first))continue;
        int cost=distance(cell.first,projected);
        if(cost<best){best=cost;waypoint=cell.first;}
    }
    if(best==99999)return 99999;
    const auto currentA=reports.at(a.a).position,currentB=reports.at(a.b).position;
    if(requireFullLadder && (a.ga[2]>0 || a.gb[2]>0) &&
       (currentA[2]>0 || currentB[2]>0) &&
       std::min(distance(Cell(currentA[0],currentA[1],0),waypoint),
                distance(Cell(currentB[0],currentB[1],0),waypoint))<=4)
        return finalCost;
    // Reach the observed supported approach first, then use the structure
    // for elevation. This waypoint comes from target projection and measured
    // floor, not literal staging coordinates or a scenario table.
    if(currentA==waypoint||currentB==waypoint)return finalCost;
    bool touchesCompleted=false;
    for(size_t i=0;i<assignments.size();++i)if(int(i)!=index&&pairComplete(int(i))){
        for(bID id:{assignments[i].a,assignments[i].b})
            if(adjacent(currentA,reports.at(id).position)||adjacent(currentB,reports.at(id).position))touchesCompleted=true;
    }
    if(touchesCompleted&&std::min(distance(currentA,a.ga),distance(currentB,a.ga))<=2)return finalCost;
    auto &distanceToFloor=floorDistances[waypoint];
    std::queue<Cell> queue;
    if(distanceToFloor.empty()){distanceToFloor.emplace(waypoint,0);queue.push(waypoint);}
    for(;!queue.empty();){Cell p=queue.front();queue.pop();
        for(const Cell&delta:{Cell(1,0,0),Cell(-1,0,0),Cell(0,1,0),Cell(0,-1,0)}){
            Cell next=p+delta;auto knownCell=known.find(next);
            if(knownCell==known.end()||knownCell->second||knownGaps.count(next)||distanceToFloor.count(next))continue;
            distanceToFloor[next]=distanceToFloor[p]+1;queue.push(next);
        }
    }
    Cell fa(pa[0],pa[1],0),fb(pb[0],pb[1],0);
    int da=distanceToFloor.count(fa)?distanceToFloor.at(fa):1000;
    int db=distanceToFloor.count(fb)?distanceToFloor.at(fb):1000;
    return 10*(da+db)+50*(pa[2]+pb[2]);
}
void AutonomousAssembly::select(bool previewOnly){
    if(phase=="BLOCKED")return;
    if(objective!="ACCESS_DISCOVERED_SITES"){blocked("unsupported_objective "+objective);return;}
    if(int(reports.size())<expectedModules){blocked("wireless_collection_timeout expected="+std::to_string(expectedModules)+" received="+std::to_string(reports.size()));return;}
    if(cityMission&&!cityCrossed&&!previewOnly){planCityCrossing();return;}
    if(int(sites.size())<expectedSites){blocked("incomplete_environmental_knowledge expectedSites="+std::to_string(expectedSites)+" observed="+std::to_string(sites.size()));return;}
    if(reports.size()<2){blocked("insufficient_wireless_module_reports");return;}
    std::vector<Cell> remaining;for(const auto&s:sites)if(!completedSites.count(s))remaining.push_back(s);
    if(remaining.empty()){
        phase="DONE";reason="all_task_sites_observed_and_externally_completed";
        updateOutcome(0);
        log("MISSION "+reason+" structure=RETAINED; no_required_access_stage_remains");radio(STATUS,0,{});
        const char *restore=std::getenv("CATOMS_TEST_RESTORE_AFTER_MISSION");
        if(restore&&std::string(restore)=="1"&&!history.empty()){
            const char *testDelay=std::getenv("CATOMS_TEST_RETURN_DELAY");
            const Time delay=testDelay?std::clamp<Time>(std::strtoull(testDelay,nullptr,10),500000,10000000):500000;
            schedule(EXTERNAL_RESTORE,delay);
        }
        if(GlutContext::GUIisEnabled&&!history.empty())schedule(LISTEN_FOR_USER,500000);
        return;
    }
    log("TASK_REQUIREMENT objective="+objective+" remainingSites="+std::to_string(remaining.size())+
        " reports="+std::to_string(reports.size())+" measuredCells="+std::to_string(known.size())+" observedGapCells="+std::to_string(knownGaps.size()));
    const Cell origin=explicitEntry?taskEntry:initial.at(self->blockId);
    std::sort(remaining.begin(),remaining.end(),[&](const Cell&a,const Cell&b){return distance(origin,a)<distance(origin,b);});activeSite=remaining.front();
    int gapMinX=9999,gapMaxX=-1,gapY=0;
    if(activeSite[2]==0)for(const auto&gap:knownGaps)
        if(gap[0]>=std::min(origin[0],activeSite[0])&&gap[0]<std::max(origin[0],activeSite[0])&&
           gap[1]>=std::min(origin[1],activeSite[1])&&gap[1]<=std::max(origin[1],activeSite[1])){
            gapMinX=std::min(gapMinX,int(gap[0]));gapMaxX=std::max(gapMaxX,int(gap[0]));gapY=gap[1];}
    if(gapMaxX>=gapMinX){
        // Measure the whole observed crossing row, not only its intersection
        // with a straight line from the coordinator to the destination.
        gapMinX=9999;gapMaxX=-1;
        for(const auto&gap:knownGaps)if(gap[1]==gapY){gapMinX=std::min(gapMinX,int(gap[0]));gapMaxX=std::max(gapMaxX,int(gap[0]));}
    }
    struct Candidate {
        std::string kind,explanation,rejection;
        std::vector<std::pair<Cell,Cell>> goals;
        std::vector<std::string> roles;
        std::optional<FullLadder::Geometry> ladder;
        int cost=0,height=0,span=0,userSteps=-1;
    };
    // An external traveler, not the Catom collective, needs access. This is
    // a point-footstep route model on measured floor, not a traveler simulator.
    auto userRoute=[&](const std::set<Cell>&scaffold,bool keepModules){
        std::set<Cell> occupied;
        if(keepModules)for(const auto&r:reports)occupied.insert(r.second.position);
        auto passable=[&](const Cell&p){auto it=known.find(p);return p[2]==0&&it!=known.end()&&!it->second&&
            (!knownGaps.count(p)||scaffold.count(p))&&(!occupied.count(p)||scaffold.count(p));};
        if(!passable(origin)||!passable(activeSite))return -1;
        std::queue<Cell> queue;std::map<Cell,int> cost{{origin,0}};queue.push(origin);
        while(!queue.empty()){Cell p=queue.front();queue.pop();if(p==activeSite)return cost[p];
            for(const Cell&d:{Cell(1,0,0),Cell(-1,0,0),Cell(0,1,0),Cell(0,-1,0)}){
                Cell n=p+d;if(passable(n)&&!cost.count(n)){cost[n]=cost[p]+1;queue.push(n);}
            }
        }
        return -1;
    };
    // All supported families are evaluated from the SAME received facts.
    // A geometric candidate is explicitly not a certificate of native reachability.
    std::vector<Candidate> candidates(3);
    auto &ground=candidates[0];ground.kind="NO_CONSTRUCTION";
    ground.explanation="observed_supported_floor_route_for_external_traveler; Catoms_stay_in_place";
    if(activeSite[2]!=0)ground.rejection="cannot_reach_elevated_destination";
    else {ground.userSteps=userRoute({},true);if(ground.userSteps<0)ground.rejection="no_known_clear_floor_route";}
    auto &climb=candidates[1];climb.kind=requireFullLadder?"LADDER":"CLIMB_FRAME";climb.height=activeSite[2];
    climb.explanation="observed_elevated_destination; climbing_support_required";
    const int h=activeSite[2];
    if(h==0)climb.rejection="no_elevation; unnecessary_structure";
    else if(requireFullLadder){
        if(h<14||h%2)climb.rejection="full_ladder_requires_even_landing_height_at_least_14";
        else {
            int bestPlacement=999999;
            auto hasLandingContact=[&](const Cell &top){
                for(const Cell &d:{Cell(1,0,0),Cell(-1,0,0),Cell(0,1,0),Cell(0,-1,0)}){
                    auto solid=known.find(top+d);
                    if(solid!=known.end()&&solid->second)return true;
                }
                return false;
            };
            for(int x=-4;x<=4;++x)for(int y=-4;y<=4;++y)for(int facing:{1,-1}){
                Cell foot=activeSite+Cell(x-(h-1)/2,y-(h-1)/2,-h);
                auto geometry=FullLadder::generate(foot,h,facing);
                if(!geometry)continue;
                const Cell &a=geometry->railCells[0].back(),&b=geometry->railCells[1].back();
                if((!adjacent(a,activeSite)&&!adjacent(b,activeSite))||!hasLandingContact(a)||!hasLandingContact(b))continue;
                if(knownGaps.count(geometry->railCells[0].front())||knownGaps.count(geometry->railCells[1].front()))continue;
                auto clear=[&](const Cell &cell){auto it=known.find(cell);return it!=known.end()&&!it->second;};
                if(!std::all_of(geometry->rails.begin(),geometry->rails.end(),clear)||
                   !std::all_of(geometry->rungs.begin(),geometry->rungs.end(),clear))continue;
                const int score=distance(origin,foot);
                if(score<bestPlacement){bestPlacement=score;climb.ladder=std::move(geometry);}
            }
            if(!climb.ladder)climb.rejection="no_observed_clear_full_ladder_with_two_landing_contacts";
            else {
                climb.goals=climb.ladder->pairs;
                for(const auto &pair:climb.goals)
                    climb.roles.push_back(climb.ladder->rungs.count(pair.first)||climb.ladder->rungs.count(pair.second)?"LADDER_RUNG":"LADDER_RAIL");
            }
        }
    }
    else if(h%2||h<2)climb.rejection="climb_family_requires_even_measured_height";
    else {
        Cell base=activeSite-Cell((h-1)/2,(h-1)/2,h);
        for(int side=0;side<2;++side)for(int z=0;z<h;z+=2){
            Cell a=base+Cell(z/2+2*side,z/2-side,z),b=base+Cell((z+1)/2+2*side,(z+1)/2-side,z+1);
            climb.goals.push_back({a,b});climb.roles.push_back(side?"RIGHT_RAIL":"LEFT_RAIL");}
        for(int z=1;z<h;z+=3){Cell a=base+Cell(z/2+1,z/2,z),b=a+Cell(0,-1,0);climb.goals.push_back({a,b});climb.roles.push_back("RUNG");}
    }
    auto &bridge=candidates[2];bridge.kind="BRIDGE";bridge.span=gapMaxX-gapMinX+1;
    bridge.explanation="observed_missing_floor_between_supply_and_access_site; connected_span_required";
    if(activeSite[2]!=0)bridge.rejection="span_does_not_resolve_elevation";
    else if(gapMaxX<gapMinX)bridge.rejection="no_observed_gap";
    else if((bridge.span+2)%2)bridge.rejection="bridge_family_requires_even_supported_span";
    else if(knownGaps.count(Cell(gapMinX-1,gapY,0))||knownGaps.count(Cell(gapMaxX+1,gapY,0)))bridge.rejection="bridge_ends_have_no_observed_floor_support";
    else for(int i=0;i<bridge.span+2;i+=2){Cell a(gapMinX-1+i,gapY,0);bridge.goals.push_back({a,a+Cell(1,0,0)});bridge.roles.push_back("BRIDGE_SPAN");}
    int selected=-1,bestCost=999999;
    std::string rejections;
    for(size_t i=0;i<candidates.size();++i){auto &candidate=candidates[i];
        if(candidate.rejection.empty()&&candidate.goals.size()*2>reports.size())candidate.rejection="insufficient_modules required="+std::to_string(candidate.goals.size()*2)+" observed="+std::to_string(reports.size());
        std::set<Cell> cells;
        for(const auto&pair:candidate.goals){
            if(!adjacent(pair.first,pair.second))candidate.rejection="generated_pair_not_FCC_adjacent";
            for(const Cell&target:{pair.first,pair.second}){
                if(!cells.insert(target).second)candidate.rejection="duplicate_candidate_target";
                auto it=known.find(target);
                if(it==known.end()||it->second)candidate.rejection="target_unknown_or_obstructed "+cellText(target);
                candidate.cost+=distance(origin,target);
            }
        }
        // Every candidate target must connect to observed floor through targets.
        std::set<Cell> reached;std::queue<Cell> queue;
        for(const auto&cell:cells)if(cell[2]==0&&!knownGaps.count(cell)){reached.insert(cell);queue.push(cell);}
        while(!queue.empty()){Cell cell=queue.front();queue.pop();for(const auto&next:cells)if(!reached.count(next)&&adjacent(cell,next)){reached.insert(next);queue.push(next);}}
        if(candidate.rejection.empty()&&reached.size()!=cells.size())candidate.rejection="candidate_has_no_grounded_graph_path";
        if(candidate.kind=="BRIDGE"&&candidate.rejection.empty()){
            candidate.userSteps=userRoute(cells,false);
            if(candidate.userSteps<0)candidate.rejection="span_does_not_connect_known_traveler_entry_to_destination";
        }
        candidate.cost+=int(cells.size())*10;
        // Explicit preference for short external access: 100 per footstep,
        // 10 per allocated module, plus a placement-distance proxy. This is
        // a declared heuristic, not a native-motion cost or load certificate.
        if(candidate.userSteps>=0)candidate.cost+=100*candidate.userSteps;
        log("CANDIDATE site="+cellText(activeSite)+" measuredHeight="+std::to_string(activeSite[2])+" strategy="+candidate.kind+
            " requiredModules="+std::to_string(cells.size())+" observedModules="+std::to_string(reports.size())+
            " height="+std::to_string(candidate.height)+" span="+std::to_string(std::max(0,candidate.span))+
            " userSteps="+std::to_string(candidate.userSteps)+" entry="+cellText(origin)+
            " geometry="+(candidate.rejection.empty()?"VALID":"REJECTED")+" nativeReachability="+(candidate.kind=="NO_CONSTRUCTION"?"NOT_REQUIRED":"UNPROVEN")+" cost="+std::to_string(candidate.cost)+
            " reason="+(candidate.rejection.empty()?candidate.explanation:candidate.rejection));
        if(candidate.rejection.empty()&&candidate.cost<bestCost){selected=int(i);bestCost=candidate.cost;}
        else if(!candidate.rejection.empty())rejections+=" "+candidate.kind+":"+candidate.rejection;
    }
    if(selected<0){blocked("no_feasible_geometric_candidate"+rejections);return;}
    const auto &chosen=candidates[selected];strategy=chosen.kind;reason=chosen.explanation;
    auto goals=chosen.goals;auto roles=chosen.roles;
    for(size_t i=0;i<candidates.size();++i)if(int(i)!=selected&&candidates[i].rejection.empty())
        rejections+=" "+candidates[i].kind+":higher_cost_"+std::to_string(candidates[i].cost)+"_vs_"+std::to_string(bestCost);
    log("ALTERNATIVE"+rejections);
    if(previewOnly){
        log("REASSESS_DECISION nextSite="+cellText(activeSite)+" candidate="+strategy+
            " action="+(history.empty()?"BUILD_WITH_IDLE_RESOURCES":"RECONFIGURE_FOR_REUSE")+" nativeReachability=UNPROVEN reason="+reason);
        return;
    }
    ladderGeometry=chosen.ladder;
    if(reports.size()%2){blocked("unpaired_resource_count");return;}
    std::vector<std::pair<bID,bID>> teams;
    if(ladderRepair){
        assignments.clear();
        if(!prepareLadderCheckpoint(goals,roles)){blocked("invalid_ladder_repair_checkpoint");return;}
    }else if(cityMission&&cityCrossed){
        for(const auto &team:assignments){
            if(!adjacent(reports.at(team.a).position,reports.at(team.b).position)){
                blocked("city_permanent_team_not_adjacent");return;
            }
            teams.emplace_back(team.a,team.b);
        }
        const auto leadingCell=[&](const auto &team){
            return std::min(reports.at(team.first).position,reports.at(team.second).position);
        };
        std::sort(teams.begin(),teams.end(),[&](const auto &a,const auto &b){return leadingCell(a)<leadingCell(b);});
    }else{
        // Discover adjacent teams from communicated positions.
        std::vector<bID> unused;for(const auto&r:reports)unused.push_back(r.first);
        std::sort(unused.begin(),unused.end(),[&](bID a,bID b){return reports[a].position<reports[b].position;});
        while(unused.size()>=2){
            const bID a=unused.front();unused.erase(unused.begin());
            const auto b=std::find_if(unused.begin(),unused.end(),[&](bID id){
                return adjacent(reports[a].position,reports[id].position);
            });
            if(b==unused.end()){blocked("initial_pair_matching_failed");return;}
            teams.emplace_back(a,*b);unused.erase(b);
        }
    }
    if(!ladderRepair)assignments.clear();
    // Dependency-aware task order is generated from target height. Assign
    // nearest unallocated team by Manhattan cost, considering both endpoints.
    std::vector<int> order;
    if(!ladderRepair)for(size_t i=0;i<goals.size();++i)order.push_back(int(i));
    const auto deploymentHeight=[&](int slot){
        int height=std::max(goals[slot].first[2],goals[slot].second[2]);
        if(strategy=="BRIDGE"&&knownGaps.count(goals[slot].first)&&knownGaps.count(goals[slot].second))++height;
        if(ladderGeometry&&ladderGeometry->rungs.count(goals[slot].first)&&
           ladderGeometry->rungs.count(goals[slot].second))height+=2;
        return height;
    };
    std::stable_sort(order.begin(),order.end(),[&](int a,int b){return deploymentHeight(a)<deploymentHeight(b);});
    for(int slot:order){int best=-1,cost=99999;bool swap=false;
        for(size_t j=0;j<teams.size();++j){
            // A touching floor line exposes its end pairs first. Allocate
            // them to low slots instead of locking both ends into top roles.
            if((ladderGeometry||strategy=="BRIDGE")&&j!=0&&j+1!=teams.size())continue;
            // Endpoint teams are safe source candidates. Select the nearest
            // one by the cost below; X ordering is not a river-bank identity.
            const auto&t=teams[j];
            const int c=distance(reports[t.first].position,goals[slot].first)+distance(reports[t.second].position,goals[slot].second);
            const int r=distance(reports[t.second].position,goals[slot].first)+distance(reports[t.first].position,goals[slot].second);
            if(std::min(c,r)<cost){cost=std::min(c,r);best=int(j);swap=r<c;}
        }
        auto t=teams[best];teams.erase(teams.begin()+best);if(swap)std::swap(t.first,t.second);
        assignments.push_back({t.first,t.second,goals[slot].first,goals[slot].second,roles[slot],{},
            ladderGeometry&&ladderGeometry->rungs.count(goals[slot].first),
            ladderGeometry&&ladderGeometry->rungs.count(goals[slot].second)});
    }
    for(auto&t:teams)assignments.push_back({t.first,t.second,reports[t.first].position,reports[t.second].position,"UNUSED_RESOURCE",{}});
    for(size_t i=0;i<assignments.size();++i){auto&a=assignments[i];
        if(!adjacent(a.ga,a.gb)){blocked("generated_pair_not_FCC_adjacent");return;}
        for(const Cell&target:{a.ga,a.gb}){auto it=known.find(target);if(it==known.end()||it->second){blocked("target_unknown_or_obstructed "+cellText(target));return;}}
        for(size_t j=0;j<assignments.size();++j)if(j!=i){const auto&b=assignments[j];
            const bool yellowOnly=ladderGeometry&&b.yellowA&&b.yellowB;
            if(!yellowOnly&&b.gb[2]<a.gb[2]&&(adjacent(a.ga,b.ga)||adjacent(a.ga,b.gb)||adjacent(a.gb,b.ga)||adjacent(a.gb,b.gb)))a.deps.insert(int(j));
            if(a.role=="RUNG"&&b.role.find("RAIL")!=std::string::npos&&(adjacent(a.ga,b.ga)||adjacent(a.ga,b.gb)||adjacent(a.gb,b.ga)||adjacent(a.gb,b.gb)))a.deps.insert(int(j));}
        if(ladderGeometry&&a.yellowA&&a.yellowB){
            for(const auto &row:ladderGeometry->rows){
                if(a.ga[2]!=row.front()[2])continue;
                for(size_t j=0;j<assignments.size();++j){
                    if(j==i)continue;
                    const auto &support=assignments[j];
                    for(const Cell &end:{row.front(),row.back()})
                        if(support.ga==end||support.gb==end)a.deps.insert(int(j));
                }
            }
        }
        if(ladderGeometry){
            for(const auto &row:ladderGeometry->rows){
                if(std::min(a.ga[2],a.gb[2])<=row.front()[2])continue;
                for(size_t j=0;j<assignments.size();++j){
                    if(j==i)continue;
                    const auto &rung=assignments[j];
                    if(rung.yellowA&&rung.yellowB&&rung.ga[2]==row.front()[2])
                        a.deps.insert(int(j));
                }
            }
        }
        if(a.role=="BRIDGE_SPAN"&&knownGaps.count(a.ga)&&knownGaps.count(a.gb)){
            for(size_t j=0;j<assignments.size();++j)if(j!=i){const auto&b=assignments[j];
                bool anchored=!knownGaps.count(b.ga)||!knownGaps.count(b.gb);
                bool touches=adjacent(a.ga,b.ga)||adjacent(a.ga,b.gb)||adjacent(a.gb,b.ga)||adjacent(a.gb,b.gb);
                if(b.role=="BRIDGE_SPAN"&&anchored&&touches)a.deps.insert(int(j));
            }
        }
    }
    std::set<int> dependencyReady;
    bool advanced=true;
    while(advanced){
        advanced=false;
        for(size_t i=0;i<assignments.size();++i){
            if(dependencyReady.count(int(i)))continue;
            const auto &dependencies=assignments[i].deps;
            if(std::all_of(dependencies.begin(),dependencies.end(),
                [&](int index){return dependencyReady.count(index)!=0;})){
                dependencyReady.insert(int(i));advanced=true;
            }
        }
    }
    if(dependencyReady.size()!=assignments.size()){
        blocked("generated_construction_dependency_cycle");return;
    }
    log("SELECT site="+cellText(activeSite)+" measuredHeight="+std::to_string(activeSite[2])+" strategy="+strategy+" reason="+reason+" fullRoute=ONLINE_VALIDATION");
    if(ladderGeometry)log("LADDER_INVENTORY known="+std::to_string(reports.size())+
        " assigned="+std::to_string(goals.size()*2)+" blue="+std::to_string(ladderGeometry->rails.size())+
        " yellow="+std::to_string(ladderGeometry->rungs.size())+" physicalCompletion=UNVERIFIED");
    for(size_t i=0;i<assignments.size();++i)logAssignment(int(i));
    ++epoch;beginStage();visited.clear();positionVisits.clear();
    installedPairs.clear();nativeRoute.clear();attemptedNativePlans.clear();
    recoveryAttempts=0;recovering=false;
    lastInstallationPivot=pivotCount;
    phase="BUILD";reverse=false;publishPlan();
    if(ladderRepair)schedule(CHECK_TEAM,3500000);
    else schedule(NEXT,300000);
}
void AutonomousAssembly::logAssignment(int index)const{
    const auto &a=assignments.at(index);
    log("ASSIGN pair="+std::to_string(index)+" a="+std::to_string(a.a)+" b="+std::to_string(a.b)+
        " role="+a.role+" ga="+cellText(a.ga)+" gb="+cellText(a.gb)+" deps="+std::to_string(a.deps.size()));
}

bool AutonomousAssembly::prepareLadderCheckpoint(const std::vector<FullLadder::Pair> &goals,
        const std::vector<std::string> &roles){
    if(!ladderGeometry||!history.empty())return false;
    std::map<Cell,bID> occupants;
    std::set<bID> available;
    for(const auto &[id,report]:reports){
        occupants.emplace(report.position,id);
        available.insert(id);
    }
    // Preserve every already installed pair. One two-cell rail slot is open.
    remainingRail=-1;
    for(size_t i=0;i<goals.size();++i){
        const auto &[ga,gb]=goals[i];
        auto a=occupants.find(ga),b=occupants.find(gb);
        Assignment team{0,0,ga,gb,roles[i],{},bool(ladderGeometry->rungs.count(ga)),bool(ladderGeometry->rungs.count(gb))};
        if(a!=occupants.end()&&b!=occupants.end()){
            team.a=a->second;team.b=b->second;
            if(!available.erase(team.a)||!available.erase(team.b))return false;
        }else{
            if(a!=occupants.end()||b!=occupants.end()||remainingRail!=-1||roles[i]!="LADDER_RAIL")return false;
            remainingRail=int(i);
        }
        assignments.push_back(team);
    }
    if(remainingRail<0||available.size()<2||available.size()%2)return false;
    // At this checkpoint the first two uninstalled IDs form the scheduled
    // team. Additional adjacent floor pairs are on standby.
    bool first=true;
    while(!available.empty()){
        const bID a=*available.begin();available.erase(a);
        const bID b=*available.begin();available.erase(b);
        const auto &pa=reports.at(a),&pb=reports.at(b);
        if(pa.position[2]||pb.position[2]||!pa.neighbours.count(b)||!pb.neighbours.count(a))return false;
        if(first){
            assignments[remainingRail].a=a;
            assignments[remainingRail].b=b;
            first=false;
        }else assignments.push_back({a,b,pa.position,pb.position,"UNUSED_RESOURCE",{}});
    }
    return true;
}

void AutonomousAssembly::checkLadderTeam(){
    if(motorStatus.size()!=reports.size()){blocked("motor_report_timeout");return;}
    const auto &original=assignments.at(remainingRail);
    bID failed=0;
    for(const auto &[id,healthy]:motorStatus){
        if(healthy)continue;
        if(failed||(id!=original.a&&id!=original.b)){blocked("unsupported_motor_fault_location");return;}
        failed=id;
    }
    if(!failed){schedule(NEXT,1000);return;}
    const bID partnerId=failed==original.a?original.b:original.a;
    const auto linked=[&](bID a,bID b){
        const auto &pa=reports.at(a),&pb=reports.at(b);
        return pa.neighbours.count(b)&&pa.neighbours.at(b)==pb.position&&
               pb.neighbours.count(a)&&pb.neighbours.at(a)==pa.position;
    };
    std::map<bID,Cell> cells;
    for(const auto &[id,pose]:reports)cells[id]=pose.position;
    for(size_t i=0;i<assignments.size();++i){
        const auto &reserve=assignments[i];
        if(reserve.role!="UNUSED_RESOURCE")continue;
        for(bID spare:{reserve.a,reserve.b}){
            const bID stay=spare==reserve.a?reserve.b:reserve.a;
            if(!linked(spare,partnerId)||!linked(failed,stay))continue;
            auto team=original;
            if(failed==team.a)team.a=spare;
            else team.b=spare;
            const auto members=SourceSafety::remainder(cells,sourceSupply,team.a,team.b,adjacent);
            std::vector<Motion> route;
            if(!searchNativeRoute(remainingRail,team,reports,route,true,&members))continue;
            if(std::any_of(route.begin(),route.end(),[&](const Motion &move){return move.pivot==failed;}))continue;
            // Commit the new team only after a complete candidate route exists.
            assignments[remainingRail]=team;
            assignments[i]={failed,stay,cells.at(failed),cells.at(stay),"UNUSED_RESOURCE",{}};
            replacement=spare;
            nativeRoute.assign(route.rbegin(),route.rend());
            ++epoch;
            log("SPARE_ASSIGNED failed="+std::to_string(failed)+" spare="+std::to_string(spare)+
                " partner="+std::to_string(partnerId)+" steps="+std::to_string(route.size()));
            logAssignment(remainingRail);
            logAssignment(int(i));
            publishPlan();
            displayedSpare.store(spare);
            schedule(NEXT,1800000);
            return;
        }
    }
    blocked("no_safe_replacement_available");
}
bool AutonomousAssembly::planNativeRoute(int index){
    std::string state=std::to_string(index);
    for(const auto &[id,report]:reports)
        state+=":"+std::to_string(id)+"@"+cellText(report.position)+":"+std::to_string(report.orientation);
    if(!attemptedNativePlans.insert(state).second)return false;
    std::vector<Motion> route;
    if(!searchNativeRoute(index,assignments[index],reports,route,cityMission))return false;
    std::reverse(route.begin(),route.end());nativeRoute=std::move(route);
    return true;
}
bool AutonomousAssembly::searchNativeRoute(int index,const Assignment &team,
        const std::map<bID,Snapshot> &poses,std::vector<Motion> &route,bool groundedSweep,const std::vector<bID>* explicitSource){
    Motion candidate;candidate.pair=index;
    const auto members=explicitSource?*explicitSource:sourceMembers(candidate,poses);
    std::map<bID,Cell> sourceCells;for(const auto &[id,pose]:poses)sourceCells[id]=pose.position;
    if(!SourceSafety::connected(sourceCells,members,adjacent)){
        log("SOURCE_PLAN_REJECTED pair="+std::to_string(index)+" reason=source_remainder_disconnected");return false;
    }
    const char *executable=std::getenv("CATOMS_NATIVE_PLANNER");
    if(!executable||access(executable,X_OK)!=0)return false;
    const std::string prefix="native-plan-"+std::to_string(epoch)+"-"+std::to_string(++offerRound);
    const std::string requestFile=prefix+".txt",sceneFile=prefix+".xml",resultFile=prefix+".result";
    std::ofstream request(requestFile);
    request<<team.a<<" "<<team.b<<" "<<team.ga[0]<<" "<<team.ga[1]<<" "<<team.ga[2]<<" "
           <<team.gb[0]<<" "<<team.gb[1]<<" "<<team.gb[2]<<"\n";
    request<<"R "<<radioRange<<" 0 0\n";
    if(groundedSweep)request<<"A 1 0 0\n";
    for(bID id:members)request<<"C "<<id<<" 0 0\n";
    for(const auto &[cell,solid]:known)
        request<<(solid?'S':'F')<<" "<<cell[0]<<" "<<cell[1]<<" "<<cell[2]<<"\n";
    for(const auto &cell:knownGaps)request<<"G "<<cell[0]<<" "<<cell[1]<<" "<<cell[2]<<"\n";
    request.close();
    std::ofstream scene(sceneFile);
    scene<<"<world gridSize=\""<<lattice->gridSize[0]<<","<<lattice->gridSize[1]<<","<<lattice->gridSize[2]
         <<"\"><blockList ids=\"MANUAL\" blockSize=\""<<lattice->gridScale[0]<<","<<lattice->gridScale[1]<<","<<lattice->gridScale[2]<<"\">\n";
    for(const auto &[id,report]:poses)
        scene<<"<block id=\""<<id<<"\" position=\""<<report.position[0]<<","<<report.position[1]<<","<<report.position[2]
             <<"\" orientation=\""<<report.orientation<<"\"/>\n";
    scene<<"</blockList></world>\n";scene.close();
    const pid_t child=fork();
    if(child==0){
        setenv("CATOMS_NATIVE_PLAN_INPUT",requestFile.c_str(),1);
        setenv("CATOMS_NATIVE_PLAN_OUTPUT",resultFile.c_str(),1);
        const int output=open((prefix+".log").c_str(),O_WRONLY|O_CREAT|O_TRUNC,0600);
        if(output>=0){dup2(output,STDOUT_FILENO);dup2(output,STDERR_FILENO);close(output);}
        execl(executable,executable,"-t","-c",sceneFile.c_str(),static_cast<char*>(nullptr));
        _exit(127);
    }
    if(child<0){log("NATIVE_PLAN_PROCESS_FAILED");return false;}
    planningPair.store(index);
    log("NATIVE_PLAN_SEARCH pair="+std::to_string(index)+" maxStates=16000");
    int status=0;
    pid_t finished;
    do { finished=waitpid(child,&status,0); } while(finished<0&&errno==EINTR);
    planningPair.store(-1);
    if(finished<0||!WIFEXITED(status)||WEXITSTATUS(status)!=0){
        log("NATIVE_PLAN_PROCESS_FAILED pair="+std::to_string(index));return false;
    }
    std::ifstream result(resultFile);std::string outcome;size_t count=0,states=0;
    result>>outcome>>count>>states;
    if(outcome!="PLAN"||count==0||count>1000){
        log("NATIVE_PLAN_UNAVAILABLE pair="+std::to_string(index)+" result="+outcome);return false;
    }
    for(size_t i=0;i<count;++i){
        Motion motion;int x,y,z;
        motion.pair=index;
        motion.sourceRemainder=members;
        result>>motion.moving>>motion.pivot>>x>>y>>z;motion.source=Cell(x,y,z);
        result>>x>>y>>z>>motion.destinationOrientation;motion.dest=Cell(x,y,z);
        if(!result||(motion.moving!=team.a&&motion.moving!=team.b))return false;
        route.push_back(motion);
    }
    log("NATIVE_PLAN_READY pair="+std::to_string(index)+" steps="+std::to_string(count)+
        " states="+std::to_string(states)+" source=RECEIVED_OBSERVATIONS");
    return true;
}
void AutonomousAssembly::planCityCrossing(){
    if(reports.size()!=40||!explicitEntry||!rootedRadio){
        blocked("city_requires_40_reported_modules_entry_and_rooted_radio");return;
    }
    std::vector<bID> line;
    for(const auto &[id,report]:reports)line.push_back(id);
    std::sort(line.begin(),line.end(),[&](bID a,bID b){
        return reports.at(a).position[0]>reports.at(b).position[0];
    });
    for(size_t i=0;i<line.size();++i){
        const Cell cell=reports.at(line[i]).position;
        if(cell[2]!=0||(i&&!adjacent(cell,reports.at(line[i-1]).position))){
            blocked("city_start_requires_touching_ground_line");return;
        }
    }
    cityPreferredRow=taskEntry[1];
    for(const int offset:{0,-1,1,-2,2})
        if(tryCityCrossingRow(taskEntry[1]+offset,line))return;
    blocked("city_crossing_preflight_exhausted");
}
bool AutonomousAssembly::tryCityCrossingRow(int row,const std::vector<bID> &line){
    const auto rejected=[&](const std::string &why){
        log("CITY_CROSSING_REJECTED row="+std::to_string(row)+" reason="+why);
        return false;
    };
    const auto supported=[&](const Cell &cell){
        const auto found=known.find(cell);
        return found!=known.end()&&!found->second&&cell[2]==0&&!knownGaps.count(cell);
    };
    int near=taskEntry[0];
    while(supported(Cell(near+1,row,0)))++near;
    int far=near+1;
    while(knownGaps.count(Cell(far,row,0)))++far;
    if(far-near!=3||!supported(Cell(near,row,0))||!supported(Cell(far,row,0))){
        return rejected("no_observed_two_cell_river_with_supported_banks");
    }
    log("CITY_CROSSING_CANDIDATE near="+cellText(Cell(near,row,0))+" far="+cellText(Cell(far,row,0)));
    assignments.clear();
    for(size_t i=0;i<line.size();i+=2){
        const bID a=line[i],b=line[i+1];
        assignments.push_back({a,b,reports.at(a).position,reports.at(b).position,
            i<4?"BRIDGE_SPAN":"TRANSIT",{}});
    }
    auto trial=reports;
    std::set<bID> trialSupply;for(const auto &[id,report]:trial)trialSupply.insert(id);
    std::map<bID,std::vector<bID>> trialCohorts;
    cityRoute.clear();
    const auto stage=[&](int index,const Cell &a,const Cell &b){
        auto goal=assignments[index];
        goal.ga=a;goal.gb=b;
        const bID key=std::min(goal.a,goal.b);
        std::map<bID,Cell> sourceCells;for(const auto &[id,pose]:trial)sourceCells[id]=pose.position;
        if(!trialCohorts.count(key))trialCohorts[key]=SourceSafety::remainder(sourceCells,trialSupply,goal.a,goal.b,adjacent);
        std::vector<bID> members;for(bID id:trialCohorts.at(key))if(trialSupply.count(id))members.push_back(id);
        std::vector<Motion> moves;
        if(!searchNativeRoute(index,goal,trial,moves,true,&members))return false;
        for(const auto &move:moves){
            auto &pose=trial.at(move.moving);
            if(pose.position!=move.source)return false;
            pose.position=move.dest;
            pose.orientation=move.destinationOrientation;
        }
        cityRoute.insert(cityRoute.end(),moves.begin(),moves.end());
        trialSupply.erase(goal.a);trialSupply.erase(goal.b);
        return true;
    };
    if(!stage(0,Cell(near,row,0),Cell(near+1,row,0))||
       !stage(1,Cell(far-1,row,0),Cell(far,row,0))){
        return rejected("city_bridge_native_preflight_failed");
    }
    cityBridgeEnd=cityRoute.size();
    const int parkingX=far+2;
    for(int i=0;i<18;++i){
        const int y=i<9?row+3+2*i:row-4-2*(i-9);
        const Cell a(parkingX,y,0),b(parkingX,y+1,0);
        if(!supported(a)||!supported(b)||!stage(19-i,a,b)){
            return rejected("city_far_bank_transit_preflight_failed pair="+std::to_string(19-i));
        }
    }
    cityRecoveryStart=cityRoute.size();
    if(!stage(0,Cell(parkingX,row+1,0),Cell(parkingX,row+2,0))||
       !stage(1,Cell(parkingX,row-1,0),Cell(parkingX,row,0))){
        return rejected("city_bridge_recovery_native_preflight_failed");
    }
    for(const auto &[id,pose]:trial)if(pose.position[0]<far||!supported(pose.position)){
        return rejected("city_preflight_strands_module robot="+std::to_string(id));
    }
    cityNearBank=near;cityFarBank=far;cityCrossingRow=row;cityNext=0;
    taskEntry=Cell(taskEntry[0],row,taskEntry[2]);
    log("RIVER_DETECTED near="+cellText(Cell(near,row,0))+" far="+cellText(Cell(far,row,0)));
    strategy="BRIDGE";phase="BUILD";reason="Observed river blocks floor; native crossing and recovery preflight passed";
    log("CITY_PREFLIGHT_VERIFIED modules=40 pairs=20 pivots="+std::to_string(cityRoute.size())+
        " bridgePivots="+std::to_string(cityBridgeEnd));
    ++epoch;beginStage();publishPlan();schedule(NEXT,1000000);
    return true;
}
void AutonomousAssembly::advanceCityCrossing(){
    if(cityNext==cityBridgeEnd){
        log("CITY_BRIDGE_COMPLETED");
        reason="Bridge installed; crossing with permanent pairs";
    }
    if(cityNext==cityRecoveryStart){
        log("CITY_BRIDGE_RECOVERY_STARTED");
        reason="Transit pairs are across; recovering bridge from near end";
    }
    if(cityNext==cityRoute.size()){
        for(const auto &[id,report]:reports)if(report.position[0]<cityFarBank||
            report.position[2]!=0||knownGaps.count(report.position)){
            blocked("city_far_bank_checkpoint_failed robot="+std::to_string(id));return;
        }
        log("CITY_FAR_BANK_VERIFIED modules="+std::to_string(reports.size()));
        cityCrossed=true;taskEntry=Cell(cityFarBank+3,taskEntry[1],0);
        phase="REASSESS";reason="All Catoms recovered on far bank; surveying building";
        radio(STATUS,0,{},SENSE);schedule(DECIDE,FullCollectionWindow);
        return;
    }
    Motion move=cityRoute[cityNext];
    move.sourceRemainder=sourceMembers(move,reports);
    if(reports.at(move.moving).position!=move.source||!modelSafe(move)||!detachGraphSafe(move)){
        blocked("city_preflight_diverged step="+std::to_string(cityNext));return;
    }
    ++cityNext;
    activePair=move.pair;move.sourceOrientation=reports.at(move.moving).orientation;
    move.tx=++transaction;grant(move);
}
void AutonomousAssembly::nextAction(){
    if(phase=="BLOCKED"||inFlight||heldForObstacle)return;
    if(cityMission&&!cityCrossed){advanceCityCrossing();return;}
    if(recovering&&history.size()==recoveryHistorySize){
        recovering=false;reverse=false;
        log("LADDER_BACKTRACK_RESUME attempts="+std::to_string(recoveryAttempts));
    }
    if(reverse){if(history.size()==reverseUntil){
            bool restored=true;
            if(fullReturn){
                phase="VERIFY_RETURN";verificationAfter=scheduler->now();
                reason="All recorded moves reversed; collecting fresh original-pose and connector reports";
                radio(STATUS,0,{});radio(STATUS,0,{},SENSE);schedule(VERIFY_RETURN,(requireFullLadder||rootedRadio)?FullCollectionWindow:2000000);return;
            }
            for(const auto &[id,pose]:stageInitial){auto current=reports.find(id);restored=restored&&current!=reports.end()&&current->second.position==pose.position&&current->second.orientation==pose.orientation;}
            if(!restored){blocked("stage_restoration_mismatch");return;}
            log("RESTORATION scope=STAGE exact=1");reverse=false;phase="REASSESS";reports.clear();known.clear();knownGaps.clear();sites.clear();++epoch;radio(STATUS,0,{},SENSE);sense();schedule(DECIDE,(requireFullLadder||rootedRadio)?FullCollectionWindow:2000000);return;}
        if(history.size()<reverseUntil){blocked("reverse_history_boundary_invalid");return;}
        auto inverse=MissionHistory::exactInverseMotion(history.back(),MissionHistory::pairIndexFor(assignments,history.back().moving),++transaction);
        if(!inverse){blocked("reverse_pose_or_pair_invalid");return;}
        inverse->replay=true;
        activePair=inverse->pair;grant(*inverse);return;}
    bool all=true;std::vector<int> eligible;
    for(size_t i=0;i<assignments.size();++i){
        if((requireFullLadder&&installedPairs.count(int(i)))||pairComplete(int(i)))continue;
        all=false;bool ready=true;
        for(int d:assignments[i].deps)
            ready=ready&&((requireFullLadder&&installedPairs.count(d))||pairComplete(d));
        if(ready)eligible.push_back(int(i));
    }
    if(all){
        phase="VERIFY";reason="targets occupied; collecting fresh two-ended physical connector reports";
        verificationAfter=scheduler->now();radio(STATUS,0,{});radio(STATUS,0,{},SENSE);schedule(VERIFY_CONSTRUCTION,(requireFullLadder||rootedRadio)?FullCollectionWindow:2000000);
        return;}
    if(eligible.empty()){blocked("dependency_deadlock");return;}
    if(!nativeRoute.empty()||((requireFullLadder||strategy=="BRIDGE")&&std::getenv("CATOMS_NATIVE_PLANNER"))){
        if(nativeRoute.empty()){
            for(int index:eligible)if(planNativeRoute(index))break;
        }
        if(!nativeRoute.empty()){
            Motion move=nativeRoute.back();
            if(reports.at(move.moving).position==move.source&&modelSafe(move)&&detachGraphSafe(move)){
                nativeRoute.pop_back();activePair=move.pair;
                move.sourceOrientation=reports.at(move.moving).orientation;
                move.tx=++transaction;grant(move);return;
            }
            log("NATIVE_PLAN_INVALIDATED reason=changed_or_unsafe_live_state");
            nativeRoute.clear();
        }
    }
    offers.clear();
    Motion query;query.tx=++offerRound;
    if(requireFullLadder){
        auto p=std::make_shared<Packet>(QUERY);
        p->origin=self->blockId;p->seq=++sequence;p->sent=scheduler->now();
        p->epoch=epoch;p->motion=query;
        p->eligiblePairs=std::make_shared<const std::vector<int>>(std::move(eligible));
        receive(p,nullptr);
    }else for(int pair:eligible)radio(QUERY,0,query,pair);
    schedule(CHOOSE,rootedRadio?1000000:300000,offerRound);
}
void AutonomousAssembly::verifyConstruction(){
    for(const auto&r:reports){
        if(r.second.time<verificationAfter){blocked("final_connector_report_timeout robot="+std::to_string(r.first));return;}
        for(const auto&other:reports)if(r.first!=other.first&&adjacent(r.second.position,other.second.position)){
            auto connection=r.second.neighbours.find(other.first);
            if(connection==r.second.neighbours.end()||connection->second!=other.second.position){blocked("final_physical_connector_missing endpoint="+std::to_string(r.first)+" neighbour="+std::to_string(other.first));return;}
        }
    }
    for(size_t i=0;i<assignments.size();++i)if(!pairComplete(int(i))){blocked("final_pair_target_mismatch");return;}
    std::set<bID> grounded;std::queue<bID> queue;
    for(const auto&r:reports)if(r.second.position[2]==0&&!knownGaps.count(r.second.position)){grounded.insert(r.first);queue.push(r.first);}
    while(!queue.empty()){
        auto id=queue.front();queue.pop();
        for(const auto&edge:reports.at(id).neighbours)if(reports.count(edge.first)&&!grounded.count(edge.first)){
            grounded.insert(edge.first);queue.push(edge.first);
        }
    }
    if(grounded.size()!=reports.size()){blocked("final_physical_graph_not_grounded");return;}
    if(strategy=="LADDER"){
        if(!ladderGeometry){blocked("missing_full_ladder_geometry");return;}
        std::map<Cell,bool> actual;
        std::map<Cell,bID> occupants;
        const Cell foot=ladderGeometry->railCells[0].front();
        const int facing=ladderGeometry->railCells[1].front()[0]>foot[0]?1:-1;
        for(const auto &[id,report]:reports){
            const Cell &cell=report.position;
            const int level=cell[2];
            if(level<0||level>=int(ladderGeometry->railCells[0].size()))continue;
            const Cell rail=ladderGeometry->railCells[0][level];
            const int acrossX=(cell[0]-rail[0])*facing;
            if(acrossX<0||acrossX>4||cell[1]!=rail[1])continue;
            if(!(report.color==RailBlue)&&!(report.color==RungYellow)){blocked("unexpected_full_ladder_color");return;}
            actual.emplace(cell,report.color==RungYellow);occupants.emplace(cell,id);
        }
        auto connected=[&](const Cell &a,const Cell &b){
            const auto &neighbours=reports.at(occupants.at(a)).neighbours;
            const auto link=neighbours.find(occupants.at(b));
            return link!=neighbours.end()&&link->second==b;
        };
        if(!FullLadder::verify(*ladderGeometry,actual,connected)){blocked("full_ladder_occupancy_or_connector_mismatch");return;}
        for(const auto &rail:ladderGeometry->railCells){
            if(rail.front()[2]!=0||knownGaps.count(rail.front())){
                blocked("full_ladder_base_not_grounded");return;
            }
            bool contact=false;
            for(const Cell &delta:{Cell(1,0,0),Cell(-1,0,0),Cell(0,1,0),Cell(0,-1,0)}){
                const auto solid=known.find(rail.back()+delta);
                if(solid!=known.end()&&solid->second){contact=true;break;}
            }
            if(!contact){blocked("full_ladder_missing_landing_contact");return;}
        }
        // Independent acceptance check against the rendered house envelope.
        // The planner continues to consume only reported FCC terrain samples.
        const double radius=lattice->gridScale[0]/2.0;
        const double tolerance=radius*0.001;
        const auto leftTip=lattice->gridToWorldPosition(ladderGeometry->railCells[0].back());
        const auto rightTip=lattice->gridToWorldPosition(ladderGeometry->railCells[1].back());
        bool sameRoof=false;
        for(const auto &box:SceneAdapter::solids){
            const auto bounds=SceneAdapter::buildingBounds(box,*lattice);
            const auto &lower=bounds.first;
            const auto &upper=bounds.second;
            const auto touchesRoofFace=[&](const Vector3D &tip){
                return std::abs(lower[1]-tip[1]-radius)<=tolerance &&
                    tip[0]>=lower[0] && tip[0]<=upper[0] &&
                    tip[2]<=upper[2] && upper[2]-tip[2]<=radius;
            };
            for(const auto &[cell,isRung]:actual){
                const auto center=lattice->gridToWorldPosition(cell);
                double distanceSquared=0;
                for(int axis=0;axis<3;++axis){
                    const double distance=center[axis]-std::clamp(double(center[axis]),double(lower[axis]),double(upper[axis]));
                    distanceSquared+=distance*distance;
                }
                if(std::sqrt(distanceSquared)<radius-tolerance){
                    blocked("full_ladder_penetrates_house cell="+cellText(cell));return;
                }
            }
            if(touchesRoofFace(leftTip)&&touchesRoofFace(rightTip)){
                sameRoof=true;
                log("ROOF_WORLD_CONTACT leftGap="+std::to_string(lower[1]-leftTip[1]-radius)+
                    " rightGap="+std::to_string(lower[1]-rightTip[1]-radius)+
                    " roofZ="+std::to_string(upper[2]));
            }
        }
        if(!sameRoof){blocked("full_ladder_tips_do_not_contact_same_house_roof");return;}
        const auto front=ladderFrontView(*ladderGeometry,*lattice);
        const Vector3D right(-front.outward[1],front.outward[0],0);
        const auto project=[&](const Cell &cell){
            const auto offset=lattice->gridToWorldPosition(cell)-front.target;
            const double scale=front.distance/(front.distance-offset*front.outward)/(2*radius);
            return std::make_pair((offset*right)*scale,offset[2]*scale);
        };
        const auto range=[&](const auto &cells,bool horizontal){
            double lo=1e9,hi=-1e9;
            for(const auto &cell:cells){
                const auto point=project(cell);
                const double value=horizontal?point.first:point.second;
                lo=std::min(lo,value);hi=std::max(hi,value);
            }
            return hi-lo;
        };
        const double left=range(ladderGeometry->railCells[0],true);
        const double rightRail=range(ladderGeometry->railCells[1],true);
        double rung=0;
        for(const auto &row:ladderGeometry->rows)rung=std::max(rung,range(row,false));
        log("LADDER_FRONT_PROJECTION leftRailDiameters="+std::to_string(left)+
            " rightRailDiameters="+std::to_string(rightRail)+" rungDiameters="+std::to_string(rung));
        if(std::max({left,rightRail,rung})>=0.20){blocked("ladder_front_projection_outside_tolerance");return;}
        if(ladderRepair&&replacement){
            const auto &team=assignments.at(remainingRail);
            const auto &dest=team.a==replacement?team.ga:team.gb;
            if(reports.at(replacement).position!=dest){blocked("replacement_slot_mismatch");return;}
            log("SPARE_ATTACHED spare="+std::to_string(replacement)+" dest="+cellText(dest));
        }
        if(ladderRepair)displayedRepairComplete.store(true);
        log("LADDER_COMPLETE assembled="+std::to_string(actual.size())+" rails="+std::to_string(ladderGeometry->rails.size())+
            " yellow="+std::to_string(ladderGeometry->rungs.size())+" rungs=4 landingContacts=2 known="+std::to_string(reports.size()));
    }
    log("FINAL_CONNECTOR_CHECK freshReports="+std::to_string(reports.size())+" bothEndpoints=VERIFIED groundedPhysicalGraph=VERIFIED mechanics=NOT_PROVEN");
    phase="WAIT_PURPOSE";reason=verifyTravelerRoute?"Construction verified; checking traveler access route":"Construction verified; U: Operator confirms current structure used and cleared";
    updateOutcome(verifyTravelerRoute?3:0);
    log("VERIFY strategy="+strategy+" targetMatched=1 pivots="+std::to_string(pivotCount)+" purpose="+(verifyTravelerRoute?"WAIT_ROUTE_PROBE":"WAIT_EXTERNAL_INPUT"));radio(STATUS,0,{});
    if(verifyTravelerRoute)schedule(TRAVELER_PROBE,3000000);
    else if(std::getenv("CATOMS_TEST_COMPLETE_PURPOSE"))schedule(EXTERNAL_COMPLETE,500000);
    if(std::getenv("CATOMS_TEST_DETACH_WHILE_IN_USE"))schedule(EXTERNAL_RESTORE,250000);
    if(GlutContext::GUIisEnabled)schedule(LISTEN_FOR_USER,500000);
}
void AutonomousAssembly::updateAssignmentColor(){
    if(motorDisabled){self->setColor(RED);return;}
    for(const auto &a:assignments)if(a.a==self->blockId||a.b==self->blockId){
        if(ladderRepair&&a.role=="UNUSED_RESOURCE"){self->setColor(Color(150,160,176));return;}
        if(replacement==self->blockId&&self->position!=a.ga&&self->position!=a.gb){
            self->setColor(Color(0,230,175));return;
        }
        const bool yellow=a.role=="RUNG"||(self->position==a.ga?a.yellowA:self->position==a.gb?a.yellowB:
                                          self->blockId==a.a?a.yellowA:a.yellowB);
        self->setColor(a.role=="BRIDGE_SPAN"?BridgeOrange:yellow?RungYellow:RailBlue);
        return;
    }
}
void AutonomousAssembly::collectOffer(int index,int round){
    if(phase!="BUILD"||self->getState()!=BuildingBlock::State::ALIVE)return;
    if(index<0||index>=int(assignments.size()))return;
    const auto&a=assignments[index];if(self->blockId!=a.a&&self->blockId!=a.b)return;
    partner=self->blockId==a.a?a.b:a.a;
    auto candidates=Catoms3DMotionEngine::getAllRotationsForModule(self);
    int offered=0, pairRejected=0, terrainRejected=0, supportRejected=0;
    for(auto candidate:candidates){
        auto rotation=candidate.second;rotation.init(static_cast<Catoms3DGlBlock*>(self->ptrGlBlock)->mat);Cell dest;short orientation;rotation.getFinalPositionAndOrientation(dest,orientation);
        if(!reports.count(partner)||!adjacent(dest,reports.at(partner).position)){++pairRejected;continue;}
        if(!nativeTerrainClear(rotation,self->position,dest)){++terrainRejected;continue;}
        Motion m{self->blockId,rotation.pivot->blockId,self->position,dest,round,index};
        m.destinationOrientation=orientation;m.sourceOrientation=self->orientationCode;
        if(!detachGraphSafe(m)){++supportRejected;continue;}
        if(std::getenv("CATOMS_TEST_STALE_OFFERS")){Motion stale=m;stale.tx=round-1;radio(OFFER,coordinator,stale,index);}
        radio(OFFER,coordinator,m,index);++offered;
    }
    log("LOCAL_OFFERS robot="+std::to_string(self->blockId)+" pair="+std::to_string(index)+" native="+std::to_string(candidates.size())+" accepted="+std::to_string(offered)+
        " pair_rejected="+std::to_string(pairRejected)+" terrain_rejected="+std::to_string(terrainRejected)+" support_rejected="+std::to_string(supportRejected));
}
void AutonomousAssembly::grant(const Motion&m){
    if(ladderRepair&&((motorStatus.count(m.moving)&&!motorStatus.at(m.moving))||
                     (motorStatus.count(m.pivot)&&!motorStatus.at(m.pivot)))){
        blocked("disabled_motor_cannot_move_or_support");return;
    }
    pending=m;
    if(!reverse){pending.sourceRemainder=sourceMembers(pending,reports);pending.sourceOrientation=reports.at(m.moving).orientation;}
    bID displayPartner=0;
    if(pending.pair>=0&&pending.pair<int(assignments.size())){
        const auto &team=assignments[pending.pair];
        displayPartner=pending.moving==team.a?team.b:team.a;
    }
    liveSafety.begin(displayKey(epoch,pending),pending.moving,
        displayPartner,pending.pivot,pending.pair,
        std::vector<unsigned>(pending.sourceRemainder.begin(),pending.sourceRemainder.end()));
    const bool connected=sourceSafe(pending);
    displayCheck(epoch,pending,LiveSafety::Check::Source,connected?LiveSafety::State::Pass:LiveSafety::State::Blocked,
        pending.sourceRemainder.empty()?"No undeployed source remains":
        std::to_string(pending.sourceRemainder.size())+" source Catoms: "+(connected?"connected after pair leaves":"would disconnect"));
    if(!connected){blocked("source_remainder_disconnected");return;}
    if(pending.sourceOrientation<0||pending.sourceOrientation>=24||pending.destinationOrientation<0||pending.destinationOrientation>=24){blocked("motion_orientation_unresolved");return;}
    if(holdForObstacle(pending))return;
    std::string members;for(bID id:pending.sourceRemainder)members+=(members.empty()?"":",")+std::to_string(id);
    log("SOURCE_REMAINDER tx="+std::to_string(m.tx)+" members="+(members.empty()?"-":members)+" connected=1");
    inFlight=true;updateOutcome(3);radio(GRANT,m.moving,pending,activePair);schedule(WATCHDOG,2000000,m.tx);
}
bool AutonomousAssembly::holdForObstacle(const Motion &move){
    const auto &config=SceneAdapter::obstacle;
    if(!config||reverse||pivotCount<config->afterPivots||move.dest!=config->blocking)return false;
    auto state=SceneAdapter::readObstacle();
    if(state.phase!=ObstaclePhase::Parked)return false;
    const auto key=displayKey(epoch,move);
    if(inFlight||!SceneAdapter::obstacleSweepClear(config->parked,config->blocking)){
        displayCheck(epoch,move,LiveSafety::Check::Collision,LiveSafety::State::Blocked,"Barrier cannot clear the stationary Catoms or scenery");
        blocked("moving_obstacle_sweep_unsafe");
        return true;
    }

    // Reserve the proposed pivot before GRANT. A cancelled proposal never
    // receives endpoint approvals and never enters the return journal.
    heldForObstacle=move;
    state.phase=ObstaclePhase::Entering;
    state.frame=0;
    SceneAdapter::writeObstacle(state);
    liveSafety.stage(key,"Barrier entering route");
    displayCheck(epoch,move,LiveSafety::Check::Collision,LiveSafety::State::Wait,"Barrier crossing while Catoms are stationary");
    log("OBSTACLE_ENTER tx="+std::to_string(move.tx)+" parked="+cellText(config->parked)+" dest="+cellText(move.dest));
    schedule(OBSTACLE_TICK,Time(config->travelMs)*1000/ObstacleFrames);
    return true;
}
void AutonomousAssembly::advanceObstacle(){
    if(!heldForObstacle)return;
    const auto move=*heldForObstacle;
    const auto key=displayKey(epoch,move);
    const auto &config=*SceneAdapter::obstacle;
    auto state=SceneAdapter::readObstacle();
    const Time frameDelay=Time(config.travelMs)*1000/ObstacleFrames;
    constexpr Time ObservationPoll=50000;

    if(state.travelling()){
        if(++state.frame<ObstacleFrames){
            SceneAdapter::writeObstacle(state);
            schedule(OBSTACLE_TICK,frameDelay);
            return;
        }
        const bool blocking=state.phase==ObstaclePhase::Entering;
        state.phase=blocking?ObstaclePhase::ObserveBlocked:ObstaclePhase::ObserveClear;
        ++state.revision;
        SceneAdapter::writeObstacle(state);
        obstacleObservationDeadline=scheduler->now()+FullCollectionWindow;
        liveSafety.stage(key,blocking?"Checking the occupied route":"Checking the cleared route");
        displayCheck(epoch,move,LiveSafety::Check::Collision,LiveSafety::State::Wait,"Waiting for a fresh terrain report from the moving Catom");
        radio(STATUS,move.moving,{},SENSE_OBSTACLE);
        schedule(OBSTACLE_TICK,ObservationPoll);
        return;
    }

    if(state.phase==ObstaclePhase::Holding){
        if(config.persistent()){
            heldForObstacle.reset();
            displayCheck(epoch,move,LiveSafety::Check::Collision,LiveSafety::State::Blocked,"Destination occupied. Original move cancelled");
            log("OBSTACLE_CANCEL tx="+std::to_string(move.tx)+" pair="+std::to_string(move.pair)+
                " dest="+cellText(move.dest)+" pivots="+std::to_string(pivotCount));
            if(config.response==ObstacleResponse::Stop){
                blocked("persistent_obstacle_stop_only");
                return;
            }
            rerouteAroundObstacle(move);
            return;
        }
        if(SceneAdapter::guidedObstacle()&&!SceneAdapter::obstacleReleaseRequested.exchange(false)){
            schedule(OBSTACLE_TICK,100000);
            return;
        }
        if(!SceneAdapter::obstacleSweepClear(config.blocking,config.parked)){
            displayCheck(epoch,move,LiveSafety::Check::Collision,LiveSafety::State::Blocked,"Barrier return path is obstructed");
            blocked("moving_obstacle_sweep_unsafe");
            return;
        }
        state.phase=ObstaclePhase::Retracting;
        state.frame=0;
        SceneAdapter::writeObstacle(state);
        liveSafety.stage(key,"Barrier leaving route");
        displayCheck(epoch,move,LiveSafety::Check::Collision,LiveSafety::State::Wait,"Waiting for barrier to clear");
        log("OBSTACLE_RETRACT tx="+std::to_string(move.tx)+" dest="+cellText(move.dest));
        schedule(OBSTACLE_TICK,frameDelay);
        return;
    }

    const bool blocking=state.phase==ObstaclePhase::ObserveBlocked;
    if(!blocking&&state.phase!=ObstaclePhase::ObserveClear)return;
    const auto report=reports.find(move.moving);
    const auto parked=known.find(config.parked);
    const auto destination=known.find(config.blocking);
    const bool fresh=report!=reports.end()&&report->second.obstacleRevision==state.revision&&
        parked!=known.end()&&destination!=known.end()&&
        obstacleTerrain[config.parked].revision==state.revision&&
        obstacleTerrain[config.blocking].revision==state.revision;
    if(!fresh){
        if(scheduler->now()>=obstacleObservationDeadline){
            displayCheck(epoch,move,LiveSafety::Check::Collision,LiveSafety::State::Blocked,"Fresh barrier observations timed out");
            blocked("moving_obstacle_observation_timeout");
        }else schedule(OBSTACLE_TICK,ObservationPoll);
        return;
    }
    if(parked->second==blocking||destination->second!=blocking){
        displayCheck(epoch,move,LiveSafety::Check::Collision,LiveSafety::State::Blocked,"Barrier report did not match the expected occupied cells");
        blocked("moving_obstacle_observation_mismatch");
        return;
    }
    const auto evidence=" tx="+std::to_string(move.tx)+" revision="+std::to_string(state.revision)+
        " observer="+std::to_string(move.moving)+" dest="+cellText(move.dest);
    if(blocking){
        state.phase=ObstaclePhase::Holding;
        SceneAdapter::writeObstacle(state);
        liveSafety.stage(key,"Waiting for barrier");
        displayCheck(epoch,move,LiveSafety::Check::Collision,LiveSafety::State::Wait,"Moving barrier occupies the destination");
        log("OBSTACLE_WAIT"+evidence+" occupied=1");
        const bool manual=SceneAdapter::guidedObstacle()&&!config.persistent();
        schedule(OBSTACLE_TICK,manual?100000:Time(config.holdMs)*1000);
        return;
    }
    if(report->second.position!=move.source||report->second.orientation!=move.sourceOrientation||
       !sweepKnown(move.source,move.dest)||!modelSafe(move)||!detachGraphSafe(move)){
        displayCheck(epoch,move,LiveSafety::Check::Collision,LiveSafety::State::Blocked,"Route needs a new safe movement plan");
        blocked("moving_obstacle_resume_revalidation_failed");
        return;
    }
    state.phase=ObstaclePhase::Finished;
    SceneAdapter::writeObstacle(state);
    heldForObstacle.reset();
    liveSafety.stage(key,"Route clear; checking the next pivot");
    displayCheck(epoch,move,LiveSafety::Check::Collision,LiveSafety::State::Wait,"Fresh reports clear; awaiting native checks and approvals");
    log("OBSTACLE_RESUME"+evidence+" occupied=0");
    grant(move);
}
void AutonomousAssembly::rerouteAroundObstacle(const Motion &cancelled){
    // The river convoy has intermediate waypoints in a joint preflight plan.
    // Its initial assignments are not valid destinations for a local detour.
    if(cityMission&&!cityCrossed){
        blocked("persistent_obstacle_during_city_crossing");
        return;
    }
    const auto &observer=reports.at(cancelled.moving);
    auto state=SceneAdapter::readObstacle();
    if(inFlight||reverse||observer.position!=cancelled.source||observer.orientation!=cancelled.sourceOrientation||
       observer.obstacleRevision!=state.revision||!known.at(cancelled.dest)||!sourceSafe(cancelled)){
        blocked("obstacle_replan_checkpoint_changed");
        return;
    }
    const auto &team=assignments.at(cancelled.pair);
    const auto oldSteps=nativeRoute.size()+1;
    nativeRoute.clear();
    attemptedNativePlans.clear();
    offers.clear();
    liveSafety.stage(displayKey(epoch,cancelled),"Searching for a safe detour");
    log("OBSTACLE_REPLAN tx="+std::to_string(cancelled.tx)+" pair="+std::to_string(cancelled.pair)+
        " revision="+std::to_string(state.revision)+" ga="+cellText(team.ga)+" gb="+cellText(team.gb)+
        " discardedSteps="+std::to_string(oldSteps));
    if(team.ga==cancelled.dest||team.gb==cancelled.dest){
        blocked("persistent_obstacle_occupies_required_target");
        return;
    }
    std::vector<Motion> route;
    if(!searchNativeRoute(cancelled.pair,team,reports,route,true,&cancelled.sourceRemainder)){
        blocked("no_safe_detour_found_within_search_limit");
        return;
    }
    Cell a=reports.at(team.a).position,b=reports.at(team.b).position;
    const auto midpoint=[&](){
        return 0.5*(lattice->gridToWorldPosition(a)+lattice->gridToWorldPosition(b));
    };
    state.detour.push_back(midpoint());
    for(const auto &step:route){
        auto &position=step.moving==team.a?a:b;
        if(position!=step.source||step.dest==cancelled.dest||!sweepKnown(step.source,step.dest)){
            blocked("obstacle_detour_invalid_step");
            return;
        }
        position=step.dest;
        state.detour.push_back(midpoint());
    }
    if(!((a==team.ga&&b==team.gb)||(a==team.gb&&b==team.ga))||
       !modelSafe(route.front())||!detachGraphSafe(route.front())){
        blocked("obstacle_detour_revalidation_failed");
        return;
    }
    // Normal dispatch gives each replacement a new transaction, all live
    // checks, and its own inverse certificate after confirmed attachment.
    nativeRoute.assign(route.rbegin(),route.rend());
    state.phase=ObstaclePhase::Detour;
    SceneAdapter::writeObstacle(state);
    reason="Barrier remains in place. Following a new route to the same goal";
    log("OBSTACLE_DETOUR cancelledTx="+std::to_string(cancelled.tx)+" pair="+std::to_string(cancelled.pair)+
        " steps="+std::to_string(route.size())+" firstDest="+cellText(route.front().dest)+
        " ga="+cellText(a)+" gb="+cellText(b));
    schedule(NEXT,stepDelay);
}
void AutonomousAssembly::beginApproval(const Motion&m){
    if(phase=="BLOCKED")return;
    if(motorDisabled){blocked("disabled_motor_cannot_move");return;}
    pending=m;partnerAck=supportAck=false;inFlight=true;dispatchQueued=false;
    for(const auto&a:assignments)if(a.a==self->blockId||a.b==self->blockId)partner=a.a==self->blockId?a.b:a.a;
    detachPending=0;pendingDetach.clear();releasedConnections.clear();nativeStarted=false;
    // Additional external contacts can inhibit the engine's reverse pivot.
    // Check support/clearance first, then release by consent, query the native
    // engine, and restore these exact physical links if it rejects the pivot.
    const bool sourceMatches=self->position==m.source&&self->orientationCode==m.sourceOrientation;
    const bool sweepClear=sweepKnown(m.source,m.dest);
    const bool destinationSupported=modelSafe(m);
    const bool detachmentSupported=detachGraphSafe(m);
    if(!sweepClear)displayCheck(epoch,m,LiveSafety::Check::Collision,LiveSafety::State::Blocked,"Unknown or obstructed terrain sweep");
    else displayCheck(epoch,m,LiveSafety::Check::Collision,LiveSafety::State::Wait,"Terrain known; checking native clearance");
    if(!destinationSupported||!detachmentSupported){
        if(!sourceSafe(m))displayCheck(epoch,m,LiveSafety::Check::Source,LiveSafety::State::Blocked,"Remaining source is disconnected");
        displayCheck(epoch,m,LiveSafety::Check::Pivot,LiveSafety::State::Blocked,"Support or pair geometry validation refused");
    }else displayCheck(epoch,m,LiveSafety::Check::Pivot,LiveSafety::State::Wait,"Ground paths checked; awaiting pivot consent");
    if(!sourceMatches||!sweepClear||!destinationSupported||!detachmentSupported){
        log("DETACH_VALIDATION_FAILED tx="+std::to_string(m.tx)+
            " source="+cellText(m.source)+" actual="+cellText(self->position)+" dest="+cellText(m.dest)+
            " sweepKnown="+std::to_string(sweepClear)+" groundedDestination="+std::to_string(destinationSupported)+
            " groundedDetachment="+std::to_string(detachmentSupported)+" reports="+std::to_string(reports.size())+
            " knownCells="+std::to_string(known.size()));
        blocked("pre_detachment_clearance_or_support_validation_failed");return;
    }
    approvedParticipants.clear();
    for(bID id:std::set<bID>{self->blockId,partner,m.pivot}){
        auto pose=reports.find(id);
        if(pose==reports.end()){blocked("participant_report_missing");return;}
        approvedParticipants[id]={pose->second.position,pose->second.orientation};
    }
    // Reverse releases only external connectors after explicit endpoint consent.
    // A permanent partner or the recorded pivot is never opened here.
    if(reverse||m.tx>0) {
        std::vector<bID> release;
        for(int f=0;f<12;++f){auto*link=self->getInterface(f);if(link->connectedInterface){bID id=link->getConnectedBlockId();if(id!=partner&&id!=m.pivot)release.push_back(id);}}
        pendingDetach.insert(release.begin(),release.end());detachPending=int(pendingDetach.size());
        if(detachPending&&!detachGraphSafe(m)){blocked("external_detachment_would_remove_ground_path");return;}
        for(bID id:release)physical(DETACH_REQUEST,id);
    }
    if(detachPending==0)prepareRotation();
    schedule(WATCHDOG,1500000,m.tx);
}
void AutonomousAssembly::prepareRotation(){
    const auto&m=pending;
    if(!releasedConnections.empty()&&std::getenv("CATOMS_TEST_REJECT_AFTER_RELEASE")){
        blocked("injected_native_rejection_after_external_release");return;
    }
    if(!findRotation(m)){
        displayCheck(epoch,m,LiveSafety::Check::Collision,LiveSafety::State::Blocked,"Native clearance or pose revalidation refused");
        blocked("native_grant_revalidation_failed source="+cellText(self->position)+" target="+cellText(m.dest)+" pivot="+std::to_string(m.pivot));return;
    }
    displayCheck(epoch,m,LiveSafety::Check::Collision,LiveSafety::State::Pass,"Native rotation and modeled terrain clear");
    liveSafety.stage(displayKey(epoch,m),"Waiting for physical approvals");
    physical(PARTNER_REQUEST,partner);physical(SUPPORT_REQUEST,m.pivot);
}
bool AutonomousAssembly::findRotation(const Motion&m){
    pendingRotation.reset();
    if(motorDisabled)return false;
    if(self->position!=m.source||self->orientationCode!=m.sourceOrientation||self->getState()!=BuildingBlock::ALIVE)return false;
    std::optional<ExactRotation> replay;
    if(m.replay){
        if(!m.inverseRotation||!m.postScene||m.postScene->size()!=reports.size()||!lattice->isInGrid(m.dest)||!lattice->isFree(m.dest))return false;
        for(const auto &[id,pose]:*m.postScene){auto report=reports.find(id);if(report==reports.end()||report->second.position!=pose.first||report->second.orientation!=pose.second)return false;}
        replay.emplace(*m.inverseRotation);replay->prepare(static_cast<Catoms3DGlBlock*>(self->ptrGlBlock)->mat);
        Cell endpoint;short orientation;replay->getFinalPositionAndOrientation(endpoint,orientation);
        if(!replay->mobile||replay->mobile->blockId!=m.moving||!replay->pivot||replay->pivot->blockId!=m.pivot||endpoint!=m.dest||orientation!=m.destinationOrientation||!nativeTerrainClear(*replay,m.source,m.dest))return false;
        // The exact inverse is not always re-enumerated by this simulator's
        // directed rule table. Its certificate proves the same trajectory in
        // reverse, in the recorded post-scene. Recheck the original native
        // clearance stencil against live lattice occupancy as well.
        for(const auto &cell:m.clearanceCells)
            if(lattice->isInGrid(cell)&&!lattice->isFree(cell)&&lattice->getBlock(cell)!=self)return false;
        auto *link=self->getP2PNetworkInterfaceByDestBlockId(m.pivot);
        if(!link||!link->connectedInterface||link->connectedInterface->connectedInterface!=link)return false;
        replay->conFromP=replay->pivot->getConnectorId(m.source);replay->conToP=replay->pivot->getConnectorId(m.dest);
        if(replay->conFromP<0||replay->conFromP>=12||replay->conToP<0||replay->conToP>=12)return false;
        pendingRotation=std::make_shared<Catoms3DRotation>(*replay);
        log("REPLAY_AUTHORIZED tx="+std::to_string(m.tx)+" exactTrajectory=1 sceneMatched=1 liveClearance=1");
        return true;
    }
    for(auto candidate:Catoms3DMotionEngine::getAllRotationsForModule(self)){
        auto r=candidate.second;r.init(static_cast<Catoms3DGlBlock*>(self->ptrGlBlock)->mat);Cell dest;short ori;r.getFinalPositionAndOrientation(dest,ori);
        if(r.pivot->blockId==m.pivot&&dest==m.dest&&
           (replay||ori==m.destinationOrientation)&&nativeTerrainClear(r,m.source,m.dest)){
            bool clear=true;
            const auto clearance=candidate.first->getBlockingCellsList(self);
            for(const auto &cell:clearance)
                if(lattice->isInGrid(cell)&&!lattice->isFree(cell))clear=false;
            if(!clear)continue;
            // This fork's engine does not initialize these metadata fields.
            // Take the real connector IDs from its returned motion-rules link.
            r.conFromP=candidate.first->getConFromID();r.conToP=candidate.first->getConToID();
            pendingRotation=std::make_shared<Catoms3DRotation>(r);pending.clearanceCells.assign(clearance.begin(),clearance.end());
            break;}}
    return bool(pendingRotation);
}
void AutonomousAssembly::dispatchApproved(int tx){
    if(!dispatchQueued||!inFlight||nativeStarted||pending.tx!=tx||phase=="BLOCKED")return;
    dispatchQueued=false;
    // Native motion disconnects these faces. Let all already queued physical
    // packets drain first; otherwise this simulator can strand an outgoing
    // queue on the disconnected face and later lose the completion handshake.
    for(auto *link:self->getP2PNetworkInterfaces()){
        const auto *remote=link->connectedInterface;
        if(link->messageBeingTransmitted||!link->outgoingQueue.empty()||
           (remote&&(remote->messageBeingTransmitted||!remote->outgoingQueue.empty()))){
            dispatchQueued=true;schedule(GUARDED_START,1000,tx);return;
        }
    }
    if(std::getenv("CATOMS_TEST_STALE_DISPATCH"))self->orientationCode=(self->orientationCode+1)%24;
    for(const auto &[id,pose]:approvedParticipants){
        BuildingBlock *participant=self;
        if(id!=self->blockId){
            auto *link=self->getP2PNetworkInterfaceByDestBlockId(id);
            if(!link||!link->connectedInterface){blocked("dispatch_participant_connection_lost");return;}
            participant=link->connectedInterface->hostBlock;
        }
        if(participant->position!=pose.first||participant->orientationCode!=pose.second||participant->getState()!=BuildingBlock::ALIVE){
            displayCheck(epoch,pending,LiveSafety::Check::Collision,LiveSafety::State::Wait,"Pose changed; previous clearance is invalid");
            displayCheck(epoch,pending,LiveSafety::Check::Partner,LiveSafety::State::Wait,"Approvals invalidated by changed participant");
            displayCheck(epoch,pending,LiveSafety::Check::Pivot,LiveSafety::State::Wait,"Support approval needs fresh participant pose");
            blocked("stale_participant_at_dispatch");return;
        }
    }
    // Keep the controller's original validation order and short circuiting.
    // The display records the decision; it never grants a motion itself.
    const bool approvals=partnerAck&&supportAck;
    const bool model=approvals&&modelSafe(pending);
    const bool ground=model&&detachGraphSafe(pending);
    const bool native=ground&&findRotation(pending);
    if(!approvals||!model||!ground||!native){
        if(!partnerAck)displayCheck(epoch,pending,LiveSafety::Check::Partner,LiveSafety::State::Blocked,"Partner approval not received");
        if(!supportAck)displayCheck(epoch,pending,LiveSafety::Check::Pivot,LiveSafety::State::Blocked,"Pivot approval not received");
        if(approvals&&(!model||!ground)){
            if(!sourceSafe(pending))displayCheck(epoch,pending,LiveSafety::Check::Source,LiveSafety::State::Blocked,"Source failed final connectivity check");
            displayCheck(epoch,pending,LiveSafety::Check::Pivot,LiveSafety::State::Blocked,"Support not authorized: final precheck refused");
        }
        if(ground&&!native)displayCheck(epoch,pending,LiveSafety::Check::Collision,LiveSafety::State::Blocked,"Native clearance or pose changed before start");
        blocked("dispatch_safety_revalidation_failed");return;
    }
    displayCheck(epoch,pending,LiveSafety::Check::Collision,LiveSafety::State::Pass,"Native clearance rechecked at dispatch");
    displayCheck(epoch,pending,LiveSafety::Check::Source,LiveSafety::State::Pass,
        pending.sourceRemainder.empty()?"No undeployed source remains":"Remaining source rechecked at dispatch");
    displayCheck(epoch,pending,LiveSafety::Check::Pivot,LiveSafety::State::Pass,"Pivot consent and ground paths rechecked");
    if(!pending.replay){
        ExactRotation forward(*pendingRotation);forward.prepare(static_cast<Catoms3DGlBlock*>(self->ptrGlBlock)->mat);
        auto inverse=forward.inverse();Cell source;short orientation;inverse.getFinalPositionAndOrientation(source,orientation);
        if(source!=pending.source||orientation!=pending.sourceOrientation||!forward.retraces(inverse)){blocked("inverse_trajectory_certificate_invalid");return;}
        pending.inverseRotation=std::make_shared<const Catoms3DRotation>(inverse);
        log("INVERSE_CERTIFIED tx="+std::to_string(pending.tx)+" fullMatrices=1 samples="+std::to_string(2*Catoms3DRotation::nbRotationSteps+1));
    }
    liveSafety.stage(displayKey(epoch,pending),"Moving; attachment is not yet confirmed");
    displayCheck(epoch,pending,LiveSafety::Check::Attachment,LiveSafety::State::Wait,"Waiting for arrival and endpoint handshake");
    log("PIVOT_START tx="+std::to_string(pending.tx)+" moving="+std::to_string(self->blockId)+" pivot="+std::to_string(pending.pivot)+" source="+cellText(self->position)+" dest="+cellText(pending.dest)+" sourceOrientation="+std::to_string(pending.sourceOrientation)+" destinationOrientation="+std::to_string(pending.destinationOrientation));
    log("NATIVE_ROTATION tx="+std::to_string(pending.tx)+" from="+std::to_string(pendingRotation->conFromP)+" to="+std::to_string(pendingRotation->conToP));
    nativeStarted=true;releasedConnections.clear();self->setColor(Color(255,120,30));
    const auto rotation=*pendingRotation;pendingRotation.reset();
    Catoms3DRotationStartEvent event(scheduler->now(),self,rotation);event.consume();
}
void AutonomousAssembly::physical(int kind,bID target){
    P2PNetworkInterface *link=nullptr;
    for(int face=0;face<12;++face){
        auto *candidate=self->getInterface(face);
        if(candidate&&candidate->connectedInterface&&bID(candidate->getConnectedBlockId())==target){
            link=candidate;
            break;
        }
    }
    if(!link){blocked("physical_connector_missing");return;}
    auto *p=new Packet(kind);p->origin=self->blockId;p->target=target;p->motion=pending;p->sent=scheduler->now();p->epoch=epoch;
    if(std::getenv("CATOMS_TEST_DUPLICATE_PHYSICAL"))sendMessage("DUPLICATE_TEST",p->clone(),link,2000,0);
    if(std::getenv("CATOMS_TEST_STALE_PHYSICAL")){
        auto *stale=static_cast<Packet*>(p->clone());stale->epoch=epoch-1;
        sendMessage("STALE_TEST",stale,link,1000,0);
    }
    sendMessage("PHYSICAL_APPROVAL",p,link,1000,0);
}
void AutonomousAssembly::receive(std::shared_ptr<Message>message,P2PNetworkInterface*sender){
    const std::lock_guard<std::recursive_mutex> lock(stateMutex);
    auto *p=static_cast<Packet*>(message.get());
    if(p->type==PhysicalId){
        if(phase=="BLOCKED")return;
        if(p->epoch!=epoch||p->sent>scheduler->now()||scheduler->now()-p->sent>3000000||completedTransactions.count(p->motion.tx)){
            log("STALE_PHYSICAL_IGNORED robot="+std::to_string(self->blockId)+" tx="+std::to_string(p->motion.tx));return;
        }
        if(sender&&!sender->connectedInterface){log("CLOSED_FACE_MESSAGE_IGNORED tx="+std::to_string(p->motion.tx));return;}
        if(!sender||self->getInterfaceBId(sender)>=12||bID(sender->getConnectedBlockId())!=p->origin){blocked("physical_sender_mismatch");return;}
        if(p->kind==DETACH_REQUEST){
            bool permanent=false;for(const auto&a:assignments)if((a.a==p->origin&&a.b==self->blockId)||(a.b==p->origin&&a.a==self->blockId))permanent=true;
            if(permanent||!modelSafe(p->motion)||!detachGraphSafe(p->motion)){blocked("unsafe_external_detachment");return;}
            if(!consentReplies.emplace(p->kind,p->origin,p->motion.tx).second){log("DUPLICATE_CONSENT_IGNORED tx="+std::to_string(p->motion.tx));return;}
            displayMessage(epoch,p->motion,p->origin,self->blockId,"DETACH request received",true,scheduler->now());
            auto *reply=new Packet(DETACH_ACK);reply->origin=self->blockId;reply->motion=p->motion;reply->epoch=epoch;reply->sent=scheduler->now();
            sendMessage("EXTERNAL_DETACH_APPROVED",reply,sender,1000,0);return;
        }
        if(p->kind==DETACH_ACK){
            if(p->motion.tx!=pending.tx||!pendingDetach.erase(p->origin))return;
            displayMessage(epoch,p->motion,p->origin,self->blockId,"DETACH approval received",true,scheduler->now());
            auto *remote=sender->connectedInterface;
            releasedConnections.push_back({sender,remote});
            sender->connect(nullptr);
            if(sender->connectedInterface||(remote&&remote->connectedInterface)){blocked("external_connector_endpoints_disagree");return;}
            log("EXTERNAL_DETACH tx="+std::to_string(pending.tx)+" moving="+std::to_string(self->blockId)+" neighbour="+std::to_string(p->origin)+" partnerPreserved=1 nativeConnectorOpen=1");
            if(--detachPending==0)prepareRotation();
            return;
        }
        if(p->kind==PARTNER_REQUEST||p->kind==SUPPORT_REQUEST){
            if(p->motion.tx<pending.tx){log("STALE_REQUEST_IGNORED tx="+std::to_string(p->motion.tx));return;}
            if(!consentReplies.emplace(p->kind,p->origin,p->motion.tx).second){log("DUPLICATE_CONSENT_IGNORED tx="+std::to_string(p->motion.tx));return;}
            pending=p->motion;
            bool consentValid=modelSafe(p->motion)&&self->getState()==BuildingBlock::State::ALIVE;
            if(p->kind==SUPPORT_REQUEST)consentValid=consentValid&&self->blockId==p->motion.pivot;
            else {
                bool samePair=false;
                for(const auto&a:assignments)if((a.a==p->origin&&a.b==self->blockId)||(a.b==p->origin&&a.a==self->blockId))samePair=true;
                consentValid=consentValid&&samePair;
            }
            if(!consentValid){
                displayCheck(epoch,p->motion,p->kind==PARTNER_REQUEST?LiveSafety::Check::Partner:LiveSafety::Check::Pivot,
                    LiveSafety::State::Blocked,"Physical endpoint refused safety consent");
                blocked("physical_consent_safety_check_failed");return;
            }
            displayMessage(epoch,p->motion,p->origin,self->blockId,
                p->kind==PARTNER_REQUEST?"PARTNER request received":"SUPPORT request received",true,scheduler->now());
            if(p->kind==SUPPORT_REQUEST&&std::getenv("CATOMS_TEST_DROP_SUPPORT_ACK"))return;
            auto *reply=new Packet(p->kind==PARTNER_REQUEST?PARTNER_ACK:SUPPORT_ACK);reply->origin=self->blockId;reply->target=p->origin;reply->motion=p->motion;reply->epoch=epoch;reply->sent=scheduler->now();
            sendMessage("CONSENT",reply,sender,1000,0);self->setColor(GREEN);return;}
        if(p->motion.tx!=pending.tx)return;
        if(p->kind==PARTNER_ACK||p->kind==SUPPORT_ACK){
            if((p->kind==PARTNER_ACK&&p->origin!=partner)||(p->kind==SUPPORT_ACK&&p->origin!=pending.pivot)){blocked("approval_from_wrong_endpoint");return;}
            bool &ack=p->kind==PARTNER_ACK?partnerAck:supportAck;
            if(ack)return;
            ack=true;log("APPROVAL tx="+std::to_string(pending.tx)+" kind="+std::to_string(p->kind)+" receiver="+std::to_string(self->blockId));
            displayMessage(epoch,p->motion,p->origin,self->blockId,
                p->kind==PARTNER_ACK?"PARTNER approval received":"SUPPORT approval received",true,scheduler->now());
            displayCheck(epoch,pending,p->kind==PARTNER_ACK?LiveSafety::Check::Partner:LiveSafety::Check::Pivot,
                LiveSafety::State::Pass,"Physical approval received from Catom "+std::to_string(p->origin));
            if(partnerAck&&supportAck&&pendingRotation&&!dispatchQueued&&!nativeStarted){
                dispatchQueued=true;schedule(GUARDED_START,1000,pending.tx);
                if(std::getenv("CATOMS_TEST_BLOCK_BEFORE_DISPATCH"))blocked("injected_stop_before_dispatch");
            }
            return;}
        if(p->kind==COMPLETE_REQUEST){
            if(!adjacent(self->position,p->motion.dest)){
                displayCheck(epoch,pending,LiveSafety::Check::Attachment,LiveSafety::State::Blocked,"Endpoint attachment confirmation failed");
                blocked("two_endpoint_attachment_confirmation_failed");return;
            }
            if(!confirmedTransactions.insert(pending.tx).second)return;
            displayMessage(epoch,p->motion,p->origin,self->blockId,"ATTACH request received",true,scheduler->now());
            log("ATTACH_CONFIRM tx="+std::to_string(pending.tx)+" endpoint="+std::to_string(self->blockId)+" neighbour="+std::to_string(sender->getConnectedBlockId())+" physicalFace="+std::to_string(self->getInterfaceBId(sender)));
            auto *reply=new Packet(COMPLETE_ACK);reply->origin=self->blockId;reply->target=p->origin;reply->motion=p->motion;reply->epoch=epoch;reply->sent=scheduler->now();sendMessage("ATTACHMENT_CONFIRMED",reply,sender,1000,0);return;}
        if(p->kind==COMPLETE_ACK){
            if(p->origin!=pending.pivot||!inFlight)return;
            displayMessage(epoch,p->motion,p->origin,self->blockId,"ATTACH confirmation received",true,scheduler->now());
            displayCheck(epoch,pending,LiveSafety::Check::Attachment,LiveSafety::State::Wait,"Both endpoints confirmed; checking coordinator result");
            completedTransactions.insert(pending.tx);
            log("COMPLETE_ACK_RX tx="+std::to_string(pending.tx)+" endpoint="+std::to_string(self->blockId)+" physicalFace="+std::to_string(self->getInterfaceBId(sender)));
            inFlight=false;radio(DONE,coordinator,pending);
            // Both large scenarios send current poses with every motion grant.
            if(!cityMission&&!ladderRepair)sense();
            return;}
        return;
    }
    if(rootedRadio){
        const bool remoteDelivery=sender&&((p->downstream&&p->target==self->blockId)||
            (!p->downstream&&self->blockId==coordinator&&p->origin!=coordinator));
        if(!sender&&requiresRadioAck(p->kind)&&p->radioAttempt==0&&
           (self->blockId!=coordinator||(p->target!=0&&p->target!=coordinator))){
            radioAwaitingAck[p->seq]=message;
            schedule(ROUTE_RETRY,p->kind==REPORT?3000000:750000,p->seq);
        }
        if(!routeMissionPacket(*p,sender))return;
        if(p->kind==ROUTE_ACK){
            if(remoteDelivery){
                auto outstanding=radioAwaitingAck.find(p->number);
                if(outstanding!=radioAwaitingAck.end()){
                    const auto &original=static_cast<const Packet&>(*outstanding->second);
                    const bID expected=original.target?original.target:coordinator;
                    if(expected==p->origin){
                        log("RADIO_ACK module="+std::to_string(self->blockId)+" peer="+
                            std::to_string(p->origin)+" seq="+std::to_string(p->number));
                        radioAwaitingAck.erase(outstanding);
                    }
                }
            }
            return;
        }
        if(remoteDelivery&&requiresRadioAck(p->kind)){
            if(!(p->kind==REPORT&&p->radioAttempt==0&&std::getenv("CATOMS_TEST_SKIP_FIRST_REPORT_ACK")))
                radio(ROUTE_ACK,p->origin,{},p->seq);
            if(!radioDelivered.emplace(p->origin,p->seq).second)return;
        }
    }else{
        const std::string key=std::to_string(p->origin)+":"+std::to_string(p->seq);
        if(!seenMessages.insert(key).second)return;
        if(scheduler->now()<p->sent||scheduler->now()-p->sent>(requireFullLadder?2*FullCollectionWindow:3000000))return;
        sendWirelessMessage(p,radioRange,1000,0);
    }
    if(sender&&!rootedRadio&&(p->kind==GRANT||p->kind==DONE))
        displayMessage(p->epoch,p->motion,sender->getConnectedBlockId(),self->blockId,p->kind==GRANT?"GRANT hop":"DONE hop",false,scheduler->now());
    if(sender)log("WIRE_RX receiver="+std::to_string(self->blockId)+" source="+std::to_string(p->origin)+" via="+std::to_string(sender->getConnectedBlockId())+" faces="+std::to_string(self->getNbInterfaces()));
    if(p->kind==REPORT){const auto&s=*p->snapshot;
        auto previous=reports.find(s.observer);if(previous!=reports.end()&&previous->second.time>s.time)return;
        // Retain only pose/link metadata per observer. Terrain is merged once
        // into known; duplicating every terrain map in every robot's reports
        // consumed gigabytes at the city profile's observation range.
        Snapshot summary;summary.observer=s.observer;summary.time=s.time;summary.position=s.position;
        summary.orientation=s.orientation;summary.color=s.color;summary.neighbours=s.neighbours;
        if(SceneAdapter::obstacle&&s.measured.count(SceneAdapter::obstacle->parked)&&
           s.measured.count(SceneAdapter::obstacle->blocking))
            summary.obstacleRevision=s.obstacleRevision;
        reports[s.observer]=std::move(summary);
        mergeTerrain(s);
        knownGaps.insert(s.unsupportedFloor.begin(),s.unsupportedFloor.end());
        for(const auto &site:s.sites)sites.insert(site.cell);
        return;}
    if(p->kind==PLAN){
        if(p->origin!=coordinator||p->epoch<epoch)return;
        assignments=*p->plan;epoch=p->epoch;strategy=p->strategy;activeSite=p->site;phase="BUILD";
        if(ladderRepair){
            replacement=bID(p->number);
            if(!replacement)schedule(CHECK_MOTOR,1000000);
        }
        if((cityMission||ladderRepair)&&p->snapshot){
            known.insert(p->snapshot->measured.begin(),p->snapshot->measured.end());
            knownGaps.insert(p->snapshot->unsupportedFloor.begin(),p->snapshot->unsupportedFloor.end());
        }
        updateAssignmentColor();
        return;
    }
    if(p->kind==STATUS&&p->number==SENSE_OBSTACLE){
        if(SceneAdapter::obstacle&&p->origin==coordinator&&p->target==self->blockId&&p->epoch==epoch)
            schedule(SENSE_OBSTACLE,1000);
        return;
    }
    if(p->kind==STATUS&&p->number==SENSE){
        if(p->phase=="VERIFY")updateAssignmentColor();
        schedule(SENSE,1000);return;
    }
    if(p->kind==STATUS&&p->origin==coordinator){
        phase=p->phase;reason=p->reason;strategy=p->strategy;
        if(phase=="VERIFY"||phase=="WAIT_PURPOSE"||phase=="DONE")updateAssignmentColor();
        return;
    }
    if(p->kind==POSE_UPDATE){
        if(p->origin==coordinator&&p->epoch==epoch&&self->blockId!=coordinator){
            auto report=reports.find(p->motion.moving);
            if(report!=reports.end()&&report->second.time<=p->sent){
                report->second.position=p->motion.dest;
                report->second.time=p->sent;
                if(p->motion.destinationOrientation>=0)
                    report->second.orientation=p->motion.destinationOrientation;
            }
        }
        return;
    }
    if((cityMission||ladderRepair)&&p->kind==GRANT&&p->origin==coordinator&&p->epoch==epoch&&
       p->poses&&self->blockId!=coordinator){
        for(const auto &pose:*p->poses){
            auto &report=reports[pose.id];
            if(report.observer&&report.time>pose.time)continue;
            report.observer=pose.id;report.position=pose.cell;
            report.orientation=pose.orientation;report.time=pose.time;
        }
    }
    if(p->target&&p->target!=self->blockId)return;
    if(p->epoch!=epoch)return;
    if(p->kind==FAILURE&&self->blockId==coordinator){blocked("remote_failure robot="+std::to_string(p->origin)+" "+p->reason);return;}
    if(phase=="BLOCKED")return;
    if(p->kind==MOTOR_REPORT){
        if(ladderRepair&&self->blockId==coordinator&&phase=="BUILD"&&!replacement&&
           reports.count(p->origin)&&motorStatus.emplace(p->origin,p->number==1).second&&!p->number){
            displayedFailure.store(p->origin);
            log("MOTOR_FAILURE_RECEIVED robot="+std::to_string(p->origin));
        }
        return;
    }
    if((p->kind==QUERY||p->kind==GRANT)&&p->origin!=coordinator)return;
    if(p->kind==QUERY){
        if(p->eligiblePairs){
            for(int index:*p->eligiblePairs){
                if(index<0||index>=int(assignments.size()))continue;
                const auto &pair=assignments[index];
                if(self->blockId==pair.a||self->blockId==pair.b){
                    activePair=index;collectOffer(index,p->motion.tx);break;
                }
            }
        }else{activePair=p->number;collectOffer(p->number,p->motion.tx);}
        return;
    }
    if(p->kind==OFFER&&self->blockId==coordinator){
        if(p->motion.tx!=offerRound){log("STALE_OFFER_IGNORED round="+std::to_string(p->motion.tx));return;}
        if(p->origin!=p->motion.moving)return;
        offers.push_back(p->motion);return;
    }
    if(p->kind==GRANT){
        if(p->snapshot)mergeTerrain(*p->snapshot);
        beginApproval(p->motion);
        return;
    }
    if(p->kind==DONE&&self->blockId==coordinator){
        if(p->motion.tx!=pending.tx||p->origin!=pending.moving||!committedTransactions.insert(p->motion.tx).second)return;
        if(!p->snapshot||p->snapshot->observer!=pending.moving||p->snapshot->position!=pending.dest||
           p->snapshot->orientation!=pending.destinationOrientation||p->motion.source!=pending.source||
           p->motion.pivot!=pending.pivot||p->motion.sourceOrientation!=pending.sourceOrientation||
           p->motion.sourceRemainder!=pending.sourceRemainder){
            displayCheck(epoch,pending,LiveSafety::Check::Attachment,LiveSafety::State::Blocked,"Coordinator rejected arrival pose or certificate");
            blocked("completion_pose_or_certificate_mismatch");return;
        }
        reports[pending.moving].position=p->snapshot->position;
        reports[pending.moving].orientation=p->snapshot->orientation;
        reports[pending.moving].time=std::max(reports[pending.moving].time,p->sent);
        if(reverse){if(history.empty()||!MissionHistory::matchingRecordedInverse(history.back(),pending)||history.back().sourceRemainder!=pending.sourceRemainder||p->motion.clearanceCells!=pending.clearanceCells){blocked("reverse_history_mismatch");return;}history.pop_back();rebuildSupply();}
        else{
            if(!p->motion.inverseRotation){blocked("inverse_certificate_missing");return;}
            pending.inverseRotation=p->motion.inverseRotation;
            pending.clearanceCells=p->motion.clearanceCells;
            auto scene=std::make_shared<PoseMap>();for(const auto &[id,report]:reports)(*scene)[id]={report.position,report.orientation};pending.postScene=scene;
            if(requireFullLadder&&pairComplete(activePair)&&installedPairs.insert(activePair).second){
                // Installing a pair changes the anchors available to every
                // remaining team. A rejected revisit from the old assembly
                // cannot be treated as exhausted in this new configuration.
                visited.clear();
                positionVisits.clear();
                installedHistorySize=history.size()+1;
                recoveryAttempts=0;
                lastInstallationPivot=pivotCount+1;
                log("LADDER_SUPPORT_CHANGED pair="+std::to_string(activePair));
            }
            history.push_back(pending);visited.insert(jointKey(pending));
            const auto &team=assignments[pending.pair];const bID key=std::min(team.a,team.b);
            sourceCohorts.emplace(key,pending.sourceRemainder);sourceSupply.erase(team.a);sourceSupply.erase(team.b);
            if(requireFullLadder)++positionVisits[jointKey(pending,false)];
        }
        if(cityMission&&cityCrossed&&!cityBuildingReached&&ladderGeometry&&
           (pending.dest==ladderGeometry->railCells[0].front()||
            pending.dest==ladderGeometry->railCells[1].front())){
            cityBuildingReached=true;
            log("CITY_BUILDING_REACHED approach="+cellText(pending.dest)+" robot="+
                std::to_string(pending.moving));
        }
        if(rootedRadio)radio(POSE_UPDATE,0,pending);
        displayCheck(epoch,pending,LiveSafety::Check::Attachment,LiveSafety::State::Pass,"Measured pose and both endpoint confirmations verified");
        liveSafety.stage(displayKey(epoch,pending),"Verified pivot; ready for next step");
        ++pivotCount;inFlight=false;log("PIVOT_VERIFIED tx="+std::to_string(pending.tx)+" reverse="+std::to_string(reverse));schedule(NEXT,stepDelay);return;
    }
}
void AutonomousAssembly::onMotionEnd(){
    const std::lock_guard<std::recursive_mutex> lock(stateMutex);
    if(phase=="BLOCKED"||!nativeStarted||!inFlight)return;
    if(std::getenv("CATOMS_TEST_ARRIVAL_ORIENTATION"))self->orientationCode=(self->orientationCode+1)%24;
    if(self->position!=pending.dest){
        displayCheck(epoch,pending,LiveSafety::Check::Attachment,LiveSafety::State::Blocked,"Arrived at an unexpected position");
        blocked("native_destination_mismatch");return;
    }
    if(self->orientationCode!=pending.destinationOrientation){
        displayCheck(epoch,pending,LiveSafety::Check::Attachment,LiveSafety::State::Blocked,"Arrived with an unexpected orientation");
        blocked("native_orientation_mismatch");return;
    }
    log("ARRIVAL_POSE tx="+std::to_string(pending.tx)+" moving="+std::to_string(self->blockId)+" position="+cellText(self->position)+" orientation="+std::to_string(self->orientationCode)+" expectedOrientation="+std::to_string(pending.destinationOrientation));
    auto partnerReport=reports.find(partner);if(partnerReport==reports.end()||!adjacent(self->position,partnerReport->second.position)){
        displayCheck(epoch,pending,LiveSafety::Check::Attachment,LiveSafety::State::Blocked,"Permanent partner not adjacent at arrival");
        blocked("permanent_pair_lost");return;
    }
    auto *partnerLink=self->getInterface(partnerReport->second.position);
    if(!partnerLink||!partnerLink->connectedInterface||bID(partnerLink->getConnectedBlockId())!=partner){
        displayCheck(epoch,pending,LiveSafety::Check::Attachment,LiveSafety::State::Blocked,"Permanent partner connector not restored");
        blocked("permanent_partner_connector_not_restored");return;
    }
    displayCheck(epoch,pending,LiveSafety::Check::Attachment,LiveSafety::State::Wait,"Arrived with partner link; awaiting pivot confirmation");
    updateAssignmentColor();
    physical(COMPLETE_REQUEST,pending.pivot);
}
void AutonomousAssembly::tick(int kind,int generation){
    const std::lock_guard<std::recursive_mutex> lock(stateMutex);
    if(kind==GUARDED_START){dispatchApproved(generation);return;}
    if(kind==ROUTE_RETRY){
        auto outstanding=radioAwaitingAck.find(generation);
        if(outstanding==radioAwaitingAck.end()||phase=="BLOCKED"||phase=="DONE"||phase=="RESTORED")return;
        auto &packet=static_cast<Packet&>(*outstanding->second);
        if(packet.radioAttempt>=2){
            log("RADIO_ACK_TIMEOUT module="+std::to_string(self->blockId)+" seq="+std::to_string(generation));
            const bool motionPacket=packet.kind!=REPORT;
            radioAwaitingAck.erase(outstanding);
            if(motionPacket)blocked("wireless_route_acknowledgement_timeout");
            return;
        }
        ++packet.radioAttempt;
        log("RADIO_RETRY module="+std::to_string(self->blockId)+" seq="+std::to_string(generation)+
            " attempt="+std::to_string(packet.radioAttempt));
        receive(outstanding->second,nullptr);
        schedule(ROUTE_RETRY,packet.kind==REPORT?3000000:750000,generation);
        return;
    }
    if(kind==SENSE){if(phase!="BLOCKED"&&phase!="RESTORED")sense();return;}
    if(kind==SENSE_OBSTACLE){
        if(phase!="BLOCKED"&&generation==epoch)sense(true);
        return;
    }
    if(kind==WATCHDOG){if(inFlight&&pending.tx==generation){
        if(self->blockId==pending.moving){
            if(!nativeStarted){
                if(!partnerAck)displayCheck(epoch,pending,LiveSafety::Check::Partner,LiveSafety::State::Blocked,"Timed out waiting for partner approval");
                if(!supportAck)displayCheck(epoch,pending,LiveSafety::Check::Pivot,LiveSafety::State::Blocked,"Timed out waiting for pivot approval");
            }else displayCheck(epoch,pending,LiveSafety::Check::Attachment,LiveSafety::State::Blocked,"Timed out waiting for motion or attachment");
        }
        blocked("communication_or_motion_timeout tx="+std::to_string(generation));
    }return;}
    if(kind==CHECK_MOTOR){
        if(!ladderRepair||phase!="BUILD"||generation!=epoch||replacement)return;
        // A simulated actuator fault leaves the radio and connectors functional.
        motorDisabled=int(self->blockId)==faultModule;
        if(motorDisabled){
            self->setColor(RED);
            log("MOTOR_FAILURE robot="+std::to_string(self->blockId)+" position="+cellText(self->position));
        }
        radio(MOTOR_REPORT,coordinator,{},motorDisabled?0:1);
        return;
    }
    if(self->blockId!=coordinator||phase=="BLOCKED")return;
    if(kind==CHECK_TEAM){if(ladderRepair&&generation==epoch&&phase=="BUILD")checkLadderTeam();return;}
    if(kind==OBSTACLE_TICK){if(generation==epoch)advanceObstacle();return;}
    if(kind==ROUTE_ADVERTISE){
        if(phase!="DONE"&&phase!="RESTORED"){advertiseRoute();schedule(ROUTE_ADVERTISE,RouteInterval);}
        return;
    }
    if(kind==LISTEN_FOR_USER){if(phase=="WAIT_PURPOSE"||(phase=="DONE"&&!history.empty()))schedule(LISTEN_FOR_USER,500000);return;}
    if(kind==DECIDE){for(const auto&r:reports)if(!initial.count(r.first)){initial[r.first]=r.second.position;initialOrientations[r.first]=r.second.orientation;for(const auto &[id,cell]:r.second.neighbours)initialLinks[r.first].insert(id);log("INITIAL_POSE robot="+std::to_string(r.first)+" position="+cellText(r.second.position)+" orientation="+std::to_string(r.second.orientation));}select();return;}
    if(kind==NEXT){nextAction();return;}
    if(kind==EXTERNAL_COMPLETE){onUserKeyPressed('u',0,0);return;}
    if(kind==EXTERNAL_RESTORE){log("EXTERNAL_RESTORE_REQUEST source=TEST_OPERATOR");onUserKeyPressed('d',0,0);return;}
    if(kind==REASSESS_TASK){reassess();return;}
    if(kind==VERIFY_CONSTRUCTION){verifyConstruction();return;}
    if(kind==VERIFY_RETURN){
        if(phase!="VERIFY_RETURN")return;
        if(reports.size()!=initial.size()){blocked("return_reports_missing");return;}
        for(const auto &[id,cell]:initial){
            const auto report=reports.find(id);
            if(report==reports.end()||report->second.time<verificationAfter){blocked("return_reports_stale");return;}
            if(report->second.position!=cell||report->second.orientation!=initialOrientations.at(id)){blocked("reverse_restoration_mismatch");return;}
            std::set<bID> links;for(const auto &[other,position]:report->second.neighbours)links.insert(other);
            if(links!=initialLinks[id]){blocked("return_final_connector_mismatch");return;}
        }
        reverse=false;phase="RESTORED";reason="Entire mission returned to exact initial poses and connectors";updateOutcome(0);
        if(SceneAdapter::obstacle){
            auto state=SceneAdapter::readObstacle();
            state.restored=true;
            SceneAdapter::writeObstacle(state);
        }
        log("MISSION_RESTORED exact=1 positions=1 orientations=1 connectors=1 freshReports="+std::to_string(reports.size()));radio(STATUS,0,{});return;
    }
    if(kind==TRAVELER_PROBE){verifyTravelerAccess();return;}
    if(kind==CHOOSE){
        if(generation!=offerRound||heldForObstacle)return;
        const int pivotBudget=requireFullLadder?3200:600;
        if(pivotCount>=pivotBudget){blocked("bounded_native_search_budget_exhausted");return;}
        if(requireFullLadder&&pivotCount-lastInstallationPivot>=700){
            blocked("ladder_search_stalled_without_new_installation");return;
        }
        const auto tryBacktrack=[&](){
            for(size_t i=installedHistorySize;i<history.size();++i)
                if(installedPairs.count(history[i].pair))installedHistorySize=i+1;
            if(!requireFullLadder||history.size()<=installedHistorySize||recoveryAttempts>=8)
                return false;
            ++recoveryAttempts;
            recoveryHistorySize=history.size()-std::min<std::size_t>(
                history.size()-installedHistorySize,std::size_t(4)<<(recoveryAttempts-1));
            recovering=true;reverse=true;
            reverseUntil=recoveryHistorySize;
            log("LADDER_BACKTRACK_START undo="+std::to_string(history.size()-recoveryHistorySize));
            schedule(NEXT,stepDelay);
            return true;
        };
        if(offers.empty()){
            if(!tryBacktrack())blocked("no_native_pivot_offered; unknown_clearance_or_no_support");
            return;
        }
        bool found=false;Motion best;int bestScore=99999;
        std::map<Cell,std::map<Cell,int>> floorDistances;
        using PairPose=std::pair<Cell,Cell>;
        std::map<int,std::map<PairPose,int>> approachDistances;
        const auto orderedPose=[](Cell a,Cell b){return a<b?PairPose(a,b):PairPose(b,a);};
        const auto approachMap=[&](int index)->const std::map<PairPose,int>&{
            auto existing=approachDistances.find(index);
            if(existing!=approachDistances.end())return existing->second;
            auto &cost=approachDistances[index];
            const auto &team=assignments[index];
            std::set<Cell> occupied;
            for(const auto &[id,report]:reports)
                if(id!=team.a&&id!=team.b)occupied.insert(report.position);
            const auto free=[&](const Cell &cell){
                const auto observation=known.find(cell);
                return lattice->isInGrid(cell)&&observation!=known.end()&&!observation->second&&
                    !occupied.count(cell);
            };
            const auto supported=[&](const Cell &cell){
                if(cell[2]==0&&!knownGaps.count(cell))return true;
                for(const Cell &delta:lattice->getRelativeConnectivity(cell))
                    if(occupied.count(cell+delta))return true;
                return false;
            };
            const PairPose target=orderedPose(team.ga,team.gb);
            std::queue<PairPose> frontier;
            if(free(target.first)&&free(target.second)){cost[target]=0;frontier.push(target);}
            while(!frontier.empty()&&cost.size()<12000){
                const auto pose=frontier.front();frontier.pop();
                const int nextCost=cost.at(pose)+1;
                for(int member=0;member<2;++member){
                    const Cell moving=member==0?pose.first:pose.second;
                    const Cell anchor=member==0?pose.second:pose.first;
                    if(!supported(anchor))continue;
                    std::vector<Cell> pivots{anchor};
                    for(const Cell &delta:lattice->getRelativeConnectivity(moving))
                        if(occupied.count(moving+delta))pivots.push_back(moving+delta);
                    for(const auto &pivot:pivots)
                        for(const Cell &delta:lattice->getRelativeConnectivity(pivot)){
                            const Cell destination=pivot+delta;
                            if(destination==moving||!free(destination)||!adjacent(destination,anchor))continue;
                            const auto next=orderedPose(anchor,destination);
                            if(cost.emplace(next,nextCost).second)frontier.push(next);
                        }
                }
            }
            if(offerRound%20==0)log("ABSTRACT_PAIR_APPROACH pair="+std::to_string(index)+
                " states="+std::to_string(cost.size())+" bound=12000 nativeFeasibility=REVALIDATE_EACH_PIVOT");
            return cost;
        };
        int stale=0, unsafe=0, detach=0, revisited=0, unscored=0, radioPartition=0;
        const auto radioReachable=[&](const Motion &move){
            std::set<bID> reached{coordinator};
            std::queue<bID> frontier;
            frontier.push(coordinator);
            const auto position=[&](bID id){
                return id==move.moving?move.dest:reports.at(id).position;
            };
            while(!frontier.empty()){
                const auto from=position(frontier.front());frontier.pop();
                for(const auto &entry:reports){
                    if(reached.count(entry.first))continue;
                    const auto to=position(entry.first);
                    const int x=from[0]-to[0],y=from[1]-to[1],z=from[2]-to[2];
                    if(x*x+y*y+z*z<=radioRange*radioRange){
                        reached.insert(entry.first);frontier.push(entry.first);
                    }
                }
            }
            return reached.size()==reports.size();
        };
        for(auto m:offers){
            m.sourceRemainder=sourceMembers(m,reports);
            if(reports.at(m.moving).position!=m.source){++stale;continue;}
            if(!modelSafe(m)){++unsafe;continue;}
            if(!detachGraphSafe(m)){++detach;continue;}
            if(visited.count(jointKey(m))){++revisited;continue;}
            if(requireFullLadder&&!radioReachable(m)){++radioPartition;continue;}
            // BFS measures an observed floor approach; native movement is
            // still offered locally and checked separately at every pivot.
            int score=routeScore(m,m.pair,floorDistances);
            if(score>=99999){++unscored;continue;}
            if(requireFullLadder){
                if(std::min(assignments[m.pair].ga[2],assignments[m.pair].gb[2])>=4){
                    const auto &team=assignments[m.pair];
                    const Cell a=m.moving==team.a?m.dest:reports.at(team.a).position;
                    const Cell b=m.moving==team.b?m.dest:reports.at(team.b).position;
                    const auto &approach=approachMap(m.pair);
                    const auto route=approach.find(orderedPose(a,b));
                    if(route!=approach.end())score=30*route->second+
                        std::min(distance(a,team.ga)+distance(b,team.gb),
                                 distance(b,team.ga)+distance(a,team.gb));
                    else score+=500;
                }
                const bool distanceFirst=std::getenv("CATOMS_DISTANCE_FIRST")!=nullptr;
                if(distanceFirst)score*=100;
                const auto visit=positionVisits.find(jointKey(m,false));
                if(visit!=positionVisits.end())score+=(distanceFirst?35:12)*visit->second;
                const auto &pair=assignments[m.pair];
                if(std::getenv("CATOMS_UPPER_ANCHOR_BIAS")&&
                   std::min(pair.ga[2],pair.gb[2])>=8){
                    // Prefer a route along installed anchors for upper tiers.
                    // Descent remains legal when it is needed to escape.
                    if(m.dest[2]<m.source[2])score+=18;
                    for(size_t i=0;i<assignments.size();++i){
                        const auto &support=assignments[i];
                        if(int(i)!=m.pair&&(support.a==m.pivot||support.b==m.pivot)&&
                           support.role!="UNUSED_RESOURCE"&&pairComplete(int(i))){
                            score-=12;break;
                        }
                    }
                }
            }
            if(score<bestScore){bestScore=score;best=m;found=true;}}
        if(!found){
            log("OFFER_REJECTIONS total="+std::to_string(offers.size())+
                " stale="+std::to_string(stale)+" model_safety="+std::to_string(unsafe)+
                " detach_graph="+std::to_string(detach)+" revisited="+std::to_string(revisited)+
                " no_approach_score="+std::to_string(unscored)+
                " radio_partition="+std::to_string(radioPartition));
            if(revisited>0&&tryBacktrack())return;
            blocked("all_native_offers_rejected_by_reported_support_or_visited_state");return;
        }
        activePair=best.pair;best.tx=++transaction;grant(best);
    }
}
void AutonomousAssembly::onUserKeyPressed(unsigned char c,int,int){
    if(c=='k'||c=='K'){liveSafetyVisible.store(!liveSafetyVisible.load());return;}
    if((c=='\r'||c=='\n')&&SceneAdapter::guidedObstacle()&&!SceneAdapter::obstacle->persistent()){
        if(SceneAdapter::readObstacle().phase==ObstaclePhase::Holding)
            SceneAdapter::obstacleReleaseRequested.store(true);
        return;
    }
    const std::lock_guard<std::recursive_mutex> lock(stateMutex);
    if(self->blockId!=coordinator)return;
    if(ladderGeometry&&(c=='c'||c=='C'||c=='v'||c=='V')){
        setLadderCamera(c=='v'||c=='V');return;
    }
    if((c=='u'||c=='U')&&phase=="WAIT_PURPOSE"){
        completePurpose("USER_OR_TEST_DRIVER");
        if(GlutContext::GUIisEnabled)scheduler->start(SCHEDULER_MODE_REALTIME);
    }else if(c=='d'||c=='D'){
        if(phase=="DONE"&&!history.empty()){
            reverse=true;fullReturn=true;reverseUntil=0;phase="RECONFIGURE";updateOutcome(3);reason="operator requested exact full mission return after confirmed clearance";
            log("MISSION_RETURN_BEGIN history="+std::to_string(history.size()));
            if(ladderRepair)displayedRepairReturn.store(true);
            if(SceneAdapter::obstacle){
                auto state=SceneAdapter::readObstacle();
                state.returning=true;
                SceneAdapter::writeObstacle(state);
            }
            if(rootedRadio){advertiseRoute();schedule(ROUTE_ADVERTISE,RouteInterval);}
            radio(STATUS,0,{});schedule(NEXT,rootedRadio?FullCollectionWindow:1000);if(GlutContext::GUIisEnabled)scheduler->start(SCHEDULER_MODE_REALTIME);
        }else if(phase=="WAIT_PURPOSE")log("REVERSE_REJECTED reason=external_traveler_clearance_not_confirmed; press_U_after_use");
    }
}
void AutonomousAssembly::completePurpose(const std::string &source){
    log("EXTERNAL_PURPOSE_COMPLETION site="+cellText(activeSite)+" source="+source);
    completedSites.insert(activeSite);
    if(std::all_of(sites.begin(),sites.end(),[&](const Cell &site){return completedSites.count(site); })){
        select();
        return;
    }
    phase="REASSESS";reason="Traveler clearance recorded; sensing remaining access requirements";
    radio(STATUS,0,{});reports.clear();known.clear();knownGaps.clear();sites.clear();
    radio(STATUS,0,{},SENSE);schedule(REASSESS_TASK,(requireFullLadder||rootedRadio)?FullCollectionWindow:2000000);
}
void AutonomousAssembly::verifyTravelerAccess(){
    if(phase!="WAIT_PURPOSE")return;
    const Cell entry=explicitEntry?taskEntry:initial.at(self->blockId);
    std::map<Cell,bID> occupied;
    for(const auto &[id,report]:reports)occupied.emplace(report.position,id);
    std::set<Cell> scaffold;
    for(const auto &assignment:assignments)if(assignment.role!="UNUSED_RESOURCE"){
        scaffold.insert(assignment.ga);scaffold.insert(assignment.gb);
    }
    const auto clearFloor=[&](const Cell &cell){
        const auto measured=known.find(cell);
        return cell[2]==0&&measured!=known.end()&&!measured->second&&
            !knownGaps.count(cell)&&!occupied.count(cell);
    };
    if(!clearFloor(entry)){blocked("traveler_entry_not_clear");return;}
    // A point route probe validates reachability from fresh observations.
    // Track whether a path actually used a climbing or crossing surface.
    using State=std::pair<Cell,bool>;
    std::queue<State> frontier;
    std::map<State,State> previous;
    const State start{entry,false};
    frontier.push(start);previous.emplace(start,start);
    const bool requiresStructure=strategy!="NO_CONSTRUCTION";
    const bool bridge=strategy=="BRIDGE";
    const int crossingDirection=activeSite[0]>entry[0]?1:-1;
    while(!frontier.empty()){
        const auto state=frontier.front();frontier.pop();
        const auto &[cell,usedStructure]=state;
        if(cell==activeSite&&(!requiresStructure||usedStructure)){
            int steps=0;
            for(auto point=state;point!=start;point=previous.at(point))++steps;
            log("TRAVELER_ROUTE_VERIFIED model=point_connectivity steps="+std::to_string(steps)+
                " site="+cellText(activeSite)+" strategy="+strategy);
            completePurpose("TRAVELER_ROUTE_PROBE");
            return;
        }
        for(const auto &delta:lattice->getRelativeConnectivity(cell)){
            const Cell next=cell+delta;
            const bool onScaffold=scaffold.count(cell);
            const bool nextScaffold=scaffold.count(next)&&occupied.count(next);
            const bool landing=onScaffold&&next==activeSite&&next[2]>0&&
                !occupied.count(next)&&known.count(next)&&!known.at(next)&&
                known.count(next-Cell(0,0,1))&&known.at(next-Cell(0,0,1));
            if(!landing&&!nextScaffold&&!clearFloor(next))continue;
            // Bridge rails run along X. Traverse the measured gap in the
            // destination direction and exit at its far bank.
            if(bridge&&(knownGaps.count(cell)||knownGaps.count(next))&&
                (next[0]-cell[0]!=crossingDirection||next[1]!=cell[1]||next[2]!=0))continue;
            if(!onScaffold&&nextScaffold&&next[2]!=0)continue;
            if(onScaffold&&nextScaffold&&
                !reports.at(occupied.at(cell)).neighbours.count(occupied.at(next)))continue;
            const State candidate{next,usedStructure||
                (nextScaffold&&(next[2]>0||knownGaps.count(next)))};
            if(previous.emplace(candidate,state).second)frontier.push(candidate);
        }
    }
    blocked("traveler_probe_no_connected_route_to_destination");
}
void AutonomousAssembly::reassess(){
    // Selection is triggered by refreshed observations and outstanding access
    // requirements, never by U selecting a named next structure.
    const std::string previousStrategy=strategy;const Cell previousSite=activeSite;
    select(true);
    if(phase=="BLOCKED"||phase=="DONE")return;
    const std::string nextStrategy=strategy;
    if(history.empty()){
        phase="SELECT";reason="no assembled structure to reclaim; plan remaining access requirement";select();return;
    }
    strategy=previousStrategy;activeSite=previousSite;
    reverse=true;fullReturn=false;reverseUntil=stageBase;phase="RECONFIGURE";
    reason="Traveler clearance recorded; observed remaining access requires "+nextStrategy+"; reclaim modules by native reverse";
    radio(STATUS,0,{});schedule(NEXT,1000);
}
void AutonomousAssembly::setLadderCamera(bool context){
    if(!ladderGeometry||!GlutContext::GUIisEnabled)return;
    // Camera access is presentation-only. Positions come from actual reports.
    auto *camera=Catoms3DWorld::getWorld()->getCamera();
    if(!camera)return;
    const auto front=ladderFrontView(*ladderGeometry,*lattice);
    camera->setTarget(front.target);
    camera->setNearFar(1,10000);
    if(context){
        camera->setFOV(20);
        camera->setDistance(front.distance*std::tan(front.fov*M_PI/360.0)/std::tan(M_PI/18.0));
        camera->setDirection(-65,14);
    }else{
        camera->setFOV(front.fov);
        camera->setDistance(front.distance);
        camera->setDirection(std::atan2(front.outward[1],front.outward[0])*180.0/M_PI,0);
    }
}
std::string AutonomousAssembly::onInterfaceDraw(){
    // This independent snapshot also works when a non-coordinator is selected
    // or when the planning thread is busy. It is never used as robot knowledge.
    const bool detailed=liveSafetyVisible.load();
    if(detailed)LiveSafetyRender::drawPanel(liveSafety.snapshot(),GlutContext::screenWidth,GlutContext::screenHeight);
    if(ladderRepair){
        const auto failed=displayedFailure.load(),spare=displayedSpare.load();
        const auto outcome=runOutcome.load();
        std::string headline="Final ladder rail",detail="Checking the team",stage;
        if(outcome==2){
            headline="Assembly stopped";detail=liveSafety.snapshot().stopReason;stage="blocked";
        }else if(displayedRepairReturn.load()){
            headline=outcome==0?"Checkpoint restored":"Returning to base";
            detail=outcome==0?"Original poses verified":"Retracing approved moves";
            stage=outcome==0?"restored":"returning";
        }else if(displayedRepairComplete.load()){
            headline=spare?"C"+std::to_string(spare)+" attached":"Rail complete";
            detail="Ladder verified  /  40 Catoms";stage="complete";
        }else if(spare){
            headline="C"+std::to_string(spare)+" replaces C"+std::to_string(failed);
            detail="Finishing the upper rail";stage=liveSafety.snapshot().key.tx>=24?"climbing":"assigned";
        }else if(failed){
            headline="C"+std::to_string(failed)+" motor failure";
            detail="Checking for a safe replacement";stage="failed";
        }else if(liveSafety.snapshot().active){
            detail="Finishing the upper rail";
        }
        LiveSafetyRender::drawRepairStatus(headline,detail,outcome==2||(failed&&!spare),
            GlutContext::screenWidth,GlutContext::screenHeight,detailed);
        if(std::getenv("CATOMS_SAFETY_CAPTURE")&&!stage.empty()){
            static std::set<std::string> saved;
            if(!saved.count(stage)&&GlutContext::saveScreen(("repair-"+stage+".ppm").c_str()))saved.insert(stage);
        }
    }
    if(SceneAdapter::guidedObstacle()){
        using LiveSafetyRender::BarrierDemoStage;
        static bool titled=false;
        if(!titled){
            glutSetWindowTitle(SceneAdapter::obstacle->persistent()?"VisibleSim - Blocked Route":"VisibleSim - Moving Barrier Demo");
            titled=true;
        }
        LiveSafetyRender::BarrierDemoView view;
        const auto barrier=SceneAdapter::readObstacle();
        const auto obstaclePhase=barrier.phase;
        view.persistent=SceneAdapter::obstacle->persistent();
        view.reroute=SceneAdapter::obstacle->response==ObstacleResponse::Reroute;
        view.detourSteps=barrier.detour.empty()?0:int(barrier.detour.size()-1);
        view.returning=barrier.returning;
        view.restored=barrier.restored;
        switch(obstaclePhase){
            case ObstaclePhase::Parked:view.stage=BarrierDemoStage::Ready;break;
            case ObstaclePhase::Entering:
            case ObstaclePhase::ObserveBlocked:view.stage=BarrierDemoStage::Crossing;break;
            case ObstaclePhase::Holding:
                view.stage=planningPair.load()>=0?BarrierDemoStage::Clearing:BarrierDemoStage::Waiting;
                break;
            case ObstaclePhase::Retracting:
            case ObstaclePhase::ObserveClear:view.stage=BarrierDemoStage::Clearing;break;
            case ObstaclePhase::Detour:
            case ObstaclePhase::Finished:view.stage=BarrierDemoStage::Moving;break;
        }
        view.awaitingInput=!view.persistent&&obstaclePhase==ObstaclePhase::Holding&&!SceneAdapter::obstacleReleaseRequested.load();
        view.stopped=runOutcome.load()==2;
        view.completed=runOutcome.load()==0;
        if(view.stopped)view.stopReason=liveSafety.snapshot().stopReason;
        LiveSafetyRender::drawBarrierDemo(view,GlutContext::screenWidth,GlutContext::screenHeight);
        if(!detailed)return {};
    }
    const std::unique_lock<std::recursive_mutex> lock(stateMutex,std::try_to_lock);
    if(!lock)return {};
    const bool retainedStructure=phase=="WAIT_PURPOSE"||phase=="DONE";
    if(self->blockId==coordinator&&GlutContext::GUIisEnabled){
        if(!capturedInitial&&pivotCount==0)
            capturedInitial=GlutContext::saveScreen("initial-floor-line.ppm");
        const bool cityBridgeInUse=cityMission&&cityBridgeEnd&&cityNext>cityBridgeEnd&&cityNext<=cityRecoveryStart;
        if(!capturedFarBank&&cityCrossed&&phase=="REASSESS")
            capturedFarBank=GlutContext::saveScreen("city-far-bank.ppm");
        if(cityBridgeInUse&&bridgeCameraFrames==0&&!capturedBridge){
            auto *camera=Catoms3DWorld::getWorld()->getCamera();
            const auto near=lattice->gridToWorldPosition(Cell(cityNearBank,cityPreferredRow,0));
            const auto far=lattice->gridToWorldPosition(Cell(cityFarBank,cityPreferredRow,0));
            overviewTarget=camera->getTarget();
            overviewDirection=camera->getDirectionSpherical();
            overviewAngle=camera->getAngle();
            camera->setTarget(0.5*(near+far));
            camera->setDirection(-90,60);
            camera->setFOV(34);
            camera->setDistance(125);
            bridgeCameraFrames=3;
        }else if(bridgeCameraFrames>0&&--bridgeCameraFrames==0){
            if(cityBridgeInUse)capturedBridge=GlutContext::saveScreen("verified-bridge.ppm");
            auto *camera=Catoms3DWorld::getWorld()->getCamera();
            camera->setTarget(overviewTarget);
            camera->setDirection(overviewDirection[0]-90,overviewDirection[1]);
            camera->setDistance(overviewDirection[2]);
            camera->setFOV(overviewAngle);
        }else if(!cityMission&&!capturedBridge&&strategy=="BRIDGE"&&retainedStructure){
            capturedBridge=GlutContext::saveScreen("verified-bridge.ppm");
        }
    }
    if(!ladderRepair&&self->blockId==coordinator&&ladderGeometry&&strategy=="LADDER"&&retainedStructure&&GlutContext::GUIisEnabled){
        if(captureStage==0){setLadderCamera(false);captureWait=3;captureStage=1;}
        else if(captureWait>0)--captureWait;
        else if(captureStage==1){
            GlutContext::saveScreen("verified-ladder-front.ppm");
            setLadderCamera(true);captureWait=3;captureStage=2;
        }else if(captureStage==2){
            GlutContext::saveScreen("verified-ladder-building.ppm");
            setLadderCamera(false);captureStage=3;
        }
    }
    return {};
}
void AutonomousAssembly::onGlDraw(){
    // Rendering may access ground truth, but cannot feed planner decisions.
    GLint program=0,mode=GL_MODELVIEW;glGetIntegerv(GL_CURRENT_PROGRAM,&program);glGetIntegerv(GL_MATRIX_MODE,&mode);glMatrixMode(GL_MODELVIEW);glPushAttrib(GL_ENABLE_BIT|GL_CURRENT_BIT);glUseProgram(0);glDisable(GL_LIGHTING);glDisable(GL_TEXTURE_2D);glDisable(GL_CULL_FACE);glColor3f(.5f,.52f,.56f);
    for(const auto&b:SceneAdapter::solids){
        const auto [a,c]=SceneAdapter::buildingBounds(b,*lattice);
        glPushMatrix();glTranslatef((a[0]+c[0])/2,(a[1]+c[1])/2,(a[2]+c[2])/2);
        glScalef(c[0]-a[0],c[1]-a[1],c[2]-a[2]);
        // Immediate faces avoid GLUT's cube array state conflicting with the
        // Catoms OBJ renderer. Scenery only; planner still sees bounded masks.
        static const GLfloat vertices[8][3]={{-.5,-.5,-.5},{.5,-.5,-.5},{.5,.5,-.5},{-.5,.5,-.5},{-.5,-.5,.5},{.5,-.5,.5},{.5,.5,.5},{-.5,.5,.5}};
        static const int faces[6][4]={{0,1,2,3},{4,5,6,7},{0,1,5,4},{1,2,6,5},{2,3,7,6},{3,0,4,7}};
        glBegin(GL_QUADS);
        for(int face=0;face<6;++face){float shade=.36f+.045f*face;glColor3f(shade,shade+.02f,shade+.04f);for(int v:faces[face])glVertex3fv(vertices[v]);}
        glEnd();
        if(b.hi[2]-b.lo[2]>=10){
            // Surface details share the terrain box's transform. They do
            // not create openings or change the collision volume.
            glColor3f(.10f,.14f,.19f);
            glBegin(GL_QUADS);
            glVertex3f(-.13f,-.501f,-.5f);glVertex3f(.13f,-.501f,-.5f);
            glVertex3f(.13f,-.501f,-.22f);glVertex3f(-.13f,-.501f,-.22f);
            glEnd();
            for(float z:{-.08f,.20f}){
                for(float x:{-.29f,.29f}){
                    glColor3f(.16f,.35f,.48f);
                    glBegin(GL_QUADS);
                    glVertex3f(x-.085f,-.502f,z-.075f);glVertex3f(x+.085f,-.502f,z-.075f);
                    glVertex3f(x+.085f,-.502f,z+.075f);glVertex3f(x-.085f,-.502f,z+.075f);
                    glEnd();
                    glColor3f(.68f,.75f,.79f);
                    glBegin(GL_LINE_LOOP);
                    glVertex3f(x-.085f,-.503f,z-.075f);glVertex3f(x+.085f,-.503f,z-.075f);
                    glVertex3f(x+.085f,-.503f,z+.075f);glVertex3f(x-.085f,-.503f,z+.075f);
                    glEnd();
                }
            }
            glColor3f(.22f,.25f,.29f);
            glBegin(GL_QUADS);
            glVertex3f(-.5f,-.504f,.43f);glVertex3f(.5f,-.504f,.43f);
            glVertex3f(.5f,-.504f,.5f);glVertex3f(-.5f,-.504f,.5f);
            glEnd();
        }
        glPopMatrix();
    }
    if(cityMission||SceneAdapter::guidedObstacle())glColor3f(.06f,.35f,.63f);
    else glColor3f(.035f,.035f,.05f);
    for(const auto&b:SceneAdapter::gaps){Vector3D a=lattice->gridToWorldPosition(b.lo),c=lattice->gridToWorldPosition(b.hi);glBegin(GL_QUADS);glVertex3f(a[0]-5,a[1]-5,.2f);glVertex3f(c[0]+5,a[1]-5,.2f);glVertex3f(c[0]+5,c[1]+5,.2f);glVertex3f(a[0]-5,c[1]+5,.2f);glEnd();}
    glPopAttrib();glUseProgram(program);glMatrixMode(mode);
    SceneAdapter::drawObstacle(*lattice);
    const bool repairMarkers=ladderRepair&&displayedFailure.load();
    const bool finished=ladderRepair&&displayedRepairComplete.load()&&
        (!displayedRepairReturn.load()||runOutcome.load()==0);
    if(repairMarkers||(liveSafetyVisible.load()&&!finished)){
        const auto view=liveSafety.snapshot();
        const bool showMotion=liveSafetyVisible.load()&&view.active&&!finished;
        if(!repairMarkers&&!showMotion)return;
        const auto positions=displayPositions();
        const auto radius=lattice->gridScale[0]/2.0;
        if(repairMarkers)LiveSafetyRender::drawRepairMarkers(displayedFailure.load(),displayedSpare.load(),positions,radius);
        if(showMotion)LiveSafetyRender::drawScene(view,positions,radius,displayedSpare.load());
    }
}
