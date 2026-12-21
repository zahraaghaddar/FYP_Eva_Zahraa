// This executable is an isolated planning world. Its state changes explore
// hypotheses only. The live application must execute returned pivots natively.
#include <algorithm>
#include <array>
#include <cstdlib>
#include <fstream>
#include <map>
#include <queue>
#include <set>
#include <tuple>
#include "robots/catoms3D/catoms3DBlockCode.h"
#include "robots/catoms3D/catoms3DMotionEngine.h"
#include "robots/catoms3D/catoms3DSimulator.h"
#include "sourceSafety.h"

using namespace BaseSimulator;
using namespace Catoms3D;
using Cell = Cell3DPosition;

namespace {
struct Pose {
    std::array<Cell,2> cell;
    std::array<short,2> orientation;
    bool operator<(const Pose &other) const {
        return std::tie(cell,orientation)<std::tie(other.cell,other.orientation);
    }
};
struct Step {
    bID moving=0,pivot=0;
    Cell source,destination;
    short orientation=0;
};
struct Node {
    Pose pose;
    int parent=-1,depth=0;
    Step step;
};
class Planner final : public Catoms3DBlockCode {
    Catoms3DBlock *self;
public:
    explicit Planner(Catoms3DBlock *block):Catoms3DBlockCode(block),self(block){}
    void startup() override {
        if(self->blockId!=1)return;
        const char *input=std::getenv("CATOMS_NATIVE_PLAN_INPUT");
        const char *output=std::getenv("CATOMS_NATIVE_PLAN_OUTPUT");
        if(!input||!output)return;
        std::ifstream request(input);
        bID aId,bId;
        int x,y,z;
        Cell ga,gb;
        request>>aId>>bId>>x>>y>>z;ga=Cell(x,y,z);
        request>>x>>y>>z;gb=Cell(x,y,z);
        std::set<Cell> free,gaps,solids;
        std::vector<bID> sourceMembers;
        int radioRadius=0;
        bool requireGroundedSweep=false;
        char kind;
        while(request>>kind>>x>>y>>z){
            if(kind=='F')free.insert(Cell(x,y,z));
            if(kind=='G')gaps.insert(Cell(x,y,z));
            if(kind=='S')solids.insert(Cell(x,y,z));
            if(kind=='R')radioRadius=x;
            if(kind=='A')requireGroundedSweep=x!=0;
            if(kind=='C'&&x>0)sourceMembers.push_back(bID(x));
        }
        auto *world=Catoms3DWorld::getWorld();
        auto *a=static_cast<Catoms3DBlock*>(world->getBlockById(aId));
        auto *b=static_cast<Catoms3DBlock*>(world->getBlockById(bId));
        std::ofstream result(output);
        if(!a||!b||free.empty()){result<<"INVALID_INPUT\n";return;}
        auto *grid=world->lattice;
        const auto adjacent=[&](const Cell &first,const Cell &second){
            return grid->cellsAreAdjacent(first,second);
        };
        std::map<bID,Cell> sourcePoses;for(const auto &[id,module]:world->getMap())sourcePoses[id]=module->position;
        if(!SourceSafety::connected(sourcePoses,sourceMembers,adjacent)){
            result<<"SOURCE_REMAINDER_DISCONNECTED\n";return;
        }
        const auto reset=[&](const Pose &pose){
            world->disconnectBlock(a,false);world->disconnectBlock(b,false);
            a->setPositionAndOrientation(pose.cell[0],pose.orientation[0]);
            b->setPositionAndOrientation(pose.cell[1],pose.orientation[1]);
            grid->insert(a,a->position,false);grid->insert(b,b->position,false);
            world->linkBlock(a->position);world->linkBlock(b->position);
        };
        const auto terrainClear=[&](Catoms3DRotation rotation,const Cell &source,const Cell &destination){
            const Vector3D start=grid->gridToWorldPosition(source);
            const double diameter=(grid->gridToWorldPosition(source+Cell(1,0,0))-start).norme();
            std::vector<Vector3D> centers;
            for(int x=std::min(source[0],destination[0])-2;x<=std::max(source[0],destination[0])+2;++x)
                for(int y=std::min(source[1],destination[1])-2;y<=std::max(source[1],destination[1])+2;++y)
                    for(int z=std::max(0,std::min(source[2],destination[2])-2);z<=std::max(source[2],destination[2])+2;++z){
                        const Cell cell(x,y,z);
                        if(!grid->isInGrid(cell))continue;
                        if(solids.count(cell))centers.push_back(grid->gridToWorldPosition(cell));
                        else if(!free.count(cell))return false;
                    }
            if(centers.empty())return true;
            Vector3D previous=start;Matrix pose;bool end;
            do{
                end=rotation.nextStep(pose);
                const auto next=pose*Vector3D(0,0,0,1);
                const auto segment=next-previous;
                for(const auto &center:centers){
                    const auto offset=center-previous;
                    const double length=segment.norme2();
                    const double fraction=length>0?std::clamp((offset*segment)/length,0.0,1.0):0.0;
                    if((offset-fraction*segment).norme2()<diameter*diameter*(1.0-1e-5))return false;
                }
                previous=next;
            }while(!end);
            return true;
        };
        const auto heuristic=[&](const Pose &pose){
            const auto distance=[](const Cell &p,const Cell &q){
                return std::abs(p[0]-q[0])+std::abs(p[1]-q[1])+std::abs(p[2]-q[2]);
            };
            return std::min(distance(pose.cell[0],ga)+distance(pose.cell[1],gb),
                            distance(pose.cell[0],gb)+distance(pose.cell[1],ga));
        };
        const auto withinRadio=[&](const Cell &p,const Cell &q){
            const int dx=p[0]-q[0],dy=p[1]-q[1],dz=p[2]-q[2];
            return dx*dx+dy*dy+dz*dz<=radioRadius*radioRadius;
        };
        std::vector<Cell> fixedPositions;
        for(const auto &[id,block]:world->getMap())
            if(id!=aId&&id!=bId)fixedPositions.push_back(block->position);
        const auto floorSupported=[&](const Cell &cell){
            return cell[2]==0&&!gaps.count(cell)&&free.count(cell);
        };
        std::vector<Cell> fixedGrounded;
        std::vector<std::vector<Cell>> fixedUngrounded;
        if(requireGroundedSweep){
            std::set<size_t> classified;
            for(size_t i=0;i<fixedPositions.size();++i){
                if(!classified.insert(i).second)continue;
                std::vector<Cell> component;
                std::queue<size_t> frontier;
                frontier.push(i);
                bool hasFloor=false;
                while(!frontier.empty()){
                    const auto current=fixedPositions[frontier.front()];frontier.pop();
                    component.push_back(current);
                    hasFloor=hasFloor||floorSupported(current);
                    for(size_t j=0;j<fixedPositions.size();++j){
                        if(classified.count(j)||!adjacent(current,fixedPositions[j]))continue;
                        classified.insert(j);frontier.push(j);
                    }
                }
                if(hasFloor)fixedGrounded.insert(fixedGrounded.end(),component.begin(),component.end());
                else fixedUngrounded.push_back(std::move(component));
            }
        }
        const auto stationaryGrounded=[&](const Cell &partner){
            const auto touches=[&](const std::vector<Cell> &component){
                return std::any_of(component.begin(),component.end(),
                    [&](const Cell &cell){return adjacent(partner,cell);});
            };
            // Every fixed component without floor contact depends on the
            // stationary partner. A settled mover touches that same partner.
            return (floorSupported(partner)||touches(fixedGrounded))&&
                std::all_of(fixedUngrounded.begin(),fixedUngrounded.end(),touches);
        };
        std::vector<std::vector<Cell>> radioComponents;
        std::set<size_t> classified;
        for(size_t i=0;i<fixedPositions.size();++i){
            if(!classified.insert(i).second)continue;
            std::vector<Cell> component;
            std::queue<size_t> queue;queue.push(i);
            while(!queue.empty()){
                const auto current=fixedPositions[queue.front()];queue.pop();
                component.push_back(current);
                for(size_t j=0;j<fixedPositions.size();++j)
                    if(!classified.count(j)&&withinRadio(current,fixedPositions[j])){
                        classified.insert(j);queue.push(j);
                    }
            }
            radioComponents.push_back(std::move(component));
        }
        const auto radioConnected=[&](const Pose &pose){
            if(radioRadius<=0)return true;
            bool pairLinked=withinRadio(pose.cell[0],pose.cell[1]);
            for(const auto &component:radioComponents){
                int contacts=0;
                for(const auto &cell:component){
                    if(withinRadio(cell,pose.cell[0]))contacts|=1;
                    if(withinRadio(cell,pose.cell[1]))contacts|=2;
                    if(contacts==3)break;
                }
                if(contacts==0)return false;
                if(contacts==3)pairLinked=true;
            }
            return pairLinked;
        };
        std::vector<Node> nodes{{{{a->position,b->position},{short(a->orientationCode),short(b->orientationCode)}}}};
        std::map<Pose,int> best{{nodes.front().pose,0}};
        using Entry=std::pair<int,int>;
        std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> frontier;
        frontier.emplace(heuristic(nodes.front().pose),0);
        int solution=-1;
        while(!frontier.empty()&&nodes.size()<16000){
            const int index=frontier.top().second;frontier.pop();
            const auto current=nodes[index];
            if(best.at(current.pose)!=current.depth)continue;
            if(heuristic(current.pose)==0){solution=index;break;}
            reset(current.pose);
            for(int member=0;member<2;++member){
                auto *mobile=member==0?a:b;
                auto *partner=member==0?b:a;
                // A bridge module may be the sole link to a bank. Test
                // the stationary graph without the moving module first.
                if(requireGroundedSweep&&!stationaryGrounded(partner->position))continue;
                for(const auto &candidate:Catoms3DMotionEngine::getAllRotationsForModule(mobile)){
                    auto rotation=candidate.second;
                    rotation.init(static_cast<Catoms3DGlBlock*>(mobile->ptrGlBlock)->mat);
                    Cell destination;short orientation;
                    rotation.getFinalPositionAndOrientation(destination,orientation);
                    if(!free.count(destination)||!adjacent(destination,partner->position))continue;
                    if(!terrainClear(rotation,mobile->position,destination))continue;
                    // The stationary partner needs a floor or external anchor.
                    bool anchored=partner->position[2]==0&&!gaps.count(partner->position);
                    for(const auto &delta:grid->getRelativeConnectivity(partner->position)){
                        auto *neighbor=grid->getBlock(partner->position+delta);
                        if(neighbor&&neighbor!=mobile)anchored=true;
                    }
                    if(!anchored)continue;
                    Pose next=current.pose;
                    next.cell[member]=destination;next.orientation[member]=orientation;
                    if(!radioConnected(next))continue;
                    const int depth=current.depth+1;
                    const auto old=best.find(next);
                    if(old!=best.end()&&old->second<=depth)continue;
                    best[next]=depth;
                    Step step{mobile->blockId,rotation.pivot->blockId,mobile->position,destination,orientation};
                    nodes.push_back({next,index,depth,step});
                    // Weighted best-first search. Optimality is not claimed.
                    frontier.emplace(depth+3*heuristic(next),int(nodes.size()-1));
                }
            }
        }
        if(solution<0){result<<"SEARCH_EXHAUSTED "<<nodes.size()<<"\n";return;}
        std::vector<Step> steps;
        for(int index=solution;nodes[index].parent>=0;index=nodes[index].parent)
            steps.push_back(nodes[index].step);
        std::reverse(steps.begin(),steps.end());
        result<<"PLAN "<<steps.size()<<" "<<nodes.size()<<"\n";
        for(const auto &step:steps)
            result<<step.moving<<" "<<step.pivot<<" "<<step.source[0]<<" "<<step.source[1]<<" "<<step.source[2]
                  <<" "<<step.destination[0]<<" "<<step.destination[1]<<" "<<step.destination[2]
                  <<" "<<step.orientation<<"\n";
    }
    static BlockCode *build(BuildingBlock *block){return new Planner(static_cast<Catoms3DBlock*>(block));}
};
}
int main(int argc,char **argv){createSimulator(argc,argv,Planner::build);deleteSimulator();}
