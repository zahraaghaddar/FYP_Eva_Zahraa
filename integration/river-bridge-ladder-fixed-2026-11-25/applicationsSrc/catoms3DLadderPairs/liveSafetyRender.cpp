#include "liveSafetyRender.h"
#include "gui/openglViewer.h"
#include "math/vector3D.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <cstdlib>

// Presentation only: every status and arrow comes from the telemetry snapshot.
// Drawing never queries controllers, changes module colors or authorizes motion.
namespace LiveSafetyRender {
namespace Detail {
struct Tint { float r,g,b; };
constexpr Tint Cyan{.12f,.92f,1.f}, Blue{.30f,.59f,1.f}, Green{.28f,.94f,.56f};
constexpr Tint Gold{1.f,.77f,.30f}, Violet{.83f,.57f,1.f};
constexpr Tint Teal{.12f,1.f,.74f}, StopRed{1.f,.40f,.40f};
constexpr double Pi=3.14159265358979323846;

class UntexturedSceneState {
public:
    UntexturedSceneState() {
        glGetIntegerv(GL_CURRENT_PROGRAM,&program);
        glGetIntegerv(GL_ACTIVE_TEXTURE,&activeTexture);
        glPushAttrib(GL_ENABLE_BIT|GL_CURRENT_BIT|GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT|GL_LINE_BIT|GL_TEXTURE_BIT);
        // Unit 1 can still have the depth-comparison texture from the world
        // shadow pass. Disable it for both polygons and bitmap labels.
        glActiveTexture(GL_TEXTURE1);glDisable(GL_TEXTURE_2D);
        glActiveTexture(GL_TEXTURE0);glDisable(GL_TEXTURE_2D);
        glUseProgram(0);
        glDisable(GL_LIGHTING);
        glDisable(GL_COLOR_MATERIAL);
        glDisable(GL_CULL_FACE);
        glDisable(GL_POLYGON_SMOOTH);
    }
    ~UntexturedSceneState() {
        glPopAttrib();
        glActiveTexture(activeTexture);
        glUseProgram(program);
    }
    UntexturedSceneState(const UntexturedSceneState &)=delete;
    UntexturedSceneState &operator=(const UntexturedSceneState &)=delete;
private:
    GLint program=0;
    GLint activeTexture=GL_TEXTURE0;
};

inline void tint(Tint c,float alpha=1.f){glColor4f(c.r,c.g,c.b,alpha);}
inline Tint statusTint(LiveSafety::State state){
    switch(state){
    case LiveSafety::State::Pass:return Green;
    case LiveSafety::State::Blocked:return {1.f,.38f,.39f};
    default:return Gold;
    }
}
inline int textWidth(const std::string &text,void *font){
    int width=0;
    for(unsigned char c:text)width+=glutBitmapWidth(font,c);
    return width;
}
inline std::string fit(std::string text,int pixels,void *font){
    for(char &c:text)if(static_cast<unsigned char>(c)<32||static_cast<unsigned char>(c)>126)c=' ';
    if(pixels<=0)return {};
    if(textWidth(text,font)<=pixels)return text;
    const std::string dots="...";
    if(textWidth(dots,font)>pixels)return {};
    while(!text.empty()&&textWidth(text+dots,font)>pixels)text.pop_back();
    return text+dots;
}
inline void text(int x,int y,const std::string &value,int maxWidth,void *font=GLUT_BITMAP_HELVETICA_12){
    glRasterPos2i(x,y);
    for(unsigned char c:fit(value,maxWidth,font))glutBitmapCharacter(font,c);
}
inline void captureEvidence(const LiveSafety::View &view){
    // Optional development/demo captures use the application's framebuffer,
    // so another desktop window cannot obscure the recorded simulation.
    static const bool enabled=std::getenv("CATOMS_SAFETY_CAPTURE")!=nullptr;
    static unsigned captured=0;
    if(!enabled||!view.active)return;
    const bool complete=std::all_of(view.rows.begin(),view.rows.end(),[](const LiveSafety::Row &row){return row.state==LiveSafety::State::Pass;});
    const unsigned flag=view.stopped?4:complete?2:1;
    if(captured&flag)return;
    const char *file=flag==4?"safety-blocked.ppm":flag==2?"safety-pass.ppm":"safety-wait.ppm";
    if(GlutContext::saveScreen(file))captured|=flag;
}
inline void quad(int x,int y,int w,int h){
    glBegin(GL_QUADS);glVertex2i(x,y);glVertex2i(x+w,y);glVertex2i(x+w,y+h);glVertex2i(x,y+h);glEnd();
}
inline void vertex(const Vector3D &v){glVertex3d(v[0],v[1],v[2]);}
inline Vector3D ringPoint(const Vector3D &p,int axis,double angle,double radius){
    const double c=radius*std::cos(angle),s=radius*std::sin(angle);
    return p+Vector3D(axis==0?0:c,axis==1?0:(axis==0?c:s),axis==2?0:s);
}
inline void halo(const Vector3D &p,double radius,Tint color){
    tint(color);
    // Filled thin ribbons avoid Mesa's legacy wide-line geometry shader path.
    const double inner=radius*.977,outer=radius*1.023;
    glBegin(GL_QUADS);
    for(int axis=0;axis<3;++axis){
        for(int i=0;i<32;++i){
            const double a=2*Pi*i/32,b=2*Pi*(i+1)/32;
            vertex(ringPoint(p,axis,a,inner));vertex(ringPoint(p,axis,a,outer));
            vertex(ringPoint(p,axis,b,outer));vertex(ringPoint(p,axis,b,inner));
        }
    }
    glEnd();
}
inline void label(const Vector3D &p,const std::string &value,Tint color){
    tint(color);glRasterPos3d(p[0],p[1],p[2]);
    for(unsigned char c:value)glutBitmapCharacter(GLUT_BITMAP_HELVETICA_12,c);
}

void centeredLabel(const Vector3D &p,const std::string &value,Tint color,void *font) {
    const float offset=-.5f*textWidth(value,font);
    const auto draw=[&](Tint ink,float x,float y) {
        tint(ink);
        glRasterPos3d(p[0],p[1],p[2]);
        glBitmap(0,0,0,0,offset+x,y,nullptr);
        for(unsigned char c:value)glutBitmapCharacter(font,c);
    };
    constexpr Tint shadow{.04f,.05f,.08f};
    draw(shadow,-1.f,0.f);
    draw(shadow,1.f,0.f);
    draw(shadow,0.f,-1.f);
    draw(shadow,0.f,1.f);
    draw(color,0.f,0.f);
}

struct DemoCaption {
    int step;
    Tint accent;
    std::string headline;
    std::string explanation;
};

DemoCaption barrierCaption(const BarrierDemoView &view) {
    if(view.completed)
        return {3,Green,"Demo complete","The Catoms continued once the route was clear."};
    switch(view.stage){
    case BarrierDemoStage::Ready:
        return {0,Gold,"Watch the orange barrier","The amber track shows where the barrier will move."};
    case BarrierDemoStage::Crossing:
        return {0,Gold,"Barrier crossing","The Catoms hold their positions."};
    case BarrierDemoStage::Waiting:
        return {1,Gold,"Catoms waiting","The barrier occupies the cell marked by the blue ring."};
    case BarrierDemoStage::Clearing:
        return {2,Cyan,"Checking the path","Sensors check the route after the barrier leaves."};
    case BarrierDemoStage::Moving:
        return {3,Green,"Route clear","Fresh approvals are required before the Catoms move."};
    }
    return {0,Gold,"Observing the route","Waiting for sensor reports."};
}

DemoCaption recoveryCaption(const BarrierDemoView &view) {
    if(view.restored || (view.returning && view.completed))
        return {3,Green,"Back at the start","Original positions, orientations and links verified."};
    if(view.returning)
        return {2,Teal,"Returning home","The Catoms check each reverse move before starting."};
    if(view.completed && view.stage==BarrierDemoStage::Moving)
        return {3,Green,"Destination verified","The Catoms reached the goal with the barrier in place."};
    switch(view.stage){
    case BarrierDemoStage::Ready:
        return {0,Cyan,"Following the original route","The blue ring marks a cell on the planned route."};
    case BarrierDemoStage::Crossing:
        return {1,Gold,"Barrier entering the route","The Catoms hold still while the barrier moves."};
    case BarrierDemoStage::Waiting:
        if(!view.reroute)
            return {2,Gold,"Route blocked","The Catoms hold position. Rerouting is off."};
        return {1,Gold,"Route blocked","The barrier stays. The Catoms need a new route."};
    case BarrierDemoStage::Clearing:
        return {2,Gold,"Checking alternatives","The controller looks for a safe sequence of rotations."};
    case BarrierDemoStage::Moving:
        return {2,Teal,"Following the detour","Teal arrows show the pair's route. Each move needs approval."};
    }
    return {0,Gold,"Observing the route","Waiting for sensor reports."};
}
}

void drawBarrierDemo(const BarrierDemoView &view,int width,int height) {
    if(width<180||height<260)return;
    using namespace Detail;
    constexpr Tint ink{.94f,.97f,1.f}, muted{.72f,.80f,.87f};
    constexpr Tint background{.035f,.073f,.12f};
    auto [step,accent,headline,explanation]=view.persistent?recoveryCaption(view):barrierCaption(view);
    const bool stopOnly=view.persistent&&!view.reroute;
    if(view.stopped){
        accent=StopRed;
        headline="Catoms stopped";
        explanation="Press K to see the safety checks.";
        if(stopOnly && view.stage==BarrierDemoStage::Waiting){
            headline="Stopped at the barrier";
            explanation="Rerouting is off. The blocked move was cancelled.";
        }else if(view.stopReason=="persistent_obstacle_occupies_required_target"){
            headline="Required destination blocked";
            explanation="Every route needs this cell. The Catoms hold position.";
        }else if(view.stopReason=="no_safe_detour_found_within_search_limit"){
            headline="No safe detour found";
            explanation="Search stopped. The pair stays at its last verified position.";
        }else if(view.returning){
            headline="Return paused for safety";
            explanation="A return check failed. Press K for the reason.";
        }
    }
    std::array<const char *,4> stages{"Cross","Wait","Check","Move"};
    std::string title="MOVING BARRIER";
    if(stopOnly){
        title="REROUTING OFF";
        stages={"Original route","Barrier","Stop",""};
    }else if(view.persistent){
        title="AUTOMATIC REROUTING";
        stages={"Original route","Barrier","Detour","Goal"};
        if(view.returning || view.restored){
            title="SAFE RETURN";
            stages={"Goal","Clearance","Return","Home"};
        }
    }

    const int margin=14;
    const int cardWidth=std::min(420,width-2*margin);
    const int cardHeight=height>=400?183:155;
    const int right=width-margin, top=height-margin;
    const int left=right-cardWidth, bottom=top-cardHeight;
    const int inset=left+14, content=cardWidth-28;
    const bool compact=cardWidth<300;
    const bool showAction=!view.persistent&&view.awaitingInput&&!view.stopped&&!view.completed;
    const UntexturedSceneState state;
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_SCISSOR_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    GLint oldMode=GL_MODELVIEW;
    glGetIntegerv(GL_MATRIX_MODE,&oldMode);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0,width,0,height,-1,1);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();

    tint({0.f,0.f,0.f},.32f);
    quad(left+3,bottom-4,cardWidth,cardHeight);
    tint(background,.97f);
    quad(left,bottom,cardWidth,cardHeight);
    tint(accent);
    quad(left,top-3,cardWidth,3);
    text(inset,top-25,title,content,GLUT_BITMAP_HELVETICA_12);

    const int stageCount=stopOnly?3:4;
    const int gap=4, tileWidth=(content-(stageCount-1)*gap)/stageCount;
    for(int index=0;index<stageCount;++index){
        const int x=inset+index*(tileWidth+gap);
        const bool active=index==step;
        const Tint color=active?accent:index<step?Green:muted;
        tint(color,active?.23f:.08f);
        quad(x,top-58,tileWidth,22);
        tint(color);
        if(active)quad(x,top-58,tileWidth,2);
        text(x+5,top-50,stages[index],tileWidth-8,GLUT_BITMAP_HELVETICA_10);
    }

    tint(accent);
    text(inset,top-85,headline,content,compact?GLUT_BITMAP_HELVETICA_12:GLUT_BITMAP_HELVETICA_18);
    tint(ink);
    std::string first=explanation, second;
    if(textWidth(first,GLUT_BITMAP_HELVETICA_12)>content){
        const auto split=first.find_last_of(' ');
        while(first.size() && textWidth(first,GLUT_BITMAP_HELVETICA_12)>content){
            const auto boundary=first.find_last_of(' ');
            if(boundary==std::string::npos)break;
            first.resize(boundary);
        }
        if(first.size()<explanation.size()&&split!=std::string::npos)
            second=explanation.substr(first.size()+1);
    }
    text(inset,top-106,first,content);
    text(inset,top-122,second,content);

    if(showAction){
        const int actionY=bottom+9;
        tint(accent,.18f);
        quad(inset,actionY,content,21);
        tint(accent);
        text(inset+7,actionY+6,"ENTER",46);
        tint(ink);
        text(inset+57,actionY+6,"Move the barrier away",content-64);
        if(cardHeight>=180){
            tint(muted);
            text(inset,bottom+37,"K   Safety checks",content);
        }
    }else if(cardHeight>=180){
        if(view.persistent && view.detourSteps>0 && !view.returning){
            tint(Teal);
            const std::string unit=view.detourSteps==1?" rotation":" rotations";
            text(inset,bottom+36,"Detour plan   "+std::to_string(view.detourSteps)+unit,content);
        }
        tint(muted);
        text(inset,bottom+15,"K   Safety checks",content);
    }
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(oldMode);
    if(view.persistent && std::getenv("CATOMS_SAFETY_CAPTURE")){
        static std::set<std::string> saved;
        const char *file=nullptr;
        if(view.stopped)file="detour-stopped.ppm";
        else if(view.restored)file="detour-restored.ppm";
        else if(view.returning)file="detour-return.ppm";
        else if(view.completed)file="detour-goal.ppm";
        else if(view.stage==BarrierDemoStage::Moving)file="detour-route.ppm";
        else if(view.stage==BarrierDemoStage::Waiting)file="detour-occupied.ppm";
        if(file && !saved.count(file) && GlutContext::saveScreen(file))saved.insert(file);
    }
}

void drawBarrierTrack(const Vector3D &parked,const Vector3D &destination,double radius,bool persistent) {
    if(!std::isfinite(radius)||radius<=0)return;
    using namespace Detail;
    const double paintHeight=radius*.065;
    const Vector3D start(parked[0],parked[1],paintHeight);
    const Vector3D target(destination[0],destination[1],paintHeight);
    const auto delta=target-start;
    const double length=delta.norme();
    const UntexturedSceneState state;
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_FALSE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);

    if(std::isfinite(length)&&length>radius*.2){
        const auto direction=(1.0/length)*delta;
        const auto side=Vector3D(-direction[1],direction[0],0);
        const double trackLength=length-std::min(radius*1.55,length*.25);
        const auto paintStrip=[&](double from,double to,double halfWidth) {
            const auto a=start+from*direction;
            const auto b=start+to*direction;
            const auto width=halfWidth*side;
            vertex(a-width);
            vertex(b-width);
            vertex(b+width);
            vertex(a+width);
        };
        glBegin(GL_QUADS);
        tint({.12f,.10f,.065f},.80f);
        paintStrip(0,trackLength,radius*.72);
        tint(Gold,.98f);
        const int count=std::clamp(int(std::ceil(trackLength/(2*radius))),1,18);
        const double spacing=trackLength/count;
        for(int dash=0;dash<count;++dash)
            paintStrip(dash*spacing,(dash+.68)*spacing,radius*.44);
        glEnd();
    }

    // The ring marks the Catom destination independently from the barrier track.
    const auto ring=[&](double inner,double outer) {
        constexpr int segments=40;
        glBegin(GL_QUADS);
        for(int segment=0;segment<segments;++segment){
            const double a=2*Pi*segment/segments;
            const double b=2*Pi*(segment+1)/segments;
            vertex(ringPoint(target,2,a,inner));
            vertex(ringPoint(target,2,a,outer));
            vertex(ringPoint(target,2,b,outer));
            vertex(ringPoint(target,2,b,inner));
        }
        glEnd();
    };
    tint({.04f,.12f,.15f},.92f);
    ring(1.08*radius,1.58*radius);
    tint(Cyan);
    ring(1.17*radius,1.47*radius);
    centeredLabel(target+Vector3D(0,0,radius*.28),persistent?"Original route":"Next Catom cell",
                  Cyan,GLUT_BITMAP_HELVETICA_12);
}

void drawDetour(const std::vector<Vector3D> &points,double radius,bool returning) {
    if(points.size()<2 || !std::isfinite(radius) || radius<=0)return;
    using namespace Detail;
    const UntexturedSceneState state;
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_FALSE);
    glDisable(GL_BLEND);

    // These arrows connect planned waypoints. VisibleSim draws the actual
    // rotation arcs, which can curve away from the straight line between cells.
    for(std::size_t i=1;i<points.size();++i){
        const auto &from=points[returning?i:i-1];
        const auto &to=points[returning?i-1:i];
        const auto delta=to-from;
        const double length=delta.norme();
        if(!std::isfinite(length) || length<.05*radius)continue;
        const auto direction=(1.0/length)*delta;
        auto side=Vector3D(-direction[1],direction[0],0);
        if(side.norme()<1e-5)side=Vector3D(1,0,0);
        side=side.normer();
        const double size=std::min(radius,length*.5);
        const auto base=to-(.68*size)*direction;
        const auto drawArrow=[&](Tint color,double width,double border) {
            const auto edge=(size*width)*side;
            const auto wing=(size*(width+.22))*side;
            tint(color);
            glBegin(GL_QUADS);
            vertex(from-edge);vertex(from+edge);
            vertex(base+edge);vertex(base-edge);
            glEnd();
            glBegin(GL_TRIANGLES);
            vertex(to+(size*border)*direction);
            vertex(base+wing);vertex(base-wing);
            glEnd();
        };
        drawArrow({.01f,.12f,.13f},.17,.10);
        drawArrow(Teal,.10,0);
    }
}

void drawRepairStatus(const std::string &title,const std::string &detail,bool alert,
                      int width,int height,bool panelVisible){
    using namespace Detail;
    const int w=std::min(236,width-24),x=width-12-w;
    const int y=height-70-(panelVisible&&x<384?360:0);
    if(y<12||w<140)return;
    const UntexturedSceneState state;
    glDisable(GL_DEPTH_TEST);glDisable(GL_SCISSOR_TEST);
    glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    GLint oldMode=GL_MODELVIEW;glGetIntegerv(GL_MATRIX_MODE,&oldMode);
    glMatrixMode(GL_PROJECTION);glPushMatrix();glLoadIdentity();glOrtho(0,width,0,height,-1,1);
    glMatrixMode(GL_MODELVIEW);glPushMatrix();glLoadIdentity();
    glColor4f(.025f,.055f,.105f,.95f);quad(x,y,w,58);
    tint(alert?StopRed:Teal);quad(x,y,3,58);
    text(x+14,y+34,title,w-24,GLUT_BITMAP_HELVETICA_18);
    glColor3f(.78f,.84f,.91f);text(x+14,y+13,detail,w-24);
    glPopMatrix();glMatrixMode(GL_PROJECTION);glPopMatrix();glMatrixMode(oldMode);
}

void drawRepairMarkers(unsigned failed,unsigned spare,const std::map<unsigned,Vector3D> &positions,double radius){
    using namespace Detail;
    const UntexturedSceneState state;
    glDisable(GL_DEPTH_TEST);
    for(unsigned id:{failed,spare}){
        const auto p=positions.find(id);
        if(!id||p==positions.end())continue;
        const auto color=id==failed?StopRed:Teal;
        halo(p->second,1.25*radius,color);
        const double offset=id==failed?-1.95:1.85;
        centeredLabel(p->second+Vector3D(0,0,offset*radius),"C"+std::to_string(id),color,GLUT_BITMAP_HELVETICA_12);
    }
}

void drawPanel(const LiveSafety::View &view,int width,int height){
    const int panelWidth=std::min(360,width-24),panelHeight=std::min(view.active?350:230,height-24);
    if(panelWidth<150||panelHeight<100)return;
    const int left=12,top=height-12,bottom=top-panelHeight;
    GLint oldMode=GL_MODELVIEW,oldProgram=0;
    glGetIntegerv(GL_MATRIX_MODE,&oldMode);glGetIntegerv(GL_CURRENT_PROGRAM,&oldProgram);
    glPushAttrib(GL_ENABLE_BIT|GL_CURRENT_BIT|GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT|GL_LINE_BIT|GL_SCISSOR_BIT);
    glUseProgram(0);glDisable(GL_DEPTH_TEST);glDisable(GL_LIGHTING);glDisable(GL_TEXTURE_2D);glDisable(GL_CULL_FACE);
    glDisable(GL_SCISSOR_TEST);glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    glMatrixMode(GL_PROJECTION);glPushMatrix();glLoadIdentity();glOrtho(0,width,0,height,-1,1);
    glMatrixMode(GL_MODELVIEW);glPushMatrix();glLoadIdentity();
    glColor4f(.025f,.055f,.105f,.96f);Detail::quad(left,bottom,panelWidth,panelHeight);
    Detail::tint(Detail::Cyan,.8f);glLineWidth(1.f);glDisable(GL_LINE_SMOOTH);glDisable(GL_LINE_STIPPLE);
    Detail::quad(left,bottom,panelWidth,1);Detail::quad(left,top-1,panelWidth,1);
    Detail::quad(left,bottom,1,panelHeight);Detail::quad(left+panelWidth-1,bottom,1,panelHeight);
    const int inset=left+12,content=panelWidth-24;
    Detail::tint(Detail::Cyan);Detail::text(inset,top-20,"LIVE SAFETY + COMMUNICATION   [K]",content);
    if(panelHeight<210){
        if(view.stopped){
            glColor4f(.025f,.055f,.105f,1.f);Detail::quad(inset,top-26,content,18);
            Detail::tint(Detail::statusTint(LiveSafety::State::Blocked));
            Detail::text(inset,top-22,"LIVE SAFETY: BLOCKED",content);
        }
        const int rowHeight=std::max(11,std::min(24,(panelHeight-42)/5));
        constexpr std::array<LiveSafety::Check,5> checks{{LiveSafety::Check::Collision,LiveSafety::Check::Source,
            LiveSafety::Check::Pivot,LiveSafety::Check::Partner,LiveSafety::Check::Attachment}};
        for(std::size_t i=0;i<checks.size();++i){
            const int y=top-40-int(i)*rowHeight;
            glColor3f(.91f,.94f,.98f);
            Detail::text(inset,y,LiveSafety::checkName(checks[i]),content-57,GLUT_BITMAP_HELVETICA_10);
            Detail::tint(Detail::statusTint(view.rows[i].state));
            Detail::text(left+panelWidth-63,y,LiveSafety::stateName(view.rows[i].state),51,GLUT_BITMAP_HELVETICA_10);
        }
        glPopMatrix();glMatrixMode(GL_PROJECTION);glPopMatrix();glMatrixMode(oldMode);
        glPopAttrib();glUseProgram(oldProgram);
        return;
    }
    glColor3f(.89f,.93f,.98f);
    const std::string team=view.active?"Tx "+std::to_string(view.key.tx)+" | Pair "+std::to_string(view.pair+1)+" | C"+
        std::to_string(view.moving)+" + C"+std::to_string(view.partner):"Pre-movement checks";
    Detail::text(inset,top-36,team,content);
    Detail::tint(view.stopped?Detail::statusTint(LiveSafety::State::Blocked):Detail::Gold);
    Detail::text(inset,top-51,view.stopped?"BLOCKED: "+view.stopReason:(!view.stage.empty()?view.stage:"Collecting observations"),content);

    const bool details=panelHeight>=300;
    const int rowHeight=details?34:24;
    const int badgeWidth=76,rowTop=top-58;
    constexpr std::array<LiveSafety::Check,5> checks{{LiveSafety::Check::Collision,LiveSafety::Check::Source,
        LiveSafety::Check::Pivot,LiveSafety::Check::Partner,LiveSafety::Check::Attachment}};
    for(std::size_t i=0;i<checks.size();++i){
        const auto &row=view.rows[i];const int y=rowTop-int(i)*rowHeight;
        glColor3f(.91f,.94f,.98f);
        Detail::text(inset,y-13,LiveSafety::checkName(checks[i]),content-badgeWidth-8);
        const auto color=Detail::statusTint(row.state);
        Detail::tint(color,.15f);Detail::quad(left+panelWidth-badgeWidth-12,y-16,badgeWidth,16);
        Detail::tint(color);Detail::text(left+panelWidth-badgeWidth-8,y-13,LiveSafety::stateName(row.state),badgeWidth-8);
        if(details){
            glColor3f(.65f,.73f,.83f);
            Detail::text(inset,y-28,row.detail.empty()?"Awaiting evidence for this movement":row.detail,content);
        }
    }
    int y=rowTop-int(checks.size())*rowHeight-16;
    // Optional traffic lines disappear before safety rows when space is tight.
    const int footerHeight=panelHeight>=250?43:0;
    const int messageCount=std::min(3,std::max(0,(y-bottom-footerHeight-18)/15));
    if(messageCount>0){
        glColor3f(.88f,.91f,.96f);Detail::text(inset,y,"RECENT DELIVERED MESSAGES",content);y-=16;
        if(view.arrows.empty()){
            glColor3f(.65f,.73f,.83f);Detail::text(inset,y,"Waiting for communication",content);
        }else{
            int count=0;
            for(auto it=view.arrows.rbegin();it!=view.arrows.rend()&&count<messageCount;++it,++count,y-=15){
                Detail::tint(it->physical?Detail::Gold:Detail::Violet);
                Detail::text(inset,y,"C"+std::to_string(it->from)+" -> C"+std::to_string(it->to)+"  "+it->label,content);
            }
        }
    }
    if(footerHeight){
        Detail::tint(Detail::Cyan);Detail::text(inset,bottom+29,"Cyan: moving   Blue: partner   Green: pivot",content);
        glColor3f(.65f,.73f,.83f);Detail::text(inset,bottom+13,"Gold: physical message   Violet: radio hop",content);
    }
    glPopMatrix();glMatrixMode(GL_PROJECTION);glPopMatrix();glMatrixMode(oldMode);
    glPopAttrib();glUseProgram(oldProgram);
    Detail::captureEvidence(view);
}

void drawScene(const LiveSafety::View &view,const std::map<unsigned,Vector3D> &positions,double radius,unsigned trackedSpare){
    if(!view.active||radius<=0)return;
    const Detail::UntexturedSceneState state;
    glDisable(GL_DEPTH_TEST);glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    const std::array<unsigned,3> ids{{view.moving,view.partner,view.pivot}};
    const std::array<Detail::Tint,3> colors{{Detail::Cyan,Detail::Blue,Detail::Green}};
    const std::array<const char*,3> roles{{"moving","partner","pivot"}};
    for(std::size_t i=0;i<ids.size();++i){
        auto p=positions.find(ids[i]);if(!ids[i]||p==positions.end())continue;
        if(ids[i]==trackedSpare)continue; // Already has a persistent ring and ID.
        const int duplicate=int(std::count(ids.begin(),ids.begin()+i,ids[i]));
        Detail::halo(p->second,radius*(1.16+.18*duplicate),colors[i]);
        if(trackedSpare)continue;
        const auto location=p->second+Vector3D(0,0,radius*(1.55+.65*duplicate));
        Detail::label(location,"C"+std::to_string(ids[i])+" "+roles[i],colors[i]);
    }
    // A bounded trail of actual delivered hops; no inferred/direct radio links.
    int drawn=0;
    for(auto it=view.arrows.rbegin();it!=view.arrows.rend()&&drawn<6;++it){
        auto a=positions.find(it->from),b=positions.find(it->to);
        if(a==positions.end()||b==positions.end()||a==b)continue;
        const auto delta=b->second-a->second;const double length=delta.norme();if(length<1e-6)continue;
        const auto direction=(1.0/length)*delta;
        auto side=Vector3D(-direction[1],direction[0],0);
        if(side.norme()<1e-5)side=Vector3D(1,0,0);
        side=side.normer();
        const double offset=radius*(.16+.14*(drawn%3));
        const auto start=a->second+radius*.8*direction+offset*side+Vector3D(0,0,radius*.65);
        const auto finish=b->second-radius*.8*direction+offset*side+Vector3D(0,0,radius*.65);
        const double usable=(finish-start).norme();
        if(usable<radius*.15)continue;
        const double head=std::min(radius*.55,usable*.35);
        Detail::tint(it->physical?Detail::Gold:Detail::Violet,.9f);
        // Shafts and dashes are narrow filled ribbons, never GL_LINES. This
        // keeps outlines/arrows independent of the driver's line expansion.
        const auto halfWidth=(radius*.035)*side;
        const auto ribbon=[&](const Vector3D &a,const Vector3D &b){
            Detail::vertex(a-halfWidth);Detail::vertex(a+halfWidth);
            Detail::vertex(b+halfWidth);Detail::vertex(b-halfWidth);
        };
        const auto shaftEnd=finish-head*direction;
        glBegin(GL_QUADS);
        if(it->physical)ribbon(start,shaftEnd);
        else for(int dash=0;dash<12;dash+=2)
            ribbon(start+(double(dash)/12.0)*(shaftEnd-start),
                   start+(double(dash+1)/12.0)*(shaftEnd-start));
        glEnd();
        glBegin(GL_TRIANGLES);Detail::vertex(finish);
        Detail::vertex(shaftEnd+.55*head*side);Detail::vertex(shaftEnd-.55*head*side);glEnd();
        ++drawn;
    }
}

void drawObstacle(const Vector3D &center,double radius,bool persistent) {
    if(!std::isfinite(radius)||radius<=0)return;
    const Detail::UntexturedSceneState state;
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);

    // Inscribed polygons draw the modeled sphere. The amber band is part of
    // the surface so it does not extend the visible barrier beyond its radius.
    constexpr int slices=24,stacks=16;
    const auto surface=[&](double latitude,double longitude,Detail::Tint color) {
        const double x=std::cos(latitude)*std::cos(longitude);
        const double y=std::cos(latitude)*std::sin(longitude);
        const double z=std::sin(latitude);
        const float light=float(.56+.44*std::max(0.0,-.48*x-.36*y+.80*z));
        Detail::tint({color.r*light,color.g*light,color.b*light});
        glVertex3d(center[0]+radius*x,center[1]+radius*y,center[2]+radius*z);
    };
    glBegin(GL_QUADS);
    for(int stack=0;stack<stacks;++stack) {
        const double south=Detail::Pi*(double(stack)/stacks-.5);
        const double north=Detail::Pi*(double(stack+1)/stacks-.5);
        const bool band=stack==stacks/2-1||stack==stacks/2;
        const Detail::Tint color=band?Detail::Tint{1.f,.82f,.32f}:Detail::Tint{1.f,.34f,.06f};
        for(int slice=0;slice<slices;++slice) {
            const double west=2*Detail::Pi*slice/slices;
            const double east=2*Detail::Pi*(slice+1)/slices;
            surface(south,west,color);
            surface(south,east,color);
            surface(north,east,color);
            surface(north,west,color);
        }
    }
    glEnd();

    glDisable(GL_DEPTH_TEST);
    Detail::centeredLabel(center+Vector3D(0,0,radius*1.35),persistent?"Barrier":"Moving barrier",
                          {1.f,.94f,.77f},GLUT_BITMAP_HELVETICA_18);
}
}
