#pragma once

#include "liveSafety.h"
#include "math/vector3D.h"
#include <map>
#include <string>
#include <vector>

// Presentation only; no controller or safety decisions read the renderer.
namespace LiveSafetyRender {
enum class BarrierDemoStage { Ready, Crossing, Waiting, Clearing, Moving };

struct BarrierDemoView {
    BarrierDemoStage stage=BarrierDemoStage::Ready;
    bool awaitingInput=false;
    bool stopped=false;
    bool completed=false;
    bool persistent=false;
    bool reroute=false;
    bool returning=false;
    bool restored=false;
    int detourSteps=0;
    std::string stopReason;
};

void drawPanel(const LiveSafety::View &view, int width, int height);
void drawRepairStatus(const std::string &title,const std::string &detail,bool alert,
                      int width,int height,bool panelVisible);
void drawRepairMarkers(unsigned failed,unsigned spare,const std::map<unsigned,Vector3D> &positions,double radius);
void drawScene(const LiveSafety::View &view,
               const std::map<unsigned,Vector3D> &positions, double radius, unsigned trackedSpare=0);
void drawObstacle(const Vector3D &center, double radius, bool persistent=false);
void drawBarrierDemo(const BarrierDemoView &view, int width, int height);
void drawBarrierTrack(const Vector3D &parked, const Vector3D &destination, double radius, bool persistent=false);
void drawDetour(const std::vector<Vector3D> &points, double radius, bool returning);
}
