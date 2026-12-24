// Replaces ORB-SLAM3's src/Viewer.cc and src/MapDrawer.cc: the same functions
// without the window. See pangolin/pangolin.h.
#include "MapDrawer.h"
#include "Viewer.h"

namespace ORB_SLAM3
{

MapDrawer::MapDrawer(Atlas * atlas, const string &, Settings *)
: mpAtlas(atlas) {}
void MapDrawer::SetCurrentCameraPose(const Sophus::SE3f &) {}

// Only reached when a viewer exists, which it never does here.
Viewer::Viewer(System *, FrameDrawer *, MapDrawer *, Tracking *, const string &, Settings *) {}
void Viewer::Run() {}
void Viewer::RequestStop() {}
void Viewer::Release() {}
bool Viewer::isStopped() {return true;}

}  // namespace ORB_SLAM3
