// Stand-in for the Pangolin library, which ORB-SLAM3 uses only for its own
// viewer window. This project shows the map in RViz instead, so the viewer is
// left out and these two types are all that the remaining headers need.
#pragma once

typedef unsigned char GLubyte;

namespace pangolin
{
struct OpenGlMatrix {};
}  // namespace pangolin
