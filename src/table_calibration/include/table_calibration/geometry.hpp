#pragma once
#include <array>
#include <cmath>
#include <optional>
namespace table_calibration {
using Homography = std::array<double,9>;
struct XY { double x,y; };
inline std::optional<XY> project(const Homography &h,double u,double v) {
  if(!std::isfinite(u)||!std::isfinite(v)) return {};
  const double w=h[6]*u+h[7]*v+h[8];
  if(!std::isfinite(w)||std::abs(w)<1e-12) return {};
  XY p{(h[0]*u+h[1]*v+h[2])/w,(h[3]*u+h[4]*v+h[5])/w};
  if(!std::isfinite(p.x)||!std::isfinite(p.y)) return {};
  return p;
}
inline bool within(XY p,double width,double height,double margin=0.001) {
  return std::isfinite(p.x)&&std::isfinite(p.y)&&p.x>=-margin&&p.y>=-margin&&p.x<=width+margin&&p.y<=height+margin;
}
inline XY board_coordinate(int c,int r,int cols,int rows,int origin,double square) {
  return {(origin&1 ? cols-1-c:c)*square,(origin&2 ? rows-1-r:r)*square};
}
}
