#include <table_calibration/geometry.hpp>
#include <iostream>
#include <limits>
using namespace table_calibration;
int main(){
  const double s=0.025/60;
  Homography h{s,0,-160*s,0,s,-150*s,0,0,1};
  auto p=project(h,400,270);
  if(!p||std::abs(p->x-.1)>1e-10||std::abs(p->y-.05)>1e-10) return 1;
  if(project(h,std::numeric_limits<double>::infinity(),1)) return 2;
  if(project(Homography{},1,1)) return 3;
  if(!within(*p,.2,.125)||within({.3,.05},.2,.125)) return 4;
  for(int id=0;id<4;++id){
    auto o=board_coordinate(id&1?8:0,id&2?5:0,9,6,id,.025);
    if(o.x!=0||o.y!=0) return 5;
    auto opposite=board_coordinate(id&1?0:8,id&2?0:5,9,6,id,.025);
    if(std::abs(opposite.x-.2)>1e-10||std::abs(opposite.y-.125)>1e-10) return 6;
  }
  std::cout<<"PASS: projection, invalid input, bounds, four origins\n";
}
