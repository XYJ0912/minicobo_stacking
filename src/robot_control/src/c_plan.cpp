// ROS 2 Humble. Reuse the course MoveGroupInterface pattern, planning only.
// No call to move(), execute(), a JAKA SDK, an I/O endpoint or a controller.
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cmath>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <thread>
#include <stdexcept>
#include <string>
#include <vector>

using Group=moveit::planning_interface::MoveGroupInterface;
using Pose=geometry_msgs::msg::Pose;
static void check(bool ok,const std::string& msg) {
  if(!ok)throw std::runtime_error(msg);
}
static void show(const geometry_msgs::msg::PoseStamped& stamped) {
  const auto& p=stamped.pose.position;
  const auto& q=stamped.pose.orientation;
  std::cout<<std::fixed<<std::setprecision(8)
    <<"frame "<<stamped.header.frame_id<<"\nxyz "<<p.x<<" "<<p.y<<" "<<p.z
    <<"\nq_xyzw "<<q.x<<" "<<q.y<<" "<<q.z<<" "<<q.w<<std::endl;
}
static void probe(const rclcpp::Node::SharedPtr& n) {
  std::string group=n->declare_parameter<std::string>("group","jaka_minicobo");
  std::string link=n->declare_parameter<std::string>("link","dummy_tcp");
  std::string mode=n->declare_parameter<std::string>("mode","joint");
  Group arm(n,group);
  check(arm.setEndEffectorLink(link),"link not in planning group");
  arm.setPoseReferenceFrame(arm.getPlanningFrame());
  auto state=arm.getCurrentState(5.0);
  check(bool(state),"no joint state: check /joint_states, domain and clock");
  const auto* jmg=state->getJointModelGroup(group);
  check(jmg!=nullptr,"missing planning group");
  std::cout<<"PLAN ONLY: "<<group<<" / "<<link<<std::endl;
  auto pose=arm.getCurrentPose(link);
  check(pose.header.frame_id==arm.getPlanningFrame(),"unknown pose frame");
  show(pose);
  if(mode=="read")return;
  arm.setStartState(*state);
  if(mode=="joint"){
    std::vector<double> q;
    state->copyJointGroupPositions(jmg,q);
    check(q.size()==6,"expected 6 joint values");
    q.back()+=q.back()>0 ? -.05 : .05;
    check(arm.setJointValueTarget(q),"outside joint bounds");
    Group::Plan plan;
    const auto status=arm.plan(plan);
    check(status==moveit::core::MoveItErrorCode::SUCCESS &&
          !plan.trajectory_.joint_trajectory.points.empty(),"MoveIt planning failed");
    std::cout<<"PLAN_OK joint points="<<plan.trajectory_.joint_trajectory.points.size()
             <<" NO EXECUTION"<<std::endl;
    return;
  }
  check(mode=="path","mode must be read, joint or path");
  std::ifstream in(n->declare_parameter<std::string>("file",""));
  std::string tag,frame,tool;
  check(bool(in>>tag>>frame>>tool) && tag=="C_PREVIEW" &&
        frame==arm.getPlanningFrame() && tool==link,"wrong file or frame/link");
  std::vector<Pose> waypoints;
  std::string last;
  while(in>>last){
    Pose a;
    auto& p=a.position;auto& q=a.orientation;
    check(bool(in>>p.x>>p.y>>p.z>>q.x>>q.y>>q.z>>q.w),"invalid pose");
    check(std::hypot(p.x,p.y,p.z)<2.0 &&
          std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)<.001,"check units and quaternion");
    waypoints.push_back(a);
  }
  check(waypoints.size()>=9 && last=="CLEAR","need full preview from OBSERVE to CLEAR");
  moveit_msgs::msg::RobotTrajectory trj;
  // Current state through the observation pose and all subsequent waypoints.
  double f=arm.computeCartesianPath(waypoints,.002,2.0,trj,true);
  std::cout<<"Cartesian fraction="<<f<<" points="<<trj.joint_trajectory.points.size()<<std::endl;
  check(std::isfinite(f)&&f>=1.0 && !trj.joint_trajectory.points.empty(),"partial/unreachable path");
  std::cout<<"PLAN_OK path NO EXECUTION"<<std::endl;
}
int main(int argc,char**argv) {
  rclcpp::init(argc,argv);
  auto n=rclcpp::Node::make_shared("c_plan_preview");
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(n);
  std::thread spinner([&ex](){ex.spin();});
  int code=0;
  try {probe(n);}catch(const std::exception& e){std::cerr<<"CHECK "<<e.what()<<std::endl;code=1;}
  ex.cancel();spinner.join();
  if(rclcpp::ok())rclcpp::shutdown();
  return code;
}
