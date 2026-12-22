#pragma once
#include <visualization_msgs/MarkerArray.h>
#include <nav_msgs/Odometry.h>
#include <Eigen/Geometry>
#include "wire.hpp"

using Markers=visualization_msgs::MarkerArray;
inline Markers display(const nav_msgs::Odometry& odom, const LearnedConstraintResponse& result,
                       const Eigen::Vector3d& target, const std::string& policy){
  using M=visualization_msgs::Marker;
  auto& pose=odom.pose.pose;
  auto& q=pose.orientation;
  auto R=Eigen::Quaterniond(q.w,q.x,q.y,q.z).normalized().toRotationMatrix();
  Eigen::AngleAxisd yaw(std::atan2(R(1,0),R(0,0)),Eigen::Vector3d::UnitZ());
  Eigen::Vector3d origin(pose.position.x,pose.position.y,pose.position.z);
  Markers all;
  auto make=[&](int type,float size,float r,float g,float b){
    M m;
    m.header=odom.header;
    m.ns="guide8_diagnostic";
    m.id=all.markers.size();
    m.type=type;
    m.pose.orientation.w=1;
    m.scale.x=m.scale.y=m.scale.z=size;
    m.color.r=r;m.color.g=g;m.color.b=b;m.color.a=1;
    m.lifetime=ros::Duration(.45);
    return m;
  };
  auto path=make(M::LINE_STRIP,.025f,1,.51,.08);
  path.points.push_back(pose.position);
  for(size_t j=0;j<24;j+=3){
    Eigen::Vector3d v=origin+yaw*Eigen::Vector3d(result.guide[j],result.guide[j+1],result.guide[j+2]);
    geometry_msgs::Point p;
    p.x=v.x();p.y=v.y();p.z=v.z();
    path.points.push_back(p);
  }
  all.markers.push_back(path);
  auto dots=make(M::SPHERE_LIST,.105f,1,.74,.06);
  dots.points.assign(path.points.begin()+1,path.points.end());
  all.markers.push_back(dots);
  auto goal=make(M::SPHERE,.16f,.93,.1,.6);
  goal.pose.position.x=target.x();goal.pose.position.y=target.y();goal.pose.position.z=target.z();
  all.markers.push_back(goal);
  auto body=make(M::ARROW,.44f,.05,.82,.96);
  body.pose=pose;body.scale.y=body.scale.z=.07;
  all.markers.push_back(body);
  auto label=make(M::TEXT_VIEW_FACING,.14f,1,1,1);
  label.pose.position=pose.position;label.pose.position.z+=.42;
  label.text=policy+" | synthetic goal | no control";
  if(policy=="accepted")label.text+=" | no commits";
  all.markers.push_back(label);
  return all;
}
