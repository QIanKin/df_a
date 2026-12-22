#pragma once
#include <Eigen/Core>
namespace p124 {
extern Eigen::Matrix3Xd refs;
extern Eigen::VectorXd weight;
inline double tracking(int i,const Eigen::Vector3d& p,Eigen::Vector3d& grad){
  const Eigen::Vector3d delta=p-refs.col(i);
  grad=2.*weight(i)*delta;
  return weight(i)*delta.squaredNorm();
}
}
