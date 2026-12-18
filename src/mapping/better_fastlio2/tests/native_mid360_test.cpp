#include "preprocess.h"
#include "IMU_Processing.hpp"
#include <limits>
#include <stdexcept>

void require(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}
void no_measurement(state_ikfom &, esekfom::dyn_share_datastruct<double> &data) {
  data.valid=false;
}
int main(int argc, char **argv) {
  rclcpp::init(argc,argv);
  Preprocess preprocess;
  preprocess.N_SCANS=4; preprocess.point_filter_num=1;
  preprocess.feature_enabled=false; preprocess.blind=0.2;
  auto msg=std::make_shared<livox_ros_driver2::msg::CustomMsg>();
  for (int i=0;i<6;++i) {
    livox_ros_driver2::msg::CustomPoint p;
    p.x=i+1; p.line=i%4; p.offset_time=20000000+i*1000000; p.tag=0;
    msg->points.push_back(p);
  }
  msg->points[1].x=0.05f; msg->points[1].y=0.001f;  // x/y change must not bypass blind zone
  msg->points[2].offset_time=1000000;
  msg->points[3].x=std::numeric_limits<float>::quiet_NaN();
  msg->points[4].line=4;
  msg->points[5].offset_time=99000000;
  msg->point_num=100;  // malformed declared count must not index past the vector
  pcl::PointCloud<PointType>::Ptr out(new pcl::PointCloud<PointType>());
  preprocess.process(msg,out);
  require(out->size()==3,"Invalid/near/NaN points not filtered");
  require(std::abs(out->points[0].curvature-1)<1e-5,"Native offsets must be milliseconds internally");
  require(std::abs(out->points[2].curvature-99)<1e-5,"Native frame end time lost");

  // Exercise the actual OpenMP transform with distinguishable points.
  pcl::PointCloud<PointType>::Ptr cloud(new pcl::PointCloud<PointType>());
  cloud->resize(20000);
  for (size_t i=0;i<cloud->size();++i) {
    auto &p=cloud->points[i]; p.x=i*0.001f; p.y=i*0.002f; p.z=1; p.intensity=i;
  }
  PointTypePose pose{}; pose.x=1; pose.y=2; pose.z=3; pose.yaw=0.4;
  auto transformed=transformPointCloud(cloud,&pose);
  const auto transform=pclPointToAffine3f(pose);
  for (size_t i=0;i<cloud->size();++i) {
    const auto &p=cloud->points[i];
    Eigen::Vector3f expected=transform*Eigen::Vector3f(p.x,p.y,p.z);
    const auto &q=transformed->points[i];
    require((expected-Eigen::Vector3f(q.x,q.y,q.z)).norm()<1e-5,"Parallel transform mixed points");
    require(q.intensity==p.intensity,"Parallel transform mixed metadata");
  }

  // First propagation must be independent of uninitialized previous-frame state.
  ImuProcess imu;
  imu.set_extrinsic(V3D(-0.011,-0.02329,0.04412),M3D::Identity());
  imu.set_gyr_cov(V3D::Zero()); imu.set_acc_cov(V3D::Zero());
  imu.set_gyr_bias_cov(V3D::Zero()); imu.set_acc_bias_cov(V3D::Zero());
  esekfom::esekf<state_ikfom,12,input_ikfom> filter;
  double epsilon[23]; std::fill(epsilon,epsilon+23,0.001);
  filter.init_dyn_share(get_f,df_dx,df_dw,no_measurement,1,epsilon);
  for (int frame=0;frame<8;++frame) {
    MeasureGroup measure;
    measure.lidar_beg_time=10.0+frame*0.1;
    measure.lidar_end_time=measure.lidar_beg_time+0.099;
    measure.lidar.reset(new pcl::PointCloud<PointType>());
    PointType a{}; a.x=2; a.curvature=0;
    PointType b=a; b.y=1; b.curvature=99;
    measure.lidar->push_back(a); measure.lidar->push_back(b);
    for (int i=0;i<20;++i) {
      auto m=std::make_shared<sensor_msgs::msg::Imu>();
      m->header.stamp=rclcpp::Time(static_cast<int64_t>((measure.lidar_beg_time+i*0.005)*1e9));
      m->linear_acceleration.z=1.0;  // official driver raw g
      measure.imu.push_back(m);
    }
    imu.Process(measure,filter,out);
  }
  // Existing gravity manifold uses 9.809 vs G_m_s2=9.81; allow that rounding.
  require(filter.get_x().pos.norm()<1e-4,"Stationary initialization drifted");
  require(filter.get_x().vel.norm()<1e-3,"Stationary initial propagation has spurious velocity");
  require(out->size()==2 && std::abs(out->points[1].x-2)<1e-6,"Static scan deskew changed coordinates");
  MeasureGroup no_imu;
  imu.Process(no_imu,filter,out);
  require(out->empty(),"Frame without IMU reused a stale cloud");
  rclcpp::shutdown();
}
