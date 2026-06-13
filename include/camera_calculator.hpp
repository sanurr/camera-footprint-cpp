#include "camera_types.hpp"
#include <eigen3/Eigen/Dense>
#include <array>


class CameraFootprintCalculator{
    public:

      Eigen::Matrix<double, 4, 3> getRayGroundIntersection() const;
      CameraFootprintCalculator(const camera::CameraIntrinsics& intrinsics, const camera::CameraPose& cam_pose, const camera::GeoPosition& geo_position): 
      intrinsics_(intrinsics), cam_pose_(cam_pose), geo_position_(geo_position){
      }

    private: 
      camera::CameraIntrinsics intrinsics_; 
      camera::CameraPose cam_pose_;
      camera::GeoPosition geo_position_;

      Eigen::Vector3d computeRayTopLeft() const;
      Eigen::Vector3d computeRayTopRight() const; 
      Eigen::Vector3d computeRayBottomLeft() const;
      Eigen::Vector3d computeRayBottomRight() const;
      std::array<Eigen::Vector3d, 4> rotateRays() const;
      Eigen::Vector3d findRayGroundIntersection(Eigen::Vector3d ray, Eigen::Vector3d origin) const;

};