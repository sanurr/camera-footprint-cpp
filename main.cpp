#include <iostream>
#include "camera_calculator.hpp"
#include "camera_types.hpp"
#include "geodetic_conv.hpp"
#include "math_utils.hpp"

int main() {
    
     
    camera::CameraPose pose; 
    camera::CameraIntrinsics intrinsics; 
    camera::GeoPosition geo;
    camera::Quaternion q; 

    //!> Used dataset: AMvalley02. 1658231123.639750.png
    //!> dataset link: https://mars.hku.hk/dataset.html

    double lat = 39.9453653561034;
    double lon = 44.89402205576259; 
    double alt = 130.044677734;

    pose.position = Eigen::Vector3d(0, 0, alt);

    intrinsics.horizontal_fov_rad = deg2rad(82.7); 
    intrinsics.vertical_fov_rad = deg2rad(66.85); 

    q.w = 0.9058295374507567;
    q.x = 0.01570883542973396;
    q.y = -0.05884782862754101;
    q.z = 0.41924099827785605;

    geo.latitude_deg = lat; 
    geo.longitude_deg = lon; 
    geo.altitude_m = alt;

    Eigen::Vector3d euler_angles = quaternion2euler(q.w, q.x, q.y, q.z);
    pose.roll_rad = euler_angles[0];
    pose.pitch_rad = euler_angles[1];
    pose.yaw_rad = euler_angles[2];


    CameraFootprintCalculator calculator(intrinsics, pose, geo); 

    Eigen::Matrix<double, 4, 3> intersections = calculator.getRayGroundIntersection(); 
    Eigen::Matrix<double, 4, 3> ecef_corners = geodesy::enu2ecef(intersections, geo.latitude_deg, geo.longitude_deg, geo.altitude_m);
    Eigen::Matrix<double, 4, 3> lla_corners = geodesy::ecef2lla(ecef_corners);

    std::cout << "Corner 1: " << lla_corners.row(0) << std::endl;
    std::cout << "Corner 2: " << lla_corners.row(1) << std::endl;
    std::cout << "Corner 3: " << lla_corners.row(2) << std::endl;
    std::cout << "Corner 4: " << lla_corners.row(3) << std::endl;




    





}