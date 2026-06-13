#include <limits> 

constexpr double PI = 3.141592653589793;

inline 
double rad2deg(const double radians){
    return (radians / PI) * 180.0;
}

inline
double deg2rad(const double degrees){
    return (degrees / 180.0) * PI; 
}

inline 
Eigen::Vector3d quaternion2euler(double qw, double qx, double qy, double qz){
    
    double roll = std::atan2(2.0 * (qw * qx + qy * qz), 1 - 2* (qx * qx + qy * qy)); 

    double pitch = std::asin(2.0 * (qw * qy - qz * qx));

    double yaw = std::atan2(2.0 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz));

    Eigen::Vector3d euler_angles; 
    euler_angles << roll, pitch, yaw; 

    return euler_angles; 
}