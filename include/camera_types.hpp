#pragma once
#include <eigen3/Eigen/Dense>


namespace camera {

    struct CameraIntrinsics{
        double horizontal_fov_rad;
        double vertical_fov_rad;
    };

    struct CameraPose{
        Eigen::Vector3d position;

        double roll_rad; 
        double pitch_rad; 
        double yaw_rad; 

        double gimbal_roll_rad;
        double gimbal_pitch_rad; 
        double gimbal_yaw_rad;        
        
        Eigen::Matrix3d rotation_world_camera = Eigen::Matrix3d::Identity();
    };

    struct GeoPosition{
        double latitude_deg; 
        double longitude_deg; 
        double altitude_m;
    }; 

    struct Quaternion{
        double w; 
        double x; 
        double y; 
        double z;
    };
}



