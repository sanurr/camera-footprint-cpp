#include "camera_calculator.hpp"
#include "math_utils.hpp"
#include <cmath> 

Eigen::Vector3d CameraFootprintCalculator::computeRayTopLeft() const{
    double x = std::tan(intrinsics_.vertical_fov_rad/2.0);
    double y = std::tan(intrinsics_.horizontal_fov_rad/2.0);
    double z = -1.0;

    Eigen::Vector3d ray(x, y, z);

    return ray.normalized();
}

Eigen::Vector3d CameraFootprintCalculator::computeRayTopRight() const{
    double x = std::tan(intrinsics_.vertical_fov_rad/2.0);
    double y = -std::tan(intrinsics_.horizontal_fov_rad/2.0);
    double z = -1.0;

    Eigen::Vector3d ray(x,y,z);

    return ray.normalized();
}

Eigen::Vector3d CameraFootprintCalculator::computeRayBottomLeft() const{
    double x = -std::tan(intrinsics_.vertical_fov_rad/2.0);
    double y = std::tan(intrinsics_.horizontal_fov_rad/2.0);
    double z = -1.0;

    Eigen::Vector3d ray(x, y, z);

    return ray.normalized();
}

Eigen::Vector3d CameraFootprintCalculator::computeRayBottomRight() const{
    double x = -std::tan(intrinsics_.vertical_fov_rad/2.0); 
    double y = -std::tan(intrinsics_.horizontal_fov_rad/2.0); 
    double z = -1.0; 

    Eigen::Vector3d ray(x,y,z);

    return ray.normalized();
}

std::array<Eigen::Vector3d,4> CameraFootprintCalculator::rotateRays() const{

    double sinAlpha = std::sin(cam_pose_.yaw_rad);
    double sinBeta  = std::sin(cam_pose_.pitch_rad);
    double sinGamma = std::sin(cam_pose_.roll_rad);

    double cosAlpha = std::cos(cam_pose_.yaw_rad);
    double cosBeta  = std::cos(cam_pose_.pitch_rad);
    double cosGamma = std::cos(cam_pose_.roll_rad);

    double m00 = cosAlpha * cosBeta;
    double m01 = cosAlpha * sinBeta * sinGamma - sinAlpha * cosGamma;
    double m02 = cosAlpha * sinBeta * cosGamma + sinAlpha * sinGamma;
    double m10 = sinAlpha * cosBeta;
    double m11 = sinAlpha * sinBeta * sinGamma + cosAlpha * cosGamma;
    double m12 = sinAlpha * sinBeta * cosGamma - cosAlpha * sinGamma;
    double m20 = -sinBeta;
    double m21 = cosBeta * sinGamma;
    double m22 = cosBeta * cosGamma;

    Eigen::Matrix3d rotationMatrix;
    rotationMatrix <<
    m00, m01, m02,
    m10, m11, m12,
    m20, m21, m22;

    Eigen::Vector3d ray1Matrix = computeRayTopLeft();
    Eigen::Vector3d ray2Matrix = computeRayTopRight(); 
    Eigen::Vector3d ray3Matrix = computeRayBottomLeft(); 
    Eigen::Vector3d ray4Matrix = computeRayBottomRight();

    Eigen::Vector3d res1 = rotationMatrix * ray1Matrix;
    Eigen::Vector3d res2 = rotationMatrix * ray2Matrix; 
    Eigen::Vector3d res3 = rotationMatrix * ray3Matrix; 
    Eigen::Vector3d res4 = rotationMatrix * ray4Matrix; 


    std::array<Eigen::Vector3d, 4> rayArray = {res1, res2, res3, res4};

    return rayArray;

}

Eigen::Vector3d CameraFootprintCalculator::findRayGroundIntersection(Eigen::Vector3d ray, Eigen::Vector3d origin) const{

    Eigen::Vector2d z;
    z << origin[2], ray[2];

    double t = -(z[0] / z[1]);
    
    return origin + t*ray;
    
}

Eigen::Matrix<double, 4, 3> CameraFootprintCalculator::getRayGroundIntersection() const {

    Eigen::Matrix<double, 4, 3> intersections; 

    std::array<Eigen::Vector3d, 4> rays = rotateRays();

    Eigen::Vector3d origin;
    Eigen::Vector3d point; 
    origin << cam_pose_.position;

    for (int i = 0; i < 4 ; i++){
        point = CameraFootprintCalculator::findRayGroundIntersection(rays[i],origin);
        intersections.row(i) = point.transpose();
    }

    return intersections;
}

