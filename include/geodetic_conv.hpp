#include "camera_types.hpp"
#include <cmath>

namespace geodesy{
    static double kSemimajorAxis = 6378137; //TODO: constexpr
    static double kSemiminorAxis = 6356752.3142;
    static double kFirstEccentricitySquared = 6.69437999014 * 0.001;
    static double kSecondEccentricitySquared = 6.73949674228 * 0.001;
    static double kFlattening = 1 / 298.257223563;

    Eigen::Matrix<double, 4, 3> enu2ecef(Eigen::Matrix<double, 4, 3> enu_points, double lat, double lon, double alt);
    Eigen::Vector3d geodetic2ecef(double lat, double lon, double alt);
    Eigen::Matrix3d enu2ecef_matrix(double lat, double lon);
    Eigen::Vector3d ecef2lla_point(const Eigen::Vector3d& ecef);
    Eigen::Matrix<double, 4, 3> ecef2lla(Eigen::Matrix<double, 4, 3> ecef_corners);

    
}
