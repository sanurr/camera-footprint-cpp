#include "geodetic_conv.hpp"
#include "math_utils.hpp"
#include <eigen3/Eigen/Dense>
#include <string>

namespace geodesy{

    Eigen::Matrix<double, 4, 3> enu2ecef(Eigen::Matrix<double, 4, 3> enu_points, double lat, double lon, double alt){
        Eigen::Vector3d ecef_cam = geodetic2ecef(lat, lon, alt);
        Eigen::Matrix3d R_enu2ecef = enu2ecef_matrix(lat, lon);

        Eigen::Matrix<double, 4, 3> ecef_points; 
        Eigen::Vector3d ecef_corner; 
        Eigen::Vector3d p;
        for (int i = 0; i < 4; ++i){
            p = enu_points.row(i).transpose();
            ecef_corner = ecef_cam + R_enu2ecef * p;
            ecef_points.row(i) = ecef_corner.transpose(); 
        }

        return ecef_points;
    }

    Eigen::Vector3d geodetic2ecef(double lat, double lon, double alt){
        double lat_rad = deg2rad(lat); 
        double lon_rad = deg2rad(lon); 
        double xi = std::sqrt(1-kFirstEccentricitySquared*std::sin(lat_rad)*std::sin(lat_rad));

        Eigen::Vector3d ecef_coords;
        ecef_coords[0] = (kSemimajorAxis / xi + alt) * std::cos(lat_rad) * std::cos(lon_rad); 
        ecef_coords[1] = (kSemimajorAxis / xi + alt) * std::cos(lat_rad) * std::sin(lon_rad); 
        ecef_coords[2] = (kSemimajorAxis / xi * (1 - kFirstEccentricitySquared) + alt) * std::sin(lat_rad);

        return ecef_coords;
    }

    Eigen::Matrix3d enu2ecef_matrix(double lat, double lon){

        double lat_rad = deg2rad(lat);
        double lon_rad = deg2rad(lon);

        double slat = std::sin(lat_rad);
        double clat = std::cos(lat_rad);
        double slon = std::sin(lon_rad);
        double clon = std::cos(lon_rad);

        Eigen::Matrix3d R;
        R << -slon,      clon,       0, 
                             -slat*clon, -slat*slon, clat, 
                             clat*clon,  clat*slon,  slat;

        return R;

    }

    Eigen::Vector3d ecef2lla_point(const Eigen::Vector3d& ecef){
        double r = std::sqrt(ecef[0]*ecef[0] + ecef[1]*ecef[1]);

        double Esq = kSemimajorAxis * kSemimajorAxis - 
                     kSemiminorAxis * kSemiminorAxis; 

        double F = 54.0 * kSemiminorAxis * kSemiminorAxis * ecef[2] * ecef[2]; 

        double G = r * r + 
                  (1.0 - kFirstEccentricitySquared) * ecef[2] * ecef[2] - 
                  kFirstEccentricitySquared * Esq; 

        double C = (kFirstEccentricitySquared * 
                    kFirstEccentricitySquared 
                    * F * r * r) / std::pow(G, 3);

        double S = std::cbrt(1.0 + C + std::sqrt(C * C + 2.0 * C));

        double P = F / (3.0 * std::pow((S + 1.0 / S + 1.0), 2) * G * G); 

        double Q = std::sqrt(
                   1.0 + 2.0 * kFirstEccentricitySquared * kFirstEccentricitySquared * P); 
        double r_0 = -(P * kFirstEccentricitySquared * r) / (1.0 + Q) + 
                     std::sqrt(0.5 * kSemimajorAxis * kSemimajorAxis * (1.0 + 1.0 / Q) - 
                     P * (1 - kFirstEccentricitySquared) * ecef[2] * ecef[2] / (Q * (1.0 + Q)) 
                     - 0.5 * P * r * r);

        double U = std::sqrt(std::pow((r - kFirstEccentricitySquared * r_0), 2) + ecef[2] * ecef[2]);  

        double V = std::sqrt(std::pow((r - kFirstEccentricitySquared * r_0), 2) + (1.0 - kFirstEccentricitySquared) * ecef[2] * ecef[2]);

        double Z_0 =  kSemiminorAxis * kSemiminorAxis * ecef[2] / (kSemimajorAxis * V); 

        double altitude  = U * (1.0 - kSemiminorAxis * kSemiminorAxis / (kSemimajorAxis * V));

        double latitude  = rad2deg(std::atan((ecef[2] + kSecondEccentricitySquared * Z_0) / r));

        double longitude = rad2deg(std::atan2(ecef[1], ecef[0]));

        Eigen::Vector3d lla;
        lla << latitude, longitude, altitude;
        return lla;
    }

    Eigen::Matrix<double, 4, 3> ecef2lla(Eigen::Matrix<double, 4, 3> ecef_corners){
        Eigen::Matrix<double, 4, 3> lla_corners;
        for (int i =0 ; i < 4; i++){
            Eigen::Vector3d ecef_point = ecef_corners.row(i).transpose(); 
            Eigen::Vector3d lla_point = ecef2lla_point(ecef_point); 

            lla_corners.row(i) = lla_point.transpose();
        }

        return lla_corners; 
    }




    




}