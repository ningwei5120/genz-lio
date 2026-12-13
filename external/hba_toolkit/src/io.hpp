#pragma once

#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace hba {

using PointT = pcl::PointXYZI;

struct Pose {
    int idx = -1;
    Eigen::Vector3d t = Eigen::Vector3d::Zero();
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    double stamp = -1.0;

    Eigen::Matrix4d matrix() const {
        Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
        m.block<3, 3>(0, 0) = q.toRotationMatrix();
        m.block<3, 1>(0, 3) = t;
        return m;
    }
};

struct LoopEdge {
    int from = -1;
    int to = -1;
    Eigen::Vector3d t = Eigen::Vector3d::Zero();
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();

    Eigen::Matrix4d matrix() const {
        Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
        m.block<3, 3>(0, 0) = q.toRotationMatrix();
        m.block<3, 1>(0, 3) = t;
        return m;
    }
};

/// Loads pose export in HBA/JSON format: either a JSON array (pose.json) or
/// one JSON object per line (pose.jsonl). Keys: idx tx ty tz qw qx qy qz.
std::vector<Pose> loadPoses(const std::string &path);

/// One timestamp (seconds) per line.
std::vector<double> loadStamps(const std::string &path);

/// Loop constraints, one JSON array per line: [from,to,tx,ty,tz,qx,qy,qz,qw],
/// rel = T_from^-1 * T_to (same convention as LIO-SAM BetweenFactor).
std::vector<LoopEdge> loadLoops(const std::string &path);

void writeLoops(const std::string &path, const std::vector<LoopEdge> &loops);

void writePoses(const std::string &path, const std::vector<Pose> &poses);

/// Sorted list of *.pcd files in a directory.
std::vector<std::string> listPcd(const std::string &dir);

bool readPcd(const std::string &path, pcl::PointCloud<PointT>::Ptr &cloud);

}  // namespace hba
