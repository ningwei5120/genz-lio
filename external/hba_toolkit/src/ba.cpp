#include "ba.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <vector>

#include <Eigen/Eigenvalues>

#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

namespace hba {
namespace {

// Point-to-plane residual for one correspondence. The pose is split into two
// parameter blocks (translation, quaternion wxyz) so stock Ceres
// parameterizations can be used without product manifolds.
struct PlaneFactor {
    PlaneFactor(const Eigen::Vector3d &ps, const Eigen::Vector3d &center,
                const Eigen::Vector3d &normal)
        : ps_(ps), center_(center), normal_(normal) {}

    template <typename T>
    bool operator()(const T *const t, const T *const q, T *residual) const {
        const T qw = q[0], qx = q[1], qy = q[2], qz = q[3];
        const T vx = T(ps_.x()), vy = T(ps_.y()), vz = T(ps_.z());
        const T uvx = qy * vz - qz * vy;
        const T uvy = qz * vx - qx * vz;
        const T uvz = qx * vy - qy * vx;
        const T w0 = vx + T(2.0) * (qw * uvx + (qy * uvz - qz * uvy));
        const T w1 = vy + T(2.0) * (qw * uvy + (qz * uvx - qx * uvz));
        const T w2 = vz + T(2.0) * (qw * uvz + (qx * uvy - qy * uvx));
        residual[0] = (w0 + t[0] - T(center_.x())) * T(normal_.x()) +
                      (w1 + t[1] - T(center_.y())) * T(normal_.y()) +
                      (w2 + t[2] - T(center_.z())) * T(normal_.z());
        return true;
    }

    Eigen::Vector3d ps_, center_, normal_;
};

struct FrameState {
    double trans[3] = {0.0, 0.0, 0.0};
    double quat[4] = {1.0, 0.0, 0.0, 0.0};
};

FrameState toState(const Pose &p) {
    FrameState s;
    s.trans[0] = p.t.x();
    s.trans[1] = p.t.y();
    s.trans[2] = p.t.z();
    s.quat[0] = p.q.w();
    s.quat[1] = p.q.x();
    s.quat[2] = p.q.y();
    s.quat[3] = p.q.z();
    return s;
}

Pose fromState(const Pose &orig, const FrameState &s) {
    Pose p = orig;
    p.t = Eigen::Vector3d(s.trans[0], s.trans[1], s.trans[2]);
    Eigen::Quaterniond q(s.quat[0], s.quat[1], s.quat[2], s.quat[3]);
    p.q = q.normalized();
    return p;
}

Eigen::Matrix3d quatRot(const double q[4]) {
    return Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized().toRotationMatrix();
}

std::vector<Eigen::Vector3d> downsample(const pcl::PointCloud<PointT>::Ptr &cloud, double voxel,
                                        int max_points) {
    pcl::PointCloud<PointT>::Ptr filtered(new pcl::PointCloud<PointT>());
    if (voxel > 0.0) {
        pcl::VoxelGrid<PointT> vg;
        vg.setInputCloud(cloud);
        vg.setLeafSize(static_cast<float>(voxel), static_cast<float>(voxel),
                       static_cast<float>(voxel));
        vg.filter(*filtered);
    } else {
        *filtered = *cloud;
    }
    std::vector<Eigen::Vector3d> pts;
    if (filtered->empty()) return pts;
    size_t stride = 1;
    if (max_points > 0 && filtered->size() > static_cast<size_t>(max_points))
        stride = (filtered->size() + static_cast<size_t>(max_points) - 1) /
                 static_cast<size_t>(max_points);
    pts.reserve(filtered->size() / stride + 1);
    for (size_t i = 0; i < filtered->size(); i += stride) {
        const auto &p = filtered->points[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        pts.emplace_back(p.x, p.y, p.z);
    }
    return pts;
}

bool fitPlane(const pcl::PointCloud<PointT> &map, const std::vector<int> &neighbors,
              double max_plane_ratio, Eigen::Vector3d &center, Eigen::Vector3d &normal) {
    if (neighbors.size() < 3) return false;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (int idx : neighbors) {
        const auto &p = map.points[idx];
        mean += Eigen::Vector3d(p.x, p.y, p.z);
    }
    mean /= static_cast<double>(neighbors.size());
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (int idx : neighbors) {
        const auto &p = map.points[idx];
        const Eigen::Vector3d d = Eigen::Vector3d(p.x, p.y, p.z) - mean;
        cov += d * d.transpose();
    }
    cov /= static_cast<double>(neighbors.size());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
    if (eig.info() != Eigen::Success) return false;
    const double l0 = eig.eigenvalues()(0);
    const double l1 = eig.eigenvalues()(1);
    if (l1 < 1e-9 || l0 > max_plane_ratio * l1) return false;
    center = mean;
    normal = eig.eigenvectors().col(0);
    return normal.allFinite();
}

}  // namespace

std::vector<Pose> runBa(const std::string &pcd_dir, const std::vector<Pose> &poses,
                        const BaOptions &opt) {
    const auto files = listPcd(pcd_dir);
    if (files.size() != poses.size()) {
        throw std::runtime_error("ba: pcd count (" + std::to_string(files.size()) +
                                 ") != pose count (" + std::to_string(poses.size()) + ")");
    }
    const int n = static_cast<int>(poses.size());
    if (n < opt.window) throw std::runtime_error("ba: too few frames for the window size");

    std::printf("[hba] ba: loading %d clouds from %s\n", n, pcd_dir.c_str());
    std::vector<std::vector<Eigen::Vector3d>> coarse(n), fine(n);
    for (int i = 0; i < n; ++i) {
        pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>());
        if (!readPcd(files[i], cloud)) throw std::runtime_error("ba: cannot read " + files[i]);
        coarse[i] = downsample(cloud, opt.voxel * 2.0, opt.points_per_frame);
        fine[i] = downsample(cloud, opt.voxel, opt.points_per_frame);
    }

    std::vector<Pose> cur = poses;
    for (int level = 0; level < opt.levels; ++level) {
        const auto &frames = (level == 0) ? coarse : fine;
        std::vector<int> cnt(n, 0);
        std::vector<Eigen::Vector3d> dt(n, Eigen::Vector3d::Zero());
        std::vector<Eigen::Quaterniond> dq(n, Eigen::Quaterniond::Identity());
        int chunks = 0;

        for (int c0 = 0; c0 + 2 < n; c0 += opt.stride) {
            const int c1 = std::min(c0 + opt.window, n);
            if (c1 - c0 < 3) break;
            ++chunks;

            std::vector<FrameState> state(c1 - c0);
            for (int f = c0; f < c1; ++f) state[f - c0] = toState(cur[f]);

            for (int outer = 0; outer < opt.outer_iters; ++outer) {
                // Chunk map in the world frame, tagged with the owning frame so a
                // frame never matches against itself.
                pcl::PointCloud<PointT>::Ptr map(new pcl::PointCloud<PointT>());
                std::vector<int> tags;
                for (int f = c0; f < c1; ++f) {
                    const Eigen::Matrix3d R = quatRot(state[f - c0].quat);
                    const Eigen::Vector3d t(state[f - c0].trans[0], state[f - c0].trans[1],
                                            state[f - c0].trans[2]);
                    map->reserve(map->size() + frames[f].size());
                    for (const auto &p : frames[f]) {
                        const Eigen::Vector3d w = R * p + t;
                        PointT q;
                        q.x = static_cast<float>(w.x());
                        q.y = static_cast<float>(w.y());
                        q.z = static_cast<float>(w.z());
                        map->push_back(q);
                        tags.push_back(f);
                    }
                }
                map->width = map->size();
                map->height = 1;
                pcl::KdTreeFLANN<PointT> kdtree;
                kdtree.setInputCloud(map);

                ceres::Problem problem;
                // The Problem takes ownership of the LocalParameterization.
                auto *quat_param = new ceres::EigenQuaternionParameterization();
                ceres::LossFunction *loss = new ceres::HuberLoss(opt.huber);
                for (int f = c0; f < c1; ++f) {
                    auto &s = state[f - c0];
                    problem.AddParameterBlock(s.trans, 3);
                    problem.AddParameterBlock(s.quat, 4, quat_param);
                    if (f == c0) {
                        problem.SetParameterBlockConstant(s.trans);
                        problem.SetParameterBlockConstant(s.quat);
                    }
                }

                long total_corr = 0;
                for (int f = c0 + 1; f < c1; ++f) {
                    auto &s = state[f - c0];
                    const Eigen::Matrix3d R = quatRot(s.quat);
                    const Eigen::Vector3d t(s.trans[0], s.trans[1], s.trans[2]);
                    std::vector<int> knn_idx(opt.knn);
                    std::vector<float> knn_sqd(opt.knn);
                    for (const auto &p : frames[f]) {
                        const Eigen::Vector3d w = R * p + t;
                        PointT query;
                        query.x = static_cast<float>(w.x());
                        query.y = static_cast<float>(w.y());
                        query.z = static_cast<float>(w.z());
                        const int found = kdtree.nearestKSearch(query, opt.knn, knn_idx, knn_sqd);
                        if (found < 3) continue;
                        std::vector<int> neighbors;
                        neighbors.reserve(found);
                        for (int k = 0; k < found; ++k)
                            if (tags[knn_idx[k]] != f) neighbors.push_back(knn_idx[k]);
                        if (neighbors.size() < 3) continue;
                        Eigen::Vector3d center, normal;
                        if (!fitPlane(*map, neighbors, opt.max_plane_ratio, center, normal))
                            continue;
                        auto *cost = new ceres::AutoDiffCostFunction<PlaneFactor, 1, 3, 4>(
                            new PlaneFactor(p, center, normal));
                        problem.AddResidualBlock(cost, loss, s.trans, s.quat);
                        ++total_corr;
                    }
                }
                if (total_corr < 50) break;

                ceres::Solver::Options so;
                so.linear_solver_type = ceres::DENSE_QR;
                so.max_num_iterations = opt.inner_iters;
                so.function_tolerance = 1e-6;
                so.num_threads = 1;
                so.logging_type = ceres::SILENT;
                ceres::Solver::Summary summary;
                ceres::Solve(so, &problem, &summary);
            }

            for (int f = c0 + 1; f < c1; ++f) {
                const Eigen::Matrix4d Tp = cur[f].matrix();
                const Eigen::Matrix4d To = fromState(cur[f], state[f - c0]).matrix();
                const Eigen::Matrix4d D = Tp.inverse() * To;
                const Eigen::Vector3d dtf = D.block<3, 1>(0, 3);
                Eigen::Quaterniond dqf(D.block<3, 3>(0, 0));
                dqf.normalize();
                if (dq[f].dot(dqf) < 0.0) dqf.coeffs() *= -1.0;
                dt[f] += dtf;
                dq[f].coeffs() += dqf.coeffs();
                ++cnt[f];
            }
        }

        int updated = 0;
        for (int f = 0; f < n; ++f) {
            if (cnt[f] == 0) continue;
            const Eigen::Vector3d dta = dt[f] / static_cast<double>(cnt[f]);
            Eigen::Quaterniond dqa(dq[f]);
            dqa.normalize();
            Eigen::Matrix4d D = Eigen::Matrix4d::Identity();
            D.block<3, 3>(0, 0) = dqa.toRotationMatrix();
            D.block<3, 1>(0, 3) = dta;
            const Eigen::Matrix4d Tn = cur[f].matrix() * D;
            cur[f].t = Tn.block<3, 1>(0, 3);
            cur[f].q = Eigen::Quaterniond(Tn.block<3, 3>(0, 0)).normalized();
            ++updated;
        }
        std::printf("[hba] ba: level %d/%d done, %d chunks, %d/%d frames updated\n", level + 1,
                    opt.levels, chunks, updated, n);
    }
    return cur;
}

}  // namespace hba
