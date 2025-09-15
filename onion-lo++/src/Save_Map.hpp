#pragma once

#include <tsl/robin_map.h>
#include <Eigen/Core>
#include <sophus/se3.hpp>
#include <vector>
#include <tbb/blocked_range.h>
#include <tbb/parallel_reduce.h>
#include <thread>
#include <mutex>
#include <iostream>
#include <cmath>

using Vector3d = Eigen::Matrix<double, 3, 1>;
using Vector3dVector = std::vector<Vector3d>;
using Vector3i = Eigen::Matrix<int, 3, 1>;
using Voxel = Vector3i;

struct Save_VoxelHashMap {
    double voxel_size_;
    double reslt_;

    struct Color_VoxelBlock {
        mutable Vector3dVector points;
        mutable Vector3dVector new_points;

        explicit Color_VoxelBlock(const Vector3d& point) {
            points.push_back(point);
            new_points.push_back(point);
        }

        inline void AddPoint(const Vector3d& point, double dis) const {
            bool is_within_range = false;
            for (const auto& existing_point : points) {
                double distance = (existing_point - point).norm();
                if (distance < dis) {
                    is_within_range = true;
                    break;
                }
            }
            if (!is_within_range) {
                points.push_back(point);
                new_points.push_back(point);
            }
        }
    };

    struct Color_VoxelHash {
        size_t operator()(const Voxel& voxel) const {
            const uint32_t* vec = reinterpret_cast<const uint32_t*>(voxel.data());
            return ((1 << 20) - 1) & (vec[0] * 73856093 ^ vec[1] * 19349663 ^ vec[2] * 83492791);
        }
    };

    inline bool Color_Empty() const { return colormap_.empty(); }

    void XYZ_AddPoints(const std::vector<Vector3d>& points) {
        if (voxel_size_ < 1e-4) {
            std::cerr << "[Warning] voxel_size_ too small, may cause memory explosion!" << std::endl;
            return;
        }

        for (const auto& point : points) {
            int voxel_x = static_cast<int>(std::round(point[0] / voxel_size_));
            int voxel_y = static_cast<int>(std::round(point[1] / voxel_size_));
            int voxel_z = static_cast<int>(std::round(point[2] / voxel_size_));
            Vector3i voxel(voxel_x, voxel_y, voxel_z);

            auto search = colormap_.find(voxel);
            if (search != colormap_.end()) {
                auto& voxel_block = search->second;
                voxel_block.AddPoint(point, reslt_);
            } else {
                colormap_.emplace(voxel, Color_VoxelBlock(point));
            }
        }

        const size_t kMaxVoxels = 2e6;
        if (colormap_.size() > kMaxVoxels) {
            std::cerr << "\033[31m[Error] colormap_ size exceeded limit (" << kMaxVoxels << "), clearing.\033[0m" << std::endl;
            colormap_.clear();
            colormap_.rehash(0);
        }
    }

    std::vector<Eigen::Vector3d> Pointcloud() const {
        std::vector<Eigen::Vector3d> save_points;

        size_t estimated_point_count = 0;
        for (const auto& [_, block] : colormap_) {
            estimated_point_count += block.new_points.size();
        }

        const size_t kMaxPoints = 5e6;
        if (estimated_point_count > kMaxPoints) {
            std::cerr << "\033[31m[Error] Extracted pointcloud too large (" << estimated_point_count
                      << "), skipping to avoid bad_alloc.\033[0m" << std::endl;
            return {};
        }

        save_points.reserve(estimated_point_count);

        for (const auto& [_, voxel_block] : colormap_) {
            save_points.insert(save_points.end(),
                               voxel_block.new_points.begin(),
                               voxel_block.new_points.end());

            const_cast<Vector3dVector&>(voxel_block.new_points).clear();
        }

        return save_points;
    }

    tsl::robin_map<Voxel, Color_VoxelBlock, Color_VoxelHash> colormap_;
};

