/**
MIT License

Copyright (c) 2025 Xiaolong Cheng <chengxiaolong658@163.com>.

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

#include "map_manager.hpp"
using namespace std;
namespace traj {

std::vector<Vector6d> MapManager::DownSampling(
  const std::vector<Vector6d> &points, double ds_size, bool de_factor) {
  std::vector<Vector6d> ds_result;
  if (!de_factor) {
    tsl::robin_map<Voxel, Vector6d, VoxelHash> grid;
    grid.reserve(points.size());
    for (const auto &point : points) {
      Eigen::Vector3d p = point.head(3);
      auto v_coord = Voxel((p / ds_size).template cast<int>());
      Voxel voxel(v_coord[0], v_coord[1], v_coord[2]);
      if (grid.find(voxel) != grid.end()) continue;
      grid.insert({voxel, point});
    }
    ds_result.reserve(grid.size());
    for (const auto &[voxel, point] : grid) {
      (void)voxel;
      ds_result.emplace_back(point);
    }
  } else {
    std::cout << "\033[31m[Degenerate DownSampling]\033[0m" << std::endl;
    tsl::robin_map<Voxel, Vector6d, VoxelHash> grid;
    grid.reserve(points.size());
    double voxel_size;
    for (const auto &point : points) {
		if (point[5] != 0.0)
			voxel_size = ds_size/2.0;
		else
			voxel_size = ds_size*2.0;
        Eigen::Vector3d p = point.head(3);
        auto v_coord = Voxel((p / voxel_size).template cast<int>());
        Voxel voxel(v_coord[0], v_coord[1], v_coord[2]);
        if (grid.find(voxel) != grid.end()) continue;
        grid.insert({voxel, point});
    }
    ds_result.reserve(grid.size());
    for (const auto &[voxel, point] : grid) {
      (void)voxel;
      ds_result.emplace_back(point);
    }
  }

  return ds_result;
}

void MapManager::PreProcess(const std::vector<Vector6d> &points,
                            const tStampPair &tp, double ds_size, bool de_factor) {
  map_points_database[tp] = DownSampling(points, ds_size/3.0, de_factor);
  reg_points_database[tp] =
      DownSampling(map_points_database[tp], ds_size, de_factor);
  //cout<<"map_points_database--"<<map_points_database[tp].size()<<endl;
  //cout<<"key_point--"<<reg_points_database[tp].size()<<endl;
}

void MapManager::MapInit(const std::vector<Vector6d> &points) {

  const auto &ds = points;
  std::for_each(ds.cbegin(), ds.cend(), [&](const auto &point) {
	Eigen::Vector3d p = point.head(3);
	auto v_coord = Voxel((p / voxel_size_).template cast<int>());
    Voxel voxel(v_coord[0],v_coord[1],v_coord[2]);
    auto search = map.find(voxel);
    if (search != map.end()) {
      auto &voxel_block = search.value();
      voxel_block.AddPoint(point, max_points_per_voxel_);
    } else {
      map.insert({voxel, VoxelBlock{{point}}});
    }
  });
}

void MapManager::Update(const posePair &pp, const tStampPair &tp) {
  const auto &ds_points_map = map_points_database[tp];
  std::vector<Eigen::Vector3d> points_transformed(ds_points_map.size());
  std::vector<Vector6d> points_transformed6(ds_points_map.size());
  Sophus::Vector6d tau = Sophus::se3_logd(pp.first.inverse() * pp.second);
  // tbb parallel for
  tbb::parallel_for(size_t(0), ds_points_map.size(), [&](size_t i) {
    double w = ds_points_map[i][3];
	Sophus::SE3d T_b_i = Sophus::se3_expd(w * tau);
    Sophus::SE3d T_w_i = pp.first * T_b_i;

    points_transformed[i] = T_w_i * ds_points_map[i].head<3>();
    points_transformed6[i]<< points_transformed[i][0],points_transformed[i][1],points_transformed[i][2],ds_points_map[i][3], ds_points_map[i][4], ds_points_map[i][5];
  });

  std::for_each(
      points_transformed6.cbegin(), points_transformed6.cend(),
      [&](const auto &point) {
		Eigen::Vector3d p = point.head(3);
		auto v_coord = Voxel((p / voxel_size_).template cast<int>());
		Voxel voxel(v_coord[0],v_coord[1],v_coord[2]);
        auto search = map.find(voxel);
        if (search != map.end()) {
          auto &voxel_block = search.value();
          voxel_block.AddPoint(point, max_points_per_voxel_);
        } else {
          map.insert({voxel, VoxelBlock{{point}}});
        }
      });

  const auto max_distance2 = 300 * 300;
  for (auto &[voxel, voxel_block] : map) {
    const auto &pt = voxel_block.points.front();
    if ((pt.head<3>() - pp.first.translation()).squaredNorm() > (max_distance2)) {
      map.erase(voxel);
    }
  }

  map_points_database.erase(tp);
  reg_points_database.erase(tp);
}

bool FitPlaneFromPoints(const std::vector<Eigen::Matrix<double, 6, 1>> &neighboors,
                        double planer_threshold,
                        Eigen::Vector3d &normal) {
  const int N = neighboors.size();
  if (N < 3) return false;
  Eigen::MatrixXd A(N, 3);
  Eigen::VectorXd b(N);
  b.setOnes();
  b *= -1.0;

  for (int i = 0; i < N; ++i) {
    A.row(i) = neighboors[i].head<3>();
  }

  Eigen::Vector3d normvec = A.colPivHouseholderQr().solve(b);
  double n = normvec.norm();
  if (n == 0) return false;
  normal = normvec / n;

  for (int i = 0; i < N; ++i) {
    double residual = std::abs(normal.dot(neighboors[i].head<3>()) + 1.0 / n);
    if (residual > planer_threshold) {
      return false;
    }
  }
  return true;
}
void MapManager::PointRegistrationNormal(
    const posePairLin &ppl,
    const tStampPair &tp,
    Eigen::Matrix<double, 12, 12> &H_icp,
    Eigen::Matrix<double, 12, 1> &b_icp,
    double &error, double &inliers) {
  
  const double range_thresh = reg_thresh_*2.0;
  double th = reg_thresh_/2.0;
  auto square = [](double x) { return x * x; };
  auto Weight = [&](double residual2) {
    return square(th) / (square(th) + residual2);
  };

  const posePair &pp{ppl.first.getPose(), ppl.second.getPose()};
  Sophus::Vector6d tangent = Sophus::se3_logd(pp.first.inverse() * pp.second);
  Eigen::Matrix3d R_w_b_t = pp.first.rotationMatrix().transpose();
  Eigen::Matrix3d R_w_e_t = pp.second.rotationMatrix().transpose();
  Eigen::Matrix3d R_e_b   = R_w_e_t * pp.first.rotationMatrix();

  const auto &ds_points_reg = reg_points_database[tp];

  const auto &[JTJ, JTr, e, num] = tbb::parallel_reduce(
      tbb::blocked_range<size_t>{0, ds_points_reg.size()},
      ResultTuple(),
      [&](const tbb::blocked_range<size_t> &r, ResultTuple J) -> ResultTuple {
        for (auto i = r.begin(); i < r.end(); ++i) {
          const bool no_plane_label = (ds_points_reg[i][5] == 2.0);
          double planer_threshold = planer_threshold_;
          int neighboors_num  = 6;
          const double alpha        = ds_points_reg[i][3];
          Sophus::SE3d T_b_i    = Sophus::se3_expd(alpha * tangent);
          Sophus::SE3d T_w_i    = pp.first * T_b_i;
          Eigen::Vector3d point = ds_points_reg[i].head<3>();
          Eigen::Vector3d p_in_world = T_w_i * point;
          const auto key = Voxel(
              static_cast<int>(p_in_world[0] / voxel_size_),
              static_cast<int>(p_in_world[1] / voxel_size_),
              static_cast<int>(p_in_world[2] / voxel_size_));
          std::vector<Vector6d> neighboors;
          neighboors.reserve(7 * max_points_per_voxel_);
	      for (const auto &c : coord) {
	        auto it = map.find(key + c);
	        if (it == map.end()) continue;
	        for (const auto &q : it->second.points) {
	          if (q[5] == ds_points_reg[i][5])
	            neighboors.emplace_back(q);
	        }
	      }

          if (neighboors.size() < static_cast<size_t>(neighboors_num)) continue;

          std::nth_element(neighboors.begin(),
                           neighboors.begin() + neighboors_num,
                           neighboors.end(),
                           [&](const Vector6d &p1, const Vector6d &p2) {
                             return (p1.head<3>() - p_in_world).squaredNorm() <
                                    (p2.head<3>() - p_in_world).squaredNorm();
                           });

          if ((neighboors[0].head<3>() - p_in_world).norm() > range_thresh) continue;

          std::vector<Vector6d> nbr(neighboors.begin(),
                                    neighboors.begin() + neighboors_num);

         
          Eigen::Vector3d normal;

          if (no_plane_label)
          		planer_threshold = 5.0*planer_threshold_;
          if (!FitPlaneFromPoints(nbr, planer_threshold, normal)) continue;
          const Eigen::Vector3d residual = nbr[0].head<3>() - p_in_world;
          if (!(residual.allFinite() && normal.allFinite())) continue;

          const double w = Weight(residual.squaredNorm());
          const Eigen::Matrix3d Information = normal * normal.transpose();
          Eigen::Vector3d p0 = nbr[0].head<3>();
          if (ppl.first.isLinearized() || ppl.second.isLinearized()) {
            tangent  = Sophus::se3_logd(ppl.first.getPoseLin().inverse() *
                                        ppl.second.getPoseLin());
            R_w_b_t  = ppl.first.getPoseLin().rotationMatrix().transpose();
            R_w_e_t  = ppl.second.getPoseLin().rotationMatrix().transpose();
            R_e_b    = R_w_e_t * ppl.first.getPoseLin().rotationMatrix();

            T_b_i    = Sophus::se3_expd(alpha * tangent);
            T_w_i    = ppl.first.getPoseLin() * T_b_i;
            p_in_world = T_w_i * point;
          }

          Eigen::Matrix<double, 3, 6> J_T_wi;
          J_T_wi.block<3, 3>(0, 0) = T_w_i.rotationMatrix();
          J_T_wi.block<3, 3>(0, 3) = -T_w_i.rotationMatrix() * Sophus::SO3d::hat(point);

          Eigen::Matrix<double, 6, 6> J_begin = Eigen::Matrix<double, 6, 6>::Zero();
          Eigen::Matrix<double, 6, 6> J_end   = Eigen::Matrix<double, 6, 6>::Zero();

          Eigen::Matrix3d Jr, Jr_inv;
          const Eigen::Vector3d omega = tangent.tail<3>();
          Sophus::rightJacobianSO3(alpha * omega, Jr);
          Sophus::rightJacobianInvSO3(omega, Jr_inv);

          J_end.topLeftCorner<3, 3>() = Sophus::SO3d::exp((1.0 - alpha) * omega).matrix() * R_w_e_t;
          J_end.bottomRightCorner<3, 3>() = Jr * Jr_inv;

          const Eigen::Matrix3d R_temp = Sophus::SO3d::exp(-alpha * omega).matrix();
          J_begin.topLeftCorner<3, 3>()   = (1.0 - alpha) * R_temp * R_w_b_t;
          J_begin.bottomRightCorner<3, 3>() = R_temp - alpha * Jr * Jr_inv * R_e_b;

          Eigen::Matrix<double, 6, 12> J_be;
          J_be.block<6, 6>(0, 0) = J_begin;
          J_be.block<6, 6>(0, 6) = alpha * J_end;

          Eigen::Matrix<double, 3, 12> J_r = J_T_wi * J_be;

          J.JTJ   += w * J_r.transpose() * Information * J_r;
          J.JTr   += w * J_r.transpose() * Information * residual;
          J.inlier += 1.0;
          J.error  += std::abs(normal.dot(residual));
        }
        return J;
      },
      [&](ResultTuple a, const ResultTuple &b) -> ResultTuple { return a + b; });

  H_icp = JTJ;
  b_icp = JTr;
  error = e;
  inliers = num;
}

}  // namespace traj
