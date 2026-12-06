#pragma once

#include <Eigen/Core>
#include <sophus/se3.hpp>
#include <vector>
#include <kiss_icp/pipeline/KissICP.hpp>

namespace odometry {
    struct OdometryResult {
        Sophus::SE3d pose;
        std::vector<Eigen::Vector3d> downsampled_frame;
    };

    class Odometry{
        public:
            Odometry();
            OdometryResult register_frame(
                const std::vector<Eigen::Vector3d>& points,
                const std::vector<double>& timestamps);

        private:
            kiss_icp::pipeline::KissICP icp_;
            
    };

}