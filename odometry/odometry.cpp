#include "odometry.hpp"

#include <tuple>
#include <utility>

namespace odometry {

    Odometry::Odometry()
        : icp_(kiss_icp::pipeline::KISSConfig{})
        {}


OdometryResult Odometry::register_frame(
    const std::vector<Eigen::Vector3d>& points,
    const std::vector<double>& timestamps) 
    {
        auto scans = icp_.RegisterFrame(points, timestamps);  // scans = [pose, downsampled_frame]


        return {
            icp_.pose(), // got the pose from the icp_ object not from the scans tuple
            std::move(std::get<1>(scans)) // carry the downsampled frame from the tuple returned by RegisterFrame
        };
        
        
    }

}
