#include "scan_context.hpp" 

#include <algorithm>  // for std::max and std::clamp
#include <cmath>  // for std::hypot, std::atan2, std::ceil
#include <limits> 
#include <stdexcept>
#include <utility>  // for std::move

namespace scan_context {
    // ####### DESCRIPTOR CREATION FUNCTION ########
    Descriptor ScanContext::create_descriptor(const std::vector<Eigen::Vector3d>& points) const 
    {
        Descriptor descriptor = Descriptor::Constant
        (
            static_cast<Eigen::Index>(number_of_rings_), 
            static_cast<Eigen::Index>(number_of_sectors_), 
            -std::numeric_limits<double>::infinity()
        );

        constexpr double pi = 3.14159265358979323846;
        constexpr double two_pi = 2.0 * pi;  // for (0, 360) clip
            
        // calculations
        for (const auto& point : points) 
        {
            const double x = point.x();
            const double y = point.y();
            const double z = point.z();

            const double rho = std::hypot(x, y); // same with std::sqrt(x * x + y * y) but more numerically stable

            if (rho > max_radius_) 
            {
                continue; // skip points outside the maximum radius
            }
            
            double phi = std::atan2(y, x);

            if (phi < 0.0) 
            {
                phi += two_pi;
            }

            // #########################################3
            // ring section calculation 

            const double ring_position = (rho / max_radius_) * static_cast<double>(number_of_rings_);

            // clamp = value, min, max 
            const std::size_t ring_index_one_based = std::clamp(
                static_cast<std::size_t> (std::ceil(ring_position)),  // value is std::size_t type
                std::size_t{1},  // min  has to be std::size_t 
                number_of_rings_  // max  already std::size_t 
            );


            const std::size_t ring_index = ring_index_one_based - 1;  // convert to 0-based index

            // #########################################
            // angle section calculation

            const double sector_position = (phi / two_pi) * static_cast<double>(number_of_sectors_);

            const std::size_t sector_index_one_based = std::clamp(
                static_cast<std::size_t> (std::ceil(sector_position)),
                std::size_t{1},
                number_of_sectors_
            );

            // std::max(1, std::min(static_cast<std::size_t> (sector_position), number_of_sectors_))  
            // alternative to std::clamp

            const std::size_t sector_index = sector_index_one_based - 1;  // convert to 0-based index

            // #######################################3
            // height calculation

            const double height = z + sensor_height_; // adjust for sensor height

            const Eigen::Index row = static_cast<Eigen::Index>(ring_index);
            const Eigen::Index col = static_cast<Eigen::Index>(sector_index);

            descriptor(row, col) = std::max(descriptor(row, col), height); // store the maximum height in the sector
        }

        // #########################################3
        // Replace -inf with 0.0 in the descriptor

        for (Eigen::Index row = 0; row < descriptor.rows(); ++row) {
            for (Eigen::Index col = 0; col < descriptor.cols(); ++col) {
                if (descriptor(row, col) == -std::numeric_limits<double>::infinity()) {
                    descriptor(row, col) = 0.0; // replace -inf with 0.0
                }
            }
        }

        return descriptor;
    }


    // ####### RING KEY CREATION FUNCTION ########
    RingKey ScanContext::create_ring_key(const Descriptor& descriptor) const 
    {
        RingKey ring_key = RingKey::Zero(static_cast<Eigen::Index>(number_of_rings_));


        for (Eigen::Index row = 0;
            row < descriptor.rows();
            ++row) 
            {
                ring_key(row) = descriptor.row(row).mean(); // compute the mean height for each ring
            }

        return ring_key;
    }

    // ####### DESCRIPTOR DISTANCE FUNCTION ########
    double ScanContext::descriptor_distance(const Descriptor& first_descriptor, const Descriptor& second_descriptor) const
        {
        //##########################################
        // Security checks for valid descriptors 

        if (first_descriptor.rows() != second_descriptor.rows() || first_descriptor.cols() != second_descriptor.cols()) 
        {
            throw std::invalid_argument("Descriptors must have the same dimensions for distance calculation.");
        }

        if (first_descriptor.size() == 0 || second_descriptor.size() == 0) 
        {
            throw std::invalid_argument("Descriptors must not be empty for distance calculation.");
        }
        
        if (!first_descriptor.allFinite() || !second_descriptor.allFinite()) 
        {
            throw std::invalid_argument("Descriptors must contain only finite values.");
        }

        // ######################################3
        // Compute the cosine similarity
        
        double similarity_sum = 0.0;
        std::size_t valid_column_count = 0;

        for (Eigen::Index col = 0; 
            col < first_descriptor.cols();
            ++col) 
            {
                const Eigen::VectorXd first_column = first_descriptor.col(col);
                const Eigen::VectorXd second_column = second_descriptor.col(col);

                const double first_norm = first_column.norm();
                const double second_norm = second_column.norm();

                if (first_norm == 0.0 || second_norm == 0.0) 
                {
                    continue; // skip this column if either vector is zero
                }

                const double raw_cosine_similarity = first_column.dot(second_column) / (first_norm * second_norm);


                const double cosine_similarity = std::clamp(raw_cosine_similarity, -1.0, 1.0); // ensure the value is within [-1, 1]
                similarity_sum += cosine_similarity;
                ++valid_column_count;
            }

        if (valid_column_count == 0) 
        {
            return std::numeric_limits<double>::infinity(); // return infinity if no valid columns were found
        }

        const double average_similarity = similarity_sum / static_cast<double>(valid_column_count);

        return 1.0 - average_similarity;  // return the distance as 1 - average similarity


    }


    // ############# ALIGNMENT RESULT STRUCT #############
    ScanContext::AlignmentResult ScanContext::align_descriptors(const Descriptor& first_descriptor, const Descriptor& second_descriptor) const
    {
        if (first_descriptor.rows() != second_descriptor.rows() || first_descriptor.cols() != second_descriptor.cols()) 
        {
            throw std::invalid_argument("Descriptors must have the same dimensions for alignment.");
        }

        double best_distance = std::numeric_limits<double>::infinity();
        std::size_t best_shift = 0;

        for (std::size_t shift = 0; 
            shift < number_of_sectors_; 
            ++shift)
            {
                Descriptor shifted_second_descriptor = second_descriptor;  // create a copy to apply the shift, also could be used zero matrix and fill it with shifted values
                
                for (Eigen::Index col = 0;
                    col < second_descriptor.cols();
                    ++col) 
                    {
                        const Eigen::Index shifted_col = (col + static_cast<Eigen::Index>(shift)) % second_descriptor.cols();

                        shifted_second_descriptor.col(shifted_col) = second_descriptor.col(col);
                    }

                const double distance = descriptor_distance(first_descriptor, shifted_second_descriptor);

                if (distance < best_distance)
                {
                    best_distance = distance;
                    best_shift = shift;
                }
            }

        int signed_shift = static_cast<int>(best_shift);

        if (signed_shift > static_cast<int>(number_of_sectors_ / 2))
        {
            signed_shift -= static_cast<int>(number_of_sectors_);
        }

        constexpr double pi = 3.14159265358979323846;
        const double yaw = (static_cast<double>(signed_shift) * 2.0 * pi / static_cast<double>(number_of_sectors_));  // convert shift to radians

        return {best_distance, yaw, best_shift};
    }

    void ScanContext::add_scan(Descriptor descriptor, RingKey ring_key)
    {
        history_.push_back(ScanRecord{std::move(descriptor), std::move(ring_key)});  // Move Eigen data into history without an additional deep copy
    }


    std::vector<ScanContext::Candidate> ScanContext::find_candidates(const RingKey& query_ring_key) const
    {
        std::vector<Candidate> candidates;

        if (history_.size() < exclusion_gap_) 
        {
            return candidates; // Not enough history to find candidates
        }

        const std::size_t latest_eligible_index = history_.size() - exclusion_gap_;

        for (std::size_t index = 0; index <= latest_eligible_index; ++index)
        {
            const double distance = (query_ring_key - history_[index].ring_key).norm();

            candidates.push_back(Candidate{index, distance});
        }
        
        std::sort(
            candidates.begin(), 
            candidates.end(), 
            [](const Candidate& first, const Candidate& second) 
            {
                return first.ring_key_distance < second.ring_key_distance; // sort by distance
            });
        
        if (candidates.size() > number_of_candidates_) 
        {
            candidates.resize(number_of_candidates_); // keep only the top N candidates
        }

        return candidates;
    }


    std::optional<ScanContext::LoopClosureResult> ScanContext::detect_loop_closure(const Descriptor& query_descriptor, const RingKey& query_ring_key) const
    {
        const auto candidates = find_candidates(query_ring_key);

        if (candidates.size() < 2) 
        {
            return std::nullopt; // Not enough candidates for loop closure detection
        }

        double best_distance = std::numeric_limits<double>::infinity();

        double second_best_distance = std::numeric_limits<double>::infinity();

        std::size_t best_match_index = 0;
        double best_yaw = 0.0;

        for (const auto& candidate : candidates)
        {
            const auto& candidate_descriptor = history_[candidate.index].descriptor;

            const auto alignment_result = align_descriptors(query_descriptor, candidate_descriptor);

            if (alignment_result.distance < best_distance) 
            {
                second_best_distance = best_distance; // update second best
                best_distance = alignment_result.distance;
                best_match_index = candidate.index;
                best_yaw = alignment_result.yaw;
            } 
            else if (alignment_result.distance < second_best_distance) 
            {
                second_best_distance = alignment_result.distance; // update second best
            }
        }

        if (!std::isfinite(best_distance) || !std::isfinite(second_best_distance)) 
        {
            return std::nullopt; // Invalid distances, cannot determine loop closure
        }

        if (second_best_distance <= 0.0) 
        {
            return std::nullopt; // Avoid division by zero
        }

        const double distance_ratio = best_distance / second_best_distance;

        if (best_distance >= 0.4 || distance_ratio >= 0.75)
        {
            return std::nullopt; // No valid loop closure detected
        }

        return LoopClosureResult{history_.size(), best_match_index, best_distance, best_yaw};
    }

}