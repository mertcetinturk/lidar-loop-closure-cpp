#pragma once 

#include <Eigen/Core>
#include <vector>
#include <cstddef> 
#include <optional> // for std::optional

namespace scan_context {

    using Descriptor = Eigen::MatrixXd; // Define Descriptor as a dynamic matrix of doubles
    using RingKey = Eigen::VectorXd; // Define RingKey as a dynamic vector of doubles

    class ScanContext {
        public:
        ScanContext() = default;

        struct AlignmentResult 
        {
            double distance;
            double yaw;  // in radians
            std::size_t shift;  // number of sectors to shift for best alignment
        };

        struct LoopClosureResult 
        {
            std::size_t query_index;
            std::size_t match_index;
            double distance;
            double yaw;  // in radians
        };

        Descriptor create_descriptor (
            const std::vector<Eigen::Vector3d>& points) const;

        RingKey create_ring_key (
            const Descriptor& descriptor) const;

        double descriptor_distance (
            const Descriptor& first_descriptor,
            const Descriptor& second_descriptor) const;

        AlignmentResult align_descriptors (
            const Descriptor& first_descriptor,
            const Descriptor& second_descriptor) const;

        void add_scan(
            Descriptor descriptor,
            RingKey ring_key
        );

        std::optional<LoopClosureResult> detect_loop_closure(
            const Descriptor& query_descriptor,
            const RingKey& query_ring_key) const;

        private:
        struct ScanRecord
        {
            Descriptor descriptor;
            RingKey ring_key;
        };

        std::vector<ScanRecord> history_; // History of scan records for loop closure detection

        struct Candidate
        {
            std::size_t index;
            double ring_key_distance;
        };

        std::vector<Candidate> find_candidates(const RingKey&  query_ring_key) const; // List of candidate scans for loop closure detection

        static constexpr std::size_t exclusion_gap_ = 500; // Threshold for excluding recent scans from loop closure detection
        static constexpr std::size_t number_of_candidates_ = 10; // Number of candidates to consider for loop closure detection

        static constexpr std::size_t number_of_rings_ = 20; // Number of rings in the scan context descriptor
        static constexpr std::size_t number_of_sectors_ = 60; // Number of sectors in the scan context descriptor
        static constexpr double max_radius_ = 80.0; // Maximum radius for the scan context descriptor
        static constexpr double sensor_height_ = 2.0; // Height of the sensor for the scan context descriptor
    };
}