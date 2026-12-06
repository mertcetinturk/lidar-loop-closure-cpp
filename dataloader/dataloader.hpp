#pragma once

#include <string>
#include <vector>
#include <filesystem>
#include <fstream>
#include <tuple>

#include <Eigen/Core>

namespace dataloader {
class Dataloader {
public:
    Dataloader(const std::string& path_to_data);
    inline size_t size() const { return size_; };
    std::tuple<std::vector<Eigen::Vector3d>, std::vector<double>> operator[](const size_t idx) const;
private:
    std::filesystem::path path_to_data_;
    size_t size_;
    std::vector<std::filesystem::path> files_;
};

class Output {
public:
    Output(const std::string& path_to_output);
    Output(const std::filesystem::path& path_to_output);
    void write_closure(size_t index_a, size_t index_b, double distance, double yaw);
private:
    std::filesystem::path path_to_output_;
    std::ofstream file_;
};
} // namespace dataloader
