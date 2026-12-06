#include "dataloader.hpp"

#include <filesystem>
#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <tuple>
#include <Eigen/Core>
#include <cassert>
#include <utility>

namespace {
std::vector<std::filesystem::path> read_point_cloud_files(const std::filesystem::path& path_to_ply) {
    std::vector<std::filesystem::path> files;
    for(const auto& file : std::filesystem::directory_iterator(path_to_ply)) {
        if(file.path().extension() != ".ply") continue;
        files.emplace_back(file.path());
    }
    if(files.empty()) {
        throw std::runtime_error(" contains no files with .ply extension");
    }
    std::sort(files.begin(), files.end());
    return files;
}

std::pair<std::vector<Eigen::Vector3d>, std::vector<double>>
extract_point_cloud(const std::filesystem::path& path_to_ply) {
    std::ifstream file(path_to_ply, std::ios::binary);
    assert(file.is_open() && "ReadPointCloud| not able to open file");

    //skip header
    int line_count = 0;
    std::string line;
    while(std::getline(file, line)) {
        line_count++;
        if(line == "end_header") break;
    }
    auto header_size = file.tellg();

    file.seekg(0, std::ios::end);
    uint32_t num_points = (file.tellg() - header_size) / (4 * sizeof(double));
    file.seekg(header_size, std::ios::beg);

    std::vector<double> values(4 * num_points);
    file.read((char*)&values[0], 4 * num_points * sizeof(double));
    file.close();

    std::vector<Eigen::Vector3d> pointcloud(num_points);
    std::vector<double> timestamps(num_points);
    for (uint32_t i = 0; i < num_points; i++) {
        pointcloud[i].x() = values[i * 4];
        pointcloud[i].y() = values[i * 4 + 1];
        pointcloud[i].z() = values[i * 4 + 2];
        timestamps[i] = values[i * 4 + 3];
    }
    return std::make_pair(std::move(pointcloud), std::move(timestamps));
}
} // private namespace

namespace dataloader {
Dataloader::Dataloader(const std::string& path_to_data) : path_to_data_(path_to_data) {
    if(!std::filesystem::exists(path_to_data_)) {
        throw std::runtime_error("unable to locate data");
    }   
    files_ = read_point_cloud_files(path_to_data_ / "PLY/");
    size_ = files_.size();
}

std::tuple<std::vector<Eigen::Vector3d>, std::vector<double>> Dataloader::operator[](const size_t idx) const {
    auto [points, timestamps] = extract_point_cloud(files_[idx]);
    return std::make_tuple(points, timestamps);
}

Output::Output(const std::filesystem::path& path_to_output) : path_to_output_(path_to_output) {
    std::filesystem::create_directories(path_to_output_.parent_path());
    file_ = std::ofstream{path_to_output_};
}

Output::Output(const std::string& path_to_output) : path_to_output_(path_to_output) {
    std::filesystem::create_directories(path_to_output_.parent_path());
    file_ = std::ofstream{path_to_output_};
}

void Output::write_closure(size_t index_a, size_t index_b, double distance, double yaw) {
    file_ << index_a << ", " << index_b << ", " << std::setprecision(4) << std::fixed << distance << ", " << yaw << std::endl;
}
} // namespace dataloader
