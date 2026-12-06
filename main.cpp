#include "dataloader.hpp"
#include "odometry.hpp"
#include "scan_context.hpp"

#include <iostream>  // for std::cout, std::cerr
#include <exception>  // for std::exception
#include <cstddef>  // for std::size_t
#include <string> 
#include <utility>  // for std::move


int main(int argc, char** argv) 
{
    if (argc != 2) {
        std::cerr << "Usage: " << argv[0] << " <path_to_data>\n";
        return 1;
    }

    try {
        const dataloader::Dataloader loader(argv[1]);

        odometry::Odometry odometry;  // constructor of Odometry class, which initializes KissICP with default KISSConfig
        //const auto result = odometry.register_frame(points, timestamps);

        scan_context::ScanContext scan_context_processor;  // Scan Context processor used for descriptor and ring-key generation
        
        //const std::size_t number_of_test_frames = std::min<std::size_t>(600, loader.size());  // Limit to 600 frames or the size of the dataset, whichever is smaller
        const std::size_t number_of_test_frames = loader.size();  // Process all available frames in the dataset
        std::size_t detected_closure_count = 0;

        dataloader::Output output(std::string{"./loop_closure.csv"});  // Output file for detected loop closures

        std::cout
                << "Number of available frames: "
                << loader.size()
                << '\n'
                << "Number of frames to process: "
                << number_of_test_frames
                << '\n';

        for (std::size_t index = 0;
            index < number_of_test_frames; ++index)
            {
                const auto [points, timestamps] = loader[index];
                const auto result = odometry.register_frame(points, timestamps);
                //const auto& translation = result.pose.translation();

                auto descriptor = scan_context_processor.create_descriptor(result.downsampled_frame);
                auto ring_key = scan_context_processor.create_ring_key(descriptor);

                const auto closure_result = scan_context_processor.detect_loop_closure(descriptor, ring_key);

                if (closure_result)
                {
                    ++ detected_closure_count;

                    output.write_closure(
                        closure_result->query_index,
                        closure_result->match_index,
                        closure_result->distance,
                        closure_result->yaw
                    );

                    std::cout << "Loop closure detected: "
                              << " query_index: " << closure_result->query_index
                              << ", match_index: " << closure_result->match_index
                              << ", distance: " << closure_result->distance
                              << ", yaw: " << closure_result->yaw
                              << '\n';
                }

                scan_context_processor.add_scan(std::move(descriptor), std::move(ring_key));

                if ((index + 1) % 100 == 0 || index + 1 == number_of_test_frames)
                {
                    std::cout << "Processed " << (index + 1) << " frames, "
                              << "/ " << number_of_test_frames << " frames\n";
                }
            }
            std::cout << "Finished processing " << number_of_test_frames << " frames, "
                      << "Detected loop closures: " << detected_closure_count << '\n';

                
//                const  Eigen::Index non_zero_cells = (descriptor.array() != 0.0).count(); 
//            
//
//                std::cout << "Frame: " << index
//                          << ", input points: " << points.size() 
//                          << ", downsampled points: " << result.downsampled_frame.size() 
//                          << "-------\nDescriptor: \n" 
//                          << "x: "<< descriptor.rows() 
//                          << ", y: " << descriptor.cols()
//                          << ", non zero cells: " << non_zero_cells
//                          << ", max coefficient: " << descriptor.maxCoeff()
//                          << ", min coefficient: " << descriptor.minCoeff()
//                          << ", all finite: " << descriptor.allFinite()
//                          << "\nRing key size: \n" << ring_key.size()
//                          << "\n";
            
    }

    catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }

    return 0;
}

