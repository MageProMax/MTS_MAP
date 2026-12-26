// Replay real simulation observations against the production registration.
// Usage: map.pcd observation_directory world_x world_y world_yaw
#include "localizers/icp_localizer.h"
#include <cmath>
#include <iostream>

int main(int argc, char **argv)
{
    if (argc != 6) return 2;
    const double x = std::stod(argv[3]), y = std::stod(argv[4]), yaw = std::stod(argv[5]);
    CloudType::Ptr accumulated = std::make_shared<CloudType>();
    for (int i = 0; i < 5; ++i)
    {
        CloudType cloud;
        if (pcl::io::loadPCDFile(std::string(argv[2]) + "/body_" + std::to_string(i) + ".pcd", cloud) < 0)
            return 2;
        *accumulated += cloud;
    }
    bool original_accepted_displacement = false, planar_accumulated_passed = false;
    for (bool planar : {false, true})
    {
        ICPConfig config;
        config.planar_point_to_plane = planar;
        config.rough_scan_resolution = .15;
        config.rough_map_resolution = .20;
        config.rough_max_iteration = 20;
        config.rough_score_thresh = .50;
        config.refine_scan_resolution = .05;
        config.refine_map_resolution = .10;
        config.refine_max_iteration = 30;
        config.refine_score_thresh = .12;
        ICPLocalizer localizer(config);
        if (!localizer.loadMap(argv[1])) return 2;
        for (int i = 0; i < 6; ++i)
        {
            auto input = std::make_shared<CloudType>();
            if (i == 5) input = accumulated;
            else pcl::io::loadPCDFile(std::string(argv[2]) + "/body_" + std::to_string(i) + ".pcd", *input);
            localizer.setInput(input);
            M4F guess = M4F::Identity();
            guess.block<3, 3>(0, 0) = Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
            guess(0, 3) = x - .6;
            guess(1, 3) = y;
            bool accepted = localizer.align(guess);
            const double error = std::hypot(guess(0, 3) - x, guess(1, 3) - y);
            std::cout << (planar ? "planar" : "original") << " frame=" << i
                      << " accepted=" << accepted << " xy_error_m=" << error << '\n';
            if (planar) { auto q = localizer.planarQuality();
                std::cout << "  matches=" << q.matches << " rmse=" << q.rmse
                          << " min_information=" << q.minimum_information << " iterations=" << q.iterations << '\n'; }
            if (!planar && accepted && error > .3) original_accepted_displacement = true;
            if (planar && accepted && error > .1) return 1;
            if (planar && i == 5 && accepted && error < .1) planar_accumulated_passed = true;
        }
        if (planar)
        {
            M4F invalid = M4F::Identity(); invalid(0, 0) = std::nanf("");
            if (localizer.align(invalid)) return 1;
        }
    }
    return original_accepted_displacement && planar_accumulated_passed ? 0 : 1;
}
