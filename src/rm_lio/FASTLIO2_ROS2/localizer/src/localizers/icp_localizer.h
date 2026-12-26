#pragma once
#include "commons.h"
#include <filesystem>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/gicp.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

struct ICPConfig
{
    std::string registration_method = "gicp";
    int covariance_neighbors = 20;
    double rough_correspondence_distance = 1.0;
    double refine_correspondence_distance = 0.5;
    double min_inlier_ratio = 0.5;
    // Optional structural-prior source selection at the predicted pose.
    // Disabled by default; never widens correspondence or tracking limits.
    double static_source_distance = 0.0;
    double static_source_min_z = 0.20;
    double static_source_min_fraction = 0.10;
    int static_source_min_points = 100;
    double refine_scan_resolution = 0.1;
    double refine_map_resolution = 0.1;
    double refine_score_thresh = 0.1;
    int refine_max_iteration = 10;

    double rough_scan_resolution = 0.25;
    double rough_map_resolution = 0.25;
    double rough_score_thresh = 0.2;
    int rough_max_iteration = 5;
};

class ICPLocalizer
{
public:
    ICPLocalizer(const ICPConfig &config);
    
    bool loadMap(const std::string &path);
    
    void setInput(const CloudType::Ptr &cloud);

    bool align(M4F &guess);
    double inlierRatio() const { return m_inlier_ratio; }
    double fitness() const { return m_fitness; }
    std::size_t staticSourcePoints() const { return m_static_source_points; }
    double staticSourceFraction() const { return m_static_source_fraction; }
    int planarRank() const { return m_planar_rank; }
    const std::string &failureReason() const { return m_failure_reason; }
    ICPConfig &config() { return m_config; }
    CloudType::Ptr roughMap() { return m_rough_tgt; }
    CloudType::Ptr refineMap() { return m_refine_tgt; }


private:
    ICPConfig m_config;
    double m_inlier_ratio = 0.0;
    double m_fitness = -1.0;
    std::size_t m_static_source_points = 0;
    double m_static_source_fraction = 0.;
    pcl::KdTreeFLANN<PointType> m_target_tree;
    std::vector<V3F> m_target_normals;
    std::vector<bool> m_normal_ready;
    int m_planar_rank=3;
    std::string m_failure_reason="not_run";
    pcl::GeneralizedIterativeClosestPoint<PointType, PointType> m_rough_gicp, m_refine_gicp;
    pcl::VoxelGrid<PointType> m_voxel_filter;
    pcl::IterativeClosestPoint<PointType, PointType> m_refine_icp;
    pcl::IterativeClosestPoint<PointType, PointType> m_rough_icp;
    CloudType::Ptr m_refine_inp;
    CloudType::Ptr m_rough_inp;
    CloudType::Ptr m_refine_tgt;
    CloudType::Ptr m_rough_tgt;
    std::string m_pcd_path;
};
