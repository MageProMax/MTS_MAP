#include "icp_localizer.h"
#include <cmath>
#include <stdexcept>
#include <pcl/common/transforms.h>
#include <pcl/common/point_tests.h>
#include <pcl/kdtree/kdtree_flann.h>
#include "planar_observability.h"

ICPLocalizer::ICPLocalizer(const ICPConfig &config) : m_config(config)
{
    if (config.registration_method != "gicp" && config.registration_method != "icp")
        throw std::invalid_argument("registration_method must be gicp or icp");
    if (config.covariance_neighbors < 3 ||
        !std::isfinite(config.rough_correspondence_distance) || config.rough_correspondence_distance <= 0 ||
        !std::isfinite(config.refine_correspondence_distance) || config.refine_correspondence_distance <= 0 ||
        !std::isfinite(config.min_inlier_ratio) || config.min_inlier_ratio <= 0 || config.min_inlier_ratio > 1)
        throw std::invalid_argument("Invalid registration correspondence/overlap settings");
    if (!std::isfinite(config.static_source_distance) || config.static_source_distance<0 ||
        !std::isfinite(config.static_source_min_z) || !std::isfinite(config.static_source_min_fraction) ||
        config.static_source_min_fraction<=0 || config.static_source_min_fraction>1 || config.static_source_min_points<20)
        throw std::invalid_argument("Invalid structural source selection settings");
    m_rough_gicp.setCorrespondenceRandomness(config.covariance_neighbors);
    m_refine_gicp.setCorrespondenceRandomness(config.covariance_neighbors);
    m_refine_inp.reset(new CloudType);
    m_refine_tgt.reset(new CloudType);
    m_rough_inp.reset(new CloudType);
    m_rough_tgt.reset(new CloudType);
}
bool ICPLocalizer::loadMap(const std::string &path)
{
    if (!std::filesystem::exists(path))
    {
        std::cerr << "Map file not found: " << path << std::endl;
        return false;
    }
    pcl::PCDReader reader;
    CloudType::Ptr cloud(new CloudType);
    if (reader.read(path, *cloud) < 0 || cloud->empty())
        return false;
    auto finite = std::make_shared<CloudType>();
    for (const auto &point : *cloud) if (pcl::isFinite(point)) finite->push_back(point);
    if (finite->empty()) return false;
    cloud = finite;
    if (m_config.refine_map_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.refine_map_resolution, m_config.refine_map_resolution, m_config.refine_map_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_refine_tgt);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_refine_tgt);
    }

    if (m_config.rough_map_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.rough_map_resolution, m_config.rough_map_resolution, m_config.rough_map_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_rough_tgt);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_rough_tgt);
    }
    // Set targets only when the map changes, allowing GICP to cache covariances.
    m_rough_gicp.setInputTarget(m_rough_tgt);
    m_refine_gicp.setInputTarget(m_refine_tgt);
    m_rough_icp.setInputTarget(m_rough_tgt);
    m_refine_icp.setInputTarget(m_refine_tgt);
    m_target_tree.setInputCloud(m_refine_tgt);
    m_target_normals.assign(m_refine_tgt->size(),V3F::Zero());
    m_normal_ready.assign(m_refine_tgt->size(),false);
    return true;
}
void ICPLocalizer::setInput(const CloudType::Ptr &cloud)
{
    if (m_config.refine_scan_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.refine_scan_resolution, m_config.refine_scan_resolution, m_config.refine_scan_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_refine_inp);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_refine_inp);
    }

    if (m_config.rough_scan_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.rough_scan_resolution, m_config.rough_scan_resolution, m_config.rough_scan_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_rough_inp);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_rough_inp);
    }
}

bool ICPLocalizer::align(M4F &guess)
{
    m_inlier_ratio = 0.0;
    m_fitness = -1.0;
    m_static_source_points=0; m_static_source_fraction=0.;
    m_planar_rank=3;
    m_failure_reason="invalid_input";
    const std::size_t minimum = m_config.registration_method == "gicp" ?
        static_cast<std::size_t>(m_config.covariance_neighbors) : 3;
    if (!guess.allFinite() || m_refine_inp->size() < minimum || m_rough_inp->size() < minimum ||
        m_refine_tgt->size() < minimum || m_rough_tgt->size() < minimum) return false;
    if (m_config.static_source_distance>0) {
        auto selected=std::make_shared<CloudType>();
        std::vector<int> indices(1);std::vector<float> distances(1);
        std::size_t above_ground=0;
        const double limit=m_config.static_source_distance*m_config.static_source_distance;
        // Select by the supplied seed/LIO prediction, never by simulator
        // object identities or the fitted result. The floor does not constrain
        // XY/yaw and must not let a mostly-clutter scan pass on ground overlap.
        for (const auto &point : *m_refine_inp) {
            PointType predicted=point;
            predicted.getVector3fMap()=(guess*point.getVector4fMap()).head<3>();
            if (!pcl::isFinite(predicted) || predicted.z<m_config.static_source_min_z) continue;
            ++above_ground;
            if (m_target_tree.nearestKSearch(predicted,1,indices,distances)>0 && distances[0]<=limit)
                selected->push_back(point);
        }
        m_static_source_points=selected->size();
        m_static_source_fraction=above_ground?static_cast<double>(selected->size())/above_ground:0.;
        m_failure_reason="insufficient_static_support";
        if (selected->size()<static_cast<std::size_t>(m_config.static_source_min_points) ||
            m_static_source_fraction<m_config.static_source_min_fraction) return false;
        setInput(selected);
        if (m_refine_inp->size()<minimum || m_rough_inp->size()<minimum) return false;
    }
    auto stage = [](auto &registration, const CloudType::Ptr &source,
                    int iterations, double distance, double threshold, M4F &pose) {
        CloudType aligned;
        registration.setMaximumIterations(iterations);
        registration.setMaxCorrespondenceDistance(distance);
        registration.setTransformationEpsilon(1e-6);
        registration.setInputSource(source);
        registration.align(aligned, pose);
        // PCL getFitnessScore range is squared Euclidean distance.
        const double score = registration.getFitnessScore(distance * distance);
        if (!registration.hasConverged() || !std::isfinite(score) || score > threshold ||
            !registration.getFinalTransformation().allFinite()) return false;
        pose = registration.getFinalTransformation();
        return true;
    };
    M4F candidate = guess;
    bool ok;
    if (m_config.registration_method == "gicp") {
        ok = stage(m_rough_gicp, m_rough_inp, m_config.rough_max_iteration,
                   m_config.rough_correspondence_distance, m_config.rough_score_thresh, candidate) &&
             stage(m_refine_gicp, m_refine_inp, m_config.refine_max_iteration,
                   m_config.refine_correspondence_distance, m_config.refine_score_thresh, candidate);
    } else {
        ok = stage(m_rough_icp, m_rough_inp, m_config.rough_max_iteration,
                   m_config.rough_correspondence_distance, m_config.rough_score_thresh, candidate) &&
             stage(m_refine_icp, m_refine_inp, m_config.refine_max_iteration,
                   m_config.refine_correspondence_distance, m_config.refine_score_thresh, candidate);
    }
    if (!ok) {m_failure_reason="registration_not_converged";return false;}
    if (m_config.static_source_distance>0) {
        Eigen::Matrix3d information=Eigen::Matrix3d::Zero();int supported=0;
        std::vector<int> nearest(1);std::vector<float> squared(1);
        for(const auto &point:*m_refine_inp) {
            PointType predicted=point;predicted.getVector3fMap()=(guess*point.getVector4fMap()).head<3>();
            if(m_target_tree.nearestKSearch(predicted,1,nearest,squared)<=0)continue;
            const auto index=nearest[0];
            if(!m_normal_ready[index]) {
                std::vector<int> neighbors(20);std::vector<float> distances(20);
                const int count=m_target_tree.nearestKSearch((*m_refine_tgt)[index],20,neighbors,distances);
                if(count>=8) {
                    V3F mean=V3F::Zero();for(int j=0;j<count;++j)mean+=(*m_refine_tgt)[neighbors[j]].getVector3fMap();mean/=count;
                    M3F covariance=M3F::Zero();for(int j=0;j<count;++j) {const V3F d=(*m_refine_tgt)[neighbors[j]].getVector3fMap()-mean;covariance+=d*d.transpose();}
                    Eigen::SelfAdjointEigenSolver<M3F> solver(covariance);
                    if(solver.info()==Eigen::Success && solver.eigenvalues()[1]>1e-7 && solver.eigenvalues()[0]<.15f*solver.eigenvalues()[1])
                        m_target_normals[index]=solver.eigenvectors().col(0);
                }
                m_normal_ready[index]=true;
            }
            const V3F normal=m_target_normals[index];
            if(normal.head<2>().squaredNorm()<.25f)continue;
            const double rx=predicted.x-guess(0,3),ry=predicted.y-guess(1,3);
            const Eigen::Vector3d jacobian(normal.x(),normal.y(),(-normal.x()*ry+normal.y()*rx)/5.);
            information+=jacobian*jacobian.transpose();++supported;
        }
        if(supported<30) {m_failure_reason="insufficient_surface_normals";return false;}
        const double yaw0=std::atan2(guess(1,0),guess(0,0)),yaw1=std::atan2(candidate(1,0),candidate(0,0));
        const Eigen::Vector3d correction(candidate(0,3)-guess(0,3),candidate(1,3)-guess(1,3),5.*std::atan2(std::sin(yaw1-yaw0),std::cos(yaw1-yaw0)));
        const auto constrained=observablePlanarCorrection(information,correction,&m_planar_rank);
        if(m_planar_rank<1) {m_failure_reason="unobservable_planar_motion";return false;}
        candidate(0,3)=guess(0,3)+constrained.x();candidate(1,3)=guess(1,3)+constrained.y();
        const double adjusted_yaw=yaw0+constrained.z()/5.;
        candidate.block<3,3>(0,0)=Eigen::AngleAxisf(static_cast<float>(adjusted_yaw-yaw1),V3F::UnitZ()).toRotationMatrix()*candidate.block<3,3>(0,0).eval();
    }
    // A low residual over a tiny matched subset is not a valid localization.
    CloudType aligned;
    pcl::transformPointCloud(*m_refine_inp, aligned, candidate);
    std::vector<int> indices(1); std::vector<float> distances(1);
    std::size_t inliers = 0; double squared_error = 0;
    const double limit = m_config.refine_correspondence_distance * m_config.refine_correspondence_distance;
    for (const auto &point : aligned) {
        if (pcl::isFinite(point) && m_target_tree.nearestKSearch(point, 1, indices, distances) > 0 && distances[0] <= limit) {
            ++inliers; squared_error += distances[0];
        }
    }
    m_inlier_ratio = static_cast<double>(inliers) / aligned.size();
    if (inliers) m_fitness = squared_error / inliers;
    if (m_inlier_ratio < m_config.min_inlier_ratio) {m_failure_reason="insufficient_inliers";return false;}
    guess = candidate;
    m_failure_reason="ok";
    return true;
}
