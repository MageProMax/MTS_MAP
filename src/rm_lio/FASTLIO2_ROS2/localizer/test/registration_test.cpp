#include "localizers/icp_localizer.h"
#include "localizers/scan_history.h"
#include "localizers/planar_observability.h"
#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <iostream>
#include <stdexcept>
#include <filesystem>
#include <unistd.h>

void require(bool ok, const char *message) { if (!ok) throw std::runtime_error(message); }
M4F pose(float x, float y, float yaw) {
    M4F p=M4F::Identity(); p.block<3,3>(0,0)=Eigen::AngleAxisf(yaw,V3F::UnitZ()).toRotationMatrix();
    p(0,3)=x; p(1,3)=y; return p;
}
int main() {
    Eigen::Matrix3d corridor=Eigen::Matrix3d::Zero();corridor(0,0)=10.;corridor(2,2)=8.;int rank=0;
    const auto safe=observablePlanarCorrection(corridor,Eigen::Vector3d(.1,1.,.2),&rank);
    require(rank==2 && std::abs(safe.x()-.1)<1e-9 && std::abs(safe.y())<1e-9 && std::abs(safe.z()-.2)<1e-9,"corridor tangent correction not suppressed");
    const auto all=observablePlanarCorrection(Eigen::Matrix3d::Identity(),Eigen::Vector3d(.1,.2,.3),&rank);
    require(rank==3 && (all-Eigen::Vector3d(.1,.2,.3)).norm()<1e-9,"observable corrections changed");
    auto world=std::make_shared<CloudType>();
    // Three perpendicular, unevenly sized surfaces constrain all six axes.
    for(int i=0;i<35;++i) for(int j=0;j<25;++j) {
        PointType p; p.intensity=1;
        p.x=.09f*i; p.y=.085f*j; p.z=.003f*std::sin(i+j); world->push_back(p);
        p.x=0; p.y=.085f*j; p.z=.07f*i; world->push_back(p);
        p.x=.09f*i; p.y=2.2f; p.z=.07f*j; world->push_back(p);
    }
    ScanHistory history;
    for(int i=0;i<4;++i) {
        const auto t=pose(.1f*i,.03f*i,.1f*i);
        auto scan=std::make_shared<CloudType>(); pcl::transformPointCloud(*world,*scan,t.inverse());
        history.push({1.+i*.1,t,scan},.5,10);
    }
    const auto accumulated=history.latestBodyCloud();
    CloudType expected; pcl::transformPointCloud(*world,expected,history.scans.back().odom_body.inverse());
    require(accumulated->size()==world->size()*4,"history lost scans");
    require(history.latestBodyCloud(.11)->size()==world->size()*2,"short registration window included older scans");
    for(std::size_t i=0;i<accumulated->size();++i)
        require(((*accumulated)[i].getVector3fMap()-expected[i%expected.size()].getVector3fMap()).norm()<1e-4,
                "moving/rotating history is blurred");
    history.push({1.4,pose(.4,.1,.4),world},.15,2);
    require(history.scans.size()==2,"history time/count not bounded");
    history.push({.2,pose(0,0,0),world},.5,10);
    require(history.scans.size()==1,"clock rollback not reset");
    history.push({.3,pose(3,0,0),world},.5,10);
    require(history.scans.size()==1,"odometry jump not reset");
    const auto path=std::filesystem::temp_directory_path()/ ("registration_test_"+std::to_string(getpid())+".pcd");
    pcl::io::savePCDFileBinary(path.string(),*world);
    for(const auto method : {"icp","gicp"}) {
        ICPConfig config; config.registration_method=method;
        config.rough_max_iteration=50; config.refine_max_iteration=50;
        config.rough_scan_resolution=.08; config.rough_map_resolution=.08;
        config.refine_scan_resolution=.04; config.refine_map_resolution=.04;
        ICPLocalizer localizer(config); require(localizer.loadMap(path.string()),"map failed");
        auto source=std::make_shared<CloudType>(); const auto truth=pose(.3,-.2,.08);
        pcl::transformPointCloud(*world,*source,truth.inverse());
        localizer.setInput(source); auto estimate=pose(.2,-.1,.03);
        require(localizer.align(estimate),"known transform rejected");
        const float error=(estimate.block<3,1>(0,3)-truth.block<3,1>(0,3)).norm();
        require(error<.04,"translation accuracy regression");
        require((estimate.block<3,3>(0,0)-truth.block<3,3>(0,0)).norm()<.04,"rotation accuracy regression");
        std::cout<<method<<" synthetic translation error="<<error<<" overlap="<<localizer.inlierRatio()<<"\n";
        // Mostly unrelated returns must not pass on a tiny overlapping subset.
        auto partial=std::make_shared<CloudType>(*source);
        for(int i=0;i<10000;++i) { PointType p; p.x=20+(i%100)*.1f; p.y=20+(i/100)*.1f; p.z=1; p.intensity=1; partial->push_back(p); }
        localizer.setInput(partial); estimate=truth;
        require(!localizer.align(estimate),"low-overlap scan accepted");
        auto empty=std::make_shared<CloudType>(); localizer.setInput(empty);
        require(!localizer.align(estimate),"empty scan accepted");
        // A known seed with a structural prior must ignore a large ground
        // plane and incident clutter instead of fitting their accidental matches.
        config.static_source_distance=.18;config.static_source_min_z=.2;
        config.static_source_min_points=100;config.static_source_min_fraction=.1;
        ICPLocalizer structural(config);require(structural.loadMap(path.string()),"structural map failed");
        auto incident=std::make_shared<CloudType>(*source);
        for(int i=0;i<1000;++i) { PointType p;p.x=1.f+(i%25)*.02f;p.y=.8f+(i/25)*.02f;p.z=.5;p.intensity=1;incident->push_back(p); }
        structural.setInput(incident);estimate=pose(.28,-.18,.075);
        require(structural.align(estimate),"static structure rejected in clutter");
        require((estimate.block<3,1>(0,3)-truth.block<3,1>(0,3)).norm()<.04,"clutter corrupted structural localization");
        require(structural.staticSourcePoints()>=100,"insufficient structural support accepted");
        auto unrelated=std::make_shared<CloudType>();
        for(int i=0;i<1000;++i) {PointType p;p.x=20+(i%25)*.05f;p.y=20+(i/25)*.05f;p.z=1;p.intensity=1;unrelated->push_back(p);}
        structural.setInput(unrelated);estimate=truth;
        require(!structural.align(estimate),"unrelated scan passed structural gate");
        require(structural.failureReason()=="insufficient_static_support","structural failure not diagnosed");
        ScanHistory sparse;
        for(int frame=0;frame<2;++frame) {
            auto visible=std::make_shared<CloudType>();
            for(int k=0;k<70;++k) {
                int i=(k/10)*4+5,j=(k%10)*2+3+frame;
                visible->push_back((*world)[3*(i*25+j)+1+(k%2)]);
            }
            const auto body=pose(.3f+.01f*frame,-.2,.08);
            auto cloud=std::make_shared<CloudType>();pcl::transformPointCloud(*visible,*cloud,body.inverse());
            sparse.push({2.+frame*.7,body,cloud},1.,15);
        }
        estimate=sparse.scans.back().odom_body;
        structural.setInput(sparse.latestBodyCloud(.5));
        require(!structural.align(estimate) && structural.failureReason()=="insufficient_static_support","sparse scan bypassed minimum support");
        structural.setInput(sparse.latestBodyCloud(1.));
        require(structural.align(estimate),"bounded compensated history did not restore structural support");
        require(structural.staticSourcePoints()>=100,"fallback weakened structural minimum");
        require((estimate.block<3,1>(0,3)-sparse.scans.back().odom_body.block<3,1>(0,3)).norm()<.04,"sparse history corrupted pose");
        auto wall_world=std::make_shared<CloudType>();
        for(int i=0;i<25;++i)for(int j=0;j<25;++j) {
            PointType p;p.x=0;p.y=.5f+i*.04f;p.z=.5f+j*.05f;p.intensity=1;wall_world->push_back(p);
        }
        auto wall_body=std::make_shared<CloudType>();pcl::transformPointCloud(*wall_world,*wall_body,truth.inverse());
        structural.setInput(wall_body);estimate=truth;estimate(0,3)+=.02f;estimate(1,3)+=.25f;
        const float tangent_prediction=estimate(1,3);
        require(structural.align(estimate),"single-wall supported axes rejected");
        require(structural.planarRank()>=1 && structural.planarRank()<3,"single wall wrongly claims full planar observability");
        require(std::abs(estimate(1,3)-tangent_prediction)<1e-4,"single-wall ICP invented tangent motion");
    }
    std::filesystem::remove(path);
    std::cout<<"PASS motion compensation, history reset/bounds, ICP/GICP pose recovery, overlap rejection\n";
}
