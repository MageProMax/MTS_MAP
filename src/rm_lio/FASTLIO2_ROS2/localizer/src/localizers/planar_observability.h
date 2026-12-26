#pragma once
#include <Eigen/Eigen>
#include <cmath>

// Coordinates are [dx, dy, 5*dyaw], so rotations and translations have a
// comparable metric scale. Never let ICP invent motion along a corridor's
// unconstrained tangent; retain the LIO prediction in weak directions.
inline Eigen::Vector3d observablePlanarCorrection(
    const Eigen::Matrix3d &information, const Eigen::Vector3d &correction,
    int *rank=nullptr)
{
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(information);
    Eigen::Vector3d result=Eigen::Vector3d::Zero();int supported=0;
    if (solver.info()==Eigen::Success && solver.eigenvalues().allFinite() && solver.eigenvalues().maxCoeff()>1e-9) {
        const double threshold=solver.eigenvalues().maxCoeff()*.02;
        for(int i=0;i<3;++i) if(solver.eigenvalues()[i]>=threshold) {
            const Eigen::Vector3d axis=solver.eigenvectors().col(i);
            result+=axis*axis.dot(correction);++supported;
        }
    }
    if(rank)*rank=supported;
    return result;
}
