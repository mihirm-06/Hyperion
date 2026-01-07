#pragma once
#include <Eigen/Dense>
#include <optional>

class Radar
{
    public:
        Radar(double measurementStd);
    
        std::optional<Eigen::Vector3d> measure(const Eigen::Vector3d& targetPosition) const;
    
    private:
        double measurementStd_;
};