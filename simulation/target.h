#pragma once
#include <Eigen/Dense>

class Target
{
    public:
        Target(double x0, double y0, double z0, double vx0, double vy0, double vz0, double accelStd);
        
        Eigen::Vector3d getPosition() const;
        void updatePosition(double dt);

    private:
        Eigen::Vector3d position_;
        Eigen::Vector3d velocity_;
        double accelStd_;
};