#pragma once
#include <Eigen/Dense>
#include "estimate.h"

class KalmanFilter 
{
    public:
        explicit KalmanFilter(double measurementStd, double adaptAlpha = 1.0);

        void predict(Estimate& estimate, double dt);
        void update(Estimate& estimate, const Eigen::Vector3d& measurement);

    private:
        double measurementStd_; // radar measurement noise
        double adaptAlpha_; // smoothing factor
        
        static const Eigen::Matrix<double, 3, 6> H_; // Measurement matrix
        
        Eigen::Matrix<double, 6, 6> createF(double dt) const;
        Eigen::Matrix<double, 6, 6> createQ(const Estimate& estimate, double dt) const;
        Eigen::Matrix3d createR() const;

};
