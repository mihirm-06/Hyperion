#pragma once
#include <Eigen/Dense>
#include "estimate.h"
#include "kalman_filter.h"

class Tracker
{
    public:
        Tracker(double measurementStd, double adaptAlpha = 1.0);

        void predict(double dt);
        void update(const Eigen::Vector3d& measurement);
        void handleMissedDetection();
        const Estimate& getEstimate() const;

    private:
        Estimate currentEstimate_;
        KalmanFilter kf_;

        int missedDetections_ = 0;
};