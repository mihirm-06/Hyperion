#pragma once
#include <Eigen/Dense>

struct Estimate
{
    Eigen::Matrix<double, 6, 1> state;
    Eigen::Matrix<double, 6, 6> covariance;
    double timestamp;
    int id;
    double accelStd;

    Estimate();
    Estimate(const Eigen::Matrix<double,6,1>& initState, double ts = 0.0, int track_id = -1);
};