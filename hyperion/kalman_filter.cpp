#include "kalman_filter.h"
#include <cmath>

// define measurement matrix
const Eigen::Matrix<double,3,6> KalmanFilter::H_ = []()
{
    Eigen::Matrix<double,3,6> H;
    H << 1,0,0,0,0,0,
         0,1,0,0,0,0,
         0,0,1,0,0,0;
    return H;
}();

KalmanFilter::KalmanFilter(double measurementStd, double adaptAlpha)
    : measurementStd_(measurementStd),
      adaptAlpha_(adaptAlpha)
{}

void KalmanFilter::predict(Estimate& estimate, double dt)
{
    Eigen::Matrix<double,6,6> F = createF(dt);
    Eigen::Matrix<double,6,6> Q = createQ(estimate, dt);

    // predict state and covariance
    estimate.state = F * estimate.state;
    estimate.covariance = F * estimate.covariance * F.transpose() + Q;
}

void KalmanFilter::update(Estimate& estimate, const Eigen::Vector3d& measurement)
{
    Eigen::Matrix3d R = createR();

    // innovation
    Eigen::Vector3d y = measurement - H_ * estimate.state;

    // innovation covariance
    Eigen::Matrix3d S = H_ * estimate.covariance * H_.transpose() + R;

    // Kalman gain
    Eigen::Matrix<double,6,3> K = estimate.covariance * H_.transpose() * S.inverse();

    // update state and covariance
    estimate.state += K * y;
    Eigen::Matrix<double,6,6> I = Eigen::Matrix<double,6,6>::Identity();
    estimate.covariance = (I - K * H_) * estimate.covariance;

    // estimate process noise using innovation
    double newAccelVar = y.squaredNorm() / 3.0; // average per dimension
    double accelVar = adaptAlpha_ * (estimate.accelStd * estimate.accelStd) + (1.0 - adaptAlpha_) * newAccelVar;
    estimate.accelStd = std::sqrt(accelVar); // update accelStd
}

// create state transition matrix
Eigen::Matrix<double,6,6> KalmanFilter::createF(double dt) const
{
    Eigen::Matrix<double,6,6> F;
    F << 1,0,0,dt,0,0,
         0,1,0,0,dt,0,
         0,0,1,0,0,dt,
         0,0,0,1,0,0,
         0,0,0,0,1,0,
         0,0,0,0,0,1;
    return F;
}

// create process noise covariance matrix
Eigen::Matrix<double,6,6> KalmanFilter::createQ(const Estimate& estimate, double dt) const
{
    double dt2 = dt * dt;
    double dt3 = dt2 * dt / 2.0;
    double dt4 = dt2 * dt2 / 4.0;

    double q = estimate.accelStd * estimate.accelStd;

    Eigen::Matrix<double,6,6> Q;
    Q << q*dt4, 0, 0, q*dt3, 0, 0,
        0, q*dt4, 0, 0, q*dt3, 0,
        0, 0, q*dt4, 0, 0, q*dt3,
        q*dt3, 0, 0, q*dt2, 0, 0,
        0, q*dt3, 0, 0, q*dt2, 0,
        0, 0, q*dt3, 0, 0, q*dt2;
    return Q;
}

// create measurement noise covariance matrix
Eigen::Matrix3d KalmanFilter::createR() const
{
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity() * measurementStd_ * measurementStd_;
    return R;
}