#include "estimate.h"

// default constructor
Estimate::Estimate()
    : state(Eigen::Matrix<double, 6, 1>::Zero()),
      covariance(Eigen::Matrix<double, 6, 6>::Identity()),
      timestamp(0.0),
      id(-1),
      accelStd(1.0)
{}

// constructor with initial state specified
Estimate::Estimate(const Eigen::Matrix<double,6,1>& initState, double ts, int track_id)
    : state(initState),
      covariance(Eigen::Matrix<double,6,6>::Identity()),
      timestamp(ts),
      id(track_id),
      accelStd(1.0)
{}