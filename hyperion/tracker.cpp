#include "tracker.h"

Tracker::Tracker(double measurementStd, double adaptAlpha)
    : kf_(measurementStd, adaptAlpha)
    // currentEstimate_ is initialized using the default constructor
{}

void Tracker::predict(double dt)
{
    kf_.predict(currentEstimate_, dt);
}

void Tracker::update(const Eigen::Vector3d& measurement)
{
    kf_.update(currentEstimate_, measurement);
}

void Tracker::handleMissedDetection()
{
    missedDetections_++;
    // increase uncertainty
    const double uncertaintyFactor = 1.2;
    currentEstimate_.covariance *= uncertaintyFactor;
}
const Estimate& Tracker::getEstimate() const
{
    return currentEstimate_;
}