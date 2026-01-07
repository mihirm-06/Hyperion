#include "radar.h"
#include <random>

Radar::Radar(double measurementStd) : measurementStd_(measurementStd) {}

std::optional<Eigen::Vector3d> Radar::measure(const Eigen::Vector3d& targetPosition) const
{
    // radar error increases with range
    double range = targetPosition.norm();
    double scaledStd = measurementStd_ * (1 + 0.05 * range);

    static std::default_random_engine generator;
    std::normal_distribution<double> distribution(0.0, scaledStd);

    // real radars sometimes miss scans
    double detectionProb = 0.95;
    std::bernoulli_distribution detect(detectionProb);
    if (!detect(generator)) {
        return std::nullopt; // no measurement this timestep
    }

    Eigen::Vector3d noise(distribution(generator), distribution(generator), distribution(generator));
    Eigen::Vector3d measuredPosition = targetPosition + noise;

    return measuredPosition;
}