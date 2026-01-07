#include "target.h"
#include <random>
#include <cmath>

Target::Target(double x0, double y0, double z0, double vx0, double vy0, double vz0, double accelStd)
    : position_(x0, y0, z0), velocity_(vx0, vy0, vz0), accelStd_(accelStd) {}

Eigen::Vector3d Target::getPosition() const 
{
    return position_;
}

void Target::updatePosition(double dt)
{
    static std::default_random_engine gen;
    std::normal_distribution<double> accelDist(0.0, accelStd_);

    Eigen::Vector3d accel(accelDist(gen), accelDist(gen), accelDist(gen));

    // update velocity and bound speed
    velocity_ += accel * dt;
    double speed = velocity_.norm();
    double maxSpeed = 5.0;
    double minSpeed = 0.5;
    if(speed > maxSpeed) velocity_ = velocity_.normalized() * maxSpeed;
    if(speed < minSpeed) velocity_ = velocity_.normalized() * minSpeed;
    // update position
    position_ += velocity_ * dt;
}