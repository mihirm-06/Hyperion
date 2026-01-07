#include <iostream>
#include <fstream>
#include <vector>
#include <random>
#include <optional>
#include "simulation/target.h"
#include "simulation/radar.h"
#include "hyperion/tracker.h"

int main()
{
    // define time parameters
    double dt = 0.1;
    double totalTime = 30.0;

    // randomly generate starting position and velocity
    std::default_random_engine generator;
    std::uniform_real_distribution<double> posDist(-10.0, 10.0); // start x,y,z in [-10,10]
    std::uniform_real_distribution<double> velDist(-2.0, 2.0);   // start vx,vy,vz in [-2,2]

    double x0 = posDist(generator);
    double y0 = posDist(generator);
    double z0 = posDist(generator);
    double vx0 = velDist(generator);
    double vy0 = velDist(generator);
    double vz0 = velDist(generator);

    // create objects and files
    Target target(x0, y0, z0, vx0, vy0, vz0, 2.0);
    Radar radar(0.2);

    // vectors to store simulation data
    std::vector<Eigen::Vector3d> truePositions;
    std::vector<std::optional<Eigen::Vector3d>> measurements;

    // run simulation loop
    std::cout << "Starting simulation..." << std::endl;
    for(double t = 0.0; t <= totalTime; t += dt)
    {
        // update target position and get measurement
        target.updatePosition(dt);
        Eigen::Vector3d truePos = target.getPosition();
        auto measuredPos = radar.measure(truePos);

        truePositions.push_back(truePos);
        measurements.push_back(measuredPos);

        // log values to console
        if(measuredPos)
        {
            std::cout << "t=" << t << " | True: (" << truePos.transpose() << ")" << " | Meas: (" << measuredPos.value().transpose() << ")" << std::endl;
        }
        else
        {
            std::cout << "t=" << t << " | True: (" << truePos.transpose() << ")" << " | Meas: (NaN)" << std::endl;
        }
    }
    std::cout << "Simulation complete." << std::endl;

    // run tracking loop
    Tracker tracker(0.2, 0.9); // measurementStd, adaptAlpha
    std::vector<Eigen::Vector3d> filteredPositions;

    std::cout << "Running tracker..." << std::endl;
    for(size_t i = 0; i < measurements.size(); ++i)
    {
        tracker.predict(dt);
        if(measurements[i])
        {
            tracker.update(*measurements[i]);
        }
        else
        {
            tracker.handleMissedDetection();
        }
        filteredPositions.push_back(tracker.getEstimate().state.head<3>());
    }
    std::cout << "Tracking complete." << std::endl;

    // save everything to CSVs
    std::ofstream truthFile("data/true_positions.csv");
    std::ofstream measurementsFile("data/measurements.csv");
    std::ofstream tracksFile("data/tracks.csv");

    truthFile << "timestamp,x,y,z\n";
    measurementsFile << "timestamp,x,y,z\n";
    tracksFile << "timestamp,x,y,z\n";
    for(size_t i = 0; i < truePositions.size(); ++i)
    {
        double t = i * dt;

        truthFile << t << "," << truePositions[i].x() << "," << truePositions[i].y() << "," << truePositions[i].z() << "\n";
        if(measurements[i])
        {
            measurementsFile << t << "," << measurements[i]->x() << "," << measurements[i]->y() << "," << measurements[i]->z() << "\n";
        }
        else
        {
            measurementsFile << t << ",NaN,NaN,NaN\n";
        }   
        tracksFile << t << "," << filteredPositions[i].x() << "," << filteredPositions[i].y() << "," << filteredPositions[i].z() << "\n";
    }

    truthFile.close();
    measurementsFile.close();
    tracksFile.close();

    std::cout << "Data saved to CSV files." << std::endl;

    return 0;
}