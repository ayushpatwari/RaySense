#include "raysense/clustering.hpp"
#include "raysense/world.hpp"

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace
{
using namespace raysense;
constexpr float tolerance = 3.f;
constexpr std::size_t minPoints = 3;

// Discover the same neighbor graph as the simulation by checking every pair.
// Each edge is undirected, including the edge across the 360-degree seam.
Clusters bruteForce(const Scan& scan, float step)
{
    const auto& points = scan.points;
    std::vector<Cluster> neighbors(points.size());
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        for (std::size_t j = i + 1; j < points.size(); ++j)
        {
            if (areScanNeighbors(points[i], points[j], step, tolerance, scan.rayCount) ||
                areScanNeighbors(points[j], points[i], step, tolerance, scan.rayCount))
            {
                neighbors[i].push_back(j);
                neighbors[j].push_back(i);
            }
        }
    }

    // Flood-fill from each unvisited point. The component doubles as a work queue.
    Clusters clusters;
    std::vector<bool> visited(points.size());
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        if (visited[i])
            continue;

        Cluster component{i};
        visited[i] = true;
        for (std::size_t k = 0; k < component.size(); ++k)
        {
            for (const auto neighbor : neighbors[component[k]])
            {
                if (!visited[neighbor])
                {
                    visited[neighbor] = true;
                    component.push_back(neighbor);
                }
            }
        }
        if (component.size() >= minPoints)
            clusters.push_back(std::move(component));
    }
    return clusters;
}

Clusters adaptive(const Scan& scan, float step)
{
    return clusterScanPoints(scan.points, step, tolerance, scan.rayCount, minPoints);
}

Clusters canonical(Clusters clusters)
{
    for (auto& cluster : clusters)
        std::sort(cluster.begin(), cluster.end());
    std::sort(clusters.begin(), clusters.end());
    return clusters;
}

using Algorithm = Clusters (*)(const Scan&, float);
using Clock = std::chrono::steady_clock;

double sample(Algorithm algorithm, const Scan& scan, float step, std::size_t& checksum)
{
    // Batch short runs so timer resolution has little effect on the result.
    const auto start = Clock::now();
    std::size_t runs = 0;
    double elapsedUs;
    do
    {
        checksum += algorithm(scan, step).size();
        ++runs;
        elapsedUs = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
    } while (elapsedUs < 30000.0);
    return elapsedUs / static_cast<double>(runs);
}

double median(std::vector<double> values)
{
    std::sort(values.begin(), values.end());
    return values[values.size() / 2];
}
}

int main()
{
    const auto world = raysense::makeDefaultWorld();
    std::size_t checksum = 0;
    std::cout << "rays hits clusters adaptive_us brute_us speedup\n";
    for (float degrees : {2.f, 1.f, 0.5f, 0.25f, 0.125f})
    {
        raysense::SensorConfig config;
        config.angularResolutionDegrees = degrees;
        raysense::LidarSensor sensor(config);
        const auto& scan = sensor.capture({100.f, 200.f}, 0.f, world.obstacles);
        const float step = sf::degrees(degrees).asRadians();
        const auto reference = canonical(bruteForce(scan, step));
        if (reference.empty() || canonical(adaptive(scan, step)) != reference)
            throw std::runtime_error("Expected nonempty, matching cluster memberships");

        std::vector<double> orderedTimes, bruteTimes;
        for (int trial = 0; trial < 9; ++trial)
        {
            if (trial % 2 == 0)
                orderedTimes.push_back(sample(adaptive, scan, step, checksum));
            bruteTimes.push_back(sample(bruteForce, scan, step, checksum));
            if (trial % 2 != 0)
                orderedTimes.push_back(sample(adaptive, scan, step, checksum));
        }
        const double ordered = median(orderedTimes);
        const double brute = median(bruteTimes);
        std::cout << scan.rayCount << ' ' << scan.points.size() << ' ' << reference.size()
                  << ' ' << std::fixed << std::setprecision(2) << ordered
                  << ' ' << brute << ' ' << brute / ordered << '\n';
    }
    std::cout << "Timing checksum: " << checksum << '\n';
}
