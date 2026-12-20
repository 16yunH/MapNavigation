#include "PathFinder.h"

#include <cmath>
#include <iostream>
#include <string>

namespace {

int failures = 0;

void expect(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        ++failures;
    }
}

void expectNear(double actual, double expected, double tolerance,
                const std::string& message) {
    expect(std::abs(actual - expected) <= tolerance,
           message + " (actual=" + std::to_string(actual) +
               ", expected=" + std::to_string(expected) + ")");
}

double sumStepDistances(const routing::RoutePath& route) {
    double total = 0.0;
    for (const auto& step : route.steps) {
        total += step.distance;
    }
    return total;
}

double sumStepDurations(const routing::RoutePath& route) {
    double total = 0.0;
    for (const auto& step : route.steps) {
        total += step.duration;
    }
    return total;
}

} // namespace

int main(int argc, char* argv[]) {
    if (argc < 2 || argc > 3) {
        std::cerr << "Usage: MapNavigationTests <one_way.osm> [routing_cases.osm]\n";
        return 2;
    }

    // 1. 单行道回归测试 + 连续直行步骤合并测试
    road_network::RoadNetwork network;
    expect(network.loadFromOsm(argv[1]), "one-way fixture road network loads");
    if (failures != 0) {
        return 1;
    }

    routing::PathFinder pathFinder(network);

    const auto forward = pathFinder.findPath(0.0, 0.0, 0.0, 0.002);
    expect(forward.success, "forward travel on a one-way road succeeds");
    expectNear(forward.totalDistance, 222.39, 1.0,
               "forward route includes the complete road distance");
    expect(forward.steps.size() == 1,
           "consecutive straight edges on the same road are merged into one step");
    expectNear(sumStepDistances(forward), forward.totalDistance, 1e-6,
               "sum of merged step distances matches totalDistance");
    expectNear(sumStepDurations(forward), forward.totalDuration, 1e-6,
               "sum of merged step durations matches totalDuration");

    const auto reverse = pathFinder.findPath(0.0, 0.002, 0.0, 0.0);
    expect(!reverse.success, "reverse travel on a one-way road is rejected");

    const auto sameSegment = pathFinder.findPath(0.0001, 0.00025, 0.0001, 0.00075);
    expect(sameSegment.success, "same-segment forward travel succeeds");
    expectNear(sameSegment.totalDistance, 77.84, 1.0,
               "same-segment route includes both off-road connectors");
    expect(!sameSegment.coordinates.empty(), "same-segment route has coordinates");
    if (!sameSegment.coordinates.empty()) {
        expectNear(sameSegment.coordinates.front().first, 0.0001, 1e-9,
                   "route begins at the requested start coordinate");
        expectNear(sameSegment.coordinates.back().second, 0.00075, 1e-9,
                   "route ends at the requested destination coordinate");
    }

    const auto sameSegmentReverse =
        pathFinder.findPath(0.0, 0.00075, 0.0, 0.00025);
    expect(!sameSegmentReverse.success,
           "same-segment reverse travel on a one-way road is rejected");

    // 2. 转向判定全分支测试（含 UTURN 与跨越 0/360° 边界）
    using Direction = routing::RouteStep::Direction;
    expect(routing::PathFinder::calculateTurnDirection(350.0, 5.0) == Direction::STRAIGHT,
           "small clockwise bearing wrap is STRAIGHT");
    expect(routing::PathFinder::calculateTurnDirection(5.0, 350.0) == Direction::STRAIGHT,
           "small counter-clockwise bearing wrap is STRAIGHT");
    expect(routing::PathFinder::calculateTurnDirection(0.0, 25.0) == Direction::SLIGHT_RIGHT,
           "+25 deg is SLIGHT_RIGHT");
    expect(routing::PathFinder::calculateTurnDirection(0.0, 90.0) == Direction::TURN_RIGHT,
           "+90 deg is TURN_RIGHT");
    expect(routing::PathFinder::calculateTurnDirection(0.0, 145.0) == Direction::SHARP_RIGHT,
           "+145 deg is SHARP_RIGHT");
    expect(routing::PathFinder::calculateTurnDirection(0.0, 335.0) == Direction::SLIGHT_LEFT,
           "-25 deg is SLIGHT_LEFT");
    expect(routing::PathFinder::calculateTurnDirection(0.0, 270.0) == Direction::TURN_LEFT,
           "-90 deg is TURN_LEFT");
    expect(routing::PathFinder::calculateTurnDirection(0.0, 215.0) == Direction::SHARP_LEFT,
           "-145 deg is SHARP_LEFT");
    expect(routing::PathFinder::calculateTurnDirection(10.0, 190.0) == Direction::UTURN,
           "180 deg reversal is UTURN");
    expect(routing::PathFinder::calculateTurnDirection(0.0, 165.0) == Direction::UTURN,
           "+165 deg reversal is UTURN");
    expect(routing::PathFinder::calculateTurnDirection(0.0, 195.0) == Direction::UTURN,
           "-165 deg reversal is UTURN");

    // 3. 扩展场景测试（重复加载重置、最快/最短策略、步骤合并、单节点接驳、高纬余弦投影）
    if (argc == 3) {
        expect(network.loadFromOsm(argv[2]), "reloading routing_cases fixture succeeds");
        expect(network.getRoad(100) == nullptr && network.getNode(1) == nullptr,
               "reloading OSM clears stale roads and nodes from previous load");

        routing::PathFinder casesFinder(network);

        // 3a. 最快路线 vs 最短距离 + 转向合并
        const auto fastest = casesFinder.findPath(
            0.0, 0.0, 0.004, 0.006, routing::RouteMode::FASTEST);
        const auto shortest = casesFinder.findPath(
            0.0, 0.0, 0.004, 0.006, routing::RouteMode::SHORTEST);

        expect(fastest.success, "fastest route succeeds");
        expect(shortest.success, "shortest route succeeds");
        expect(fastest.totalDuration < shortest.totalDuration,
               "fastest mode achieves shorter duration than shortest mode");
        expect(shortest.totalDistance < fastest.totalDistance,
               "shortest mode achieves shorter physical distance than fastest mode");
        expect(fastest.steps.size() == 2,
               "fastest route merges 5 edges into 2 steps (straight + left turn)");
        if (fastest.steps.size() == 2) {
            expect(fastest.steps[0].roadName == "主干道",
                   "fastest route starts on primary road");
            expect(fastest.steps[1].direction == Direction::TURN_LEFT,
                   "fastest route turns left onto secondary road");
            expect(fastest.steps[1].roadName == "北支路",
                   "fastest route enters secondary road");
            expect(fastest.steps[1].instruction.find("左转进入北支路") != std::string::npos,
                   "fastest route turn instruction names target road");
        }
        expect(shortest.steps.size() == 1,
               "shortest route merges straight alley edges into 1 step");
        if (!shortest.steps.empty()) {
            expect(shortest.steps[0].roadName == "捷径小巷",
                   "shortest route takes shorter service alley");
        }
        expectNear(sumStepDistances(fastest), fastest.totalDistance, 1e-6,
                   "fastest route step distances sum to totalDistance");
        expectNear(sumStepDurations(fastest), fastest.totalDuration, 1e-6,
                   "fastest route step durations sum to totalDuration");

        // 3b. 单节点图路径 + 起终点离路接驳：前一步指令不被覆盖
        const auto singleNodeConnector = casesFinder.findPath(
            1.0002, 0.0007, 1.0002, 0.0013, routing::RouteMode::FASTEST);
        expect(singleNodeConnector.success, "single-node graph path with connectors succeeds");
        expect(singleNodeConnector.steps.size() == 2,
               "single-node graph path with both off-road connectors yields 2 steps");
        if (singleNodeConnector.steps.size() == 2) {
            expect(singleNodeConnector.steps[0].instruction == "前往短接路",
                   "start connector instruction is preserved (not overwritten to straight)");
            expect(singleNodeConnector.steps[1].instruction == "到达目的地",
                   "end connector instruction indicates arrival");
        }
        expectNear(sumStepDistances(singleNodeConnector),
                   singleNodeConnector.totalDistance, 1e-6,
                   "single-node connector step distances sum to totalDistance");

        // 3c. 高纬 cos(lat) 空间投影校正
        const auto projected = network.findNearestPointOnRoad(60.010, 0.000);
        expect(projected.roadId == 204, "high-latitude query projects onto road 204");
        expectNear(projected.segmentRatio, 0.5, 0.02,
                   "cos(lat) scaled projection hits true perpendicular midpoint (~0.5, not ~0.2)");
        expectNear(projected.lat, 60.005, 0.0005,
                   "projected latitude matches true perpendicular foot");
        expectNear(projected.lon, 0.010, 0.0005,
                   "projected longitude matches true perpendicular foot");
    }

    if (failures == 0) {
        std::cout << "All PathFinder regression tests passed\n";
    }
    return failures == 0 ? 0 : 1;
}
