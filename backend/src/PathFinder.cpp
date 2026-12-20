#include "PathFinder.h"
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

namespace routing {

PathFinder::PathFinder(const road_network::RoadNetwork& network)
    : network_(network) {}

RoutePath PathFinder::findPath(double startLat, double startLon,
                               double endLat, double endLon,
                               RouteMode mode) const {
    auto startPoint = network_.findNearestPointOnRoad(startLat, startLon);
    auto endPoint = network_.findNearestPointOnRoad(endLat, endLon);

    if (startPoint.roadId < 0 || endPoint.roadId < 0 ||
        !std::isfinite(startPoint.distance) || !std::isfinite(endPoint.distance)) {
        return {};
    }

    const auto* startRoad = network_.getRoad(startPoint.roadId);
    const auto* endRoad = network_.getRoad(endPoint.roadId);
    const auto* startSegment1 = network_.getNode(startPoint.segment1);
    const auto* startSegment2 = network_.getNode(startPoint.segment2);
    const auto* endSegment1 = network_.getNode(endPoint.segment1);
    const auto* endSegment2 = network_.getNode(endPoint.segment2);
    if (!startRoad || !endRoad || !startSegment1 || !startSegment2 ||
        !endSegment1 || !endSegment2) {
        return {};
    }

    const double startSegmentLength =
        startSegment1->location.distanceTo(startSegment2->location);
    const double endSegmentLength =
        endSegment1->location.distanceTo(endSegment2->location);

    struct Connector {
        long long nodeId;
        double distance;
    };

    constexpr double endpointRatioEpsilon = 1e-9;
    std::vector<Connector> startConnectors;
    std::vector<Connector> endConnectors;
    if (!startRoad->oneWay || startPoint.segmentRatio <= endpointRatioEpsilon) {
        startConnectors.push_back({
            startPoint.segment1, startPoint.segmentRatio * startSegmentLength});
    }
    startConnectors.push_back({
        startPoint.segment2, (1.0 - startPoint.segmentRatio) * startSegmentLength});

    endConnectors.push_back({
        endPoint.segment1, endPoint.segmentRatio * endSegmentLength});
    if (!endRoad->oneWay || endPoint.segmentRatio >= 1.0 - endpointRatioEpsilon) {
        endConnectors.push_back({
            endPoint.segment2, (1.0 - endPoint.segmentRatio) * endSegmentLength});
    }

    const bool sameSegment = startPoint.roadId == endPoint.roadId &&
        startPoint.segment1 == endPoint.segment1 &&
        startPoint.segment2 == endPoint.segment2;
    const bool directTravelAllowed = sameSegment &&
        (!startRoad->oneWay || startPoint.segmentRatio <= endPoint.segmentRatio);

    double bestCost = std::numeric_limits<double>::infinity();
    double directDistance = std::numeric_limits<double>::infinity();
    ShortestPathResult bestGraphPath;
    double bestStartConnector = 0.0;
    double bestEndConnector = 0.0;
    bool useDirectSegment = false;

    if (directTravelAllowed) {
        directDistance = startPoint.distance + endPoint.distance +
            std::abs(endPoint.segmentRatio - startPoint.segmentRatio) *
                startSegmentLength;
        bestCost = (mode == RouteMode::FASTEST)
            ? calculateSegmentDuration(directDistance, startRoad->speedLimit)
            : directDistance;
        useDirectSegment = true;
    }

    for (const auto& startConnector : startConnectors) {
        for (const auto& endConnector : endConnectors) {
            auto graphPath = findShortestPath(
                startConnector.nodeId, endConnector.nodeId, mode);
            if (graphPath.nodeIds.empty()) {
                continue;
            }

            const double startConnDist = startPoint.distance + startConnector.distance;
            const double endConnDist = endConnector.distance + endPoint.distance;
            const double startConnCost = (mode == RouteMode::FASTEST)
                ? calculateSegmentDuration(startConnDist, startRoad->speedLimit)
                : startConnDist;
            const double endConnCost = (mode == RouteMode::FASTEST)
                ? calculateSegmentDuration(endConnDist, endRoad->speedLimit)
                : endConnDist;
            const double candidateCost =
                startConnCost + graphPath.totalCost + endConnCost;

            if (candidateCost < bestCost) {
                bestCost = candidateCost;
                bestGraphPath = std::move(graphPath);
                bestStartConnector = startConnDist;
                bestEndConnector = endConnDist;
                useDirectSegment = false;
            }
        }
    }

    if (!std::isfinite(bestCost)) {
        return {};
    }

    auto appendCoordinate = [](std::vector<std::pair<double, double>>& coordinates,
                               double lat, double lon) {
        constexpr double epsilon = 1e-10;
        if (coordinates.empty() ||
            std::abs(coordinates.back().first - lat) > epsilon ||
            std::abs(coordinates.back().second - lon) > epsilon) {
            coordinates.emplace_back(lat, lon);
        }
    };

    if (useDirectSegment) {
        RoutePath result;
        result.success = true;
        result.totalDistance = directDistance;
        result.totalDuration =
            calculateSegmentDuration(directDistance, startRoad->speedLimit);
        result.startRoadName = startRoad->name;
        result.endRoadName = startRoad->name;
        appendCoordinate(result.coordinates, startLat, startLon);
        appendCoordinate(result.coordinates, startPoint.lat, startPoint.lon);
        appendCoordinate(result.coordinates, endPoint.lat, endPoint.lon);
        appendCoordinate(result.coordinates, endLat, endLon);

        RouteStep step;
        step.lat = startLat;
        step.lon = startLon;
        step.distance = result.totalDistance;
        step.duration = result.totalDuration;
        step.roadName = startRoad->name;
        step.roadType = startRoad->type;
        step.instruction = "沿" +
            (startRoad->name.empty() ? std::string("当前道路") : startRoad->name) +
            "行驶并到达目的地";
        result.steps.push_back(std::move(step));
        return result;
    }

    if (bestGraphPath.nodeIds.empty()) {
        return {};
    }

    auto result = constructRoutePath(bestGraphPath.nodeIds, bestGraphPath.roadIds);
    result.startRoadName = startPoint.roadName;
    result.endRoadName = endPoint.roadName;
    result.totalDistance += bestStartConnector + bestEndConnector;
    const double startConnectorDuration =
        calculateSegmentDuration(bestStartConnector, startRoad->speedLimit);
    const double endConnectorDuration =
        calculateSegmentDuration(bestEndConnector, endRoad->speedLimit);
    result.totalDuration += startConnectorDuration + endConnectorDuration;

    std::vector<std::pair<double, double>> coordinates;
    appendCoordinate(coordinates, startLat, startLon);
    appendCoordinate(coordinates, startPoint.lat, startPoint.lon);
    for (const auto& [lat, lon] : result.coordinates) {
        appendCoordinate(coordinates, lat, lon);
    }
    appendCoordinate(coordinates, endPoint.lat, endPoint.lon);
    appendCoordinate(coordinates, endLat, endLon);
    result.coordinates = std::move(coordinates);

    constexpr double connectorEpsilon = 0.01;
    const long long firstGraphRoadId =
        bestGraphPath.roadIds.empty() ? -1 : bestGraphPath.roadIds.front();
    const long long lastGraphRoadId =
        bestGraphPath.roadIds.empty() ? -1 : bestGraphPath.roadIds.back();

    if (bestStartConnector > connectorEpsilon) {
        const bool startIsOnRoad = startPoint.distance <= connectorEpsilon;
        const bool canMergeWithFirstStep = startIsOnRoad &&
            !result.steps.empty() &&
            firstGraphRoadId == startPoint.roadId &&
            result.steps.front().direction == RouteStep::Direction::STRAIGHT;

        if (canMergeWithFirstStep) {
            result.steps.front().lat = startLat;
            result.steps.front().lon = startLon;
            result.steps.front().distance += bestStartConnector;
            result.steps.front().duration += startConnectorDuration;
        } else {
            RouteStep step;
            step.lat = startLat;
            step.lon = startLon;
            step.distance = bestStartConnector;
            step.duration = startConnectorDuration;
            step.roadName = startRoad->name;
            step.roadType = startRoad->type;
            if (startIsOnRoad) {
                step.instruction = "沿" +
                    (startRoad->name.empty() ? std::string("当前道路") : startRoad->name) +
                    "行驶";
            } else {
                step.instruction = "前往" +
                    (startRoad->name.empty() ? std::string("最近道路") : startRoad->name);
            }
            result.steps.insert(result.steps.begin(), std::move(step));
        }
    }

    if (bestEndConnector > connectorEpsilon) {
        const bool endIsOnRoad = endPoint.distance <= connectorEpsilon;
        const bool singleNodeSameRoadOnRoad =
            bestGraphPath.roadIds.empty() &&
            startPoint.distance <= connectorEpsilon &&
            startPoint.roadId == endPoint.roadId;
        const bool canMergeWithLastStep = endIsOnRoad &&
            !result.steps.empty() &&
            (lastGraphRoadId == endPoint.roadId || singleNodeSameRoadOnRoad);

        if (canMergeWithLastStep) {
            result.steps.back().distance += bestEndConnector;
            result.steps.back().duration += endConnectorDuration;
            result.steps.back().instruction += "，到达目的地";
        } else {
            RouteStep step;
            step.lat = endPoint.lat;
            step.lon = endPoint.lon;
            step.distance = bestEndConnector;
            step.duration = endConnectorDuration;
            step.roadName = endRoad->name;
            step.roadType = endRoad->type;
            step.instruction = "到达目的地";
            result.steps.push_back(std::move(step));
        }
    } else if (result.steps.empty()) {
        RouteStep step;
        step.lat = endLat;
        step.lon = endLon;
        step.distance = 0.0;
        step.duration = 0.0;
        step.roadName = endRoad->name;
        step.roadType = endRoad->type;
        step.instruction = "到达目的地";
        result.steps.push_back(std::move(step));
    } else {
        result.steps.back().instruction += "，到达目的地";
    }

    return result;
}

PathFinder::ShortestPathResult PathFinder::findShortestPath(
    long long startId, long long endId, RouteMode mode) const {
    std::priority_queue<SearchNode, std::vector<SearchNode>, std::greater<>> openSet;
    std::unordered_map<long long, double> gScore;
    std::unordered_map<long long, std::pair<long long, long long>> cameFrom;
    std::unordered_set<long long> closedSet;

    const auto* startNode = network_.getNode(startId);
    const auto* goalNode = network_.getNode(endId);

    if (!startNode || !goalNode) {
        return {};
    }

    gScore[startId] = 0.0;
    openSet.push({startId, 0.0, calculateHeuristic(startNode, goalNode, mode)});

    while (!openSet.empty()) {
        const auto current = openSet.top();
        openSet.pop();
        if (!closedSet.insert(current.nodeId).second) {
            continue;
        }

        if (current.nodeId == endId) {
            ShortestPathResult result;
            result.totalCost = current.gScore;

            for (long long nodeId = endId;;) {
                result.nodeIds.push_back(nodeId);
                if (nodeId == startId) {
                    break;
                }
                const auto& [prevNodeId, roadId] = cameFrom.at(nodeId);
                result.roadIds.push_back(roadId);
                nodeId = prevNodeId;
            }
            std::reverse(result.nodeIds.begin(), result.nodeIds.end());
            std::reverse(result.roadIds.begin(), result.roadIds.end());
            return result;
        }

        const auto* node = network_.getNode(current.nodeId);
        if (!node) {
            continue;
        }

        for (const auto& edge : node->edges) {
            if (closedSet.count(edge.targetId)) {
                continue;
            }

            const double edgeCost = (mode == RouteMode::FASTEST)
                ? calculateSegmentDuration(edge.distance, edge.speedLimit)
                : edge.distance;
            const double tentativeGScore = gScore[current.nodeId] + edgeCost;
            const auto existingScore = gScore.find(edge.targetId);
            if (existingScore != gScore.end() && tentativeGScore >= existingScore->second) {
                continue;
            }

            const auto* neighborNode = network_.getNode(edge.targetId);
            if (!neighborNode) {
                continue;
            }

            cameFrom[edge.targetId] = {current.nodeId, edge.roadId};
            gScore[edge.targetId] = tentativeGScore;
            openSet.push({
                edge.targetId,
                tentativeGScore,
                tentativeGScore + calculateHeuristic(neighborNode, goalNode, mode)
            });
        }
    }

    return {};
}

double PathFinder::calculateHeuristic(
    const road_network::RoadNode* node1,
    const road_network::RoadNode* node2,
    RouteMode mode) const {
    const double distance = node1->location.distanceTo(node2->location);
    if (mode == RouteMode::FASTEST) {
        return calculateSegmentDuration(distance, network_.getMaxSpeedLimitKmh());
    }
    return distance;
}

double PathFinder::calculateBearing(
    double lat1, double lon1, double lat2, double lon2) {
    // 将角度转换为弧度
    const double lat1Rad = lat1 * road_network::PI / 180.0;
    const double lon1Rad = lon1 * road_network::PI / 180.0;
    const double lat2Rad = lat2 * road_network::PI / 180.0;
    const double lon2Rad = lon2 * road_network::PI / 180.0;

    // 计算方位角
    const double y = std::sin(lon2Rad - lon1Rad) * std::cos(lat2Rad);
    const double x = std::cos(lat1Rad) * std::sin(lat2Rad) -
                     std::sin(lat1Rad) * std::cos(lat2Rad) * std::cos(lon2Rad - lon1Rad);
    const double bearing = std::atan2(y, x);

    // 转换为度数并归一化到 [0, 360) 范围
    return std::fmod((bearing * 180.0 / road_network::PI + 360.0), 360.0);
}

RouteStep::Direction PathFinder::calculateTurnDirection(
    double prevBearing, double nextBearing) {
    // 归一化转向角到 (-180, 180]
    double angle = nextBearing - prevBearing;
    while (angle <= -180.0) {
        angle += 360.0;
    }
    while (angle > 180.0) {
        angle -= 360.0;
    }

    const double absAngle = std::abs(angle);
    if (absAngle < TURN_THRESHOLD) {
        return RouteStep::Direction::STRAIGHT;
    }
    if (absAngle >= UTURN_THRESHOLD) {
        return RouteStep::Direction::UTURN;
    }

    if (angle < 0.0) {
        if (angle <= -135.0) {
            return RouteStep::Direction::SHARP_LEFT;
        }
        if (angle <= -45.0) {
            return RouteStep::Direction::TURN_LEFT;
        }
        return RouteStep::Direction::SLIGHT_LEFT;
    }

    if (angle >= 135.0) {
        return RouteStep::Direction::SHARP_RIGHT;
    }
    if (angle >= 45.0) {
        return RouteStep::Direction::TURN_RIGHT;
    }
    return RouteStep::Direction::SLIGHT_RIGHT;
}

std::string PathFinder::generateInstruction(
    RouteStep::Direction direction,
    const std::string& roadName,
    const std::string& nextRoadName) {

    std::stringstream instruction;

    // 根据转向方向生成基础指令
    switch (direction) {
        case RouteStep::Direction::STRAIGHT:
            if (!nextRoadName.empty() && nextRoadName != roadName) {
                instruction << "继续直行进入" << nextRoadName;
            } else {
                instruction << "继续直行";
            }
            break;
        case RouteStep::Direction::TURN_LEFT:
            if (!nextRoadName.empty()) {
                instruction << "左转进入" << nextRoadName;
            } else {
                instruction << "左转";
            }
            break;
        case RouteStep::Direction::TURN_RIGHT:
            if (!nextRoadName.empty()) {
                instruction << "右转进入" << nextRoadName;
            } else {
                instruction << "右转";
            }
            break;
        case RouteStep::Direction::SLIGHT_LEFT:
            if (!nextRoadName.empty()) {
                instruction << "偏左行驶进入" << nextRoadName;
            } else {
                instruction << "偏左行驶";
            }
            break;
        case RouteStep::Direction::SLIGHT_RIGHT:
            if (!nextRoadName.empty()) {
                instruction << "偏右行驶进入" << nextRoadName;
            } else {
                instruction << "偏右行驶";
            }
            break;
        case RouteStep::Direction::SHARP_LEFT:
            if (!nextRoadName.empty()) {
                instruction << "急左转进入" << nextRoadName;
            } else {
                instruction << "急左转";
            }
            break;
        case RouteStep::Direction::SHARP_RIGHT:
            if (!nextRoadName.empty()) {
                instruction << "急右转进入" << nextRoadName;
            } else {
                instruction << "急右转";
            }
            break;
        case RouteStep::Direction::UTURN:
            if (!nextRoadName.empty() && nextRoadName != roadName) {
                instruction << "掉头进入" << nextRoadName;
            } else {
                instruction << "掉头";
            }
            break;
    }

    return instruction.str();
}

double PathFinder::calculateSegmentDuration(double distance, double speedLimitKmh) {
    const double safeSpeedKmh = (std::isfinite(speedLimitKmh) && speedLimitKmh > 0.0)
        ? speedLimitKmh
        : road_network::RoadNetwork::calculateSpeedLimit("");
    const double speedMps = safeSpeedKmh / 3.6;
    return distance / speedMps;
}

double PathFinder::calculateSegmentDuration(double distance, const std::string& roadType) {
    return calculateSegmentDuration(
        distance, road_network::RoadNetwork::calculateSpeedLimit(roadType));
}

RoutePath PathFinder::constructRoutePath(
    const std::vector<long long>& pathNodes,
    const std::vector<long long>& pathRoadIds) const {
    RoutePath result;
    result.success = true;
    result.totalDistance = 0.0;
    result.totalDuration = 0.0;

    if (pathNodes.empty()) {
        result.success = false;
        return result;
    }

    // 构建路径坐标序列
    for (const auto& nodeId : pathNodes) {
        const auto* node = network_.getNode(nodeId);
        if (!node) {
            result.success = false;
            return result;
        }
        result.coordinates.emplace_back(node->location.lat, node->location.lon);
    }

    if (pathNodes.size() < 2) {
        return result;
    }

    // 遍历边并按转向/道路变更自动合并连续直行路段
    bool hasPrevBearing = false;
    double prevBearing = 0.0;
    long long prevRoadId = -1;
    std::string prevRoadName;

    for (size_t i = 0; i + 1 < pathNodes.size(); ++i) {
        const auto* fromNode = network_.getNode(pathNodes[i]);
        const auto* toNode = network_.getNode(pathNodes[i + 1]);
        if (!fromNode || !toNode) {
            continue;
        }

        const long long roadId = (i < pathRoadIds.size()) ? pathRoadIds[i] : -1;
        const auto* road = network_.getRoad(roadId);
        const std::string currRoadName = road ? road->name : "";
        const std::string currRoadType = road ? road->type : "";
        const double speedLimit = road
            ? road->speedLimit
            : road_network::RoadNetwork::calculateSpeedLimit("");

        const double edgeDistance = fromNode->location.distanceTo(toNode->location);
        const double edgeDuration = calculateSegmentDuration(edgeDistance, speedLimit);
        result.totalDistance += edgeDistance;
        result.totalDuration += edgeDuration;

        constexpr double minBearingDistance = 1e-3;
        const bool validBearing = edgeDistance >= minBearingDistance;
        const double currBearing = validBearing
            ? calculateBearing(fromNode->location.lat, fromNode->location.lon,
                               toNode->location.lat, toNode->location.lon)
            : prevBearing;

        if (result.steps.empty()) {
            RouteStep step;
            step.lat = fromNode->location.lat;
            step.lon = fromNode->location.lon;
            step.direction = RouteStep::Direction::STRAIGHT;
            step.distance = edgeDistance;
            step.duration = edgeDuration;
            step.roadName = currRoadName;
            step.roadType = currRoadType;
            step.instruction = "沿" +
                (currRoadName.empty() ? std::string("当前道路") : currRoadName) +
                "行驶";
            result.steps.push_back(std::move(step));
        } else {
            const auto turnDir = (hasPrevBearing && validBearing)
                ? calculateTurnDirection(prevBearing, currBearing)
                : RouteStep::Direction::STRAIGHT;

            const bool sameRoadId = (roadId >= 0 && roadId == prevRoadId);
            const bool sameRoadName = (!prevRoadName.empty() && prevRoadName == currRoadName);
            const bool enteredDifferentlyNamedRoad =
                !currRoadName.empty() && currRoadName != prevRoadName;
            const bool isIntersection =
                fromNode->type == road_network::RoadNode::Type::INTERSECTION;

            const bool isGentleCurveOnSameRoad =
                (turnDir == RouteStep::Direction::SLIGHT_LEFT ||
                 turnDir == RouteStep::Direction::SLIGHT_RIGHT) &&
                (sameRoadId || sameRoadName) &&
                !isIntersection;

            const bool shouldMerge =
                (turnDir == RouteStep::Direction::STRAIGHT && !enteredDifferentlyNamedRoad) ||
                isGentleCurveOnSameRoad;

            if (shouldMerge) {
                result.steps.back().distance += edgeDistance;
                result.steps.back().duration += edgeDuration;
                if (result.steps.back().roadName.empty() && !currRoadName.empty()) {
                    result.steps.back().roadName = currRoadName;
                }
            } else {
                RouteStep step;
                step.lat = fromNode->location.lat;
                step.lon = fromNode->location.lon;
                step.direction = turnDir;
                step.distance = edgeDistance;
                step.duration = edgeDuration;
                step.roadName = currRoadName;
                step.roadType = currRoadType;
                step.instruction = generateInstruction(turnDir, prevRoadName, currRoadName);
                result.steps.push_back(std::move(step));
            }
        }

        if (validBearing) {
            prevBearing = currBearing;
            hasPrevBearing = true;
        }
        prevRoadId = roadId;
        prevRoadName = currRoadName;
    }

    return result;
}

} // namespace routing
