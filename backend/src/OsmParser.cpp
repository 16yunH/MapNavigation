#include "OsmParser.h"
#include <cmath>
#include <algorithm>

namespace road_network {

// GeoPoint方法实现
double GeoPoint::distanceTo(const GeoPoint& other) const {
    // 使用 Haversine 公式计算两点间的球面距离
    double lat1Rad = lat * PI / 180.0;
    double lon1Rad = lon * PI / 180.0;
    double lat2Rad = other.lat * PI / 180.0;
    double lon2Rad = other.lon * PI / 180.0;

    double dLat = lat2Rad - lat1Rad;
    double dLon = lon2Rad - lon1Rad;

    double a = std::sin(dLat / 2) * std::sin(dLat / 2) +
               std::cos(lat1Rad) * std::cos(lat2Rad) *
               std::sin(dLon / 2) * std::sin(dLon / 2);
    double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1 - a));

    return EARTH_RADIUS * c;
}

// RoadNode实现
RoadNode::RoadNode(long long id, double lat, double lon)
    : id(id), location{lat, lon}, type(Type::NORMAL) {}

void RoadNode::addEdge(long long targetId, long long roadId,
                       double distance, double speedLimit, int priority) {
    // 同一道路上避免重复添加，不同平行道路允许并存以便寻路器选择更优边
    auto it = std::find_if(edges.begin(), edges.end(),
        [targetId, roadId](const RoadEdge& edge) {
            return edge.targetId == targetId && edge.roadId == roadId;
        });

    if (it == edges.end()) {
        edges.push_back({targetId, roadId, distance, speedLimit, priority});
    }
}

// RoadSegment实现
RoadSegment::RoadSegment(long long id)
    : id(id), oneWay(false), speedLimit(40.0), priority(0) {}

double RoadSegment::calculateLength(const std::unordered_map<long long, RoadNode>& nodes) const {
    double totalLength = 0.0;
    // 遍历所有相邻的节点对，计算总长度
    for (size_t i = 0; i + 1 < nodeIds.size(); ++i) {
        const auto node1 = nodes.find(nodeIds[i]);
        const auto node2 = nodes.find(nodeIds[i + 1]);
        if (node1 != nodes.end() && node2 != nodes.end()) {
            totalLength += node1->second.location.distanceTo(node2->second.location);
        }
    }
    return totalLength;
}

bool RoadNetwork::loadFromOsm(const std::string& filename) {
    // 重置状态，确保重复调用 loadFromOsm 时不会残留旧路网数据
    nodes_.clear();
    roads_.clear();
    roadNodes_.clear();
    maxSpeedLimitKmh_ = 0.0;

    tinyxml2::XMLDocument doc;
    // 尝试加载OSM文件
    if (doc.LoadFile(filename.c_str()) != tinyxml2::XML_SUCCESS) {
        maxSpeedLimitKmh_ = 120.0;
        return false;
    }

    tinyxml2::XMLElement* root = doc.RootElement();
    if (!root) {
        maxSpeedLimitKmh_ = 120.0;
        return false;
    }

    // 第一次遍历：解析所有道路，收集需要的节点ID
    for (tinyxml2::XMLElement* element = root->FirstChildElement();
         element != nullptr;
         element = element->NextSiblingElement()) {

        if (std::string(element->Name()) == "way") {
            parseRoadWay(element);
        }
    }

    // 第二次遍历：只解析道路相关的节点
    for (tinyxml2::XMLElement* element = root->FirstChildElement();
         element != nullptr;
         element = element->NextSiblingElement()) {

        if (std::string(element->Name()) == "node") {
            parseNode(element, roadNodes_);
        }
    }

    if (maxSpeedLimitKmh_ <= 0.0) {
        maxSpeedLimitKmh_ = 120.0;
    }

    // 构建路网结构
    createRoadConnections();
    processIntersections();

    return true;
}

void RoadNetwork::parseRoadWay(tinyxml2::XMLElement* wayElement) {
    // 创建新的道路段落
    long long id = wayElement->Int64Attribute("id");
    RoadSegment segment(id);
    
    // 解析标签
    parseTags(wayElement, segment.tags);
    
    // 检查是否为道路
    if (!isRoadWay(segment.tags)) {
        return;
    }

    // 设置道路属性
    auto it = segment.tags.find("highway");
    if (it != segment.tags.end()) {
        segment.type = it->second;
        segment.speedLimit = parseMaxSpeed(segment.tags, segment.type);
        segment.priority = calculateRoadPriority(segment.type);
    }

    // 设置道路名称
    it = segment.tags.find("name");
    segment.name = (it != segment.tags.end()) ? it->second : "";

    // 检查是否为单向道路。OSM 的 -1 表示与节点顺序相反，先反转节点序列，
    // 后续图构建即可统一按正向处理。
    it = segment.tags.find("oneway");
    const bool reverseOneWay = it != segment.tags.end() && it->second == "-1";
    segment.oneWay = it != segment.tags.end() &&
        (it->second == "yes" || it->second == "1" || reverseOneWay);

    // 获取车道数
    it = segment.tags.find("lanes");
    segment.lanes = (it != segment.tags.end()) ? it->second : "1";

    // 获取路面类型
    it = segment.tags.find("surface");
    segment.surface = (it != segment.tags.end()) ? it->second : "unknown";

    // 收集构成道路的节点ID
    for (tinyxml2::XMLElement* ndElement = wayElement->FirstChildElement("nd");
         ndElement != nullptr;
         ndElement = ndElement->NextSiblingElement("nd")) {
        
        long long nodeId = ndElement->Int64Attribute("ref");
        segment.nodeIds.push_back(nodeId);
        roadNodes_.insert(nodeId);  // 记录这是道路节点
    }

    if (reverseOneWay) {
        std::reverse(segment.nodeIds.begin(), segment.nodeIds.end());
    }

    // 只保存有效的道路（至少有两个节点）
    if (segment.nodeIds.size() >= 2) {
        maxSpeedLimitKmh_ = std::max(maxSpeedLimitKmh_, segment.speedLimit);
        roads_[id] = std::move(segment);
    }
}

void RoadNetwork::parseNode(const tinyxml2::XMLElement* nodeElement,
                          const std::unordered_set<long long>& requiredNodes) {
    long long id = nodeElement->Int64Attribute("id");
    // 只处理道路上的节点
    if (requiredNodes.count(id)) {
        double lat = nodeElement->DoubleAttribute("lat");
        double lon = nodeElement->DoubleAttribute("lon");
        nodes_.emplace(id, RoadNode(id, lat, lon));
    }
}

void RoadNetwork::parseTags(tinyxml2::XMLElement* element,
                          std::unordered_map<std::string, std::string>& tags) {
    for (tinyxml2::XMLElement* tagElement = element->FirstChildElement("tag");
         tagElement != nullptr;
         tagElement = tagElement->NextSiblingElement("tag")) {
        
        const char* key = tagElement->Attribute("k");
        const char* value = tagElement->Attribute("v");
        if (key && value) {
            tags[key] = value;
        }
    }
}

ProjectedPoint RoadNetwork::findNearestPointOnRoad(double lat, double lon) const {
    ProjectedPoint nearestPoint;

    // 全量扫描每个道路段。旧实现实际上也会在第一次循环扫描全部道路，
    // 却先依赖只包含端点/路口的 KD 树，导致环路等图形完全无法投影。
    for (const auto& [roadId, road] : roads_) {
        for (size_t i = 0; i + 1 < road.nodeIds.size(); ++i) {
            const auto node1 = nodes_.find(road.nodeIds[i]);
            const auto node2 = nodes_.find(road.nodeIds[i + 1]);
            if (node1 == nodes_.end() || node2 == nodes_.end()) {
                continue;
            }

            ProjectedPoint projected = projectPointToSegment(
                lat, lon, node1->second, node2->second, roadId, road.name);
            if (projected.distance < nearestPoint.distance) {
                nearestPoint = std::move(projected);
            }
        }
    }

    return nearestPoint;
}

ProjectedPoint RoadNetwork::projectPointToSegment(
    double lat, double lon,
    const RoadNode& node1, const RoadNode& node2,
    long long roadId, const std::string& roadName) {

    ProjectedPoint result;
    result.roadId = roadId;
    result.roadName = roadName;
    result.segment1 = node1.id;
    result.segment2 = node2.id;

    // 使用局部等距圆柱投影（按 cos(lat) 校正经度比例），确保高纬度下垂足准确
    const double cosLat = std::cos(lat * PI / 180.0);
    const double x = lon * cosLat;
    const double y = lat;
    const double x1 = node1.location.lon * cosLat;
    const double y1 = node1.location.lat;
    const double x2 = node2.location.lon * cosLat;
    const double y2 = node2.location.lat;

    // 计算向量
    const double dx = x2 - x1;
    const double dy = y2 - y1;
    const double length_sq = dx * dx + dy * dy;

    if (length_sq == 0.0) {
        // 如果线段长度为0，返回原始端点坐标（未缩放）
        result.lat = node1.location.lat;
        result.lon = node1.location.lon;
        result.segmentRatio = 0.0;
        result.distance = GeoPoint{lat, lon}.distanceTo(node1.location);
        return result;
    }

    // 计算投影点在线段上的比例
    double t = ((x - x1) * dx + (y - y1) * dy) / length_sq;

    // 将t限制在[0,1]范围内，确保点在线段上
    t = std::max(0.0, std::min(1.0, t));
    result.segmentRatio = t;

    // 在原始经纬度上按比例插值得到投影点坐标
    result.lon = node1.location.lon + t * (node2.location.lon - node1.location.lon);
    result.lat = node1.location.lat + t * (node2.location.lat - node1.location.lat);

    // 计算实际的地理距离
    result.distance = GeoPoint{lat, lon}.distanceTo(GeoPoint{result.lat, result.lon});

    return result;
}

bool RoadNetwork::isRoadWay(const std::unordered_map<std::string, std::string>& tags) {
    auto it = tags.find("highway");
    if (it == tags.end()) {
        return false;
    }

    // 定义有效的道路类型
    static const std::unordered_set<std::string> validTypes = {
        "motorway", "trunk", "primary", "secondary", "tertiary",
        "residential", "service", "unclassified", "road",
        "motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link"
    };

    return validTypes.count(it->second) > 0;
}

    // RoadNetwork.cpp (续)

void RoadNetwork::createRoadConnections() {
    // 遍历所有道路，建立节点之间的有向边连接关系
    for (const auto& [roadId, road] : roads_) {
        const auto& nodeIds = road.nodeIds;

        // 遍历道路上的相邻节点对
        for (size_t i = 0; i + 1 < nodeIds.size(); ++i) {
            long long fromId = nodeIds[i];
            long long toId = nodeIds[i + 1];

            // 确保节点存在
            auto fromIt = nodes_.find(fromId);
            auto toIt = nodes_.find(toId);
            if (fromIt != nodes_.end() && toIt != nodes_.end()) {
                RoadNode& fromNode = fromIt->second;
                RoadNode& toNode = toIt->second;

                // 计算节点间距离
                double distance = fromNode.location.distanceTo(toNode.location);

                // 建立有向连接（对于非单向道路同时建立反向连接）
                fromNode.addEdge(toId, roadId, distance, road.speedLimit, road.priority);
                if (!road.oneWay) {
                    toNode.addEdge(fromId, roadId, distance, road.speedLimit, road.priority);
                }
            }
        }
    }
}

void RoadNetwork::processIntersections() {
    // 统计无向去重邻接度数，确保单行道交汇路口也能被准确识别
    std::unordered_map<long long, std::unordered_set<long long>> adjacentNodes;
    for (const auto& [nodeId, node] : nodes_) {
        for (const auto& edge : node.edges) {
            adjacentNodes[nodeId].insert(edge.targetId);
            adjacentNodes[edge.targetId].insert(nodeId);
        }
    }

    for (auto& [nodeId, node] : nodes_) {
        const auto it = adjacentNodes.find(nodeId);
        const size_t degree = (it != adjacentNodes.end()) ? it->second.size() : 0;
        if (degree > 2) {
            // 超过两个相邻节点的为交叉路口
            node.type = RoadNode::Type::INTERSECTION;
        } else if (degree == 1) {
            // 只有一个相邻节点的是道路端点
            node.type = RoadNode::Type::ENDPOINT;
        } else {
            // 其他为普通道路节点
            node.type = RoadNode::Type::NORMAL;
        }
    }
}

double RoadNetwork::parseMaxSpeed(const std::unordered_map<std::string, std::string>& tags,
                                  const std::string& highwayType) {
    auto it = tags.find("maxspeed");
    if (it != tags.end() && !it->second.empty()) {
        try {
            size_t parsedChars = 0;
            double parsedSpeed = std::stod(it->second, &parsedChars);
            if (parsedChars > 0 && std::isfinite(parsedSpeed)) {
                if (it->second.find("mph") != std::string::npos) {
                    parsedSpeed *= 1.60934;
                }
                if (parsedSpeed >= 5.0 && parsedSpeed <= 130.0) {
                    return parsedSpeed;
                }
            }
        } catch (...) {
            // 忽略非数值的 maxspeed（如 "signals"、"walk"）并回退到道路类型默认限速
        }
    }
    return calculateSpeedLimit(highwayType);
}

double RoadNetwork::calculateSpeedLimit(const std::string& highwayType) {
    // 根据道路类型返回默认速度限制（km/h），全系统唯一数据源
    static const std::unordered_map<std::string, double> speedLimits = {
        {"motorway", 120.0},
        {"trunk", 100.0},
        {"primary", 80.0},
        {"secondary", 60.0},
        {"tertiary", 50.0},
        {"unclassified", 40.0},
        {"road", 40.0},
        {"residential", 30.0},
        {"service", 20.0},
        {"motorway_link", 60.0},
        {"trunk_link", 50.0},
        {"primary_link", 40.0},
        {"secondary_link", 30.0},
        {"tertiary_link", 30.0}
    };

    auto it = speedLimits.find(highwayType);
    return it != speedLimits.end() ? it->second : 40.0;
}

int RoadNetwork::calculateRoadPriority(const std::string& highwayType) {
    // 根据道路类型返回优先级（值越大优先级越高）
    static const std::unordered_map<std::string, int> priorities = {
        {"motorway", 10},
        {"trunk", 9},
        {"primary", 8},
        {"secondary", 7},
        {"tertiary", 6},
        {"residential", 4},
        {"service", 2},
        {"motorway_link", 5},
        {"trunk_link", 5},
        {"primary_link", 4},
        {"secondary_link", 4},
        {"tertiary_link", 3}
    };

    auto it = priorities.find(highwayType);
    return it != priorities.end() ? it->second : 1;  // 默认最低优先级
}

// 访问器方法实现
const RoadNode* RoadNetwork::getNode(long long id) const {
    auto it = nodes_.find(id);
    return it != nodes_.end() ? &it->second : nullptr;
}

const RoadSegment* RoadNetwork::getRoad(long long id) const {
    auto it = roads_.find(id);
    return it != roads_.end() ? &it->second : nullptr;
}

const std::unordered_map<long long, RoadNode>& RoadNetwork::getAllNodes() const {
    return nodes_;
}

const std::unordered_map<long long, RoadSegment>& RoadNetwork::getAllRoads() const {
    return roads_;
}

double RoadNetwork::getMaxSpeedLimitKmh() const {
    return maxSpeedLimitKmh_;
}

} // namespace road_network
