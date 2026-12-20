#ifndef PATH_FINDER_H
#define PATH_FINDER_H

#include "OsmParser.h"
#include <vector>
#include <memory>
#include <string>

namespace routing {

// 路径规划策略
enum class RouteMode {
    FASTEST,  // 最快路线（按道路限速最小化预估通行时间）
    SHORTEST  // 最短距离（按物理距离最小化总里程）
};

// 路径导航中的转向指示
struct RouteStep {
    enum class Direction {
        STRAIGHT,      // 直行
        TURN_LEFT,     // 左转
        TURN_RIGHT,    // 右转
        SLIGHT_LEFT,   // 偏左
        SLIGHT_RIGHT,  // 偏右
        SHARP_LEFT,    // 急左转
        SHARP_RIGHT,   // 急右转
        UTURN         // 掉头
    };

    double lat = 0.0, lon = 0.0; // 转向点的坐标
    Direction direction = Direction::STRAIGHT; // 转向方向
    std::string instruction;   // 转向提示（如："在XX路口左转"）
    double distance = 0.0;     // 当前路段距离（米）
    std::string roadName;      // 当前道路名称
    std::string roadType;      // 当前道路类型
    double duration = 0.0;     // 预计时间（秒）
};

// 完整路径信息，设计用于前端显示和导航
struct RoutePath {
    std::vector<std::pair<double, double>> coordinates; // 路径点坐标序列
    std::vector<RouteStep> steps;                       // 导航步骤
    double totalDistance = 0.0; // 总距离（米）
    double totalDuration = 0.0; // 总时间（秒）
    bool success = false;       // 是否找到有效路径
    std::string startRoadName;  // 起始道路名称
    std::string endRoadName;    // 终点道路名称
};

// PathFinder类：负责路径查找和路径信息生成
class PathFinder {
public:
    explicit PathFinder(const road_network::RoadNetwork& network);

    // 核心接口：根据经纬度和策略查找路径
    [[nodiscard]] RoutePath findPath(double startLat, double startLon,
                                     double endLat, double endLon,
                                     RouteMode mode = RouteMode::FASTEST) const;

    // 计算转向角度、方向与路段耗时（公开静态方法便于直接单元测试）
    [[nodiscard]] static double calculateBearing(double lat1, double lon1, double lat2, double lon2);
    [[nodiscard]] static RouteStep::Direction calculateTurnDirection(double prevBearing, double nextBearing);
    [[nodiscard]] static double calculateSegmentDuration(double distance, double speedLimitKmh);
    [[nodiscard]] static double calculateSegmentDuration(double distance, const std::string& roadType);

private:
    // A*搜索节点数据结构
    struct SearchNode {
        long long nodeId;      // 节点ID
        double gScore;         // 从起点到当前节点的实际代价（时间或距离）
        double fScore;         // gScore + 预估代价

        // 用于优先队列的比较操作
        bool operator>(const SearchNode& other) const {
            return fScore > other.fScore;
        }
    };

    struct ShortestPathResult {
        std::vector<long long> nodeIds;
        std::vector<long long> roadIds;
        double totalCost = 0.0;
    };

    // 路径查找方法
    [[nodiscard]] ShortestPathResult findShortestPath(
        long long startId, long long endId, RouteMode mode) const;

    // 计算启发式代价（保证可采纳性）
    [[nodiscard]] double calculateHeuristic(
        const road_network::RoadNode* node1,
        const road_network::RoadNode* node2,
        RouteMode mode) const;

    // 构建并合并导航步骤
    [[nodiscard]] RoutePath constructRoutePath(
        const std::vector<long long>& pathNodes,
        const std::vector<long long>& pathRoadIds) const;

    // 生成导航指示
    [[nodiscard]] static std::string generateInstruction(RouteStep::Direction direction,
                                                         const std::string& roadName,
                                                         const std::string& nextRoadName);

    // 成员变量
    const road_network::RoadNetwork& network_;      // 路网数据的引用
    static constexpr double TURN_THRESHOLD = 20.0;  // 转向角度阈值（度）
    static constexpr double UTURN_THRESHOLD = 160.0; // 掉头角度阈值（度）
};

} // namespace routing

#endif // PATH_FINDER_H
