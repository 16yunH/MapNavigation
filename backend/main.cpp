#include <iostream>
#include <cstdint>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include "src/OsmParser.h"
#include "src/PathFinder.h"
#include "crow.h"

using namespace std;
using namespace crow;
using namespace road_network;  // 使用新的命名空间
using namespace routing;      // 使用新的路径查找命名空间

// 用于构建JSON响应的辅助函数
json::wvalue buildRouteResponse(const RoutePath& route, RouteMode mode) {
    json::wvalue result;

    // 设置基本信息
    result["success"] = route.success;
    result["mode"] = (mode == RouteMode::FASTEST) ? "fastest" : "shortest";
    result["totalDistance"] = route.totalDistance;
    result["totalDuration"] = route.totalDuration;

    // 构建路径坐标数组
    vector<json::wvalue> coordinates;
    for (const auto& coord : route.coordinates) {
        coordinates.push_back({
            {"lat", coord.first},
            {"lng", coord.second}  // 注意：Leaflet使用lng而不是lon
        });
    }
    result["coordinates"] = std::move(coordinates);

    // 构建导航步骤数组
    vector<json::wvalue> steps;
    for (const auto& step : route.steps) {
        steps.push_back({
            {"lat", step.lat},
            {"lng", step.lon},
            {"instruction", step.instruction},
            {"distance", step.distance},
            {"duration", step.duration},
            {"roadName", step.roadName},
            {"roadType", step.roadType}
        });
    }
    result["steps"] = std::move(steps);

    return result;
}

namespace {

std::filesystem::path resolveOsmPath(int argc, char* argv[]) {
    if (argc > 1) {
        return argv[1];
    }
    if (const char* configuredPath = std::getenv("MAP_NAVIGATION_OSM_PATH")) {
        return configuredPath;
    }

    const std::filesystem::path fromRepositoryRoot = "backend/data/mapofyt.osm";
    if (std::filesystem::exists(fromRepositoryRoot)) {
        return fromRepositoryRoot;
    }
    return "data/mapofyt.osm";
}

bool readCoordinate(const json::rvalue& data, const char* key,
                    double minimum, double maximum, double& result) {
    if (!data.has(key) || data[key].t() != json::type::Number) {
        return false;
    }
    result = data[key].d();
    return std::isfinite(result) && result >= minimum && result <= maximum;
}

bool readRouteMode(const json::rvalue& data, RouteMode& mode) {
    if (!data.has("mode")) {
        mode = RouteMode::FASTEST;
        return true;
    }
    if (data["mode"].t() != json::type::String) {
        return false;
    }
    const std::string modeValue = data["mode"].s();
    if (modeValue == "fastest") {
        mode = RouteMode::FASTEST;
        return true;
    }
    if (modeValue == "shortest") {
        mode = RouteMode::SHORTEST;
        return true;
    }
    return false;
}

std::string buildRoadsJson(const RoadNetwork& network) {
    json::wvalue result;
    vector<json::wvalue> roads;
    roads.reserve(network.getAllRoads().size());

    for (const auto& [roadId, road] : network.getAllRoads()) {
        vector<json::wvalue> coordinates;
        coordinates.reserve(road.nodeIds.size());
        for (const auto& nodeId : road.nodeIds) {
            if (const auto* node = network.getNode(nodeId)) {
                coordinates.push_back({
                    {"lat", node->location.lat},
                    {"lng", node->location.lon}
                });
            }
        }

        roads.push_back({
            {"id", static_cast<std::int64_t>(roadId)},
            {"name", road.name},
            {"type", road.type},
            {"coordinates", std::move(coordinates)}
        });
    }

    result["roads"] = std::move(roads);
    return result.dump();
}

struct CorsMiddleware {
    struct context {};

    std::string configuredOrigin;

    void before_handle(request& /*req*/, response& /*res*/, context& /*ctx*/) {}

    void after_handle(request& req, response& res, context& /*ctx*/) {
        std::string allowOrigin = configuredOrigin;
        if (allowOrigin.empty()) {
            const std::string requestOrigin = req.get_header_value("Origin");
            if (requestOrigin == "http://127.0.0.1:8080" ||
                requestOrigin == "http://localhost:8080") {
                allowOrigin = requestOrigin;
            } else {
                allowOrigin = "http://localhost:8080";
            }
        }
        res.set_header("Access-Control-Allow-Origin", allowOrigin);
        res.set_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
        res.set_header("Access-Control-Allow-Headers", "Content-Type");
        res.set_header("Vary", "Origin");
    }
};

uint16_t resolvePort() {
    if (const char* configuredPort = std::getenv("MAP_NAVIGATION_PORT")) {
        try {
            const int parsed = std::stoi(configuredPort);
            if (parsed > 0 && parsed <= 65535) {
                return static_cast<uint16_t>(parsed);
            }
        } catch (...) {
        }
    }
    return 8081;
}

} // namespace

int main(int argc, char* argv[]) {
    cout << "Starting navigation server..." << endl;

    // 步骤1：初始化路网数据
    RoadNetwork network;
    const auto osmPath = resolveOsmPath(argc, argv);
    if (!network.loadFromOsm(osmPath.string())) {
        cerr << "Failed to load OSM file: " << osmPath << endl;
        return 1;
    }
    cout << "Road network loaded successfully." << endl;

    // 步骤2：初始化路径查找器并预序列化道路网络缓存
    PathFinder pathFinder(network);
    const std::string cachedRoadsJson = buildRoadsJson(network);

    // 步骤3：设置Crow服务器与全局CORS中间件（Crow会在路由前自动处理OPTIONS预检，
    // 必须通过中间件在after_handle阶段写入CORS响应头，否则浏览器预检会被拦截）
    App<CorsMiddleware> app;

    if (const char* envOrigin = std::getenv("MAP_NAVIGATION_ALLOWED_ORIGIN")) {
        app.get_middleware<CorsMiddleware>().configuredOrigin = envOrigin;
    }

    // 获取道路网络信息的端点
    CROW_ROUTE(app, "/network_info")
    .methods(HTTPMethod::GET)
    ([&network](const request& /*req*/) -> response {
        json::wvalue result;
        result["nodeCount"] = network.getAllNodes().size();
        result["roadCount"] = network.getAllRoads().size();
        return response(result);
    });

    // 查找路径的端点
    CROW_ROUTE(app, "/find_path")
    .methods(HTTPMethod::POST)
    ([&pathFinder](const request& req) -> response {
        try {
            if (req.body.size() > 4096) {
                return response(413, "Request body too large");
            }

            auto data = json::load(req.body);
            if (!data) {
                return response(400, "Invalid JSON");
            }

            double startLat, startLon, endLat, endLon;
            if (!readCoordinate(data, "startLat", -90.0, 90.0, startLat) ||
                !readCoordinate(data, "startLon", -180.0, 180.0, startLon) ||
                !readCoordinate(data, "endLat", -90.0, 90.0, endLat) ||
                !readCoordinate(data, "endLon", -180.0, 180.0, endLon)) {
                return response(400, "Coordinates must be finite numbers in valid ranges");
            }

            RouteMode routeMode = RouteMode::FASTEST;
            if (!readRouteMode(data, routeMode)) {
                return response(400, "Route mode must be 'fastest' or 'shortest'");
            }

            // 计算路径
            auto route = pathFinder.findPath(startLat, startLon, endLat, endLon, routeMode);

            // 构建响应
            auto result = buildRouteResponse(route, routeMode);
            return response(result);

        } catch (const exception& e) {
            CROW_LOG_ERROR << "Route request failed: " << e.what();
            return response(500, "Internal server error");
        }
    });

    // 获取道路信息的端点（直接返回启动时缓存的 JSON）
    CROW_ROUTE(app, "/roads")
    .methods(HTTPMethod::GET)
    ([&cachedRoadsJson](const request& /*req*/) -> response {
        response res(200, cachedRoadsJson);
        res.set_header("Content-Type", "application/json");
        return res;
    });

    // 步骤4：启动服务器
    const string bindAddress = std::getenv("MAP_NAVIGATION_BIND_ADDRESS")
        ? std::getenv("MAP_NAVIGATION_BIND_ADDRESS")
        : "127.0.0.1";
    const uint16_t port = resolvePort();
    cout << "Starting server on " << bindAddress << ":" << port << "..." << endl;
    app.bindaddr(bindAddress)
       .port(port)
       .multithreaded()
       .run();

    return 0;
}
