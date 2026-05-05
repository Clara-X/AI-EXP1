#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <queue>
#include <string>
#include <vector>

using namespace std;

struct Point {
    double x, y, z;
};

struct Cuboid {
    int x1, y1, z1, x2, y2, z2;
    string label;
};

struct Scene {
    int X = 0, Y = 0, Z = 0;
    Point start{}, goal{};
    vector<Cuboid> obstacles;
};

bool readScene(const string& path, Scene& scene) {
    ifstream fin(path);
    if (!fin) return false;
    int K = 0;
    fin >> scene.X >> scene.Y >> scene.Z;
    fin >> scene.start.x >> scene.start.y >> scene.start.z;
    fin >> scene.goal.x >> scene.goal.y >> scene.goal.z;
    fin >> K;
    scene.obstacles.resize(K);
    for (int i = 0; i < K; ++i) {
        fin >> scene.obstacles[i].x1 >> scene.obstacles[i].y1 >> scene.obstacles[i].z1
            >> scene.obstacles[i].x2 >> scene.obstacles[i].y2 >> scene.obstacles[i].z2
            >> scene.obstacles[i].label;
    }
    return true;
}

vector<vector<vector<int>>> buildOccupancy(const Scene& scene) {
    vector<vector<vector<int>>> occ(scene.X, vector<vector<int>>(scene.Y, vector<int>(scene.Z, 0)));
    for (const auto& o : scene.obstacles) {
        for (int x = max(0, o.x1); x <= min(scene.X - 1, o.x2); ++x) {
            for (int y = max(0, o.y1); y <= min(scene.Y - 1, o.y2); ++y) {
                for (int z = max(0, o.z1); z <= min(scene.Z - 1, o.z2); ++z) {
                    occ[x][y][z] = 1;
                }
            }
        }
    }
    return occ;
}

bool inside(const Scene& scene, const Point& p) {
    return p.x >= 0 && p.x < scene.X && p.y >= 0 && p.y < scene.Y && p.z >= 0 && p.z < scene.Z;
}

bool occupiedPoint(const Scene& scene, const vector<vector<vector<int>>>& occ, const Point& p) {
    if (!inside(scene, p)) return true;
    int x = static_cast<int>(floor(p.x + 1e-9));
    int y = static_cast<int>(floor(p.y + 1e-9));
    int z = static_cast<int>(floor(p.z + 1e-9));
    return occ[x][y][z] != 0;
}

int flattenId(const Scene& scene, int x, int y, int z) {
    return (x * scene.Y + y) * scene.Z + z;
}

int flattenId(const Scene& scene, const Point& p) {
    return flattenId(scene,
                     static_cast<int>(round(p.x)),
                     static_cast<int>(round(p.y)),
                     static_cast<int>(round(p.z)));
}

Point pointFromId(const Scene& scene, int id) {
    return {
        static_cast<double>(id / (scene.Y * scene.Z)),
        static_cast<double>((id / scene.Z) % scene.Y),
        static_cast<double>(id % scene.Z),
    };
}

bool freePoint(const Scene& scene, const vector<vector<vector<int>>>& occ, const Point& p) {
    return inside(scene, p) && !occupiedPoint(scene, occ, p);
}

double heuristic(const Point& a, const Point& b) {
    // 已提供欧氏距离启发式，也可以改成其他合理启发式。
    return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

double computeSmoothCost(const Point& prev, const Point& cur, const Point& nxt) {
    // TODO 1: 设计平滑代价，例如1-cos(theta)，惩罚频繁转弯和方向突变。
    const double ux = cur.x - prev.x;
    const double uy = cur.y - prev.y;
    const double uz = cur.z - prev.z;
    const double vx = nxt.x - cur.x;
    const double vy = nxt.y - cur.y;
    const double vz = nxt.z - cur.z;
    const double nu = sqrt(ux * ux + uy * uy + uz * uz);
    const double nv = sqrt(vx * vx + vy * vy + vz * vz);
    if (nu <= 1e-9 || nv <= 1e-9) return 0.0;
    const double cosTheta = max(-1.0, min(1.0, (ux * vx + uy * vy + uz * vz) / (nu * nv)));
    return 1.0 - cosTheta;
}

bool lineCollisionFree(const Point& a, const Point& b, const Scene& scene) {
    auto occ = buildOccupancy(scene);
    double d = heuristic(a, b);
    int steps = max(1, static_cast<int>(ceil(d / 0.25)));
    for (int i = 0; i <= steps; ++i) {
        double t = static_cast<double>(i) / steps;
        Point p{a.x * (1.0 - t) + b.x * t, a.y * (1.0 - t) + b.y * t, a.z * (1.0 - t) + b.z * t};
        if (occupiedPoint(scene, occ, p)) return false;
    }
    return true;
}

vector<Point> shortcutSmooth(const vector<Point>& path, const Scene& scene) {
    // TODO 4: 可选shortcut smoothing，删除可被无碰撞直线连接的中间点。
    if (path.size() <= 2) return path;

    vector<Point> smoothed;
    size_t i = 0;
    smoothed.push_back(path.front());
    while (i + 1 < path.size()) {
        size_t best = i + 1;
        for (size_t j = path.size() - 1; j > i + 1; --j) {
            if (lineCollisionFree(path[i], path[j], scene)) {
                best = j;
                break;
            }
        }
        smoothed.push_back(path[best]);
        i = best;
    }
    return smoothed;
}

vector<Point> interpolatePath(const vector<Point>& path) {
    // TODO 5: 可选线性插值或其他轨迹后处理。
    if (path.empty()) return {};
    if (path.size() == 1) return {path.front()};

    vector<Point> out;
    out.push_back(path.front());
    for (size_t i = 1; i < path.size(); ++i) {
        const Point& a = path[i - 1];
        const Point& b = path[i];
        int steps = max(1, static_cast<int>(ceil(heuristic(a, b) / 0.5)));
        for (int s = 1; s <= steps; ++s) {
            double t = static_cast<double>(s) / steps;
            out.push_back({a.x * (1.0 - t) + b.x * t,
                           a.y * (1.0 - t) + b.y * t,
                           a.z * (1.0 - t) + b.z * t});
        }
    }
    out.back() = path.back();
    return out;
}

vector<Point> getNeighbors26(const Point& p) {
    vector<Point> neighbors;
    neighbors.reserve(26);
    for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dz = -1; dz <= 1; ++dz) {
                if (dx == 0 && dy == 0 && dz == 0) continue;
                neighbors.push_back({p.x + dx, p.y + dy, p.z + dz});
            }
        }
    }
    return neighbors;
}

vector<Point> reconstructPath(const Scene& scene, const vector<int>& parent) {
    vector<Point> path;
    int cur = flattenId(scene, scene.goal);
    const int start = flattenId(scene, scene.start);
    while (cur != start) {
        if (cur < 0) return {};
        path.push_back(pointFromId(scene, cur));
        cur = parent[cur];
    }
    path.push_back(scene.start);
    reverse(path.begin(), path.end());
    return path;
}

vector<Point> advancedPlan(const Scene& scene) {
    auto occ = buildOccupancy(scene);
    // TODO 2: 使用3D 26邻域搜索。
    // TODO 3: 使用 f = g + h + lambda_smooth * cost_smooth，并回溯离散路径。
    // 进阶部分不要求最短路，可以优先考虑路径平滑和可执行性。
    if (!freePoint(scene, occ, scene.start) || !freePoint(scene, occ, scene.goal)) return {};

    const int total = scene.X * scene.Y * scene.Z;
    const int startId = flattenId(scene, scene.start);
    const int goalId = flattenId(scene, scene.goal);
    const double lambdaSmooth = 0.35;

    vector<double> g(total, numeric_limits<double>::infinity());
    vector<int> parent(total, -1);

    struct QueueNode {
        int id = -1;
        double g = 0.0;
        double f = 0.0;
    };

    struct CompareNode {
        bool operator()(const QueueNode& a, const QueueNode& b) const {
            if (fabs(a.f - b.f) > 1e-12) return a.f > b.f;
            if (fabs(a.g - b.g) > 1e-12) return a.g < b.g;
            return a.id > b.id;
        }
    };

    priority_queue<QueueNode, vector<QueueNode>, CompareNode> open;
    g[startId] = 0.0;
    open.push({startId, 0.0, heuristic(scene.start, scene.goal)});

    while (!open.empty()) {
        QueueNode curNode = open.top();
        open.pop();
        if (fabs(curNode.g - g[curNode.id]) > 1e-9) continue;
        if (curNode.id == goalId) return reconstructPath(scene, parent);

        Point cur = pointFromId(scene, curNode.id);
        for (const auto& nxt : getNeighbors26(cur)) {
            if (!freePoint(scene, occ, nxt)) continue;
            if (!lineCollisionFree(cur, nxt, scene)) continue;

            const int nxtId = flattenId(scene, nxt);
            double smoothCost = 0.0;
            if (parent[curNode.id] >= 0) {
                smoothCost = computeSmoothCost(pointFromId(scene, parent[curNode.id]), cur, nxt);
            }
            // tentativeG 代表从 start 到 nxt 的代价，包含实际代价和转弯平滑代价。
            const double tentativeG = g[curNode.id] + heuristic(cur, nxt) + lambdaSmooth * smoothCost;
            if (tentativeG + 1e-9 >= g[nxtId]) continue;

            g[nxtId] = tentativeG;
            parent[nxtId] = curNode.id;
            open.push({nxtId, tentativeG, tentativeG + heuristic(nxt, scene.goal)});
        }
    }

    return {};
}

void writePath(const string& path, const vector<Point>& result) {
    ofstream fout(path);
    if (!fout) return;
    if (result.empty()) {
        fout << -1 << "\n";
        return;
    }
    double length = 0.0;
    for (size_t i = 1; i < result.size(); ++i) length += heuristic(result[i - 1], result[i]);
    fout << length << "\n";
    fout << result.size() << "\n";
    for (const auto& p : result) fout << p.x << " " << p.y << " " << p.z << "\n";
}

int main(int argc, char** argv) {
    if (argc != 3) {
        cerr << "Usage: " << argv[0] << " input.txt output.txt\n";
        return 1;
    }
    Scene scene;
    if (!readScene(argv[1], scene)) {
        cerr << "Failed to read input.\n";
        return 1;
    }
    vector<Point> result = advancedPlan(scene);
    result = shortcutSmooth(result, scene);
    result = interpolatePath(result);
    writePath(argv[2], result);
    return 0;
}
