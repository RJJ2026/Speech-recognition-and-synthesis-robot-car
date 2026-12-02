#include "navigator.h"

#include <cmath>
#include <queue>
#include <limits>
#include <algorithm>

Navigator::Navigator(Robot& robot, Lidar& lidar)
    : robot_(robot), lidar_(lidar) {
    cost_.assign(GRID * GRID, 0);
}

void Navigator::setGoal(float x_m, float y_m) {
    goalX_ = x_m;
    goalY_ = y_m;
    hasGoal_ = true;
}

void Navigator::buildCostmap(const std::vector<PolarPoint>& scan) {
    cost_.assign(GRID * GRID, 0);

    const int center = GRID / 2;
    const int inflation =
        static_cast<int>(std::ceil(INFLATION_M / RESOLUTION));

    for (const auto& point : scan) {
        float rad = point.angle_deg * 3.14159265f / 180.0f;

        int cx = center + static_cast<int>(
            std::round(point.range_m * std::cos(rad) / RESOLUTION));

        int cy = center + static_cast<int>(
            std::round(point.range_m * std::sin(rad) / RESOLUTION));

        if (cx < 0 || cy < 0 || cx >= GRID || cy >= GRID)
            continue;

        for (int dy = -inflation; dy <= inflation; ++dy) {
            for (int dx = -inflation; dx <= inflation; ++dx) {
                int x = cx + dx;
                int y = cy + dy;

                if (x < 0 || y < 0 || x >= GRID || y >= GRID)
                    continue;

                float distance = std::hypot(dx, dy) * RESOLUTION;

                if (distance <= INFLATION_M)
                    cost_[y * GRID + x] = 255;
            }
        }
    }
}

bool Navigator::forwardClear(const std::vector<PolarPoint>& scan) {
    for (const auto& point : scan) {
        bool inForwardCone =
            point.angle_deg >= 330.0f || point.angle_deg <= 30.0f;

        if (inForwardCone && point.range_m < SAFE_DISTANCE)
            return false;
    }

    return true;
}

bool Navigator::planPath() {
    if (!hasGoal_)
        return false;

    const int center = GRID / 2;
    const int startIndex = center * GRID + center;

    int goalX = center + static_cast<int>(std::round(goalX_ / RESOLUTION));
    int goalY = center + static_cast<int>(std::round(goalY_ / RESOLUTION));

    if (goalX < 0 || goalY < 0 ||
        goalX >= GRID || goalY >= GRID)
        return false;

    const int goalIndex = goalY * GRID + goalX;

    if (cost_[goalIndex] == 255)
        return false;

    struct Node {
        int x;
        int y;
        float g;
        float f;

        bool operator>(const Node& other) const {
            return f > other.f;
        }
    };

    std::vector<float> gScore(GRID * GRID,
        std::numeric_limits<float>::infinity());

    std::vector<int> cameFrom(GRID * GRID, -1);

    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;

    gScore[startIndex] = 0.0f;
    open.push({center, center, 0.0f, 0.0f});

    const int dx[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    const int dy[8] = {-1, -1, -1, 0, 0, 1, 1, 1};

    while (!open.empty()) {
        Node current = open.top();
        open.pop();

        int currentIndex = current.y * GRID + current.x;

        if (currentIndex == goalIndex) {
            path_.clear();

            for (int i = goalIndex; i != -1; i = cameFrom[i]) {
                path_.push_back({i % GRID, i / GRID});
            }

            std::reverse(path_.begin(), path_.end());
            return true;
        }

        for (int i = 0; i < 8; ++i) {
            int nx = current.x + dx[i];
            int ny = current.y + dy[i];

            if (nx < 0 || ny < 0 || nx >= GRID || ny >= GRID)
                continue;

            int neighborIndex = ny * GRID + nx;

            if (cost_[neighborIndex] == 255)
                continue;

            float stepCost =
                (dx[i] != 0 && dy[i] != 0) ? 1.4142f : 1.0f;

            float tentativeG = gScore[currentIndex] + stepCost;

            if (tentativeG < gScore[neighborIndex]) {
                gScore[neighborIndex] = tentativeG;

                float heuristic = std::hypot(
                    goalX - nx,
                    goalY - ny);

                open.push({nx, ny, tentativeG,
                           tentativeG + heuristic});

                cameFrom[neighborIndex] = currentIndex;
            }
        }
    }

    return false;
}

void Navigator::followPath() {
    if (path_.size() < 2) {
        robot_.stop();
        return;
    }

    const int center = GRID / 2;

    size_t targetIndex = std::min(path_.size() - 1, size_t(5));
    auto target = path_[targetIndex];

    float targetX = (target.first - center) * RESOLUTION;
    float targetY = (target.second - center) * RESOLUTION;

    float angle = std::atan2(targetY, targetX) *
                  180.0f / 3.14159265f;

    if (angle < 0)
        angle += 360.0f;

    robot_.moveAngle(angle);
}

void Navigator::update() {
    scan_ = lidar_.latestScan();

    if (scan_.empty()) {
        robot_.stop();
        return;
    }

    buildCostmap(scan_);

    if (!forwardClear(scan_)) {
        robot_.stop();
        return;
    }

    if (!planPath()) {
        robot_.stop();
        return;
    }

    followPath();
}
