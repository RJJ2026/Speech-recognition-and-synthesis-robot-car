#pragma once

#include "robot.h"
#include "lidar.h"

#include <vector>
#include <cstdint>

class Navigator {
public:
    Navigator(Robot& robot, Lidar& lidar);

    void setGoal(float x_m, float y_m);
    void update();

private:
    static constexpr int GRID = 101;
    static constexpr float RESOLUTION = 0.1f;
    static constexpr float INFLATION_M = 0.25f;
    static constexpr float SAFE_DISTANCE = 0.35f;

    void buildCostmap(const std::vector<PolarPoint>& scan);
    bool forwardClear(const std::vector<PolarPoint>& scan);
    bool planPath();
    void followPath();

    Robot& robot_;
    Lidar& lidar_;

    std::vector<PolarPoint> scan_;
    std::vector<uint8_t> cost_;
    std::vector<std::pair<int, int>> path_;

    float goalX_ = 0.0f;
    float goalY_ = 0.0f;
    bool hasGoal_ = false;
};
