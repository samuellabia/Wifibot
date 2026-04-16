#pragma once
#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct Position {
    double x;
    double y;
    double theta;
};

class Odometry {
private:
    static constexpr double WHEEL_DIAMETER = 0.14;
    static constexpr double WHEEL_BASE = 0.275;
    static constexpr int TICKS_PER_REVOLUTION = 336;

    static constexpr double METERS_PER_TICK =
        (M_PI * WHEEL_DIAMETER) / TICKS_PER_REVOLUTION;

    Position m_position;
    long m_last_left_ticks;
    long m_last_right_ticks;
    bool m_initialized;

public:
    Odometry();

    void update(long left_ticks, long right_ticks);

    void reset();
    void reset(double x, double y, double theta);

    Position get_position() const;

    double get_x() const { return m_position.x; }
    double get_y() const { return m_position.y; }
    double get_theta() const { return m_position.theta; }
    double get_theta_degrees() const { return m_position.theta * 180.0 / M_PI; }

    static double normalize_angle(double angle);
};
