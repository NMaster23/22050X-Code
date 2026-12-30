#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace odom_math {

struct ScreenPoint {
    int32_t x;
    int32_t y;
};

struct MapProjection {
    int32_t x;
    int32_t y;
    bool clamped;
};

inline float normalize_heading_deg(float deg) {
    if (!std::isfinite(deg)) {
        return 0.0f;
    }
    float wrapped = std::fmod(deg, 360.0f);
    if (wrapped < 0.0f) {
        wrapped += 360.0f;
    }
    if (wrapped >= 360.0f || wrapped == 0.0f) {
        wrapped = 0.0f;
    }
    return wrapped;
}

inline MapProjection project_to_map(float x_in, float y_in, float half_range_in,
                                    int32_t origin_x, int32_t origin_y, int32_t size_px) {
    const int32_t cx = origin_x + size_px / 2;
    const int32_t cy = origin_y + size_px / 2;
    if (!std::isfinite(x_in) || !std::isfinite(y_in) || !std::isfinite(half_range_in) ||
        half_range_in <= 0.0f || size_px <= 0) {
        return {cx, cy, true};
    }

    float nx = x_in / half_range_in;
    float ny = y_in / half_range_in;
    const bool clamped = (std::fabs(nx) > 1.0f) || (std::fabs(ny) > 1.0f);
    nx = std::clamp(nx, -1.0f, 1.0f);
    ny = std::clamp(ny, -1.0f, 1.0f);

    const float fx = static_cast<float>(origin_x) + ((nx + 1.0f) * 0.5f) * static_cast<float>(size_px);
    const float fy = static_cast<float>(origin_y) + ((1.0f - ny) * 0.5f) * static_cast<float>(size_px);

    return {
        static_cast<int32_t>(std::lround(fx)),
        static_cast<int32_t>(std::lround(fy)),
        clamped
    };
}

inline ScreenPoint heading_endpoint(int32_t cx, int32_t cy, float heading_deg, float radius_px) {
    constexpr float kPi = 3.14159265358979323846f;
    const float rad = normalize_heading_deg(heading_deg) * (kPi / 180.0f);
    const int32_t ex = cx + static_cast<int32_t>(std::lround(std::sin(rad) * radius_px));
    const int32_t ey = cy - static_cast<int32_t>(std::lround(std::cos(rad) * radius_px));
    return {ex, ey};
}

inline void format_metric(char* buf, size_t len, float val, bool show_plus, int decimals) {
    if (buf == nullptr || len == 0) {
        return;
    }
    if (!std::isfinite(val)) {
        if (decimals == 1) {
            std::snprintf(buf, len, "---.-");
        } else if (decimals == 0) {
            std::snprintf(buf, len, "---");
        } else {
            std::snprintf(buf, len, "--.--");
        }
        return;
    }

    float clean_val = val;
    if (decimals >= 0) {
        const float half_lsb = 0.5f * std::pow(10.0f, static_cast<float>(-decimals));
        if (std::fabs(clean_val) < half_lsb) {
            clean_val = 0.0f;
        }
    }

    if (show_plus) {
        std::snprintf(buf, len, "%+.*f", decimals, static_cast<double>(clean_val));
    } else {
        std::snprintf(buf, len, "%.*f", decimals, static_cast<double>(clean_val));
    }
}

class TrailBuffer {
public:
    struct Point {
        float x;
        float y;
    };

    static constexpr size_t MAX_POINTS = 64;

    void clear() {
        count_ = 0;
    }

    bool maybe_push(float x, float y, float min_step_in = 0.75f) {
        if (!std::isfinite(x) || !std::isfinite(y)) {
            return false;
        }
        if (count_ > 0) {
            const Point& last = points_[count_ - 1];
            const float dist = std::hypot(x - last.x, y - last.y);
            if (dist < min_step_in) {
                return false;
            }
        }
        if (count_ == MAX_POINTS) {
            for (size_t i = 1; i < MAX_POINTS; ++i) {
                points_[i - 1] = points_[i];
            }
            points_[MAX_POINTS - 1] = {x, y};
        } else {
            points_[count_++] = {x, y};
        }
        return true;
    }

    size_t count() const {
        return count_;
    }

    const Point& at(size_t i) const {
        return points_[i];
    }

private:
    Point points_[MAX_POINTS]{};
    size_t count_ = 0;
};

} // namespace odom_math
