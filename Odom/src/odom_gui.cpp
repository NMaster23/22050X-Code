#include "odom_gui.hpp"
#include "odom_math.hpp"

#include "liblvgl/lvgl.h"
#include "pros/rtos.hpp"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace odom_gui {
namespace {

// Palette
constexpr uint32_t COL_BG          = 0x0B111E;
constexpr uint32_t COL_HEADER      = 0x101828;
constexpr uint32_t COL_CARD        = 0x151F32;
constexpr uint32_t COL_RADAR_BG    = 0x0E1729;
constexpr uint32_t COL_BORDER      = 0x24344D;
constexpr uint32_t COL_RADAR_BDR   = 0x2D4363;
constexpr uint32_t COL_GRID_MINOR  = 0x1A273E;
constexpr uint32_t COL_GRID_AXIS   = 0x2B4060;
constexpr uint32_t COL_PILL_BG     = 0x1E293B;
constexpr uint32_t COL_ARC_BG      = 0x1E293B;

constexpr uint32_t COL_TEXT        = 0xF8FAFC;
constexpr uint32_t COL_TEXT_SOFT   = 0xCBD5E1;
constexpr uint32_t COL_MUTED       = 0x94A3B8;
constexpr uint32_t COL_DIM         = 0x64748B;

constexpr uint32_t COL_CYAN        = 0x38BDF8;
constexpr uint32_t COL_CYAN_TEXT   = 0x93C5FD;
constexpr uint32_t COL_GREEN       = 0x34D399;
constexpr uint32_t COL_AMBER       = 0xFBBF24;
constexpr uint32_t COL_RED         = 0xF87171;

constexpr uint32_t COL_BTN_ZERO    = 0x1D4ED8;
constexpr uint32_t COL_BTN_ZERO_PR = 0x2563EB;
constexpr uint32_t COL_BTN_CLR     = 0x334155;
constexpr uint32_t COL_BTN_CLR_PR  = 0x475569;
constexpr uint32_t COL_BTN_ZOOM    = 0x4338CA;
constexpr uint32_t COL_BTN_ZOOM_PR = 0x4F46E5;
constexpr uint32_t COL_BTN_REC     = 0xB45309;
constexpr uint32_t COL_BTN_REC_PR  = 0xD97706;

// Radar plot geometry inside 132x132 card
constexpr int32_t RADAR_ORIGIN = 4;
constexpr int32_t RADAR_PLOT_SIZE = 124;
constexpr int32_t RADAR_CENTER = RADAR_ORIGIN + RADAR_PLOT_SIZE / 2; // 66
constexpr int32_t RADAR_Q1 = RADAR_ORIGIN + RADAR_PLOT_SIZE / 4;     // 35
constexpr int32_t RADAR_Q3 = RADAR_ORIGIN + (3 * RADAR_PLOT_SIZE) / 4; // 97
constexpr int32_t RADAR_END = RADAR_ORIGIN + RADAR_PLOT_SIZE;        // 128

// Compass needle geometry inside 72x132 card (arc at x=7,y=22,w=58,h=58)
constexpr int32_t COMPASS_CX = 36;
constexpr int32_t COMPASS_CY = 51;
constexpr float COMPASS_NEEDLE_R = 18.0f;

constexpr float kZoomLevels[3] = {24.0f, 48.0f, 72.0f};

// Shared state guarded by mutex (except atomics)
pros::Mutex g_data_mutex;
OdomSnapshot g_snapshot{};
Callbacks g_callbacks{};
std::atomic<bool> g_started{false};
std::atomic<bool> g_clear_trail_req{false};

// LVGL widget handles (accessed ONLY on disp_daemon!)
lv_obj_t* g_source_label = nullptr;
lv_obj_t* g_status_dot = nullptr;
lv_obj_t* g_status_label = nullptr;

lv_obj_t* g_x_val_label = nullptr;
lv_obj_t* g_y_val_label = nullptr;
lv_obj_t* g_h_val_label = nullptr;

lv_obj_t* g_radar_scale_label = nullptr;
lv_obj_t* g_trail_line = nullptr;
lv_obj_t* g_robot_arrow = nullptr;
lv_obj_t* g_robot_dot = nullptr;

lv_obj_t* g_compass_arc = nullptr;
lv_obj_t* g_compass_needle = nullptr;
lv_obj_t* g_compass_deg_label = nullptr;
lv_obj_t* g_compass_dist_label = nullptr;

lv_obj_t* g_raw_label = nullptr;
lv_obj_t* g_zoom_btn_label = nullptr;

// Static point buffers (must outlive lv_line objects)
const lv_point_precise_t kGridV1[2] = {{RADAR_Q1, RADAR_ORIGIN}, {RADAR_Q1, RADAR_END}};
const lv_point_precise_t kGridV3[2] = {{RADAR_Q3, RADAR_ORIGIN}, {RADAR_Q3, RADAR_END}};
const lv_point_precise_t kGridH1[2] = {{RADAR_ORIGIN, RADAR_Q1}, {RADAR_END, RADAR_Q1}};
const lv_point_precise_t kGridH3[2] = {{RADAR_ORIGIN, RADAR_Q3}, {RADAR_END, RADAR_Q3}};
const lv_point_precise_t kAxisV[2]  = {{RADAR_CENTER, RADAR_ORIGIN}, {RADAR_CENTER, RADAR_END}};
const lv_point_precise_t kAxisH[2]  = {{RADAR_ORIGIN, RADAR_CENTER}, {RADAR_END, RADAR_CENTER}};

lv_point_precise_t g_trail_px[odom_math::TrailBuffer::MAX_POINTS]{};
lv_point_precise_t g_arrow_px[2]{};
lv_point_precise_t g_needle_px[2]{};

odom_math::TrailBuffer g_trail{};
int g_zoom_idx = 1; // Default 48 in half-range
bool g_force_reproject = true;

// Dirty-check caches so we avoid unnecessary LVGL redraws
char g_prev_source[24] = "";
char g_prev_status[24] = "";
uint32_t g_prev_status_col = 0;
char g_prev_x[24] = "";
char g_prev_y[24] = "";
char g_prev_h[24] = "";
char g_prev_compass_deg[16] = "";
char g_prev_compass_dist[16] = "";
char g_prev_raw[64] = "";
int32_t g_prev_arc_val = -1;
bool g_prev_clamped = false;

void set_label_if_changed(lv_obj_t* label, char* cache, size_t cache_len, const char* text) {
    if (label == nullptr || std::strncmp(cache, text, cache_len) == 0) {
        return;
    }
    std::snprintf(cache, cache_len, "%s", text);
    lv_label_set_text(label, cache);
}

void style_flat_box(lv_obj_t* obj, uint32_t bg, uint32_t border, int32_t border_w, int32_t radius) {
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_color(obj, lv_color_hex(bg), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_color(obj, lv_color_hex(border), LV_PART_MAIN);
    lv_obj_set_style_border_width(obj, border_w, LV_PART_MAIN);
    lv_obj_set_style_radius(obj, radius, LV_PART_MAIN);
    lv_obj_set_style_pad_all(obj, 0, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(obj, 0, LV_PART_MAIN);
    lv_obj_set_style_outline_width(obj, 0, LV_PART_MAIN);
}

lv_obj_t* make_line(lv_obj_t* parent, const lv_point_precise_t* pts, uint32_t count,
                    uint32_t color, int32_t width, bool rounded) {
    lv_obj_t* line = lv_line_create(parent);
    lv_obj_set_pos(line, 0, 0);
    lv_obj_remove_flag(line, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(line, LV_OBJ_FLAG_SCROLLABLE);
    lv_line_set_points(line, pts, count);
    lv_obj_set_style_line_color(line, lv_color_hex(color), LV_PART_MAIN);
    lv_obj_set_style_line_width(line, width, LV_PART_MAIN);
    lv_obj_set_style_line_rounded(line, rounded, LV_PART_MAIN);
    return line;
}

lv_obj_t* make_label(lv_obj_t* parent, const char* text, const lv_font_t* font, uint32_t color) {
    lv_obj_t* lbl = lv_label_create(parent);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_font(lbl, font, LV_PART_MAIN);
    lv_obj_set_style_text_color(lbl, lv_color_hex(color), LV_PART_MAIN);
    return lbl;
}

lv_obj_t* make_button(lv_obj_t* parent, int32_t x, int32_t y, int32_t w, int32_t h,
                      const char* text, uint32_t bg, uint32_t bg_pressed,
                      lv_event_cb_t cb, lv_obj_t** out_label = nullptr) {
    lv_obj_t* btn = lv_button_create(parent);
    lv_obj_set_pos(btn, x, y);
    lv_obj_set_size(btn, w, h);
    lv_obj_remove_flag(btn, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(btn, lv_color_hex(bg), LV_PART_MAIN);
    lv_obj_set_style_bg_color(btn, lv_color_hex(bg_pressed),
                              static_cast<lv_style_selector_t>(LV_PART_MAIN) |
                              static_cast<lv_style_selector_t>(LV_STATE_PRESSED));
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(btn, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(btn, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(btn, 0, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(btn, 0, LV_PART_MAIN);
    lv_obj_set_style_outline_width(btn, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, nullptr);

    lv_obj_t* lbl = make_label(btn, text, &lv_font_montserrat_12, COL_TEXT);
    lv_obj_align(lbl, LV_ALIGN_CENTER, 0, 0);
    if (out_label != nullptr) {
        *out_label = lbl;
    }
    return btn;
}

void create_metric_card(lv_obj_t* parent, int32_t x, int32_t y, int32_t w, int32_t h,
                        uint32_t accent, const char* axis, const char* unit,
                        const char* initial_val, lv_obj_t** out_val_label) {
    lv_obj_t* card = lv_obj_create(parent);
    lv_obj_set_pos(card, x, y);
    lv_obj_set_size(card, w, h);
    style_flat_box(card, COL_CARD, COL_BORDER, 1, 8);
    lv_obj_set_style_clip_corner(card, true, LV_PART_MAIN);

    lv_obj_t* stripe = lv_obj_create(card);
    lv_obj_set_pos(stripe, 0, 0);
    lv_obj_set_size(stripe, 5, h);
    style_flat_box(stripe, accent, accent, 0, 0);

    lv_obj_t* axis_lbl = make_label(card, axis, &lv_font_montserrat_24, accent);
    lv_obj_set_pos(axis_lbl, 14, 5);

    lv_obj_t* unit_lbl = make_label(card, unit, &lv_font_montserrat_10, COL_DIM);
    lv_obj_set_pos(unit_lbl, 16, 33);

    lv_obj_t* val_lbl = make_label(card, initial_val, &lv_font_montserrat_36, COL_TEXT);
    lv_obj_align(val_lbl, LV_ALIGN_RIGHT_MID, -10, 0);
    *out_val_label = val_lbl;
}

void update_zoom_labels() {
    const int range_in = static_cast<int>(kZoomLevels[g_zoom_idx]);
    char scale_buf[16];
    std::snprintf(scale_buf, sizeof(scale_buf), "%d in", range_in);
    if (g_radar_scale_label != nullptr) {
        lv_label_set_text(g_radar_scale_label, scale_buf);
    }
    char btn_buf[20];
    std::snprintf(btn_buf, sizeof(btn_buf), "ZOOM: %d\"", range_in);
    if (g_zoom_btn_label != nullptr) {
        lv_label_set_text(g_zoom_btn_label, btn_buf);
    }
}

void clear_trail_visuals() {
    g_trail.clear();
    if (g_trail_line != nullptr) {
        lv_obj_add_flag(g_trail_line, LV_OBJ_FLAG_HIDDEN);
    }
    g_force_reproject = true;
}

void btn_zero_cb(lv_event_t*) {
    clear_trail_visuals();
    if (g_callbacks.on_zero_pose != nullptr) {
        g_callbacks.on_zero_pose();
    }
}

void btn_clear_cb(lv_event_t*) {
    clear_trail_visuals();
}

void btn_zoom_cb(lv_event_t*) {
    g_zoom_idx = (g_zoom_idx + 1) % 3;
    update_zoom_labels();
    g_force_reproject = true;
}

void btn_recal_cb(lv_event_t*) {
    bool is_cal = false;
    {
        g_data_mutex.lock();
        is_cal = g_snapshot.calibrating;
        g_data_mutex.unlock();
    }
    if (is_cal) {
        return;
    }
    clear_trail_visuals();
    if (g_callbacks.on_recalibrate != nullptr) {
        g_callbacks.on_recalibrate();
    }
}

const char* compute_source_text(const OdomSnapshot& s) {
    const bool has_pod = s.has_odom_x || s.has_odom_y;
    if (s.has_imu && has_pod) return "IMU + PODS";
    if (s.has_imu) return "IMU + DRV";
    if (has_pod) return "ODOM PODS";
    return "DRV ENCODERS";
}

void refresh_ui_timer_cb(lv_timer_t*) {
    OdomSnapshot s{};
    {
        g_data_mutex.lock();
        s = g_snapshot;
        g_data_mutex.unlock();
    }

    if (g_clear_trail_req.exchange(false)) {
        clear_trail_visuals();
    }

    // Header pill
    set_label_if_changed(g_source_label, g_prev_source, sizeof(g_prev_source), compute_source_text(s));

    // Status dot & text
    const char* status_text = "READY";
    uint32_t status_col = COL_GREEN;
    if (s.calibrating) {
        status_text = "CALIBRATING...";
        status_col = COL_AMBER;
    } else if (s.sensor_error || !std::isfinite(s.x) || !std::isfinite(s.y) || !std::isfinite(s.theta)) {
        status_text = "SENSOR ERR";
        status_col = COL_RED;
    }
    if (status_col != g_prev_status_col && g_status_dot != nullptr) {
        g_prev_status_col = status_col;
        lv_obj_set_style_bg_color(g_status_dot, lv_color_hex(status_col), LV_PART_MAIN);
        lv_obj_set_style_border_color(g_status_dot, lv_color_hex(status_col), LV_PART_MAIN);
        lv_obj_set_style_text_color(g_status_label, lv_color_hex(status_col), LV_PART_MAIN);
    }
    const bool status_changed = (std::strncmp(g_prev_status, status_text, sizeof(g_prev_status)) != 0);
    set_label_if_changed(g_status_label, g_prev_status, sizeof(g_prev_status), status_text);
    if (status_changed && g_status_dot != nullptr && g_status_label != nullptr) {
        lv_obj_update_layout(lv_obj_get_parent(g_status_label));
        lv_obj_align_to(g_status_dot, g_status_label, LV_ALIGN_OUT_LEFT_MID, -6, 0);
    }

    // Large pose cards
    char buf[64];
    odom_math::format_metric(buf, sizeof(buf), s.x, true, 2);
    set_label_if_changed(g_x_val_label, g_prev_x, sizeof(g_prev_x), buf);

    odom_math::format_metric(buf, sizeof(buf), s.y, true, 2);
    set_label_if_changed(g_y_val_label, g_prev_y, sizeof(g_prev_y), buf);

    odom_math::format_metric(buf, sizeof(buf), s.theta, false, 1);
    set_label_if_changed(g_h_val_label, g_prev_h, sizeof(g_prev_h), buf);

    // Radar trail & robot marker
    const float half_range = kZoomLevels[g_zoom_idx];
    const bool trail_changed = g_trail.maybe_push(s.x, s.y, 0.75f);
    if ((trail_changed || g_force_reproject) && g_trail_line != nullptr) {
        const size_t n = g_trail.count();
        if (n >= 2) {
            for (size_t i = 0; i < n; ++i) {
                const auto& wp = g_trail.at(i);
                const auto mp = odom_math::project_to_map(
                    wp.x, wp.y, half_range, RADAR_ORIGIN, RADAR_ORIGIN, RADAR_PLOT_SIZE);
                g_trail_px[i].x = mp.x;
                g_trail_px[i].y = mp.y;
            }
            lv_line_set_points(g_trail_line, g_trail_px, static_cast<uint32_t>(n));
            lv_obj_remove_flag(g_trail_line, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(g_trail_line, LV_OBJ_FLAG_HIDDEN);
        }
        g_force_reproject = false;
    }

    const auto robot_mp = odom_math::project_to_map(
        s.x, s.y, half_range, RADAR_ORIGIN, RADAR_ORIGIN, RADAR_PLOT_SIZE);
    if (g_robot_dot != nullptr) {
        lv_obj_set_pos(g_robot_dot, robot_mp.x - 5, robot_mp.y - 5);
        if (robot_mp.clamped != g_prev_clamped) {
            g_prev_clamped = robot_mp.clamped;
            lv_obj_set_style_border_color(
                g_robot_dot, lv_color_hex(robot_mp.clamped ? COL_RED : COL_CYAN), LV_PART_MAIN);
        }
    }
    if (g_robot_arrow != nullptr) {
        const auto tip = odom_math::heading_endpoint(robot_mp.x, robot_mp.y, s.theta, 13.0f);
        g_arrow_px[0].x = robot_mp.x;
        g_arrow_px[0].y = robot_mp.y;
        g_arrow_px[1].x = tip.x;
        g_arrow_px[1].y = tip.y;
        lv_line_set_points(g_robot_arrow, g_arrow_px, 2);
    }

    // Compass card
    const float h_wrap = odom_math::normalize_heading_deg(s.theta);
    const int32_t h_int = static_cast<int32_t>(std::lround(h_wrap)) % 360;
    if (g_compass_arc != nullptr && h_int != g_prev_arc_val) {
        g_prev_arc_val = h_int;
        lv_arc_set_value(g_compass_arc, h_int);
    }
    if (g_compass_needle != nullptr) {
        const auto ntip = odom_math::heading_endpoint(COMPASS_CX, COMPASS_CY, h_wrap, COMPASS_NEEDLE_R);
        g_needle_px[0].x = COMPASS_CX;
        g_needle_px[0].y = COMPASS_CY;
        g_needle_px[1].x = ntip.x;
        g_needle_px[1].y = ntip.y;
        lv_line_set_points(g_compass_needle, g_needle_px, 2);
    }
    if (std::isfinite(s.theta)) {
        std::snprintf(buf, sizeof(buf), "%03d deg", static_cast<int>(h_int));
    } else {
        std::snprintf(buf, sizeof(buf), "--- deg");
    }
    set_label_if_changed(g_compass_deg_label, g_prev_compass_deg, sizeof(g_prev_compass_deg), buf);

    if (std::isfinite(s.x) && std::isfinite(s.y)) {
        const float dist = std::hypot(s.x, s.y);
        std::snprintf(buf, sizeof(buf), "R:%.1f\"", static_cast<double>(dist));
    } else {
        std::snprintf(buf, sizeof(buf), "R:--.-");
    }
    set_label_if_changed(g_compass_dist_label, g_prev_compass_dist, sizeof(g_prev_compass_dist), buf);

    // Raw sensors / battery strip
    if (s.has_imu || s.has_odom_x || s.has_odom_y) {
        char rx[12], ry[12], ri[12];
        odom_math::format_metric(rx, sizeof(rx), s.has_odom_x ? s.raw_x : s.left_drive_in, true, 1);
        odom_math::format_metric(ry, sizeof(ry), s.has_odom_y ? s.raw_y : s.right_drive_in, true, 1);
        odom_math::format_metric(ri, sizeof(ri), s.has_imu ? s.raw_imu : 0.0f, false, 0);
        if (s.has_imu) {
            std::snprintf(buf, sizeof(buf), "%s:%s %s:%s I:%s",
                          s.has_odom_x ? "X" : "L", rx,
                          s.has_odom_y ? "Y" : "R", ry, ri);
        } else {
            std::snprintf(buf, sizeof(buf), "X:%s Y:%s BAT:%d%%",
                          rx, ry, s.battery_pct >= 0 ? s.battery_pct : 0);
        }
    } else {
        char rl[12], rr[12];
        odom_math::format_metric(rl, sizeof(rl), s.left_drive_in, true, 1);
        odom_math::format_metric(rr, sizeof(rr), s.right_drive_in, true, 1);
        if (s.battery_pct >= 0) {
            std::snprintf(buf, sizeof(buf), "L:%s R:%s BAT:%d%%", rl, rr, s.battery_pct);
        } else {
            std::snprintf(buf, sizeof(buf), "L:%s R:%s BAT:--%%", rl, rr);
        }
    }
    set_label_if_changed(g_raw_label, g_prev_raw, sizeof(g_prev_raw), buf);
}

void build_ui() {
    lv_obj_t* scr = lv_screen_active();
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(scr, lv_color_hex(COL_BG), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_pad_all(scr, 0, LV_PART_MAIN);

    // 1. Top Header Bar (480x28)
    lv_obj_t* header = lv_obj_create(scr);
    lv_obj_set_pos(header, 0, 0);
    lv_obj_set_size(header, 480, 28);
    style_flat_box(header, COL_HEADER, COL_BORDER, 1, 0);
    lv_obj_set_style_border_side(header, LV_BORDER_SIDE_BOTTOM, LV_PART_MAIN);

    lv_obj_t* title = make_label(header, "22050X ODOM", &lv_font_montserrat_14, COL_TEXT);
    lv_obj_set_pos(title, 10, 6);

    lv_obj_t* pill = lv_obj_create(header);
    lv_obj_set_pos(pill, 150, 4);
    lv_obj_set_size(pill, 124, 20);
    style_flat_box(pill, COL_PILL_BG, COL_CYAN, 1, 10);
    g_source_label = make_label(pill, "DRV ENCODERS", &lv_font_montserrat_12, COL_CYAN_TEXT);
    lv_obj_align(g_source_label, LV_ALIGN_CENTER, 0, 0);

    lv_obj_t* status_box = lv_obj_create(header);
    lv_obj_set_pos(status_box, 296, 4);
    lv_obj_set_size(status_box, 176, 20);
    lv_obj_remove_flag(status_box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(status_box, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_opa(status_box, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(status_box, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(status_box, 0, LV_PART_MAIN);

    g_status_label = make_label(status_box, "CALIBRATING...", &lv_font_montserrat_12, COL_AMBER);
    lv_obj_align(g_status_label, LV_ALIGN_RIGHT_MID, -2, 0);

    g_status_dot = lv_obj_create(status_box);
    lv_obj_set_size(g_status_dot, 8, 8);
    style_flat_box(g_status_dot, COL_AMBER, COL_AMBER, 0, LV_RADIUS_CIRCLE);
    lv_obj_update_layout(g_status_label);
    lv_obj_align_to(g_status_dot, g_status_label, LV_ALIGN_OUT_LEFT_MID, -6, 0);

    // 2. Left Telemetry Column (3 cards: 246x50 at y=34, 91, 148)
    create_metric_card(scr, 8, 34, 246, 50, COL_CYAN, "X", "in", "+0.00", &g_x_val_label);
    create_metric_card(scr, 8, 91, 246, 50, COL_GREEN, "Y", "in", "+0.00", &g_y_val_label);
    create_metric_card(scr, 8, 148, 246, 50, COL_AMBER, "H", "deg", "0.0", &g_h_val_label);

    // 3a. Field / Path Radar Card (132x132 at x=262, y=34)
    lv_obj_t* radar = lv_obj_create(scr);
    lv_obj_set_pos(radar, 262, 34);
    lv_obj_set_size(radar, 132, 132);
    style_flat_box(radar, COL_RADAR_BG, COL_RADAR_BDR, 1, 8);
    lv_obj_set_style_clip_corner(radar, true, LV_PART_MAIN);

    make_line(radar, kGridV1, 2, COL_GRID_MINOR, 1, false);
    make_line(radar, kGridV3, 2, COL_GRID_MINOR, 1, false);
    make_line(radar, kGridH1, 2, COL_GRID_MINOR, 1, false);
    make_line(radar, kGridH3, 2, COL_GRID_MINOR, 1, false);
    make_line(radar, kAxisV, 2, COL_GRID_AXIS, 1, false);
    make_line(radar, kAxisH, 2, COL_GRID_AXIS, 1, false);

    g_radar_scale_label = make_label(radar, "48 in", &lv_font_montserrat_10, COL_DIM);
    lv_obj_set_pos(g_radar_scale_label, 6, 3);

    g_trail_line = make_line(radar, g_trail_px, 2, COL_CYAN, 2, true);
    lv_obj_add_flag(g_trail_line, LV_OBJ_FLAG_HIDDEN);

    g_arrow_px[0] = {RADAR_CENTER, RADAR_CENTER};
    g_arrow_px[1] = {RADAR_CENTER, RADAR_CENTER - 13};
    g_robot_arrow = make_line(radar, g_arrow_px, 2, COL_AMBER, 3, true);

    g_robot_dot = lv_obj_create(radar);
    lv_obj_set_size(g_robot_dot, 10, 10);
    lv_obj_set_pos(g_robot_dot, RADAR_CENTER - 5, RADAR_CENTER - 5);
    style_flat_box(g_robot_dot, COL_TEXT, COL_CYAN, 2, LV_RADIUS_CIRCLE);

    // 3b. Heading Compass Card (72x132 at x=400, y=34)
    lv_obj_t* compass = lv_obj_create(scr);
    lv_obj_set_pos(compass, 400, 34);
    lv_obj_set_size(compass, 72, 132);
    style_flat_box(compass, COL_CARD, COL_BORDER, 1, 8);

    lv_obj_t* comp_title = make_label(compass, "COMPASS", &lv_font_montserrat_10, COL_MUTED);
    lv_obj_align(comp_title, LV_ALIGN_TOP_MID, 0, 5);

    g_compass_arc = lv_arc_create(compass);
    lv_obj_set_pos(g_compass_arc, 7, 22);
    lv_obj_set_size(g_compass_arc, 58, 58);
    lv_arc_set_mode(g_compass_arc, LV_ARC_MODE_NORMAL);
    lv_arc_set_bg_angles(g_compass_arc, 0, 360);
    lv_arc_set_rotation(g_compass_arc, 270);
    lv_arc_set_range(g_compass_arc, 0, 360);
    lv_arc_set_value(g_compass_arc, 0);
    lv_obj_remove_flag(g_compass_arc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_pad_all(g_compass_arc, 0, LV_PART_MAIN);
    lv_obj_set_style_arc_color(g_compass_arc, lv_color_hex(COL_ARC_BG), LV_PART_MAIN);
    lv_obj_set_style_arc_width(g_compass_arc, 5, LV_PART_MAIN);
    lv_obj_set_style_arc_rounded(g_compass_arc, false, LV_PART_MAIN);
    lv_obj_set_style_arc_color(g_compass_arc, lv_color_hex(COL_AMBER), LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(g_compass_arc, 5, LV_PART_INDICATOR);
    lv_obj_set_style_arc_rounded(g_compass_arc, true, LV_PART_INDICATOR);
    lv_obj_set_style_opa(g_compass_arc, LV_OPA_TRANSP, LV_PART_KNOB);

    g_needle_px[0] = {COMPASS_CX, COMPASS_CY};
    g_needle_px[1] = {COMPASS_CX, COMPASS_CY - static_cast<int32_t>(COMPASS_NEEDLE_R)};
    g_compass_needle = make_line(compass, g_needle_px, 2, COL_AMBER, 3, true);

    lv_obj_t* hub = lv_obj_create(compass);
    lv_obj_set_pos(hub, COMPASS_CX - 3, COMPASS_CY - 3);
    lv_obj_set_size(hub, 6, 6);
    style_flat_box(hub, COL_TEXT, COL_TEXT, 0, LV_RADIUS_CIRCLE);

    g_compass_deg_label = make_label(compass, "000 deg", &lv_font_montserrat_14, COL_AMBER);
    lv_obj_align(g_compass_deg_label, LV_ALIGN_TOP_MID, 0, 88);

    g_compass_dist_label = make_label(compass, "R:0.0\"", &lv_font_montserrat_12, COL_MUTED);
    lv_obj_align(g_compass_dist_label, LV_ALIGN_TOP_MID, 0, 108);

    // 3c. Raw Sensors / Battery Strip (210x27 at x=262, y=171)
    lv_obj_t* raw_card = lv_obj_create(scr);
    lv_obj_set_pos(raw_card, 262, 171);
    lv_obj_set_size(raw_card, 210, 27);
    style_flat_box(raw_card, COL_CARD, COL_BORDER, 1, 6);

    g_raw_label = make_label(raw_card, "L:+0.0 R:+0.0 BAT:--%", &lv_font_montserrat_12, COL_TEXT_SOFT);
    lv_obj_align(g_raw_label, LV_ALIGN_LEFT_MID, 8, 0);

    // 4. Bottom Action Button Bar (4 x 110x30 at y=204)
    make_button(scr, 8,   204, 110, 30, "ZERO POSE", COL_BTN_ZERO, COL_BTN_ZERO_PR, btn_zero_cb);
    make_button(scr, 126, 204, 110, 30, "CLEAR",     COL_BTN_CLR,  COL_BTN_CLR_PR,  btn_clear_cb);
    make_button(scr, 244, 204, 110, 30, "ZOOM: 48\"", COL_BTN_ZOOM, COL_BTN_ZOOM_PR, btn_zoom_cb, &g_zoom_btn_label);
    make_button(scr, 362, 204, 110, 30, "RECAL",     COL_BTN_REC,  COL_BTN_REC_PR,  btn_recal_cb);

    update_zoom_labels();
    lv_timer_create(refresh_ui_timer_cb, 50, nullptr);
}

void init_ui_timer_cb(lv_timer_t*) {
    build_ui();
}

} // namespace

void start(const Callbacks& callbacks) {
    if (g_started.exchange(true)) {
        return;
    }
    g_callbacks = callbacks;
    lv_timer_t* t = lv_timer_create(init_ui_timer_cb, 10, nullptr);
    lv_timer_set_repeat_count(t, 1);
}

void publish(const OdomSnapshot& snapshot) {
    g_data_mutex.lock();
    g_snapshot = snapshot;
    g_data_mutex.unlock();
}

void request_clear_trail() {
    g_clear_trail_req.store(true);
}

} // namespace odom_gui
