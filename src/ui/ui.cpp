#include "ui/ui.hpp"

#include "autonomous/autonomous.hpp"
#include "beta/field_coordinates.hpp"
#include "liblvgl/lvgl.h"
#include "robot.hpp"
#include "autonomous/auton_selector.hpp"
#include "ui/pose_history.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <vector>

namespace brain_ui {
namespace {

namespace palette {
constexpr lv_color_t rgb(const std::uint32_t hex) {
    return LV_COLOR_MAKE(static_cast<std::uint8_t>(hex >> 16), static_cast<std::uint8_t>(hex >> 8),
                         static_cast<std::uint8_t>(hex));
}

constexpr auto BACKGROUND = rgb(0x071018);
constexpr auto SURFACE = rgb(0x101C27);
constexpr auto INSET_SURFACE = rgb(0x111F2A);
constexpr auto ACCENT_SURFACE = rgb(0x183D4A);
constexpr auto BORDER = rgb(0x31485C);
constexpr auto TEXT = rgb(0xF2F7FA);
constexpr auto MUTED = rgb(0xA8B9C9);
constexpr auto ACCENT = rgb(0x19D3E6);
constexpr auto SUCCESS = rgb(0x42D392);
constexpr auto WARNING = rgb(0xFFBC66);
constexpr auto ERROR = rgb(0xFF5A67);
constexpr auto CONFIRM = rgb(0x176B50);
constexpr auto UNCONFIRMED = rgb(0xC77A00);
constexpr auto RED_IDLE = rgb(0x54242D);
constexpr auto RED_ACTIVE = rgb(0xA62F40);
constexpr auto BLUE_IDLE = rgb(0x183A70);
constexpr auto BLUE_ACTIVE = rgb(0x245BC7);
constexpr auto GRID = rgb(0x243645);
constexpr auto GRID_CENTER = rgb(0x536B7B);
constexpr auto GOAL = rgb(0xD5B574);
constexpr auto ROBOT = rgb(0xFFFFFF);
}  // namespace palette

constexpr int SPACE = 8;
constexpr int HALF_SPACE = SPACE / 2;
constexpr int TOUCH_SIZE = 48;
constexpr int SCREEN_WIDTH = LV_HOR_RES_MAX;
constexpr int SCREEN_HEIGHT = LV_VER_RES_MAX;
constexpr int CONTENT_WIDTH = SCREEN_WIDTH - 2 * SPACE;
constexpr int CONTENT_BOTTOM = SCREEN_HEIGHT - TOUCH_SIZE - SPACE;
constexpr int ACTION_Y = CONTENT_BOTTOM - TOUCH_SIZE;
constexpr int TELEMETRY_ROW = 3 * SPACE;
constexpr int DETAIL_TEXT_X = SPACE + TOUCH_SIZE + SPACE;
constexpr int DETAIL_TEXT_WIDTH = SCREEN_WIDTH - SPACE - DETAIL_TEXT_X;
constexpr int DETAIL_BODY_Y = SPACE + TOUCH_SIZE + HALF_SPACE;
constexpr int ROUTE_COLS = 3;
constexpr int ROUTE_ROWS = 2;
constexpr int ROUTE_WIDTH = (CONTENT_WIDTH - (ROUTE_COLS - 1) * SPACE) / ROUTE_COLS;
constexpr int FIELD_PIXELS = 160;

constexpr std::uint32_t UI_REFRESH_MS = 200;
constexpr std::uint32_t TELEMETRY_REFRESH_MS = 250;

struct MotorStatus {
    bool installed = false;
    double temperature = 0.0;
    double rpm = 0.0;
    double current = 0.0;
};

struct TelemetrySnapshot {
    bool ready = false;
    std::uint32_t timestampMs = 0;
    double batteryPercent = 0.0;
    double batteryTemperature = 0.0;
    double batteryVoltage = 0.0;
    double batteryCurrent = 0.0;
    double batteryPower = 0.0;
    lemlib::Pose pose{0, 0, 0};
    bool motorsHealthy = true;
    unsigned motorFaultCount = 0;
    std::vector<MotorStatus> motors;
    bool controllerConnected = false;
    bool fieldConnected = false;
};

struct UiObjects {
    lv_obj_t* routeButtons[ROUTE_ROWS * ROUTE_COLS]{};
    lv_obj_t* routeStatus = nullptr;
    lv_obj_t* confirmButton = nullptr;
    lv_obj_t* confirmLabel = nullptr;
    lv_obj_t* statusMode = nullptr;
    lv_obj_t* statusAuton = nullptr;
    lv_obj_t* statusBattery = nullptr;
    lv_obj_t* statusBatteryDetail = nullptr;
    lv_obj_t* statusConnections = nullptr;
    lv_obj_t* statusMotors = nullptr;
    lv_obj_t* statusPose = nullptr;
    lv_obj_t* statusOverview = nullptr;
    lv_obj_t* motorPage = nullptr;
    std::vector<lv_obj_t*> motorLabels;
    lv_obj_t* fieldPage = nullptr;
    lv_obj_t* fieldMap = nullptr;
    lv_obj_t* fieldX = nullptr;
    lv_obj_t* fieldY = nullptr;
    lv_obj_t* fieldHeading = nullptr;
    lv_obj_t* fieldTime = nullptr;
    lv_obj_t* fieldState = nullptr;
    lv_obj_t* historyPage = nullptr;
    lv_obj_t* historyTable = nullptr;
    lv_obj_t* historySummary = nullptr;
};

TelemetrySnapshot telemetry;
pros::Mutex telemetryMutex;
pros::Task* telemetryTaskHandle = nullptr;
std::optional<AutonSelector> selectionModel;
UiObjects ui;
PoseHistory poseHistory;
PoseSample currentPose{};
bool poseReady = false;

void updateLabel(lv_obj_t* label, const char* text) {
    const char* previous = lv_label_get_text(label);
    if (!previous || std::strcmp(previous, text) != 0) lv_label_set_text(label, text);
}

template <typename... Args>
void updateLabel(lv_obj_t* label, const char* format, Args... args) {
    // The bundled LVGL formatter does not support floating-point arguments.
    char text[128];
    std::snprintf(text, sizeof(text), format, args...);
    updateLabel(label, text);
}

void updateTextColor(lv_obj_t* label, lv_color_t textColor) {
    if (!lv_color_eq(lv_obj_get_style_text_color(label, 0), textColor))
        lv_obj_set_style_text_color(label, textColor, 0);
}

const char* competitionMode() {
    if (pros::competition::is_disabled()) return "DISABLED";
    if (pros::competition::is_autonomous()) return "AUTONOMOUS";
    return "DRIVER";
}

lv_obj_t* createLabel(lv_obj_t* parent, int x, int y, int width, lv_color_t textColor = palette::TEXT,
                      const lv_font_t* font = &lv_font_montserrat_16) {
    lv_obj_t* label = lv_label_create(parent);
    lv_obj_set_pos(label, x, y);
    lv_obj_set_width(label, width);
    lv_label_set_long_mode(label, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_color(label, textColor, 0);
    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_line_space(label, 0, 0);
    return label;
}

void setBackground(lv_obj_t* object, lv_color_t background) {
    lv_obj_set_style_bg_color(object, background, 0);
    lv_obj_set_style_bg_opa(object, LV_OPA_COVER, 0);
}

lv_obj_t* createButton(lv_obj_t* parent, int x, int y, int width, lv_color_t background = palette::SURFACE) {
    lv_obj_t* button = lv_button_create(parent);
    lv_obj_set_pos(button, x, y);
    lv_obj_set_size(button, width, TOUCH_SIZE);
    setBackground(button, background);
    lv_obj_set_style_radius(button, 6, 0);
    lv_obj_set_style_border_width(button, 1, 0);
    lv_obj_set_style_border_color(button, palette::BORDER, 0);
    lv_obj_set_style_shadow_width(button, 0, 0);
    lv_obj_set_style_pad_all(button, 0, 0);
    lv_obj_set_style_text_color(button, palette::TEXT, 0);
    return button;
}

lv_obj_t* createButtonLabel(lv_obj_t* button, const char* text) {
    lv_obj_t* label = lv_label_create(button);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_16, 0);
    lv_obj_center(label);
    return label;
}

void createDetailHeader(lv_obj_t* page, lv_event_cb_t backClicked, const char* title) {
    lv_obj_t* back = createButton(page, SPACE, SPACE, TOUCH_SIZE);
    lv_obj_add_event_cb(back, backClicked, LV_EVENT_CLICKED, nullptr);
    createButtonLabel(back, LV_SYMBOL_LEFT);
    lv_label_set_text(createLabel(page, DETAIL_TEXT_X, SPACE, DETAIL_TEXT_WIDTH,
                                 palette::TEXT, &lv_font_montserrat_20), title);
}

void stylePage(lv_obj_t* page) {
    lv_obj_set_size(page, lv_pct(100), lv_pct(100));
    lv_obj_set_style_pad_all(page, 0, 0);
    lv_obj_set_style_border_width(page, 0, 0);
    lv_obj_set_style_radius(page, 0, 0);
    setBackground(page, palette::BACKGROUND);
    lv_obj_remove_flag(page, LV_OBJ_FLAG_SCROLLABLE);
}

void drawField(lv_event_t* event) {
    lv_area_t bounds;
    lv_obj_get_coords(lv_event_get_target_obj(event), &bounds);
    lv_layer_t* layer = lv_event_get_layer(event);
    const auto screenPoint = [&](float x, float y) {
        const auto [pixelX, pixelY] = projectToField(x, y, FIELD_PIXELS - 1);
        return lv_point_precise_t{static_cast<lv_value_precise_t>(bounds.x1 + pixelX),
                                  static_cast<lv_value_precise_t>(bounds.y1 + pixelY)};
    };
    const auto line = [&](float x1, float y1, float x2, float y2,
                          lv_color_t stroke, int width) {
        const auto start = screenPoint(x1, y1);
        const auto end = screenPoint(x2, y2);
        if (start.x == end.x && start.y == end.y) return;
        lv_draw_line_dsc_t dsc;
        lv_draw_line_dsc_init(&dsc);
        dsc.color = stroke;
        dsc.width = width;
        dsc.p1 = start;
        dsc.p2 = end;
        lv_draw_line(layer, &dsc);
    };

    for (int index = 1; index < 6; ++index) {
        const float offset = -FIELD_HALF_IN + index * (2 * FIELD_HALF_IN / 6);
        const lv_color_t stroke = index == 3 ? palette::GRID_CENTER : palette::GRID;
        line(offset, -FIELD_HALF_IN, offset, FIELD_HALF_IN, stroke, 1);
        line(-FIELD_HALF_IN, offset, FIELD_HALF_IN, offset, stroke, 1);
    }

    // Appendix A goal centers, translated from corner origin to center origin.
    for (const auto& [tagId, x, y] : field::TAG_ANCHORS) {
        const auto point = screenPoint(x, y);
        const lv_area_t area{static_cast<int>(point.x) - 3, static_cast<int>(point.y) - 3,
                             static_cast<int>(point.x) + 3, static_cast<int>(point.y) + 3};
        lv_draw_rect_dsc_t dsc;
        lv_draw_rect_dsc_init(&dsc);
        dsc.bg_color = palette::GOAL;
        dsc.radius = 1;
        lv_draw_rect(layer, &dsc, &area);
    }

    for (std::size_t index = 1; index < poseHistory.size(); ++index) {
        const auto& previous = poseHistory.at(index - 1).pose;
        const auto& sample = poseHistory.at(index).pose;
        if (previous.x == sample.x && previous.y == sample.y) continue;
        if (!insideField(previous) || !insideField(sample)) continue;
        line(previous.x, previous.y, sample.x, sample.y, palette::ACCENT, 2);
    }
    if (!poseReady || !insideField(currentPose.pose)) return;

    const auto [forwardX, forwardY] = headingVector(currentPose.pose.theta);
    const auto center = screenPoint(currentPose.pose.x, currentPose.pose.y);
    const auto arrowPoint = [&](float ahead, float sideways) {
        return lv_point_precise_t{
            static_cast<lv_value_precise_t>(center.x + forwardX * ahead - forwardY * sideways),
            static_cast<lv_value_precise_t>(center.y + forwardY * ahead + forwardX * sideways)};
    };
    const lv_point_precise_t arrow[] = {
        arrowPoint(9, 0), arrowPoint(-5, 5), arrowPoint(-5, -5), arrowPoint(9, 0)};
    for (int index = 1; index < 4; ++index) {
        lv_draw_line_dsc_t dsc;
        lv_draw_line_dsc_init(&dsc);
        dsc.color = palette::ROBOT;
        dsc.width = 2;
        dsc.p1 = arrow[index - 1];
        dsc.p2 = arrow[index];
        lv_draw_line(layer, &dsc);
    }
}

void historyClicked(lv_event_t* event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;
    const bool showHistory = lv_event_get_user_data(event) != nullptr;
    if (!showHistory) {
        lv_obj_add_flag(ui.historyPage, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(ui.fieldPage, LV_OBJ_FLAG_HIDDEN);
        return;
    }

    // Freeze the displayed log while browsing; live recording continues.
    lv_table_set_row_count(ui.historyTable, poseHistory.size() + 1);
    constexpr const char* headers[] = {"Uptime", "X (in)", "Y (in)", "Heading"};
    for (int col = 0; col < 4; ++col)
        lv_table_set_cell_value(ui.historyTable, 0, col, headers[col]);
    char text[48];
    for (std::size_t index = 0; index < poseHistory.size(); ++index) {
        const auto& sample = poseHistory.at(poseHistory.size() - index - 1);
        const unsigned seconds = sample.timestampMs / 1000;
        std::snprintf(text, sizeof(text), "%u:%02u.%u", seconds / 60, seconds % 60,
                      static_cast<unsigned>((sample.timestampMs % 1000) / 100));
        lv_table_set_cell_value(ui.historyTable, index + 1, 0, text);
        const float values[] = {sample.pose.x, sample.pose.y, sample.pose.theta};
        for (int col = 0; col < 3; ++col) {
            std::snprintf(text, sizeof(text), "%.1f", values[col]);
            lv_table_set_cell_value(ui.historyTable, index + 1, col + 1, text);
        }
    }
    if (poseHistory.size()) {
        lv_label_set_text_fmt(ui.historySummary, "%u samples | newest first | RAM only",
                              static_cast<unsigned>(poseHistory.size()));
    } else {
        lv_label_set_text(ui.historySummary, "Waiting for first valid odometry sample");
    }
    lv_obj_scroll_to_y(ui.historyTable, 0, LV_ANIM_OFF);
    lv_obj_add_flag(ui.fieldPage, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(ui.historyPage, LV_OBJ_FLAG_HIDDEN);
}

lv_color_t routeColor(int index, bool selected = false) {
    if (autonRoutes[index].alliance == AllianceColor::RED) return selected ? palette::RED_ACTIVE : palette::RED_IDLE;
    return selected ? palette::BLUE_ACTIVE : palette::BLUE_IDLE;
}

void refreshAutonUi() {
    if (!selectionModel.has_value()) return;

    const bool editing = selectionModel->editingAllowed();
    const bool confirmed = selectionModel->isConfirmed();
    const bool canSelect = editing && !confirmed;
    const int selected = selectionModel->selectedIndex();
    const bool hasRoute = selected >= 0 && selected < NUM_AUTONS;

    for (int index = 0; index < NUM_AUTONS && index < ROUTE_ROWS * ROUTE_COLS; ++index) {
        lv_obj_t* button = ui.routeButtons[index];
        if (button == nullptr) continue;

        const bool isSelected = index == selected;
        const auto border = isSelected ? (confirmed ? palette::SUCCESS : palette::ACCENT) : palette::BORDER;
        lv_obj_set_style_bg_color(button, canSelect ? routeColor(index, isSelected) : palette::SURFACE, 0);
        lv_obj_set_style_border_width(button, isSelected ? 3 : 1, 0);
        lv_obj_set_style_border_color(button, border, 0);
        lv_obj_set_style_text_color(button, canSelect ? palette::TEXT : palette::MUTED, 0);

        if (canSelect) {
            lv_obj_remove_state(button, LV_STATE_DISABLED);
        } else {
            lv_obj_add_state(button, LV_STATE_DISABLED);
        }
    }

    if (hasRoute) {
        lv_label_set_text_fmt(ui.routeStatus, "%s: %s  |  %s", confirmed ? "CONFIRMED" : "SELECTED",
                              autonRoutes[selected].name, competitionMode());
        lv_label_set_text(ui.confirmLabel, confirmed ? "UNCONFIRM ROUTE" : "CONFIRM ROUTE");
        updateTextColor(ui.routeStatus, confirmed ? palette::SUCCESS : palette::ACCENT);
        updateTextColor(ui.confirmLabel, confirmed ? palette::TEXT : palette::BACKGROUND);
        lv_obj_set_style_bg_color(ui.confirmButton, confirmed ? palette::CONFIRM : palette::UNCONFIRMED, 0);
    } else {
        lv_label_set_text(ui.routeStatus, "NO AUTON ROUTES");
        lv_label_set_text(ui.confirmLabel, "UNAVAILABLE");
    }

    if (editing && hasRoute) {
        lv_obj_remove_state(ui.confirmButton, LV_STATE_DISABLED);
    } else {
        lv_obj_add_state(ui.confirmButton, LV_STATE_DISABLED);
    }
}

void routeClicked(lv_event_t* event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED || !selectionModel.has_value()) return;
    if (!pros::competition::is_disabled()) {
        selectionModel->setEditingAllowed(false);
        refreshAutonUi();
        return;
    }
    const auto rawIndex = reinterpret_cast<std::intptr_t>(lv_event_get_user_data(event));
    if (selectionModel->select(static_cast<int>(rawIndex))) {
        autonSelection.store(selectionModel->selectedIndex());
        refreshAutonUi();
    }
}

void confirmClicked(lv_event_t* event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED || !selectionModel.has_value()) return;
    if (!pros::competition::is_disabled()) {
        selectionModel->setEditingAllowed(false);
        refreshAutonUi();
        return;
    }
    if (selectionModel->toggleConfirmation()) refreshAutonUi();
}

void motorPageClicked(lv_event_t* event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;
    const bool showMotors = lv_event_get_user_data(event) != nullptr;
    if (showMotors) {
        lv_obj_add_flag(ui.statusOverview, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(ui.motorPage, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(ui.motorPage, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(ui.statusOverview, LV_OBJ_FLAG_HIDDEN);
    }
}

void telemetryTask(void*) {
    TelemetrySnapshot next;
    next.motors.resize(NUM_MOTORS);
    while (true) {
        next.batteryVoltage = pros::battery::get_voltage() / 1000.0;
        next.batteryCurrent = pros::battery::get_current() / 1000.0;
        next.batteryPower = next.batteryVoltage * next.batteryCurrent;
        next.batteryPercent = pros::battery::get_capacity();
        next.batteryTemperature = pros::battery::get_temperature();
        next.controllerConnected = controller.is_connected();
        next.fieldConnected = pros::competition::is_connected();

        next.pose = robot.chassis.getPose();
        next.timestampMs = pros::millis();
        next.ready = std::isfinite(next.pose.x) && std::isfinite(next.pose.y) && std::isfinite(next.pose.theta);

        next.motorsHealthy = true;
        next.motorFaultCount = 0;
        for (int index = 0; index < NUM_MOTORS; ++index) {
            const MotorEntry& entry = motors[index];
            pros::Motor motor(entry.port);
            const bool disconnected = !motor.is_installed();
            const double temperature = disconnected ? 0.0 : motor.get_temperature();
            next.motors[index] = {!disconnected, temperature,
                                  disconnected ? 0.0 : motor.get_actual_velocity(),
                                  disconnected ? 0.0 : motor.get_current_draw() / 1000.0};
            const bool overheated = !disconnected && temperature >= MOTOR_OVERHEAT_THRESHOLD;
            if (!disconnected && !overheated) continue;

            next.motorsHealthy = false;
            ++next.motorFaultCount;
        }

        telemetryMutex.take();
        telemetry = next;
        telemetryMutex.give();
        pros::delay(TELEMETRY_REFRESH_MS);
    }
}

void refreshOverview(const TelemetrySnapshot& snapshot, const char* mode) {
    const int selected = selectionModel->selectedIndex();
    updateLabel(ui.statusMode, mode);
    updateLabel(ui.statusAuton, "Route: %s",
                selected >= 0 && selected < NUM_AUTONS ? autonRoutes[selected].name : "NONE");
    updateLabel(ui.statusBattery, "%.0f%%   %.2f V", snapshot.batteryPercent, snapshot.batteryVoltage);
    updateLabel(ui.statusBatteryDetail, "%.2f A   %.1f W   %.0f C", snapshot.batteryCurrent,
                snapshot.batteryPower, snapshot.batteryTemperature);
    updateLabel(ui.statusConnections, "Controller: %s    Field: %s",
                snapshot.controllerConnected ? "LINKED" : "OFFLINE",
                snapshot.fieldConnected ? "LINKED" : "LOCAL");
    if (snapshot.motors.empty()) {
        updateLabel(ui.statusMotors, "Motors: scanning  " LV_SYMBOL_RIGHT);
    } else if (snapshot.motorsHealthy) {
        updateLabel(ui.statusMotors, "Motors: all connected  " LV_SYMBOL_RIGHT);
    } else {
        updateLabel(ui.statusMotors, "Motors: %u faults  " LV_SYMBOL_RIGHT, snapshot.motorFaultCount);
    }
    updateTextColor(ui.statusMotors, snapshot.motorsHealthy ? palette::SUCCESS : palette::ERROR);
    updateLabel(ui.statusPose, "X %.1f in   Y %.1f in   H %.1f deg",
                snapshot.pose.x, snapshot.pose.y, snapshot.pose.theta);
}

void refreshMotors(const TelemetrySnapshot& snapshot) {
    for (std::size_t index = 0; index < ui.motorLabels.size(); ++index) {
        lv_obj_t* label = ui.motorLabels[index];
        const MotorEntry& entry = motors[index];
        if (index >= snapshot.motors.size()) {
            updateLabel(label, "P%02d %s: SCANNING", entry.port, entry.name);
            continue;
        }
        const MotorStatus& motor = snapshot.motors[index];
        const bool overheated = motor.installed && motor.temperature >= MOTOR_OVERHEAT_THRESHOLD;
        if (motor.installed) {
            updateLabel(label, "P%02d %s  %.0f C  %s\n%.0f rpm   %.2f A",
                        entry.port, entry.name, motor.temperature, overheated ? "HOT" : "OK",
                        motor.rpm, motor.current);
        } else {
            updateLabel(label, "P%02d %s\nDISCONNECTED", entry.port, entry.name);
        }
        updateTextColor(label, !motor.installed || overheated ? palette::ERROR : palette::SUCCESS);
    }
}

void refreshField(bool redrawMap) {
    const bool stale = poseReady && pros::millis() - currentPose.timestampMs > 1500;
    const bool onField = poseReady && insideField(currentPose.pose);
    if (poseReady) {
        updateLabel(ui.fieldX, "%.1f", currentPose.pose.x);
        updateLabel(ui.fieldY, "%.1f", currentPose.pose.y);
        updateLabel(ui.fieldHeading, "Heading   %.1f deg", currentPose.pose.theta);
    } else {
        updateLabel(ui.fieldX, "--");
        updateLabel(ui.fieldY, "--");
        updateLabel(ui.fieldHeading, "Heading   --");
    }
    const unsigned seconds = currentPose.timestampMs / 1000;
    updateLabel(ui.fieldTime, "Uptime   %u:%02u", seconds / 60, seconds % 60);
    updateLabel(ui.fieldState, !poseReady ? "Waiting for odometry" : stale ? "Pose data stale" :
                !onField ? "Pose outside field" : "Odometry estimate");
    updateTextColor(ui.fieldState, stale || !onField ? palette::WARNING : palette::ACCENT);
    if (redrawMap) lv_obj_invalidate(ui.fieldMap);
}

void refreshUi(lv_timer_t*) {
    if (!selectionModel.has_value()) return;

    const bool editing = pros::competition::is_disabled();
    const char* mode = competitionMode();
    static const char* lastMode = "";
    if (selectionModel->editingAllowed() != editing || std::strcmp(mode, lastMode) != 0) {
        selectionModel->setEditingAllowed(editing);
        refreshAutonUi();
        lastMode = mode;
    }

    static TelemetrySnapshot snapshot;
    telemetryMutex.take();
    snapshot = telemetry;
    telemetryMutex.give();

    const PoseSample nextPose{snapshot.timestampMs, snapshot.pose};
    const bool poseChanged = poseReady != snapshot.ready ||
        (snapshot.ready && (nextPose.pose.x != currentPose.pose.x || nextPose.pose.y != currentPose.pose.y ||
                            nextPose.pose.theta != currentPose.pose.theta));
    poseReady = snapshot.ready;
    currentPose = nextPose;
    const bool trailChanged = poseReady && poseHistory.append(currentPose);

    if (lv_obj_is_visible(ui.statusOverview)) refreshOverview(snapshot, mode);
    if (lv_obj_is_visible(ui.motorPage)) refreshMotors(snapshot);
    if (lv_obj_is_visible(ui.fieldPage)) refreshField(poseChanged || trailChanged);
}

void createAutonTab(lv_obj_t* tab) {
    stylePage(tab);

    for (int index = 0; index < NUM_AUTONS && index < ROUTE_ROWS * ROUTE_COLS; ++index) {
        const int x = SPACE + (index % ROUTE_COLS) * (ROUTE_WIDTH + SPACE);
        const int y = SPACE + (index / ROUTE_COLS) * (TOUCH_SIZE + SPACE);
        lv_obj_t* button = createButton(tab, x, y, ROUTE_WIDTH, routeColor(index));
        ui.routeButtons[index] = button;
        lv_obj_add_event_cb(button, routeClicked, LV_EVENT_CLICKED,
                            reinterpret_cast<void*>(static_cast<std::intptr_t>(index)));
        createButtonLabel(button, autonRoutes[index].name);
    }

    constexpr int statusY = ROUTE_ROWS * (TOUCH_SIZE + SPACE) + HALF_SPACE;
    ui.routeStatus = createLabel(tab, SPACE, statusY, CONTENT_WIDTH, palette::TEXT, &lv_font_montserrat_14);
    ui.confirmButton = createButton(tab, SPACE, ACTION_Y, CONTENT_WIDTH, palette::CONFIRM);
    lv_obj_add_event_cb(ui.confirmButton, confirmClicked, LV_EVENT_CLICKED, nullptr);
    ui.confirmLabel = createButtonLabel(ui.confirmButton, "");
}

void createStatusTab(lv_obj_t* tab) {
    stylePage(tab);

    ui.statusOverview = lv_obj_create(tab);
    ui.motorPage = lv_obj_create(tab);
    stylePage(ui.statusOverview);
    stylePage(ui.motorPage);
    lv_obj_add_flag(ui.motorPage, LV_OBJ_FLAG_HIDDEN);

    constexpr int modeWidth = 160;
    constexpr int routeX = SPACE + modeWidth + SPACE;
    constexpr int batteryY = SPACE + TELEMETRY_ROW + HALF_SPACE;
    constexpr int batteryDetailY = batteryY + 4 * SPACE;
    lv_obj_t* overview = ui.statusOverview;
    ui.statusMode = createLabel(overview, SPACE, SPACE, modeWidth, palette::ACCENT);
    ui.statusAuton = createLabel(overview, routeX, SPACE, SCREEN_WIDTH - SPACE - routeX);
    ui.statusBattery = createLabel(overview, SPACE, batteryY, CONTENT_WIDTH, palette::TEXT, &lv_font_montserrat_24);
    ui.statusBatteryDetail = createLabel(overview, SPACE, batteryDetailY, CONTENT_WIDTH, palette::MUTED);
    ui.statusConnections = createLabel(overview, SPACE, batteryDetailY + TELEMETRY_ROW, CONTENT_WIDTH,
                                       palette::MUTED, &lv_font_montserrat_14);
    ui.statusPose = createLabel(overview, SPACE, batteryDetailY + 2 * TELEMETRY_ROW, CONTENT_WIDTH,
                                palette::TEXT, &lv_font_montserrat_14);

    lv_obj_t* motorLink = createButton(overview, SPACE, ACTION_Y, CONTENT_WIDTH);
    ui.statusMotors = createLabel(motorLink, SPACE, 0, CONTENT_WIDTH - 2 * SPACE, palette::SUCCESS);
    lv_obj_align(ui.statusMotors, LV_ALIGN_LEFT_MID, SPACE, 0);
    lv_obj_add_event_cb(motorLink, motorPageClicked, LV_EVENT_CLICKED, ui.motorPage);

    createDetailHeader(ui.motorPage, motorPageClicked, "Motor health");
    lv_obj_t* subtitle = createLabel(ui.motorPage, DETAIL_TEXT_X, SPACE + TELEMETRY_ROW, DETAIL_TEXT_WIDTH,
                                    palette::MUTED, &lv_font_montserrat_14);
    lv_label_set_text_fmt(subtitle, "Temperature / speed / current  |  Hot >= %d C", MOTOR_OVERHEAT_THRESHOLD);

    ui.motorLabels.resize(NUM_MOTORS);
    constexpr int columnWidth = (CONTENT_WIDTH - SPACE) / 2;
    const int rows = (NUM_MOTORS + 1) / 2;
    const int motorRow = 2 * lv_font_get_line_height(&lv_font_montserrat_14);
    for (int index = 0; index < NUM_MOTORS; ++index) {
        const int x = SPACE + (index / rows) * (columnWidth + SPACE);
        const int y = DETAIL_BODY_Y + (index % rows) * motorRow;
        ui.motorLabels[index] = createLabel(ui.motorPage, x, y, columnWidth, palette::MUTED,
                                            &lv_font_montserrat_14);
    }
}

void createFieldTab(lv_obj_t* tab) {
    stylePage(tab);
    ui.fieldPage = lv_obj_create(tab);
    ui.historyPage = lv_obj_create(tab);
    stylePage(ui.fieldPage);
    stylePage(ui.historyPage);
    lv_obj_add_flag(ui.historyPage, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t* field = ui.fieldPage;
    ui.fieldMap = lv_obj_create(field);
    lv_obj_set_pos(ui.fieldMap, SPACE, SPACE);
    lv_obj_set_size(ui.fieldMap, FIELD_PIXELS, FIELD_PIXELS);
    lv_obj_set_style_pad_all(ui.fieldMap, 0, 0);
    lv_obj_set_style_radius(ui.fieldMap, 0, 0);
    setBackground(ui.fieldMap, palette::INSET_SURFACE);
    lv_obj_set_style_border_color(ui.fieldMap, palette::MUTED, 0);
    lv_obj_set_style_border_width(ui.fieldMap, 1, 0);
    lv_obj_remove_flag(ui.fieldMap, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(ui.fieldMap, drawField, LV_EVENT_DRAW_MAIN, nullptr);

    lv_obj_t* caption = createLabel(field, SPACE, SPACE + FIELD_PIXELS + HALF_SPACE, FIELD_PIXELS,
                                    palette::MUTED, &lv_font_montserrat_14);
    lv_label_set_text(caption, "Center (0,0) | +Y up");

    constexpr int detailsX = SPACE + FIELD_PIXELS + SPACE;
    constexpr int detailsWidth = SCREEN_WIDTH - SPACE - detailsX;
    constexpr int coordinateWidth = (detailsWidth - SPACE) / 2;
    constexpr int yColumnX = detailsX + coordinateWidth + SPACE;
    constexpr int coordinateY = 3 * SPACE + HALF_SPACE;
    constexpr int headingY = 8 * SPACE;
    lv_label_set_text(createLabel(field, detailsX, SPACE, coordinateWidth, palette::MUTED), "X / inches");
    lv_label_set_text(createLabel(field, yColumnX, SPACE, coordinateWidth, palette::MUTED), "Y / inches");
    ui.fieldX = createLabel(field, detailsX, coordinateY, coordinateWidth, palette::TEXT, &lv_font_montserrat_24);
    ui.fieldY = createLabel(field, yColumnX, coordinateY, coordinateWidth, palette::TEXT, &lv_font_montserrat_24);
    ui.fieldHeading = createLabel(field, detailsX, headingY, detailsWidth);
    ui.fieldTime = createLabel(field, detailsX, headingY + TELEMETRY_ROW, detailsWidth, palette::MUTED);
    ui.fieldState = createLabel(field, detailsX, headingY + 2 * TELEMETRY_ROW, detailsWidth,
                                palette::ACCENT, &lv_font_montserrat_14);

    lv_obj_t* log = createButton(field, detailsX, ACTION_Y, detailsWidth, palette::ACCENT_SURFACE);
    lv_obj_add_event_cb(log, historyClicked, LV_EVENT_CLICKED, ui.historyPage);
    createButtonLabel(log, "POSITION LOG  " LV_SYMBOL_RIGHT);

    createDetailHeader(ui.historyPage, historyClicked, "Position history / last 2 min");
    ui.historySummary = createLabel(ui.historyPage, DETAIL_TEXT_X, SPACE + TELEMETRY_ROW, DETAIL_TEXT_WIDTH,
                                    palette::MUTED, &lv_font_montserrat_14);

    ui.historyTable = lv_table_create(ui.historyPage);
    lv_obj_set_pos(ui.historyTable, SPACE, DETAIL_BODY_Y);
    lv_obj_set_size(ui.historyTable, CONTENT_WIDTH, CONTENT_BOTTOM - DETAIL_BODY_Y);
    lv_obj_set_scroll_dir(ui.historyTable, LV_DIR_VER);
    constexpr int columns = 4;
    lv_table_set_column_count(ui.historyTable, columns);
    for (int col = 0; col < columns; ++col) lv_table_set_column_width(ui.historyTable, col, CONTENT_WIDTH / columns);
    setBackground(ui.historyTable, palette::BACKGROUND);
    lv_obj_set_style_border_width(ui.historyTable, 0, 0);
    lv_obj_set_style_pad_all(ui.historyTable, 0, 0);
    lv_obj_set_style_text_font(ui.historyTable, &lv_font_montserrat_14, LV_PART_ITEMS);
    lv_obj_set_style_text_color(ui.historyTable, palette::TEXT, LV_PART_ITEMS);
    lv_obj_set_style_bg_color(ui.historyTable, palette::INSET_SURFACE, LV_PART_ITEMS);
    lv_obj_set_style_border_color(ui.historyTable, palette::GRID, LV_PART_ITEMS);
    lv_obj_set_style_pad_ver(ui.historyTable, HALF_SPACE, LV_PART_ITEMS);
    lv_obj_set_style_pad_hor(ui.historyTable, SPACE, LV_PART_ITEMS);
}

}  // namespace

void initialize() {
    selectionModel.emplace(NUM_AUTONS, autonSelection.load());
    autonSelection.store(selectionModel->selectedIndex());

    lv_obj_t* screen = lv_screen_active();
    lv_obj_clean(screen);
    setBackground(screen, palette::BACKGROUND);

    lv_obj_t* tabs = lv_tabview_create(screen);
    lv_obj_set_size(tabs, lv_pct(100), lv_pct(100));
    setBackground(tabs, palette::BACKGROUND);
    lv_tabview_set_tab_bar_size(tabs, TOUCH_SIZE);

    lv_obj_t* tabBar = lv_tabview_get_tab_bar(tabs);
    setBackground(tabBar, palette::SURFACE);
    lv_obj_set_style_text_color(tabBar, palette::MUTED, 0);
    lv_obj_set_style_text_font(tabBar, &lv_font_montserrat_14, 0);

    createAutonTab(lv_tabview_add_tab(tabs, "AUTON"));
    createStatusTab(lv_tabview_add_tab(tabs, "OVERVIEW"));
    createFieldTab(lv_tabview_add_tab(tabs, "FIELD"));
    for (std::uint32_t index = 0; index < lv_obj_get_child_count(tabBar); ++index) {
        lv_obj_t* button = lv_obj_get_child(tabBar, index);
        setBackground(button, palette::SURFACE);
        lv_obj_set_style_radius(button, 0, 0);
        lv_obj_set_style_border_width(button, 0, 0);
        lv_obj_set_style_shadow_width(button, 0, 0);
        lv_obj_set_style_text_color(button, palette::MUTED, 0);
        lv_obj_set_style_bg_color(button, palette::ACCENT_SURFACE, LV_STATE_CHECKED);
        lv_obj_set_style_text_color(button, palette::ACCENT, LV_STATE_CHECKED);
    }

    refreshUi(nullptr);
    lv_timer_create(refreshUi, UI_REFRESH_MS, nullptr);

    telemetryTaskHandle = new pros::Task(telemetryTask, nullptr, "UI Telemetry");
    if (telemetryTaskHandle != nullptr) telemetryTaskHandle->set_priority(4);
}

}  // namespace brain_ui
