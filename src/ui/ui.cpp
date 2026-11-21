#include "ui/ui.hpp"

#include "autonomous/autonomous.hpp"
#include "field_coordinates.hpp"
#include "liblvgl/lvgl.h"
#include "robot.hpp"
#include "autonomous/auton_selector.hpp"
#include "ui/pose_history.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <vector>

namespace brain_ui {
namespace {

constexpr std::uint32_t UI_REFRESH_MS = 200;
constexpr std::uint32_t TELEMETRY_REFRESH_MS = 250;
constexpr int ROUTE_BUTTON_WIDTH = 148;
constexpr int ROUTE_BUTTON_HEIGHT = 52;
constexpr int FIELD_PIXELS = 168;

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
    lv_obj_t* routeButtons[6]{};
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

lv_color_t color(const std::uint32_t hex) { return lv_color_hex(hex); }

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

void setLabel(lv_obj_t* parent, lv_obj_t*& output, const int y, const lv_color_t textColor) {
    output = lv_label_create(parent);
    lv_obj_set_pos(output, 8, y);
    lv_obj_set_width(output, 448);
    lv_label_set_long_mode(output, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_color(output, textColor, 0);
    lv_obj_set_style_text_font(output, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_line_space(output, 0, 0);
}

void styleButton(lv_obj_t* button, const lv_color_t background) {
    lv_obj_set_style_bg_color(button, background, 0);
    lv_obj_set_style_bg_opa(button, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(button, 6, 0);
    lv_obj_set_style_border_width(button, 1, 0);
    lv_obj_set_style_border_color(button, color(0x31485C), 0);
    lv_obj_set_style_shadow_width(button, 0, 0);
    lv_obj_set_style_text_color(button, color(0xF2F7FA), 0);
}

void stylePage(lv_obj_t* page) {
    lv_obj_set_size(page, lv_pct(100), lv_pct(100));
    lv_obj_set_style_pad_all(page, 0, 0);
    lv_obj_set_style_border_width(page, 0, 0);
    lv_obj_set_style_radius(page, 0, 0);
    lv_obj_set_style_bg_color(page, color(0x071018), 0);
    lv_obj_set_style_bg_opa(page, LV_OPA_COVER, 0);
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
        const lv_color_t stroke = color(index == 3 ? 0x536B7B : 0x243645);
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
        dsc.bg_color = color(0xD5B574);
        dsc.radius = 1;
        lv_draw_rect(layer, &dsc, &area);
    }

    for (std::size_t index = 1; index < poseHistory.size(); ++index) {
        const auto& previous = poseHistory.at(index - 1).pose;
        const auto& sample = poseHistory.at(index).pose;
        if (previous.x == sample.x && previous.y == sample.y) continue;
        if (!insideField(previous) || !insideField(sample)) continue;
        line(previous.x, previous.y, sample.x, sample.y, color(0x19D3E6), 2);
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
        dsc.color = color(0xFFFFFF);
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

void refreshAutonUi() {
    if (!selectionModel.has_value()) return;

    const bool editing = selectionModel->editingAllowed();
    const int selected = selectionModel->selectedIndex();
    const int confirmed = selectionModel->confirmedIndex();

    for (int index = 0; index < NUM_AUTONS && index < 6; ++index) {
        lv_obj_t* button = ui.routeButtons[index];
        if (button == nullptr) continue;

        const bool redAlliance = autonRoutes[index].alliance == AllianceColor::RED;
        const lv_color_t idle = color(redAlliance ? 0x54242D : 0x183A70);
        const lv_color_t active = color(redAlliance ? 0xA62F40 : 0x245BC7);
        lv_obj_set_style_bg_color(button, index == selected ? active : idle, 0);
        lv_obj_set_style_border_width(button, index == selected ? 3 : 1, 0);
        lv_obj_set_style_border_color(button,
                                      index == confirmed ? color(0x42D392) : color(0x19D3E6), 0);

        if (editing) {
            lv_obj_remove_state(button, LV_STATE_DISABLED);
        } else {
            lv_obj_add_state(button, LV_STATE_DISABLED);
        }
    }

    if (confirmed >= 0 && confirmed < NUM_AUTONS) {
        if (selectionModel->hasPendingSelection()) {
            lv_label_set_text_fmt(ui.routeStatus, "PENDING: %s  |  %s", autonRoutes[selected].name, competitionMode());
            lv_label_set_text(ui.confirmLabel, "CONFIRM ROUTE");
            lv_obj_set_style_bg_color(ui.confirmButton, color(0xC77A00), 0);
        } else {
            lv_label_set_text_fmt(ui.routeStatus, "READY: %s  |  %s", autonRoutes[confirmed].name, competitionMode());
            lv_label_set_text(ui.confirmLabel, editing ? "ROUTE CONFIRMED" : competitionMode());
            lv_obj_set_style_bg_color(ui.confirmButton, color(0x176B50), 0);
        }
    } else {
        lv_label_set_text(ui.routeStatus, "NO AUTON ROUTES");
        lv_label_set_text(ui.confirmLabel, "UNAVAILABLE");
    }

    if (editing && selectionModel->hasPendingSelection()) {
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
    if (selectionModel->select(static_cast<int>(rawIndex))) refreshAutonUi();
}

void confirmClicked(lv_event_t* event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED || !selectionModel.has_value()) return;
    if (!pros::competition::is_disabled()) {
        selectionModel->setEditingAllowed(false);
        refreshAutonUi();
        return;
    }
    if (selectionModel->confirm()) {
        autonSelection = selectionModel->confirmedIndex();
        refreshAutonUi();
    }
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

        next.pose = chassis.getPose();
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
    const int confirmed = selectionModel->confirmedIndex();
    updateLabel(ui.statusMode, mode);
    updateLabel(ui.statusAuton, "Route: %s",
                confirmed >= 0 && confirmed < NUM_AUTONS ? autonRoutes[confirmed].name : "NONE");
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
    updateTextColor(ui.statusMotors, color(snapshot.motorsHealthy ? 0x42D392 : 0xFF5A67));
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
        updateTextColor(label, color(!motor.installed || overheated ? 0xFF5A67 : 0x42D392));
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
    updateTextColor(ui.fieldState, color(stale || !onField ? 0xFFBC66 : 0x19D3E6));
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

    for (int index = 0; index < NUM_AUTONS && index < 6; ++index) {
        lv_obj_t* button = lv_button_create(tab);
        ui.routeButtons[index] = button;
        lv_obj_set_size(button, ROUTE_BUTTON_WIDTH, ROUTE_BUTTON_HEIGHT);
        lv_obj_set_pos(button, 4 + (index % 3) * 154, 2 + (index / 3) * 56);
        styleButton(button, color(index < 3 ? 0x54242D : 0x183A70));
        lv_obj_add_event_cb(button, routeClicked, LV_EVENT_CLICKED,
                            reinterpret_cast<void*>(static_cast<std::intptr_t>(index)));

        lv_obj_t* label = lv_label_create(button);
        lv_label_set_text(label, autonRoutes[index].name);
        lv_obj_set_style_text_font(label, &lv_font_montserrat_16, 0);
        lv_obj_center(label);
    }

    ui.routeStatus = lv_label_create(tab);
    lv_obj_set_pos(ui.routeStatus, 8, 116);
    lv_obj_set_width(ui.routeStatus, 448);
    lv_obj_set_style_text_color(ui.routeStatus, color(0xF2F7FA), 0);
    lv_obj_set_style_text_font(ui.routeStatus, &lv_font_montserrat_14, 0);

    ui.confirmButton = lv_button_create(tab);
    lv_obj_set_size(ui.confirmButton, 448, 48);
    lv_obj_align(ui.confirmButton, LV_ALIGN_BOTTOM_MID, 0, -4);
    styleButton(ui.confirmButton, color(0x176B50));
    lv_obj_add_event_cb(ui.confirmButton, confirmClicked, LV_EVENT_CLICKED, nullptr);
    ui.confirmLabel = lv_label_create(ui.confirmButton);
    lv_obj_set_style_text_font(ui.confirmLabel, &lv_font_montserrat_16, 0);
    lv_obj_center(ui.confirmLabel);
}

void createStatusTab(lv_obj_t* tab) {
    stylePage(tab);

    ui.statusOverview = lv_obj_create(tab);
    ui.motorPage = lv_obj_create(tab);
    for (lv_obj_t* page : {ui.statusOverview, ui.motorPage}) {
        stylePage(page);
    }
    lv_obj_add_flag(ui.motorPage, LV_OBJ_FLAG_HIDDEN);

    setLabel(ui.statusOverview, ui.statusMode, 8, color(0x19D3E6));
    lv_obj_set_width(ui.statusMode, 160);
    setLabel(ui.statusOverview, ui.statusAuton, 8, color(0xF2F7FA));
    lv_obj_set_x(ui.statusAuton, 184);
    lv_obj_set_width(ui.statusAuton, 280);
    setLabel(ui.statusOverview, ui.statusBattery, 36, color(0xF2F7FA));
    lv_obj_set_style_text_font(ui.statusBattery, &lv_font_montserrat_24, 0);
    setLabel(ui.statusOverview, ui.statusBatteryDetail, 68, color(0xA8B9C9));
    setLabel(ui.statusOverview, ui.statusConnections, 94, color(0xA8B9C9));
    lv_obj_set_style_text_font(ui.statusConnections, &lv_font_montserrat_14, 0);
    setLabel(ui.statusOverview, ui.statusPose, 118, color(0xF2F7FA));
    lv_obj_set_style_text_font(ui.statusPose, &lv_font_montserrat_14, 0);

    lv_obj_t* motorLink = lv_button_create(ui.statusOverview);
    lv_obj_set_pos(motorLink, 8, 140);
    lv_obj_set_size(motorLink, 448, 48);
    styleButton(motorLink, color(0x101C27));
    lv_obj_set_style_pad_all(motorLink, 0, 0);
    lv_obj_set_style_border_width(motorLink, 0, 0);
    setLabel(motorLink, ui.statusMotors, 0, color(0x42D392));
    lv_obj_align(ui.statusMotors, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_add_event_cb(motorLink, motorPageClicked, LV_EVENT_CLICKED, ui.motorPage);

    lv_obj_t* back = lv_button_create(ui.motorPage);
    lv_obj_set_pos(back, 8, 0);
    lv_obj_set_size(back, 48, 48);
    styleButton(back, color(0x101C27));
    lv_obj_add_event_cb(back, motorPageClicked, LV_EVENT_CLICKED, nullptr);
    lv_obj_t* backLabel = lv_label_create(back);
    lv_label_set_text(backLabel, LV_SYMBOL_LEFT);
    lv_obj_center(backLabel);
    lv_obj_t* title = nullptr;
    setLabel(ui.motorPage, title, 8, color(0xF2F7FA));
    lv_obj_set_pos(title, 64, 8);
    lv_obj_set_width(title, 384);
    lv_label_set_text(title, "Motor health");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_obj_t* subtitle = nullptr;
    setLabel(ui.motorPage, subtitle, 32, color(0xA8B9C9));
    lv_obj_set_x(subtitle, 64);
    lv_obj_set_width(subtitle, 384);
    lv_obj_set_style_text_font(subtitle, &lv_font_montserrat_14, 0);
    lv_label_set_text_fmt(subtitle, "Temperature / speed / current  |  Hot >= %d C", MOTOR_OVERHEAT_THRESHOLD);

    ui.motorLabels.resize(NUM_MOTORS);
    const int rows = (NUM_MOTORS + 1) / 2;
    for (int index = 0; index < NUM_MOTORS; ++index) {
        setLabel(ui.motorPage, ui.motorLabels[index], 50 + (index % rows) * 28, color(0xA8B9C9));
        lv_obj_set_x(ui.motorLabels[index], 8 + (index / rows) * 232);
        lv_obj_set_width(ui.motorLabels[index], 224);
        lv_obj_set_style_text_font(ui.motorLabels[index], &lv_font_montserrat_14, 0);
    }
}

void createFieldTab(lv_obj_t* tab) {
    stylePage(tab);
    ui.fieldPage = lv_obj_create(tab);
    ui.historyPage = lv_obj_create(tab);
    stylePage(ui.fieldPage);
    stylePage(ui.historyPage);
    lv_obj_add_flag(ui.historyPage, LV_OBJ_FLAG_HIDDEN);

    ui.fieldMap = lv_obj_create(ui.fieldPage);
    lv_obj_set_pos(ui.fieldMap, 12, 6);
    lv_obj_set_size(ui.fieldMap, FIELD_PIXELS, FIELD_PIXELS);
    lv_obj_set_style_pad_all(ui.fieldMap, 0, 0);
    lv_obj_set_style_radius(ui.fieldMap, 0, 0);
    lv_obj_set_style_bg_color(ui.fieldMap, color(0x111F2A), 0);
    lv_obj_set_style_bg_opa(ui.fieldMap, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(ui.fieldMap, color(0xA8B9C9), 0);
    lv_obj_set_style_border_width(ui.fieldMap, 1, 0);
    lv_obj_remove_flag(ui.fieldMap, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(ui.fieldMap, drawField, LV_EVENT_DRAW_MAIN, nullptr);

    lv_obj_t* caption = nullptr;
    setLabel(ui.fieldPage, caption, 176, color(0xA8B9C9));
    lv_obj_set_width(caption, 196);
    lv_obj_set_style_text_font(caption, &lv_font_montserrat_14, 0);
    lv_label_set_text(caption, "Center (0,0) | +Y up");

    lv_obj_t* xLabel = nullptr;
    lv_obj_t* yLabel = nullptr;
    setLabel(ui.fieldPage, xLabel, 6, color(0xA8B9C9));
    setLabel(ui.fieldPage, yLabel, 6, color(0xA8B9C9));
    lv_obj_set_x(xLabel, 208);
    lv_obj_set_x(yLabel, 340);
    lv_obj_set_width(xLabel, 116);
    lv_obj_set_width(yLabel, 124);
    lv_label_set_text(xLabel, "X / inches");
    lv_label_set_text(yLabel, "Y / inches");

    setLabel(ui.fieldPage, ui.fieldX, 28, color(0xF2F7FA));
    setLabel(ui.fieldPage, ui.fieldY, 28, color(0xF2F7FA));
    lv_obj_set_x(ui.fieldX, 208);
    lv_obj_set_x(ui.fieldY, 340);
    for (lv_obj_t* value : {ui.fieldX, ui.fieldY}) {
        lv_obj_set_width(value, 124);
        lv_obj_set_style_text_font(value, &lv_font_montserrat_24, 0);
    }
    setLabel(ui.fieldPage, ui.fieldHeading, 64, color(0xF2F7FA));
    setLabel(ui.fieldPage, ui.fieldTime, 88, color(0xA8B9C9));
    setLabel(ui.fieldPage, ui.fieldState, 112, color(0x19D3E6));
    for (lv_obj_t* label : {ui.fieldHeading, ui.fieldTime, ui.fieldState}) {
        lv_obj_set_x(label, 208);
        lv_obj_set_width(label, 256);
    }
    lv_obj_set_style_text_font(ui.fieldState, &lv_font_montserrat_14, 0);

    lv_obj_t* log = lv_button_create(ui.fieldPage);
    lv_obj_set_pos(log, 208, 140);
    lv_obj_set_size(log, 256, 48);
    styleButton(log, color(0x183D4A));
    lv_obj_add_event_cb(log, historyClicked, LV_EVENT_CLICKED, ui.historyPage);
    lv_obj_t* logLabel = lv_label_create(log);
    lv_label_set_text(logLabel, "POSITION LOG  " LV_SYMBOL_RIGHT);
    lv_obj_center(logLabel);

    lv_obj_t* back = lv_button_create(ui.historyPage);
    lv_obj_set_pos(back, 8, 2);
    lv_obj_set_size(back, 48, 48);
    styleButton(back, color(0x101C27));
    lv_obj_add_event_cb(back, historyClicked, LV_EVENT_CLICKED, nullptr);
    lv_obj_t* backLabel = lv_label_create(back);
    lv_label_set_text(backLabel, LV_SYMBOL_LEFT);
    lv_obj_center(backLabel);
    lv_obj_t* title = nullptr;
    setLabel(ui.historyPage, title, 2, color(0xF2F7FA));
    lv_obj_set_pos(title, 68, 2);
    lv_obj_set_width(title, 396);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_label_set_text(title, "Position history / last 2 min");
    setLabel(ui.historyPage, ui.historySummary, 28, color(0xA8B9C9));
    lv_obj_set_x(ui.historySummary, 68);
    lv_obj_set_width(ui.historySummary, 396);
    lv_obj_set_style_text_font(ui.historySummary, &lv_font_montserrat_14, 0);

    ui.historyTable = lv_table_create(ui.historyPage);
    lv_obj_set_pos(ui.historyTable, 8, 54);
    lv_obj_set_size(ui.historyTable, 456, 136);
    lv_obj_set_scroll_dir(ui.historyTable, LV_DIR_VER);
    lv_table_set_column_count(ui.historyTable, 4);
    for (int col = 0; col < 4; ++col) lv_table_set_column_width(ui.historyTable, col, 112);
    lv_obj_set_style_bg_color(ui.historyTable, color(0x071018), 0);
    lv_obj_set_style_border_width(ui.historyTable, 0, 0);
    lv_obj_set_style_text_font(ui.historyTable, &lv_font_montserrat_14, LV_PART_ITEMS);
    lv_obj_set_style_text_color(ui.historyTable, color(0xF2F7FA), LV_PART_ITEMS);
    lv_obj_set_style_bg_color(ui.historyTable, color(0x111F2A), LV_PART_ITEMS);
    lv_obj_set_style_border_color(ui.historyTable, color(0x243645), LV_PART_ITEMS);
    lv_obj_set_style_pad_ver(ui.historyTable, 6, LV_PART_ITEMS);
    lv_obj_set_style_pad_hor(ui.historyTable, 8, LV_PART_ITEMS);
}

}  // namespace

void initialize() {
    selectionModel.emplace(NUM_AUTONS, autonSelection);

    lv_obj_t* screen = lv_screen_active();
    lv_obj_clean(screen);
    lv_obj_set_style_bg_color(screen, color(0x071018), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);

    lv_obj_t* tabs = lv_tabview_create(screen);
    lv_obj_set_size(tabs, lv_pct(100), lv_pct(100));
    lv_obj_set_style_bg_color(tabs, color(0x071018), 0);
    lv_obj_set_style_bg_opa(tabs, LV_OPA_COVER, 0);
    lv_tabview_set_tab_bar_size(tabs, 48);

    lv_obj_t* tabBar = lv_tabview_get_tab_bar(tabs);
    lv_obj_set_style_bg_color(tabBar, color(0x101C27), 0);
    lv_obj_set_style_bg_opa(tabBar, LV_OPA_COVER, 0);
    lv_obj_set_style_text_color(tabBar, color(0x91A4B4), 0);
    lv_obj_set_style_text_font(tabBar, &lv_font_montserrat_14, 0);

    createAutonTab(lv_tabview_add_tab(tabs, "AUTON"));
    createStatusTab(lv_tabview_add_tab(tabs, "OVERVIEW"));
    createFieldTab(lv_tabview_add_tab(tabs, "FIELD"));
    for (std::uint32_t index = 0; index < lv_obj_get_child_count(tabBar); ++index) {
        lv_obj_t* button = lv_obj_get_child(tabBar, index);
        styleButton(button, color(0x101C27));
        lv_obj_set_style_radius(button, 0, 0);
        lv_obj_set_style_border_width(button, 0, 0);
        lv_obj_set_style_text_color(button, color(0xA8B9C9), 0);
        lv_obj_set_style_bg_color(button, color(0x183D4A), LV_STATE_CHECKED);
        lv_obj_set_style_text_color(button, color(0xF2F7FA), LV_STATE_CHECKED);
    }

    refreshUi(nullptr);
    lv_timer_create(refreshUi, UI_REFRESH_MS, nullptr);

    telemetryTaskHandle = new pros::Task(telemetryTask, nullptr, "UI Telemetry");
    if (telemetryTaskHandle != nullptr) telemetryTaskHandle->set_priority(4);
}

}  // namespace brain_ui
