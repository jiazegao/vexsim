#pragma once

#include "auton.hpp"
#include "main.h" // IWYU pragma: keep

// Autonomous selection variables
inline bool runningSkills = false;
inline bool autonMoveToPose = false;

using voidFunc = void(*)();
struct AutonEntry {
    std::string_view Name;
    voidFunc AutonFunc;
};

// Auton Collection
inline int autonCount = 0;
inline void noAuton() {}
constexpr std::array<AutonEntry, 10> AutonCollection = {{
    {"L_5P", left5pin},
    {"L_5P_E", left5pinElims},
    {"L_5P_A", left5pinAWP},
    {"L_4P", left4pin},
    {"L_4P_E", left4pinElims},
    {"R_5P", right5pin},
    {"R_5P_E", right5pinElims},
    {"R_5P_A", right5pinAWP},
    {"R_4P", right4pin},
    {"R_4P_E", right4pinElims}
}};

// GUI objects
inline lv_obj_t* label_color;
inline lv_obj_t* label_type;
inline lv_obj_t* label_skills;
inline lv_obj_t* btn_color;
inline lv_obj_t* btn_type;
inline lv_obj_t* btn_skills;
inline lv_obj_t* btn_recalibrate;
inline lv_obj_t* label_recalibrate;

// Button event callback functions
void toggle_color(lv_event_t* e);

void toggle_type(lv_event_t* e);

void toggle_skills (lv_event_t* e);

void recalibrate(lv_event_t* e);

// Initialize autonomous selector GUI
void init_auton_selector();

void runAuton();
