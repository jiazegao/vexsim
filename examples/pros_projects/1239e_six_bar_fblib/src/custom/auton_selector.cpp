
#include "custom/auton_selector.hpp"
#include "custom/auton.hpp"
#include "custom/field_image.h"
#include <cstdio>  // vexsim
#include <cstdlib>  // vexsim
#include <string>  // vexsim

// FBLib port: FBLib's AutonSelector draws the screen and handles the buttons (the six-bar's
// toggle_color(), toggle_type(), toggle_skills() and recalibrate() callbacks). It previews the
// selected route by running it in a dry run whenever the selection changes.

// The routine the selector runs (and previews) for an entry of AutonCollection: skills() when
// Skills is on, as runAuton() did
static void runEntry(int index) {
    if (selector.isSkills()) {
        skills();
        return;
    }
    AutonCollection[index].AutonFunc();
}

// Initialize autonomous selector GUI
void init_auton_selector() {
    for (int i = 0; i < (int)AutonCollection.size(); i++) {
        selector.registerAuton(std::string(AutonCollection[i].Name), [i]() { runEntry(i); });
    }

    // Keep the six-bar's selection variables in step (the lift reads runningSkills, the controller
    // display all three)
    selector.onSelectionChanged([]() {
        switch (selector.getAlliance()) {
            case FBLIB::Alliance::RED: allianceColor = alliance_color::RED; break;
            case FBLIB::Alliance::BLUE: allianceColor = alliance_color::BLUE; break;
            case FBLIB::Alliance::NONE: allianceColor = alliance_color::NONE; break;
        }
        autonCount = selector.getSelectedIndex();
        runningSkills = selector.isSkills();
    });

    selector.init();
    preview.init(&robot_field_image);
    selector.enableDryRun(chassis, preview);  // previews, and the Recal button
}

// Call the according autonomous
void runAuton() {
#ifdef VEXSIM
    // vexsim: nobody taps the simulated brain screen, so nobody picks a routine or an alliance color
    // there. The routine comes from VEXSIM_AUTON, as the selector names them (vexsim run --env
    // VEXSIM_AUTON=L_5P), or "Skills" for its Match/Skills button; without it, the selected one runs
    // (the first, L_5P), which vexsim's --routine switches. Either way it runs as if a color had been
    // picked: in Match mode FBLib's selector runs nothing until one is.
    if (const char* name = std::getenv("VEXSIM_AUTON")) {
        // "startMcl" only starts MCL, with no resets, where the run put the robot
        // (VEXSIM_START), for following a log (vexsim run --follow).
        float x, y, theta;
        const char* start = std::getenv("VEXSIM_START");
        if (std::string(name) == "startMcl" && start && std::sscanf(start, "%f,%f,%f", &x, &y, &theta) == 3) {
            startMcl(x, y, theta, false, false, false, false);
            return;
        }
        if (std::string(name) == "Skills") {
            runningSkills = true;
            skills();
            return;
        }
        for (int i = 0; i < (int)AutonCollection.size(); i++) {
            if (AutonCollection[i].Name == name) {
                autonCount = i;
                AutonCollection[i].AutonFunc();
                return;
            }
        }
        std::printf("VEXSIM_AUTON: no routine named \"%s\"\n", name);
    }
    selector.forceRunSelected();
    return;
#endif
    // Auton Selection: the selected routine, or skills() when Skills is on. FBLib's selector runs
    // nothing in Match mode until an alliance color is picked.
    selector.runSelected();
}
