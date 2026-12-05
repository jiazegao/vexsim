#include "main.h"
#include "custom/RclTracking.hpp"
#include "custom/Tracking_Util.hpp"
#include "custom/configs.hpp"
#include "custom/auton.hpp"

#include "custom/util_funcs.hpp"
#include "custom/auton_selector.hpp" // IWYU pragma: keep
#include "liblvgl/llemu.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/motors.h"

#include "custom/lift_control.hpp"
#include "vexsim_log.hpp"
#include <cstdlib>  // vexsim
#include <string>  // vexsim

// vexsim's logger (vexsim_log.hpp) logs each autonomous routine to the SD card, with every
// device on the robot (runAuton() starts it), beside the team's MCL log (initLog()): here, what
// only the code knows besides, as LemLib has poses (degrees clockwise from +y).
void initRoutineLog() {
	vexsim_log::pose("lemlib", [] {
		lemlib::Pose p = chassis.getPose();
		return vexsim_log::Pose{p.x, p.y, p.theta};
	});
	vexsim_log::pose("mcl", [] {
		Pose p = MclMain.getRawMcl();
		return vexsim_log::Pose{p.x, p.y, stdToVex(p.theta)};
	});
	vexsim_log::value("mcl_spread_x", [] { return MclMain.getSpread().x; });
	vexsim_log::value("mcl_spread_y", [] { return MclMain.getSpread().y; });
}

void initialize() {
    chassis.calibrate();
    chassis.setPose(0, 0, 0);
	pros::lcd::initialize();

	init_auton_selector();
	initControllerDisplay();
	initLog();	// Critical; DO NOT REMOVE
	initRoutineLog();  // vexsim
	initLiftPID();
	//initBrainDisplay();

	// Override gearset for 5.5 motors
	leftMotors.set_gearing(pros::MotorGears::green, 0);
	rightMotors.set_gearing(pros::MotorGears::green, 0);

	leftMotors.set_encoder_units_all(pros::MotorEncoderUnits::degrees);
	rightMotors.set_encoder_units_all(pros::MotorEncoderUnits::degrees);

	liftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	liftMotors.set_encoder_units_all(pros::MotorEncoderUnits::degrees);
	liftMotors.set_zero_position_all(0.0);

	clawGrippersMotor.set_brake_mode(pros::MotorBrake::hold);
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
	enableLiftPID = true;

	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
	clawGrippersMotor.set_zero_position(13.0);
	// vexsim: runAuton() runs the routine VEXSIM_AUTON names (auton_selector.cpp), and without
	// it the selector's, which vexsim's --routine switches
	runAuton();
	vexsim_log::stop();  // saves a routine's log, if one was started; it saves itself if autonomous ends first
}

void opcontrol() {

	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
#ifdef VEXSIM
	// vexsim: VEXSIM_BRAKE=hold makes a replayed autonomous path stop as autonomous does
	if (const char* brake = std::getenv("VEXSIM_BRAKE")) {
		if (std::string(brake) == "hold") chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
		if (std::string(brake) == "brake") chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
	}
#endif
	enableLiftPID = false;
	//startBrainFBDisplay();

	hardResetClaw();
	setLift(0.0f, 127.0f);	// full speed for teleop PID hold (auton may have lowered it)
	resetLift();			// PID takes over and holds bottom once the reset finishes

	while (true) {

		updateTankDrive();
		updateLiftMotors();

		pros::delay(20);
	}
}