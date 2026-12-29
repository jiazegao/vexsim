// Test scenarios for the vexsim C++ bridge, selected by $VEXSIM_TEST.
// tests/test_bridge.py runs each one and checks what it prints.

#include "main.h"

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

#if __has_include("vexsim/sim.hpp")
#include "vexsim/sim.hpp"
#endif

static bool is(const char* name) {
	const char* s = std::getenv("VEXSIM_TEST");
	return s && std::strcmp(s, name) == 0;
}

static unsigned now() { return static_cast<unsigned>(pros::millis()); }

struct Announce {
	Announce() {
		if (is("console")) printf("from a global constructor\n");
		// A library's global objects read the run's settings as they are constructed, before
		// main(): what they say of them then reaches vexsim too
		if (is("settings")) {
			vexsim::setting("TEST_KP", 10.5, {.group = "Drive PID", .about = "volts per inch"});
			vexsim::setting("TEST_PARTICLES", 2048, {.label = "Particles"});
		}
	}
} announce;

// Constructed before main(), as robot code usually does.
pros::MotorGroup left_drive({1, 2, 3}, pros::MotorGearset::blue);
pros::MotorGroup right_drive({-4, -5, -6}, pros::MotorGearset::blue);

static void scheduler_scenarios() {
	if (is("delay")) {
		for (int i = 0; i < 4; i++) {
			printf("tick %u\n", now());
			pros::delay(7);
		}
	} else if (is("delay_until")) {
		uint32_t start = pros::millis();
		for (int i = 0; i < 4; i++) {
			printf("loop %u\n", now());
			pros::delay(i * 3);  // work that takes time; delay_until absorbs it
			pros::Task::delay_until(&start, 10);
		}
	} else if (is("priority")) {
		pros::Task low([] { pros::delay(10); printf("low %u\n", now()); }, TASK_PRIORITY_DEFAULT - 1,
		               TASK_STACK_DEPTH_DEFAULT, "low");
		pros::Task high([] { pros::delay(10); printf("high %u\n", now()); }, TASK_PRIORITY_DEFAULT + 1,
		                TASK_STACK_DEPTH_DEFAULT, "high");
		pros::delay(20);
	} else if (is("preempt")) {
		pros::Task child([] { printf("child runs\n"); }, TASK_PRIORITY_DEFAULT + 2, TASK_STACK_DEPTH_DEFAULT, "child");
		printf("parent continues\n");
		pros::Task same([] { printf("same priority runs\n"); }, "same");
		printf("parent before delay\n");
		pros::delay(1);
	} else if (is("mutex")) {
		static pros::Mutex m;
		pros::Task holder(
		    [] {
			    m.take();
			    printf("holder took %u\n", now());
			    pros::delay(50);
			    m.give();
		    },
		    "holder");
		pros::delay(10);
		bool got = m.take(20);
		printf("try for 20 ms: %d at %u\n", got, now());
		got = m.take();
		printf("wait: %d at %u\n", got, now());
		printf("take while held: %d\n", m.take(0));
		m.give();
		static pros::RecursiveMutex r;
		bool first = r.take(), second = r.take(), give1 = r.give(), give2 = r.give(), give3 = r.give();
		printf("recursive: %d %d %d %d %d\n", first, second, give1, give2, give3);
	} else if (is("notify")) {
		pros::Task waiter(
		    [] {
			    uint32_t v = pros::Task::notify_take(true, TIMEOUT_MAX);
			    printf("woken %u value %u\n", now(), v);
			    uint32_t w = pros::Task::notify_take(true, 15);
			    printf("timed out %u value %u\n", now(), w);
		    },
		    "waiter");
		pros::delay(30);
		waiter.notify();
		pros::delay(30);
	} else if (is("join")) {
		pros::Task worker([] { pros::delay(40); }, "worker");
		worker.join();
		printf("joined %u state %u\n", now(), worker.get_state());
	} else if (is("priority_asleep")) {
		pros::Task sleeper([] { pros::delay(100); }, TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "sleeper");
		pros::delay(1);
		pros::Task equal([] { printf("equal\n"); }, "equal");
		sleeper.set_priority(TASK_PRIORITY_DEFAULT + 1);
		printf("raised\n");
	} else if (is("priority_max")) {
		pros::Task top([] {
			printf("made %u\n", unsigned(pros::Task::current().get_priority()));
			pros::Task::current().set_priority(TASK_PRIORITY_MAX);
			printf("set %u\n", unsigned(pros::Task::current().get_priority()));
		}, TASK_PRIORITY_MAX, TASK_STACK_DEPTH_DEFAULT, "top");
	} else if (is("suspend")) {
		pros::Task counter(
		    [] {
			    while (true) {
				    printf("count %u\n", now());
				    pros::delay(10);
			    }
		    },
		    "counter");
		pros::delay(25);
		counter.suspend();
		pros::delay(30);
		counter.resume();
		pros::delay(5);
		counter.remove();
		printf("removed %u state %u\n", now(), counter.get_state());
		pros::delay(30);
	} else if (is("spin")) {
		while (pros::millis() < 25) {
		}
		printf("spun until %u\n", now());
	} else if (is("give_turns")) {  // loops that only let their equals go first, until some time comes
		pros::Task equal([] { while (true) { pros::delay(1); printf("equal %u\n", now()); } }, "equal");
		int turns = 0;
		for (; now() < 5 && turns < 20000; ++turns) pros::delay(0);
		printf("%s %u\n", now() < 5 ? "stuck" : "delay(0)", now());
		std::uint32_t due = 0;
		for (turns = 0; now() < 10 && turns < 20000; ++turns) pros::c::task_delay_until(&due, 0);
		printf("%s %u\n", now() < 10 ? "stuck" : "delay_until", now());
	} else if (is("busy")) {
		volatile unsigned long x = 0;
		while (true) x = x + 1;
	} else if (is("crash")) {
		pros::Task crasher(
		    [] {
			    pros::delay(5);
			    printf("about to crash\n");
			    volatile int* p = nullptr;
			    *p = 1;
		    },
		    "crasher");
		pros::delay(100);
	} else if (is("throw")) {
		pros::delay(5);
		throw std::runtime_error("boom");
	} else if (is("console")) {
		printf("no newline yet...");
		pros::delay(5);
		printf(" done\n");
		std::cout << "cout line" << std::endl;
		fprintf(stderr, "stderr line\n");
	} else if (is("competition")) {
		pros::Task background(
		    [] {
			    while (true) {
				    printf("background %u\n", now());
				    pros::delay(100);
			    }
		    },
		    "background");
	}
}

static void device_scenarios() {
	if (is("drive")) {
		left_drive.move_velocity(300);
		right_drive.move_velocity(300);
		pros::delay(1000);
		printf("left %.0f right %.0f\n", left_drive.get_position(), right_drive.get_position());
		printf("rotation %d\n", pros::Rotation(11).get_position());
		printf("reversed rotation %d\n", pros::Rotation(-11).get_position());
		left_drive.brake();
		right_drive.brake();
	} else if (is("zero")) {
		pros::Motor m(1);
		m.move_absolute(100, 300);
		pros::delay(1000);
		printf("at %.0f\n", m.get_position());
		m.set_zero_position(80);
		printf("after set_zero_position(80): %.0f\n", m.get_position());
		m.move_absolute(100, 300);
		pros::delay(1000);
		printf("moved to %.0f target %.0f\n", m.get_position(), m.get_target_position());
		m.tare_position();
		printf("after tare: %.0f reversed object: %.0f\n", m.get_position(), pros::Motor(-1).get_position());
		m.set_encoder_units(pros::MotorUnits::rotations);
		m.move_relative(1, 300);
		pros::delay(1000);
		printf("rotations %.2f\n", m.get_position());
	} else if (is("gearing")) {
		pros::Motor m(1, pros::MotorGears::green);  // every cartridge is blue
		left_drive.set_gearing_all(pros::MotorGears::green);
		right_drive.set_gearing_all(pros::MotorGears::green);
		left_drive.move_velocity(100);
		right_drive.move_velocity(100);
		pros::delay(1000);
		printf("reported %.1f rpm\n", m.get_actual_velocity());
	} else if (is("untold")) {
		// Motors on mechanisms of the test's robot, their cartridges never said: port 9's is
		// blue, 17's red, 18's green. Driven by voltage they need none; then they're read.
		for (int port : {9, 17, 18}) pros::Motor(port).move_voltage(6000);
		pros::delay(100);
		printf("driven\n");
		for (int k = 0; k < 2; k++) {
			for (int port : {9, 17, 18}) printf("port %d: %.0f rpm\n", port, pros::Motor(port).get_actual_velocity());
			pros::delay(20);
		}
	} else if (is("small_motor")) {
		// The test's robot has a 5.5W motor on port 9, on a mechanism of its own: its type, its
		// gearing (green, whatever the code declares), and its drive (8 V: 12 V gives the same)
		pros::Motor small(9, pros::MotorGears::blue);
		printf("types %d %d\n", (int)pros::Motor(1).get_type(), (int)small.get_type());
		printf("gearing %d %d\n", (int)small.get_gearing(), (int)pros::Motor(1).get_gearing());
		for (int mv : {12000, 8000, 6000}) {
			small.move_voltage(mv);
			pros::delay(1500);
			printf("at %d mV: %.0f rpm, %d mV on it\n", mv, small.get_actual_velocity(), small.get_voltage());
		}
	} else if (is("group_brake")) {
		left_drive.set_brake_mode(pros::MotorBrake::hold);  // PROS 4: only the first motor
		right_drive.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
		printf("left modes %d %d %d\n", (int)left_drive.get_brake_mode(0), (int)left_drive.get_brake_mode(1),
		       (int)left_drive.get_brake_mode(2));
		pros::delay(10);
	} else if (is("imu")) {
		pros::Imu imu(10);
		printf("calibrating %d rotation %.1f\n", imu.is_calibrating(), imu.get_rotation());
		imu.set_heading(90);
		printf("heading %.1f rotation %.1f\n", imu.get_heading(), imu.get_rotation());
		uint32_t start = pros::millis();
		imu.reset(true);
		printf("reset took %u ms, heading %.1f\n", now() - start, imu.get_heading());
		imu.reset(false);
		errno = 0;
		double r = imu.get_rotation();
		printf("during calibration: %s errno %s\n", r == PROS_ERR_F ? "PROS_ERR_F" : "value",
		       errno == EAGAIN ? "EAGAIN" : "other");
	} else if (is("distance")) {
		pros::Distance sensor(13);
		pros::delay(200);
		printf("distance %d confidence %d size %d velocity %.1f\n", sensor.get(), sensor.get_confidence(),
		       sensor.get_object_size(), sensor.get_object_velocity());
	} else if (is("element")) {
		vexsim::set_element("box", false);  // the field lets it change
		vexsim::set_element("wall", false);  // it doesn't
		pros::delay(10);
		printf("took them\n");
		vexsim::set_element("box", true);
		pros::delay(10);
	} else if (is("sensor_use")) {
		// as a localizer says it, after every update: the same three times
		for (int i = 0; i < 3; i++) {
			vexsim::sensor_use({{13, "used"}, {7, "obstacle"}});
			pros::delay(10);
		}
		// a word with a space, ports that aren't ones, no word at all
		vexsim::sensor_use({{13, "out of range"}, {7, "obstacle"}, {0, "used"}, {22, "used"}, {5, ""}});
		pros::delay(10);
		vexsim_sensor_use("13=used\n7=obstacle");  // the C function, as C code calls it
		pros::delay(10);
		vexsim::sensor_use({});  // the localizer stopped, twice
		pros::delay(10);
		vexsim::sensor_use({});
		pros::delay(10);
	} else if (is("missing")) {
		errno = 0;
		int32_t result = pros::Motor(7).move(50);
		printf("move on empty port: %s errno %s\n", result == PROS_ERR ? "PROS_ERR" : "ok",
		       errno == ENODEV ? "ENODEV" : "other");
		errno = 0;
		double d = pros::Imu(1).get_heading();
		printf("imu on motor port: %s errno %s\n", d == PROS_ERR_F ? "PROS_ERR_F" : "value",
		       errno == ENODEV ? "ENODEV" : "other");
		pros::adi::Pneumatics piston('A', false);
		piston.extend();
		printf("piston extended %d\n", piston.is_extended());
		pros::delay(10);
	} else if (is("controller")) {
		pros::Controller master(pros::E_CONTROLLER_MASTER);
		for (int i = 0; i < 6; i++) {
			printf("t %u LY %d A %d new %d\n", now(), master.get_analog(ANALOG_LEFT_Y), master.get_digital(DIGITAL_A),
			       master.get_digital_new_press(DIGITAL_A));
			pros::delay(20);
		}
		master.print(0, 0, "hello %d", 7);
		pros::lcd::initialize();
		pros::lcd::print(3, "lcd %d", 3);
		pros::delay(10);
	} else if (is("disabled")) {
		left_drive.move(127);
		right_drive.move(127);
		pros::delay(500);
		printf("moved %.0f\n", left_drive.get_position());
	} else if (is("kitchen_sink")) {
		void kitchen_sink();
		kitchen_sink();
	} else if (is("lvgl")) {
		void lvgl_screen();
		lvgl_screen();
	} else if (is("seed")) {
		printf("seed %s\n", std::getenv("VEXSIM_SEED"));
	} else if (is("report_pose")) {
		vexsim::report_pose(12, 24, 90);
		pros::delay(10);
	} else if (is("draw")) {
		vexsim::draw_point("mcl", 1, 2);
		vexsim::draw_point("mcl", 3, 4, vexsim::Color::aqua, 5);
		vexsim::draw_line("rays", 0, 0, 10, 0, vexsim::Color::yellow);
		pros::delay(10);
		vexsim::draw_clear("mcl");  // drawn again: only what comes after the clear stays
		vexsim::draw_circle("mcl", 5, 6, 2.5);
		vexsim::draw_ellipse("mcl", 5, 6, 4, 2, 30, vexsim::Color::blue);
		vexsim::draw_pose("my layer", 12, 24, 90, vexsim::Color::orange);
		vexsim::draw_text("mcl", -1.5, 2, "spread 2.5 in\nmax", vexsim::Color::muted);
		pros::delay(10);
	}
}

// --- CPU accounting (tests/test_cpu.py) -------------------------------------------------------

static void busy_for(double ms) {  // on the wall clock: with the PC to itself, as long on the thread's
	const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double, std::milli>(ms);
	while (std::chrono::steady_clock::now() < end) {
	}
}

static unsigned long long us() { return pros::micros(); }

void rival_ends();   // rival.cpp
void run_scripts();  // scripts.cpp

static std::atomic<double> thought_x{0};  // where its odometry has the robot

static void cpu_scenarios() {
	static pros::Mutex mutex;
	static std::atomic<unsigned long long> said{0};
	if (is("cpu_load") || is("cpu_rival")) {
		rival_ends();
		vexsim::name_task("control");
		for (int i = 0; i < (is("cpu_load") ? 100 : 20); ++i) {
			busy_for(2);
			pros::delay(10);
		}
	} else if (is("cpu_calls")) {  // by turns: a lot of PROS calls, and as many looks at a clock
		vexsim::name_task("control");
		volatile long long sink = 0;
		for (int i = 0; i < 50; ++i) {
			for (int k = 0; k < 900; ++k) {
				sink = i % 2 ? std::chrono::steady_clock::now().time_since_epoch().count() : pros::millis();
			}
			pros::delay(10);
		}
	} else if (is("cpu_marks")) {
		vexsim::name_task("control");
		for (int i = 0; i < 20; ++i) {
			busy_for(1);
			pros::battery::get_voltage();
			busy_for(1);
			pros::c::motor_move_voltage(1, 6000);
			pros::delay(10);
		}
	} else if (is("cpu_yields")) {  // three slices to a period, as a task that lets its equals in has
		vexsim::name_task("control");
		for (int i = 0; i < 20; ++i) {
			for (int k = 0; k < 3; ++k) {
				busy_for(1);
				if (k < 2) pros::delay(0);
			}
			pros::delay(10);
		}
	} else if (is("cpu_priority")) {
		pros::Task a([] { us(); printf("a\n"); }, "a");
		pros::Task b([] { us(); printf("b\n"); }, "b");
		pros::Task low([] { us(); printf("low\n"); }, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "low");
		pros::Task high([] { pros::delay(1); us(); printf("high\n"); }, TASK_PRIORITY_DEFAULT + 1,
		                TASK_STACK_DEPTH_DEFAULT, "high");
	} else if (is("cpu_clock")) {
		vexsim::name_task("control");
		auto start = us();
		pros::c::motor_move_voltage(1, 6000);
		auto end = us();
		printf("clock %llu %llu\n", start, end);
		pros::delay(10);
		printf("wake %u\n", now());
	} else if (is("cpu_lag")) {  // drives a motor with what the battery reads
		vexsim::name_task("control");
		while (true) {
			const int read = pros::battery::get_voltage();
			pros::c::motor_move_voltage(1, read);
			pros::delay(10);
		}
	} else if (is("cpu_order")) {  // tasks that tell each other the time
		pros::Task slow([] {
			while (true) {
				const auto at = us(), other = said.load();
				printf("slow %llu %llu\n", at, other);
				said = us();
				pros::delay(10);
			}
		}, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "slow");
		pros::Task quick([] {
			while (true) {
				const auto at = us(), other = said.load();
				printf("quick %llu %llu\n", at, other);
				said = us();
				pros::delay(1);
			}
		}, TASK_PRIORITY_DEFAULT + 1, TASK_STACK_DEPTH_DEFAULT, "quick");
	} else if (is("cpu_ticks")) {  // each wait begins 0.3 ms into a tick
		vexsim::name_task("control");
		pros::delay(10);
		printf("delay %llu\n", us());
		pros::Task::notify_take(true, 10);
		printf("notify %llu\n", us());
		pros::Task holder([] { mutex.take(); pros::delay(100); }, TASK_PRIORITY_DEFAULT + 1, TASK_STACK_DEPTH_DEFAULT, "holder");
		mutex.take(10);
		printf("mutex %llu\n", us());
		uint32_t last = pros::millis();
		pros::delay(3);
		pros::Task::delay_until(&last, 10);
		printf("until %llu\n", us());
	} else if (is("cpu_busy")) {  // one that never waits, an equal and one below it
		pros::Task spins([] { while (pros::millis() < 10) {} printf("spun %llu\n", us()); }, "spins");
		pros::Task equal([] { while (true) { pros::delay(1); printf("equal %llu\n", us()); } }, "equal");
		pros::Task below([] { while (true) { pros::delay(1); printf("below %llu\n", us()); } },
		                 TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "below");
	} else if (is("cpu_inherit")) {  // `low` has the mutex `high` wants, and `middle` a lot to do
		pros::Task low([] {
			mutex.take();
			us();
			mutex.give();
			printf("low gave %llu\n", us());
		}, TASK_PRIORITY_DEFAULT - 2, TASK_STACK_DEPTH_DEFAULT, "low");
		pros::Task middle([] { pros::delay(2); us(); printf("middle %llu\n", us()); }, TASK_PRIORITY_DEFAULT - 1,
		                  TASK_STACK_DEPTH_DEFAULT, "middle");
		pros::Task high([] {
			pros::delay(1);
			mutex.take();
			printf("high has it %llu\n", us());
			mutex.give();
		}, TASK_PRIORITY_DEFAULT + 1, TASK_STACK_DEPTH_DEFAULT, "high");
	} else if (is("cpu_more")) {  // work between two short holds of a mutex that another task wants
		pros::Task works([] {
			if (std::getenv("VEXSIM_TEST_MORE")) us();  // (one call that wasn't in the recording)
			mutex.take();
			mutex.give();
			busy_for(2);
			mutex.take();
			mutex.give();
		}, "works");
		pros::Task wants([] {
			while (true) {
				const auto from = us();
				mutex.take();
				printf("waited %llu\n", us() - from);
				mutex.give();
				pros::delay(1);
			}
		}, TASK_PRIORITY_DEFAULT + 1, TASK_STACK_DEPTH_DEFAULT, "wants");
	} else if (is("cpu_status")) {
		pros::Task watch([] {
			while (true) {
				us();
				printf("status %d %llu\n", pros::competition::get_status(), us());
				pros::delay(1);
			}
		}, "watch");
	} else if (is("cpu_deleted")) {
		pros::Task victim([] { pros::delay(100); }, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "victim");
		pros::delay(5);
		victim.remove();
		pros::delay(5);
	} else if (is("cpu_names")) {
		pros::Task renamed([] {
			vexsim::name_task("contr\xc3\xb4le \xe6\x8e\xa7\xe5\x88\xb6");  // UTF-8, as this file would be
			pros::delay(1);
		});
		pros::Task unnamed([] { pros::delay(1); });
		pros::Task again([] { pros::delay(1); });
		pros::Task old([] { pros::delay(1); }, "r\xe9glage");  // saved as Windows-1252
		// 33 bytes, of which PROS keeps 32: the last character doesn't fit
		pros::Task cut([] { pros::delay(1); }, "0123456789012345678901234567890\xc3\xa9");
	} else if (is("cpu_origin")) {  // one of a higher priority creates a task as this one does
		pros::Task other([] {
			pros::delay(1);
			pros::c::task_create([](void*) {}, nullptr, TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, nullptr);
		}, TASK_PRIORITY_DEFAULT + 1, TASK_STACK_DEPTH_DEFAULT, "other");
		pros::Task unnamed([] {});
		vexsim_task_origin("[with F = <lambda()>]");  // one made as the program starts
		pros::c::task_create([](void*) {}, nullptr, TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "");
	} else if (is("cpu_pose")) {  // autonomous() says where it starts
		pros::Task odometry([] {
			while (true) {
				vexsim::report_pose(thought_x, 0, 90);
				pros::delay(10);
			}
		}, "odometry");
	} else if (is("cpu_scripts")) {
		run_scripts();
	}
}

// A period that ends while its function has to do with tasks that end, or wait for that
static pros::task_t sleeper = nullptr, ends_at_40 = nullptr;

static void cut_short() {
	if (!is("cut_join") && !is("cut_delete")) return;
	ends_at_40 = pros::c::task_create([](void*) { pros::delay(40); }, nullptr, TASK_PRIORITY_DEFAULT,
	                                  TASK_STACK_DEPTH_DEFAULT, "ends at 40");
	if (is("cut_join")) return;
	sleeper = pros::c::task_create([](void*) { pros::delay(1000); }, nullptr, TASK_PRIORITY_DEFAULT,
	                               TASK_STACK_DEPTH_DEFAULT, "sleeper");
	pros::Task slow([] { pros::c::task_join(sleeper); printf("slow %u\n", now()); }, "slow");
	pros::Task quick([] {
		pros::delay(1);
		pros::c::task_join(sleeper);
		us();
		printf("quick %u\n", now());
	}, TASK_PRIORITY_DEFAULT + 1, TASK_STACK_DEPTH_DEFAULT, "quick");
}

void initialize() {
    if (is("rates")) {
        pros::c::imu_set_data_rate(10, 5);
        pros::c::rotation_set_data_rate(11, 15);
        pros::c::gps_set_data_rate(12, 25);
        return;
    }
	scheduler_scenarios();
	device_scenarios();
	cpu_scenarios();
	cut_short();
	if (is("settings")) {
		vexsim::setting("TEST_MCL", true, {.group = "Localization"});
		vexsim::setting("TEST_AUTON", "", {.label = "Routine", .choices = {"Left 5 pin", "Right\t5 pin"}});
		vexsim::setting("TEST_NOTE", "as it\nis");
		vexsim::setting("TEST_KP", 12.0, {.group = "Drive PID"});  // said again: as it says now
		vexsim::setting("TEST_KD", 171.9f);                        // a float, as a float says it
		vexsim::setting("not a name", 1);                          // (left out)
		const char* kp = std::getenv("TEST_KP");
		printf("TEST_KP is %s\n", kp ? kp : "not given");
	}
}

void competition_initialize() {}

void disabled() {
	if (is("competition") || is("hold")) {
		printf("disabled %u status %d\n", now(), pros::competition::get_status());
	}
}

// Motions as a library reports them (vexsim::motion_started and motion_ended): four, on the
// vertical tracking wheel's own "odometry", which is an inch ahead of the truth.
static void motion_reports() {
	pros::Rotation wheel(11);  // 2 in across
	wheel.reset_position();
	left_drive.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	right_drive.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	auto x = [&] { return wheel.get_position() / 36000.0 * 2.0 * 3.14159265358979 + 1.0; };
	auto drive_to = [&](double target) {
		left_drive.move_voltage(6000);
		right_drive.move_voltage(6000);
		while (x() < target) {
			vexsim::report_pose(x(), 0, 90);
			pros::delay(10);
		}
	};
	// 1: to (12, 0), stopping there before saying so
	vexsim::motion_started(1, "drive", {.x = 12, .y = 0, .tolerance_in = 3});
	drive_to(12);
	left_drive.brake();
	right_drive.brake();
	pros::delay(500);
	vexsim::report_pose(x(), 0, 90);
	vexsim::motion_ended(1, "settled");
	// 2: on to (24, 0), called settled while still rolling, in a tolerance it doesn't keep
	vexsim::motion_started(2, "drive", {.x = 24, .y = 0, .tolerance_in = 0.25});
	drive_to(24);
	vexsim::report_pose(x(), 0, 90);
	vexsim::motion_ended(2, "settled", vexsim::MotionEnd::settled);
	left_drive.brake();
	right_drive.brake();
	pros::delay(500);
	// 3: a turn it gives up on, where it stands
	vexsim::motion_started(3, "turn", {.theta = 180, .tolerance_deg = 2});
	pros::delay(100);
	vexsim::motion_ended(3, "timeout", vexsim::MotionEnd::gave_up);
	// 4: one that passes through without stopping, and 5: one still going at the end
	vexsim::motion_started(4, "drive", {.x = 30, .y = 0});
	drive_to(30);
	vexsim::motion_ended(4, "passed", vexsim::MotionEnd::passed);
	left_drive.brake();
	right_drive.brake();
	vexsim::motion_started(5, "turn", {.x = 0, .y = 24, .theta = 180, .facing = true});
	pros::delay(200);
}

void autonomous() {
	if (is("motions")) motion_reports();
	if (is("cut_join")) {
		pros::c::task_join(ends_at_40);
		printf("the period was over by then\n");
	}
	if (is("cut_delete")) {
		pros::delay(3);
		pros::c::task_delete(sleeper);
	}
	if (is("cpu_pose")) {
		us();
		us();  // (with the work it does before)
		thought_x = 62;
		vexsim::report_pose(thought_x, 0, 90);
		pros::delay(100);
	}
	if (is("hold")) {
		// As a library with a motion task of its own leaves things: a task that goes on driving
		// after autonomous() has returned. Under field control the period lasts its time.
		static pros::Task driving(
		    [] {
			    while (true) {
				    left_drive.move(40);
				    right_drive.move(-40);
				    printf("driving %u status %d\n", now(), pros::competition::get_status());
				    pros::delay(100);
			    }
		    },
		    "driving");
		pros::delay(200);
		printf("autonomous returns %u\n", now());
		return;
	}
	if (is("competition")) {
		while (true) {
			printf("autonomous %u status %d\n", now(), pros::competition::get_status());
			pros::delay(100);
		}
	}
}

void opcontrol() {
	if (is("cut_join")) {
		pros::Task::notify_take(true, TIMEOUT_MAX);
		printf("notified %u\n", now());
		pros::c::task_join(ends_at_40);
		printf("joined %u\n", now());
	}
	if (is("cut_delete")) {
		pros::c::task_join(ends_at_40);
		printf("later %u\n", now());
	}
	if (is("hold")) printf("opcontrol %u status %d\n", now(), pros::competition::get_status());
	if (is("competition")) printf("opcontrol %u status %d\n", now(), pros::competition::get_status());
}
