#ifndef MCLTRACKING_HPP
#define MCLTRACKING_HPP

#include "lemlib/chassis/chassis.hpp"
#include "pros/distance.hpp"
#include "main.h"
#include <vector>
#include <cmath>
#include <random>
#include "Tracking_Util.hpp"
#include "pros/rotation.hpp"
#include <atomic>

struct Pose { float x, y, theta; };
struct Coord {float x, y; };
struct Circle { float x, y, radius; };
struct Line_ { Pose p1, p2; };
struct Trig { float cos_m, sin_m; };

class MclTracking {
private:

    // --- Configuration Constants ---
    static constexpr int PARTICLE_COUNT = 2048;
    static constexpr float INV_PARTICLE_COUNT = 1.0f / PARTICLE_COUNT;
    static constexpr float RESAMPLE_THRESHOLD = PARTICLE_COUNT * 0.5f;
    static constexpr float CRITICAL_RESAMPLE_THRESHOLD = PARTICLE_COUNT * 0.25f;
    static constexpr float MIN_DIST_FROM_RESAMPLE = 5.0f;
    static constexpr float MAX_VELO_RESAMPLE = 40.0f;
    static constexpr int LOG_AMOUNT = 1;
    static constexpr int LOG_RATIO = PARTICLE_COUNT / LOG_AMOUNT;
    static constexpr float PARTICLE_VALID_BOUND = FIELD_HALF_LENGTH - 5.0f;
    static constexpr float NON_WALL_Z_MULTIPLIER = 1.0f;
    static constexpr float WALL_ANGLE_COS_SQR_THRESHOLD = 0.5868f; // Rays > 40 degrees are kept

    static constexpr float MAX_RANGE = 100.0f;
    static constexpr float DIST_RESAMPLE_STDEV = 0.75f;
    static constexpr float CRITICAL_RESAMPLE_STDEV = 4.0f;
    static constexpr int CONFIDENCE_THRESHOLD = 20;
    static constexpr float CONFIDENCE_SCALING_BASE = 32.0f;
    static constexpr float SENSOR_COUNT_SCALING = 0.5f;

    static constexpr float DIST_SENS_BELOW_200MM_STDEV = 0.787f;
    static constexpr float DIST_SENS_ABOVE_200MM_MULTIPLIER = 0.05f;
    
    static constexpr float TRACKING_WHEEL_VARIANCE = 0.03f;
    static constexpr float FAULT_TOLERANCE = 0.20f;
    static constexpr float LONG_READING_TOLERANCE = 0.05f;
    static constexpr float LONG_READING_SCALE = (1.0f + FAULT_TOLERANCE) / (1.0f + LONG_READING_TOLERANCE);
    static constexpr float LONG_READING_TOLERANCE_THRESHOLD = 1.0f;
    static constexpr float OUT_OF_BOUNDS_WEIGHT = 1e-35f;
    static constexpr float DIST_SYNC_PROP_DRIVING = 0.35f;
    static constexpr float DIST_SYNC_PROP_IDLE = 0.173f;
    float DIST_SYNC_PROP = DIST_SYNC_PROP_IDLE;
    bool syncing = true;
    static constexpr float HORIZ_DEPENDENT_VARIANCE_PROP = 0.05f;
    static constexpr float HORIZ_CONSTANT_NOISE = 0.10f;
    static constexpr float MAX_DIFF_SQR = 196.0f;

    static constexpr float MSPT_DRIVING = 25.0f;
    static constexpr float MSPT_IDLE = 35.0f;
    static constexpr float MIN_PAUSE = 15.0f;

    static constexpr float SENSOR_LAG_MS = 20.0f;
    
    struct Particle {
        Coord pose;
        float weight;
    };
    
    // Walls
    static constexpr Line_ walls[4] = {
        {{-70.2, -70.2}, { 70.2, -70.2}}, 
        {{ 70.2, -70.2}, { 70.2,  70.2}}, 
        {{ 70.2,  70.2}, {-70.2,  70.2}}, 
        {{-70.2,  70.2}, {-70.2, -70.2}}
    };

    // Field Elements
    static constexpr Line_ match_loaders[12] = {
        // Top Right
        {{70.5, 56.75}, {66.5, 56.75}},
        {{66.5, 56.75}, {66.5, 60.75}},
        {{66.5, 60.75}, {70.5, 60.75}},
        // Top Left
        {{-70.5, 56.75}, {-66.5, 56.75}},
        {{-66.5, 56.75}, {-66.5, 60.75}},
        {{-66.5, 60.75}, {-70.5, 60.75}},
        // Bottom Left
        {{-70.5, -56.75}, {-66.5, -56.75}},
        {{-66.5, -56.75}, {-66.5, -60.75}},
        {{-66.5, -60.75}, {-70.5, -60.75}},
        // Bottom Right
        {{70.5, -56.75}, {66.5, -56.75}},
        {{66.5, -56.75}, {66.5, -60.75}},
        {{66.5, -60.75}, {70.5, -60.75}}
    };

    // Cups and pins next to walls
    static constexpr Line_ cups_and_pins_next_to_walls[24] = {
        // Top Left
        {{-29.0f, 72.0f}, {-29.0f, 67.4f}},
        {{-29.0f, 67.4f}, {-18.0f, 67.4f}},
        {{-18.0f, 67.4f}, {-18.0f, 72.0f}},
        // Top Right
        {{29.0f, 72.0f}, {29.0f, 67.4f}},
        {{29.0f, 67.4f}, {18.0f, 67.4f}},
        {{18.0f, 67.4f}, {18.0f, 72.0f}},
        // Bottom Left
        {{-29.0f, -72.0f}, {-29.0f, -67.4f}},
        {{-29.0f, -67.4f}, {-18.0f, -67.4f}},
        {{-18.0f, -67.4f}, {-18.0f, -72.0f}},
        // Bottom Right
        {{29.0f, -72.0f}, {29.0f, -67.4f}},
        {{29.0f, -67.4f}, {18.0f, -67.4f}},
        {{18.0f, -67.4f}, {18.0f, -72.0f}},
        // Left Up
        {{-72.0f, 29.0f}, {-67.4f, 29.0f}},
        {{-67.4f, 29.0f}, {-67.4f, 18.0f}},
        {{-67.4f, 18.0f}, {-72.0f, 18.0f}},
        // Left Down
        {{-72.0f, -29.0f}, {-67.4f, -29.0f}},
        {{-67.4f, -29.0f}, {-67.4f, -18.0f}},
        {{-67.4f, -18.0f}, {-72.0f, -18.0f}},
        // Right Up
        {{72.0f, 29.0f}, {67.4f, 29.0f}},
        {{67.4f, 29.0f}, {67.4f, 18.0f}},
        {{67.4f, 18.0f}, {72.0f, 18.0f}},
        // Right Down
        {{72.0f, -29.0f}, {67.4f, -29.0f}},
        {{67.4f, -29.0f}, {67.4f, -18.0f}},
        {{67.4f, -18.0f}, {72.0f, -18.0f}}
    };

    // > 5 inch is high
    static constexpr Circle high_center_base = {0.0, 0.0, 1.5937075};
    static constexpr Line_ low_center_base[4] = {
        {{2.8056165, 2.8056165},{2.8056165, -2.8056165}},
        {{2.8056165, -2.8056165},{-2.8056165, -2.8056165}},
        {{-2.8056165, -2.8056165},{-2.8056165, 2.8056165}},
        {{-2.8056165, 2.8056165},{2.8056165, 2.8056165}}
    };

    // <= 5.8 inch is visible
    static constexpr Line_ neutral_bases[16] = {
        // LEFTMOST
        {{-44.5, 26.0},{-44.5, 21.0}},
        {{-44.5, 21.0},{-49.5, 21.0}},
        {{-49.5, 21.0},{-49.5, 26.0}},
        {{-49.5, 26.0},{-44.5, 26.0}},
        // UPMOST
        {{-21.0, 49.5},{-21.0, 44.5}},
        {{-21.0, 44.5},{-26.0, 44.5}},
        {{-26.0, 44.5},{-26.0, 49.5}},
        {{-26.0, 49.5},{-21.0, 49.5}},
        // RIGHTMOST
        {{44.5, -26.0},{44.5, -21.0}},
        {{44.5, -21.0},{49.5, -21.0}},
        {{49.5, -21.0},{49.5, -26.0}},
        {{49.5, -26.0},{44.5, -26.0}},
        // DOWNMOST
        {{21.0, -49.5},{21.0, -44.5}},
        {{21.0, -44.5},{26.0, -44.5}},
        {{26.0, -44.5},{26.0, -49.5}},
        {{26.0, -49.5},{21.0, -49.5}}
    };

    // <= 3.25 inch is visible
    static constexpr Line_ alliance_bases[16] = {
        // LEFTMOST
        {{-44.5, -26.0},{-44.5, -21.0}},
        {{-44.5, -21.0},{-49.5, -21.0}},
        {{-49.5, -21.0},{-49.5, -26.0}},
        {{-49.5, -26.0},{-44.5, -26.0}},
        // DOWNMOST
        {{-21.0, -49.5},{-21.0, -44.5}},
        {{-21.0, -44.5},{-26.0, -44.5}},
        {{-26.0, -44.5},{-26.0, -49.5}},
        {{-26.0, -49.5},{-21.0, -49.5}},
        // RIGHTMOST
        {{44.5, 26.0},{44.5, 21.0}},
        {{44.5, 21.0},{49.5, 21.0}},
        {{49.5, 21.0},{49.5, 26.0}},
        {{49.5, 26.0},{44.5, 26.0}},
        // UPMOST
        {{21.0, 49.5},{21.0, 44.5}},
        {{21.0, 44.5},{26.0, 44.5}},
        {{26.0, 44.5},{26.0, 49.5}},
        {{26.0, 49.5},{21.0, 49.5}}
    };
    std::array<bool, 4> alliance_base_scored = {false, false, false, false};

    static constexpr Line_ pins_and_cups[24] = {
        // Top Left
        {{-49.5, 47.5}, {-45.5, 47.5}},
        {{-47.5, 49.5}, {-47.5, 45.5}},
        {{-25.5, 23.5}, {-21.5, 23.5}},
        {{-23.5, 25.5}, {-23.5, 21.5}},
        // Top Right
        {{49.5, 47.5}, {45.5, 47.5}},
        {{47.5, 49.5}, {47.5, 45.5}},
        {{25.5, 23.5}, {21.5, 23.5}},
        {{23.5, 25.5}, {23.5, 21.5}},
        // Bottom Left
        {{-49.5, -47.5}, {-45.5, -47.5}},
        {{-47.5, -49.5}, {-47.5, -45.5}},
        {{-25.5, -23.5}, {-21.5, -23.5}},
        {{-23.5, -25.5}, {-23.5, -21.5}},
        // Bottom Right
        {{49.5, -47.5}, {45.5, -47.5}},
        {{47.5, -49.5}, {47.5, -45.5}},
        {{25.5, -23.5}, {21.5, -23.5}},
        {{23.5, -25.5}, {23.5, -21.5}},
        // Middle
        {{-2.0, 23.5}, {2.0, 23.5}},
        {{0.0, 25.5}, {0.0, 21.5}},
        {{-2.0, -23.5}, {2.0, -23.5}},
        {{0.0, -25.5}, {0.0, -21.5}},
        {{21.5, 0.0}, {25.5, 0.0}},
        {{23.5, -2.0}, {23.5, 2.0}},
        {{-21.5, 0.0}, {-25.5, 0.0}},
        {{-23.5, -2.0}, {-23.5, 2.0}}
    };
    std::array<bool, 12> cup_and_pin_disabled = {false, false, false, false, false, false, false, false, false, false, false, false};

    // Sensor mounts
    static constexpr int SENSOR_COUNT = 6;
    static constexpr Pose sensor_mounts[SENSOR_COUNT] = {
        // x (fwd/back), y (left/right), theta (angle sensor is pointing)
        // Front, Back, Left, Right, Back Left, Back Right
        {2.754921f, 6.500079f, 0.0},
        {-5.374094f, -4.756890f, std::numbers::pi},
        {0.289449f, 6.759719f, std::numbers::pi/2},
        {0.289449f, -6.759720f, std::numbers::pi*3/2},
        {-5.833577f, 6.104867f, std::numbers::pi*3/4},
        {-5.833577f, -6.104868f, std::numbers::pi*5/4}
    };
    static constexpr bool low_center_base_visible[SENSOR_COUNT] = {false, false, false, false, false, false};
    static constexpr bool neutral_base_visible[SENSOR_COUNT] = {true, true, true, true, true, true};
    static constexpr bool alliance_base_visible_if_scored[SENSOR_COUNT] = {true, true, true, true, true, true};

    // --- Corridor culling ---
    static constexpr float CULL_MARGIN = 0.01f; // inches of slack so float rounding never drops a real hit
    static constexpr int MAX_OBJECT_SEGMENTS =
        std::size(low_center_base) + std::size(neutral_bases) + std::size(alliance_bases) +
        std::size(cups_and_pins_next_to_walls) + std::size(pins_and_cups);

    // A corridor in ray coordinates: u = distance along the ray, v = sideways offset from it
    struct Corridor { float u_min, u_max, v_min, v_max; };

    // The map pieces one sensor's rays could hit this tick, grouped the way get_intersection_full() checks them
    struct RayCandidates {
        bool center_circle = false;
        int object_count = 0;
        int loader_count = 0;
        int wall_count = 0;
        const Line_* object_segs[MAX_OBJECT_SEGMENTS];
        const Line_* loader_segs[std::size(match_loaders)];
        const Line_* wall_segs[std::size(walls)];
    };
    std::array<RayCandidates, SENSOR_COUNT> ray_candidates;

    std::array<pros::Distance*, SENSOR_COUNT> distance_collection = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
    std::array<Trig, SENSOR_COUNT> mountTrigs;
    std::array<Timer, SENSOR_COUNT> disableTimers;

    // Disabling line obstacles
    std::vector<Line_>* disabling_line_obstacles = nullptr;

    // Disabling circle obstacles
    std::vector<Circle>* disabling_circle_obstacles = nullptr;

    // Gaussian cheatsheeet for dynamic sigma
    static constexpr int GAUSSIAN_LUT_RES = 2048;
    static constexpr float GAUSSIAN_LUT_RANGE = 4.0f;
    static constexpr float GAUSSIAN_LUT_MULTIPLIER = GAUSSIAN_LUT_RES / GAUSSIAN_LUT_RANGE;
    alignas(64) float gaussian_lut[GAUSSIAN_LUT_RES];

    // Particles
    std::array<Particle, PARTICLE_COUNT> particles_array;
    std::array<bool, PARTICLE_COUNT> valid_particles;
    std::array<Particle, PARTICLE_COUNT> new_gen_array;
    std::array<Particle, PARTICLE_COUNT>* particles_ptr = &particles_array;
    std::array<Particle, PARTICLE_COUNT>* new_gen_ptr = &new_gen_array;
    Trig currTrig;
    std::mt19937 gen;
    lemlib::Chassis* chassis;
    lemlib::Drivetrain* dt;
    bool vertical_tracking_mode;
    pros::Task* MclTrackingTask = nullptr;
    bool autoSync = false;
    float lastImuTheta = 0.0;
    pros::Rotation* vertical_tracking_wheel = nullptr;
    float vert_c = 0.0;
    float vert_offset = 0.0;
    float last_vertical_reading = 0.0;
    pros::Rotation* horizontal_tracking_wheel = nullptr;
    float horiz_c = 0.0;
    float horiz_offset = 0.0;
    float last_horizontal_reading = 0.0;
    Pose lastResamplePose = {0, 0, 0};
    float latest_speed = 0.0;
    // Sensor lag compensation
    float step_x = 0.0f, step_y = 0.0f, step_theta = 0.0f;

    lemlib::Pose odomLast = {0, 0, 0};
    float mspt = MSPT_IDLE;
    float inv_mspt = 1 / mspt;
    Timer t = Timer(mspt);
    Pose rawMcl = {0, 0, 0};
    Coord spread = {0, 0};  // vexsim: the particles' standard deviation in x and y (updateSpread)

    // set_pose() can be called from the autonomous task while the MCL task is in the middle of a tick.
    // The request is stored here and the MCL task applies it at the start of its next tick.
    struct PoseRequest { float x, y, vex_theta, spread; };
    PoseRequest pose_request = {0.0f, 0.0f, 0.0f, 0.0f};
    std::atomic<bool> pose_requested{false};

    // Sensor data access
    std::array<bool, SENSOR_COUNT> valid_sensors;
    std::array<int, SENSOR_COUNT> sensor_readings_mm;
    std::array<float, SENSOR_COUNT> sensor_readings_inch;
    std::array<int, SENSOR_COUNT> sensor_confs;
    std::array<bool, SENSOR_COUNT> disabled_sensors = {false, false, false, false, false, false};
    std::array<int, SENSOR_COUNT> sensor_object_sizes;
    std::array<float, SENSOR_COUNT> sensor_object_velocities;

    // --- Extra values for the SD-card log (format notes at the top of MclTracking.cpp) ---
    // Why each sensor reading was or wasn't used this tick
    static constexpr int SENSOR_USED = 0;
    static constexpr int SENSOR_DISABLED = 1;        // disableSens() / disableSensFor()
    static constexpr int SENSOR_OUT_OF_RANGE = 2;    // > 2000 mm or < 10 mm
    static constexpr int SENSOR_LOW_CONFIDENCE = 3;  // > 200 mm with confidence < CONFIDENCE_THRESHOLD
    static constexpr int SENSOR_OBSTACLE = 4;        // ray crosses a disabling line/circle obstacle
    static constexpr int SENSOR_WALL_ANGLE = 5;      // wall hit at a grazing angle (WALL_ANGLE_COS_SQR_THRESHOLD)
    std::array<int, SENSOR_COUNT> sensor_status;
    // The motion predict() applied this tick, so a replay can reproduce MCL exactly
    float log_d_vert = 0.0f, log_d_horiz = 0.0f, log_d_theta = 0.0f;
    // Filter state this tick
    float log_ess = 0.0f;
    bool log_resampled = false, log_collapsed = false;
    int log_valid_particles = 0;
    int set_pose_count = 0;  // set_pose() / uniform_reset() calls, including collapse re-seeds
    int log_marker = 0;      // tags a test segment, see setLogMarker()

    static constexpr int NOISE_POOL_SIZE = 2048;
    static constexpr int NOISE_MASK = NOISE_POOL_SIZE - 1;

    alignas(64) std::array<float, NOISE_POOL_SIZE> noise_pool;
    std::normal_distribution<float> dist;
    int noise_idx = 0;
    int regen_idx = 0;
    static constexpr int REGEN_PT = 3;

    // Helper to get next noise value
    inline float next_noise() {
        noise_idx = (noise_idx + 123) & NOISE_MASK;
        return noise_pool[noise_idx];
    }

    inline void regen_noise() {
        float v = dist(gen); noise_pool[regen_idx] = v; noise_pool[regen_idx+1] = -v;
        regen_idx = (regen_idx + 2) & NOISE_MASK;
    }

    float vertical_drift = 0.0;
    float horizontal_drift = 0.0;

    float intersect_line(Coord ray, Line_ wall, float max_range, float rayCos, float raySin);

    float intersect_circle(Coord ray, Circle c, float max_range, float dx, float dy);

    std::pair<float, bool> get_intersection_full(Coord origin, Trig rayTrig, int sensor_idx);

    // Corridor culling
    static bool segment_in_corridor(const Line_& seg, Trig ray, const Corridor& c);
    static bool circle_in_corridor(const Circle& circle, Trig ray, const Corridor& c);
    void build_candidates(int sensor_idx, Trig ray, const Corridor& c);
    std::pair<float, bool> get_intersection_culled(Coord origin, Trig rayTrig, int sensor_idx);
    void reseed(float x, float y, float vex_theta, float spread);

public:
    MclTracking(lemlib::Chassis* chassis, lemlib::Drivetrain* dt, std::array<pros::Distance*, SENSOR_COUNT> dist_collection, std::tuple<pros::Rotation*, float, float> vertical_tracking_wheel, std::tuple<pros::Rotation*, float, float> horizontal_tracking_wheel, float start_x, float start_y, float start_vex_theta, bool autoSync_ = true);

    // Update particles and pTrigs
    void predict();

    void update_weights();

    void resample();

    std::pair<Pose, float> get_estimate();

    void set_pose(float x, float y, float vex_theta, float resample_variance = DIST_RESAMPLE_STDEV);

    Pose updateMcl();

    void updateBotPose();

    void startTracking();

    void stopSyncing();

    void startSyncing();

    void stopTracking();

    void logMcl();

    void updateSpread(Pose around);  // vexsim

    void uniform_reset();

    void enableSens(int sens);

    void disableSens(int sens);

    void disableSensFor(int sens, float ms);

    void startAsyncLogger();

    void stopAsyncLogger();

    // Tag the following log ticks with a number (e.g. a test id); it is written on every stats line until changed
    void setLogMarker(int marker);

    void setObstacles(std::vector<Line_>* newLineObstaclesPtr = nullptr, std::vector<Circle>* newCirleObstaclesPtr = nullptr);

    void setDrift(float verticalDrift, float horizontalDrift);

    void setPinAndCupDisability(int index, bool visible);

    void setAllianceBaseScored(int index, bool scored);

    float getDTWheelDegrees();

    Pose getRawMcl();

    Coord getSpread();  // vexsim: the particles' spread, for vexsim's logger

    ~MclTracking();
};

#endif