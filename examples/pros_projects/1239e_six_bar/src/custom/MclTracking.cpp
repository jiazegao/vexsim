#include <cstdlib>  // vexsim
#if __has_include("vexsim/sim.hpp")  // vexsim
#include "vexsim/sim.hpp"
#endif
#include "custom/MclTracking.hpp"
#include "custom/Tracking_Util.hpp"
#include "custom/configs.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/odom.hpp"
#include "pros/motor_group.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <random>
#include <queue>

#include "pros/rtos.h"

#ifdef VEXSIM
// vexsim: MCL draws what it sees on the simulator's field, in the layers the browser app
// draws a real MCL log in: each sensor's ray to its reading, every 16th particle, and the
// particles' 2-sigma spread around the estimate.
namespace {
void drawRay(float mm, float x, float y, float angle) {
    const bool seen = mm < 9000;
    const float length = seen ? mm / 25.4f : 10.0f;
    const float ex = x + length * std::cos(angle), ey = y + length * std::sin(angle);
    vexsim::draw_line("rays", x, y, ex, ey, seen ? vexsim::Color::yellow : vexsim::Color::muted);
    if (seen) vexsim::draw_point("rays", ex, ey, vexsim::Color::yellow, 5);
}
}  // namespace
#endif

// --- Async Logging Variables ---
//
// SD-card log format: one block per MCL tick, lines in this order (comma-separated):
//   6 sensor lines   mm, sensor x, sensor y, ray angle (std rad), confidence, object size (0-400),
//                    object velocity (m/s), status
//                    status: 0 used, 1 disabled, 2 out of range, 3 low confidence, 4 obstacle, 5 wall-angle gate
//   LOG_AMOUNT particle lines   x, y
//   time line        seconds on mclLogTimer
//   pose line        MCL x, y, theta (std rad)
//   stats line       std x, std y (the original two values, still first), then
//                    chassis x, y, theta (LemLib pose after this tick's sync; VEX degrees),
//                    chassis speed x, y (in/s), theta (deg/s) (lemlib::getSpeed),
//                    d_vert, d_horiz (in), d_theta (rad): the motion predict() applied this tick,
//                    vertical wheel, horizontal wheel (cumulative wheel degrees), IMU heading (std rad),
//                    ESS (nan after a collapse), resampled (0/1), collapsed (0/1), particles that passed the gates,
//                    DIST_SYNC_PROP in effect, disabled pins/cups (bit mask), scored alliance bases (bit mask),
//                    set_pose() count, marker (setLogMarker), compute time so far this tick (ms)
// Older logs: 4-field sensor lines (before 11/29), 5 fields (with confidence, 11/29 morning), stats line "std x,std y,".
enum class LogType { PARTICLE, POSE, SENSOR, STATS };

static constexpr int LOG_MAX_VALUES = 24;
struct LogData {
    LogType type;
    int n = 0;                 // number of values in v
    float v[LOG_MAX_VALUES];   // payload; for POSE: time, x, y, theta
};

static void write_values(std::ostream& out, const float* v, int n) {
    for (int k = 0; k < n; k++) {
        if (k) out << ',';
        out << v[k];
    }
    out << '\n';
}

std::queue<LogData> log_queue;
pros::Mutex log_mutex;
pros::Task* asyncLogTask = nullptr;

float MclTracking::intersect_line(Coord ray, Line_ wall, float max_range, float rayCos, float raySin) {

    // Vert wall
    float xMin = std::min(wall.p1.x, wall.p2.x);
    float xMax = std::max(wall.p1.x, wall.p2.x);
    float yMin = std::min(wall.p1.y, wall.p2.y);
    float yMax = std::max(wall.p1.y, wall.p2.y);

    if ((rayCos > 0 && ray.x > xMax) ||
        (rayCos < 0 && ray.x < xMin) ||
        (raySin > 0 && ray.y > yMax) ||
        (raySin < 0 && ray.y < yMin)) return max_range;

    float x1 = wall.p1.x; float y1 = wall.p1.y;
    float x2 = wall.p2.x; float y2 = wall.p2.y;
    float x3 = ray.x;     float y3 = ray.y;
    float x4 = ray.x + rayCos * max_range;
    float y4 = ray.y + raySin * max_range;

    float den = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
    if (std::abs(den) < 1e-6f) return max_range;

    float t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / den;
    float u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / den;

    if (t >= 0 && t <= 1 && u >= 0 && u <= 1) return u * max_range;
    return max_range;
}

float MclTracking::intersect_circle(Coord ray, Circle c, float max_range, float dx, float dy) {
    // Bound check
    float x_diff = ray.x - c.x;
    float y_diff = ray.y - c.y;
    float c_temp = max_range + c.radius;
    if (x_diff * x_diff + y_diff * y_diff > c_temp * c_temp) {
        return max_range; 
    }
    // Calculations
    float fx = ray.x - c.x;
    float fy = ray.y - c.y;
    float b = 2 * (fx * dx + fy * dy);
    float val_c = (fx * fx + fy * fy) - (c.radius * c.radius);
    float discriminant = b * b - 4 * val_c;
    if (discriminant < 0) return max_range;
    discriminant = std::sqrtf(discriminant);
    float t1 = (-b - discriminant) * 0.5f;
    float t2 = (-b + discriminant) * 0.5f;
    if (t1 >= 0 && t1 <= max_range) return t1;
    if (t2 >= 0 && t2 <= max_range) return t2;
    return max_range;
}

std::pair<float, bool> MclTracking::get_intersection_full(Coord origin, Trig rayTrig, int sensor_idx) {
    float p_dist = MAX_RANGE;
    bool hit_wall = false;

    // Center base
    if (!low_center_base_visible[sensor_idx]) {
        p_dist = std::min(p_dist, intersect_circle(origin, high_center_base, MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
    }
    else {
        for (const auto& l_ : low_center_base) {
            p_dist = std::min(p_dist, intersect_line(origin, l_, MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
        }
    }

    // Neutral bases
    if (neutral_base_visible[sensor_idx]) {
        for (const auto& l_ : neutral_bases) {
            p_dist = std::min(p_dist, intersect_line(origin, l_, MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
        }
    }

    // Alliance bases
    if (alliance_base_visible_if_scored[sensor_idx]) {
        for (int al_b_i = 0; al_b_i < 4; al_b_i++) {
            if (alliance_base_scored[al_b_i]) {
                p_dist = std::min(p_dist, intersect_line(origin, alliance_bases[al_b_i*4], MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
                p_dist = std::min(p_dist, intersect_line(origin, alliance_bases[al_b_i*4+1], MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
                p_dist = std::min(p_dist, intersect_line(origin, alliance_bases[al_b_i*4+2], MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
                p_dist = std::min(p_dist, intersect_line(origin, alliance_bases[al_b_i*4+3], MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
            }
        }
    }
    
    // Pins & Cups next to walls
    for (const auto& l_ : cups_and_pins_next_to_walls) {
        p_dist = std::min(p_dist, intersect_line(origin, l_, MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
    }

    // Pins & Cups
    for (int p_c_i = 0; p_c_i < 12; p_c_i++) {
        if (cup_and_pin_disabled[p_c_i]) continue;
        p_dist = std::min(p_dist, intersect_line(origin, pins_and_cups[p_c_i*2], MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
        p_dist = std::min(p_dist, intersect_line(origin, pins_and_cups[p_c_i*2+1], MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
    }

    // If didn't intersect any field objections, check the matchloaders and walls
    if (std::abs(p_dist-MAX_RANGE) < 1e-6) {
        // Matchloaders
        for (const auto& l_ : match_loaders) {
            p_dist = std::min(p_dist, intersect_line(origin, l_, MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
        }
        // Walls
        if (std::abs(p_dist-MAX_RANGE) < 1e-6) {
            for (const auto& wall : walls) {
                p_dist = std::min(p_dist, intersect_line(origin, wall, MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
                // Immediately break if intersect with one of the walls
                if (std::abs(p_dist-MAX_RANGE) > 1e-6) {
                    hit_wall = true;
                    break;
                }
            }
        }
    }

    return {p_dist, hit_wall};
}

// --- Corridor culling -------------------------------------------------------------------------
//
// Ray coordinates: for a ray pointing along (cos, sin), describe any point (x, y) by
//   u =  x*cos + y*sin    how far along the ray direction the point is
//   v = -x*sin + y*cos    how far to the side of the ray the point is
// A ray that starts at (u0, v0) only ever visits points with v == v0 and u0 <= u <= u0 + MAX_RANGE.

// Could a ray starting anywhere in corridor c hit this segment? false means certainly not.
bool MclTracking::segment_in_corridor(const Line_& seg, Trig ray, const Corridor& c) {
    float u1 =  ray.cos_m * seg.p1.x + ray.sin_m * seg.p1.y;
    float u2 =  ray.cos_m * seg.p2.x + ray.sin_m * seg.p2.y;
    float v1 = -ray.sin_m * seg.p1.x + ray.cos_m * seg.p1.y;
    float v2 = -ray.sin_m * seg.p2.x + ray.cos_m * seg.p2.y;

    // 1. Entirely to one side of the corridor: no ray crosses it
    if (std::max(v1, v2) < c.v_min - CULL_MARGIN) return false;
    if (std::min(v1, v2) > c.v_max + CULL_MARGIN) return false;
    // 2. Entirely behind every ray's starting point
    if (std::max(u1, u2) < c.u_min - CULL_MARGIN) return false;
    // 3. Entirely beyond MAX_RANGE, even from the farthest-forward starting point
    if (std::min(u1, u2) > c.u_max + MAX_RANGE + CULL_MARGIN) return false;
    return true;
}

// The same test for a circle, which covers center +- radius in both u and v
bool MclTracking::circle_in_corridor(const Circle& circle, Trig ray, const Corridor& c) {
    float u =  ray.cos_m * circle.x + ray.sin_m * circle.y;
    float v = -ray.sin_m * circle.x + ray.cos_m * circle.y;
    float r = circle.radius + CULL_MARGIN;
    return v + r >= c.v_min && v - r <= c.v_max
        && u + r >= c.u_min && u - r <= c.u_max + MAX_RANGE;
}

// Fill ray_candidates[sensor_idx] with the map pieces inside corridor c.
// Same visibility rules and same grouping as get_intersection_full().
void MclTracking::build_candidates(int sensor_idx, Trig ray, const Corridor& c) {
    RayCandidates& rc = ray_candidates[sensor_idx];
    rc.center_circle = false;
    rc.object_count = 0;
    rc.loader_count = 0;
    rc.wall_count = 0;

    auto add_object = [&](const Line_& seg) {
        if (segment_in_corridor(seg, ray, c)) rc.object_segs[rc.object_count++] = &seg;
    };

    // Field objects
    if (!low_center_base_visible[sensor_idx]) {
        rc.center_circle = circle_in_corridor(high_center_base, ray, c);
    }
    else {
        for (const auto& seg : low_center_base) add_object(seg);
    }
    if (neutral_base_visible[sensor_idx]) {
        for (const auto& seg : neutral_bases) add_object(seg);
    }
    if (alliance_base_visible_if_scored[sensor_idx]) {
        for (int al_b_i = 0; al_b_i < 4; al_b_i++) {
            if (!alliance_base_scored[al_b_i]) continue;
            for (int k = 0; k < 4; k++) add_object(alliance_bases[al_b_i*4 + k]);
        }
    }
    for (const auto& seg : cups_and_pins_next_to_walls) add_object(seg);
    for (int p_c_i = 0; p_c_i < 12; p_c_i++) {
        if (cup_and_pin_disabled[p_c_i]) continue;
        add_object(pins_and_cups[p_c_i*2]);
        add_object(pins_and_cups[p_c_i*2 + 1]);
    }

    // Match loaders and walls get their own lists: they're only checked when no object is hit
    for (const auto& seg : match_loaders) {
        if (segment_in_corridor(seg, ray, c)) rc.loader_segs[rc.loader_count++] = &seg;
    }
    for (const auto& seg : walls) {
        if (segment_in_corridor(seg, ray, c)) rc.wall_segs[rc.wall_count++] = &seg;
    }
}

// get_intersection_full(), but walking this tick's candidate lists instead of the whole map.
// For any ray origin inside the corridor it returns exactly what get_intersection_full() returns.
std::pair<float, bool> MclTracking::get_intersection_culled(Coord origin, Trig rayTrig, int sensor_idx) {
    const RayCandidates& rc = ray_candidates[sensor_idx];
    float p_dist = MAX_RANGE;
    bool hit_wall = false;

    // Field objects
    if (rc.center_circle) {
        p_dist = std::min(p_dist, intersect_circle(origin, high_center_base, MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
    }
    for (int k = 0; k < rc.object_count; k++) {
        p_dist = std::min(p_dist, intersect_line(origin, *rc.object_segs[k], MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
    }

    // If didn't intersect any field objects, check the matchloaders and walls
    if (std::abs(p_dist-MAX_RANGE) < 1e-6) {
        for (int k = 0; k < rc.loader_count; k++) {
            p_dist = std::min(p_dist, intersect_line(origin, *rc.loader_segs[k], MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
        }
        if (std::abs(p_dist-MAX_RANGE) < 1e-6) {
            for (int k = 0; k < rc.wall_count; k++) {
                p_dist = std::min(p_dist, intersect_line(origin, *rc.wall_segs[k], MAX_RANGE, rayTrig.cos_m, rayTrig.sin_m));
                // Immediately break if intersect with one of the walls
                if (std::abs(p_dist-MAX_RANGE) > 1e-6) {
                    hit_wall = true;
                    break;
                }
            }
        }
    }

    return {p_dist, hit_wall};
}

MclTracking::MclTracking(lemlib::Chassis* chassis, lemlib::Drivetrain* dt, std::array<pros::Distance*, SENSOR_COUNT> dist_collection, std::tuple<pros::Rotation*, float, float> vertical_tracking_wheel, std::tuple<pros::Rotation*, float, float> horizontal_tracking_wheel, float start_x, float start_y, float start_vex_theta, bool autoSync_) {
    this->chassis = chassis;
    this->dt = dt;
    for (int i = 0; i < SENSOR_COUNT; i++) {this->distance_collection[i] = dist_collection[i];}
    this->autoSync = autoSync_;

    this->vertical_tracking_wheel = get<0>(vertical_tracking_wheel);
    if (this->vertical_tracking_wheel != nullptr) {
        this->vert_c = get<1>(vertical_tracking_wheel)*std::numbers::pi;
        this->vert_offset = get<2>(vertical_tracking_wheel);
        this->last_vertical_reading = this->vertical_tracking_wheel->get_position()/100.0f;
    }
    else {
        this->vert_c = dt->wheelDiameter*std::numbers::pi;
        this->vert_offset = 0.0;
        this->last_vertical_reading = getDTWheelDegrees();
    }

    this->horizontal_tracking_wheel = get<0>(horizontal_tracking_wheel);
    if (this->horizontal_tracking_wheel != nullptr) {
        this->horiz_c = get<1>(horizontal_tracking_wheel)*std::numbers::pi;
        this->horiz_offset = get<2>(horizontal_tracking_wheel);
        this->last_horizontal_reading = -this->horizontal_tracking_wheel->get_position()/100.0f;
    }
    else {
        this->horiz_c = 0.0;
        this->horiz_offset = 0.0;
        this->last_horizontal_reading = 0.0;
    }

#ifdef VEXSIM
    // vexsim: seeded from the simulation's seed (VEXSIM_SEED), so a run can be repeated exactly.
    const char* seed = std::getenv("VEXSIM_SEED");
    gen = std::mt19937(seed ? std::strtoul(seed, nullptr, 10) : 0u);
#else
    std::random_device rd;
    gen = std::mt19937(rd());
#endif
    
    this->lastImuTheta = vexToStd(this->chassis->getPose().theta);
    std::normal_distribution<float> x_init(start_x, DIST_RESAMPLE_STDEV);
    std::normal_distribution<float> y_init(start_y, DIST_RESAMPLE_STDEV);

    particles_ptr = &particles_array;
    new_gen_ptr = &new_gen_array;

    auto& particles = *particles_ptr;
    for (int i = 0; i < PARTICLE_COUNT; i++) {
        particles[i] = {{x_init(gen), y_init(gen)}, 1.0f};
    }

    // Mount trig calculation
    for(int i = 0; i < SENSOR_COUNT; i++) {
        mountTrigs[i] = {std::cosf(sensor_mounts[i].theta), std::sinf(sensor_mounts[i].theta)};
    }

    // Pre-generated noise
    dist = std::normal_distribution<float>(0.0f, 1.0f);
    for (int i = 0; i < NOISE_POOL_SIZE; i += 2) { float v = dist(gen); noise_pool[i] = v; noise_pool[i+1] = -v; }

    // Reset timers
    for (int i = 0; i < SENSOR_COUNT; i++) {
        disableTimers[i] = Timer(0);
    }

    // Initialize gaussian lut
    for (int i = 0; i < GAUSSIAN_LUT_RES; i++) {
        float x = (static_cast<float>(i) / GAUSSIAN_LUT_RES) * GAUSSIAN_LUT_RANGE;
        gaussian_lut[i] = std::exp(-(x * x) / 2.0f);
    }
}

void MclTracking::predict() {
    // Refresh noise
    noise_idx = gen() & NOISE_MASK;

    // Update theta deviation
    float currentImuTheta = vexToStd(chassis->getPose().theta);

    float d_theta = currentImuTheta - lastImuTheta;
    while (d_theta > M_PI) d_theta -= 2 * M_PI;
    while (d_theta < -M_PI) d_theta += 2 * M_PI;

    // Arc Approximation
    float half_d_theta = d_theta * 0.5f;
    float move_scale;

    // Half angle trig
    currTrig.cos_m = std::cosf(rawMcl.theta + half_d_theta);
    currTrig.sin_m = std::sinf(rawMcl.theta + half_d_theta);

    // Temporarily estimate rawMcl theta
    rawMcl.theta += d_theta;

    // Avoid division by zero when driving straight
    if (std::abs(d_theta) < 1e-6f) {
        move_scale = 1.0f;
    }
    else {
        move_scale = std::sinf(half_d_theta) / half_d_theta;
    }

    // Noise variables
    float drift_variance = std::hypotf(vertical_drift, horizontal_drift) * 0.5f;

    // Calculate vertical tracking wheel vector
    float vert_reading = 0.0f;
    // Retrieve reading from verticle tracking wheel
    if (vertical_tracking_wheel != nullptr) {
        vert_reading = vertical_tracking_wheel->get_position() * 0.01f;
    }
    // Retrieve readings from drive motors
    else {
        vert_reading = getDTWheelDegrees();
    }
    float d_vert_raw = (vert_reading-last_vertical_reading) * 0.0027777777777f * vert_c;
    last_vertical_reading = vert_reading;

    // Calculate horizontal tracking wheel vector
    float horiz_reading = 0.0f;
    // Retrieve reading from horizontal tracking wheel
    if (horizontal_tracking_wheel != nullptr) {
        horiz_reading = -horizontal_tracking_wheel->get_position() * 0.01f;
    }
    float d_horiz_raw = (horiz_reading-last_horizontal_reading) * 0.0027777777777f * horiz_c;
    last_horizontal_reading = horiz_reading;

    // Get raw reading
    float d_vert_pure = d_vert_raw - (vert_offset * d_theta) + vertical_drift;
    float d_horiz_pure = d_horiz_raw + (horiz_offset * d_theta) + horizontal_drift;

    this->latest_speed = std::hypotf(d_vert_pure, d_horiz_pure) * inv_mspt * 1000.0f;

    // Sensor lag compensation: record the step size for this tick
    step_x = (d_vert_pure*currTrig.cos_m + d_horiz_pure*currTrig.sin_m) * move_scale;
    step_y = (d_vert_pure*currTrig.sin_m - d_horiz_pure*currTrig.cos_m) * move_scale;
    step_theta = d_theta;

    // If horizontal wheel is absent, introduce more variance
    float horiz_dependent_variance = 0.0f;
    if (horizontal_tracking_wheel == nullptr) {
        horiz_dependent_variance = d_vert_pure * HORIZ_DEPENDENT_VARIANCE_PROP;
    }

    auto& particles = *particles_ptr;
    for (int i = 0; i < PARTICLE_COUNT; i++) {
        auto& p = particles[i];

        // Get noise
        float vert_noise = 1.0f + next_noise()*TRACKING_WHEEL_VARIANCE;
        float horiz_noise = 1.0f + next_noise()*TRACKING_WHEEL_VARIANCE;

        // Forward / Backward motion with noise
        float forward_dist = d_vert_pure * vert_noise + next_noise()*drift_variance;
        float strafe_dist = d_horiz_pure * horiz_noise + next_noise()*drift_variance + next_noise()*horiz_dependent_variance;

        // Update position using Arc Approximation
        float local_vert = forward_dist * move_scale;
        float local_horiz = strafe_dist * move_scale + next_noise()*HORIZ_CONSTANT_NOISE;

        p.pose.x += local_vert*currTrig.cos_m + local_horiz*currTrig.sin_m;
        p.pose.y += local_vert*currTrig.sin_m - local_horiz*currTrig.cos_m;
    }

    // Full angle trig
    currTrig.cos_m = std::cosf(rawMcl.theta);
    currTrig.sin_m = std::sinf(rawMcl.theta);

    lastImuTheta = currentImuTheta;

    // For the log: the motion applied this tick
    log_d_vert = d_vert_pure;
    log_d_horiz = d_horiz_pure;
    log_d_theta = d_theta;
}

void MclTracking::update_weights() {

    // Pre-processing filters
    float active_sensors = 0.0f;
    Coord sensor_offsets[SENSOR_COUNT];
    float log_sx[SENSOR_COUNT], log_sy[SENSOR_COUNT], log_ray[SENSOR_COUNT];

    // Sensor lag compensation: calculate the lagged position of the robot
    float x_lag = step_x * SENSOR_LAG_MS * inv_mspt;
    float y_lag = step_y * SENSOR_LAG_MS * inv_mspt;
    float theta_lag = step_theta * SENSOR_LAG_MS * inv_mspt;
    float lagTheta = rawMcl.theta - theta_lag;
    Trig lagTrig = {std::cosf(lagTheta), std::sinf(lagTheta)};
    float now_x = rawMcl.x + step_x;
    float now_y = rawMcl.y + step_y;

    // Use rawMcl location to perform obstacle intersections
    for (int i = 0; i < SENSOR_COUNT; i++) {
        sensor_readings_mm[i] = distance_collection[i]->get();
        sensor_readings_inch[i] = sensor_readings_mm[i] * mmToInch;
        sensor_confs[i] = distance_collection[i]->get_confidence();
        sensor_object_sizes[i] = distance_collection[i]->get_object_size();
        sensor_object_velocities[i] = distance_collection[i]->get_object_velocity();
        valid_sensors[i] = true;
        sensor_status[i] = SENSOR_USED;

        // Sensor positions
        float sx = rawMcl.x + (sensor_mounts[i].x * currTrig.cos_m - sensor_mounts[i].y * currTrig.sin_m);
        float sy = rawMcl.y + (sensor_mounts[i].x * currTrig.sin_m + sensor_mounts[i].y * currTrig.cos_m);
        float ray_ang = rawMcl.theta + sensor_mounts[i].theta;
        log_sx[i] = sx;
        log_sy[i] = sy;
        log_ray[i] = ray_ang;
#ifdef VEXSIM
        if (i == 0) vexsim::draw_clear("rays");
        drawRay(sensor_readings_mm[i], sx, sy, ray_ang);  // vexsim
#endif

        // Lag-compensated sensor position and ray, used by every check below (the log keeps sx, sy, ray_ang)
        sensor_offsets[i].x = sensor_mounts[i].x * lagTrig.cos_m - sensor_mounts[i].y * lagTrig.sin_m - x_lag;
        sensor_offsets[i].y = sensor_mounts[i].x * lagTrig.sin_m + sensor_mounts[i].y * lagTrig.cos_m - y_lag;
        Coord sCoord = {now_x + sensor_offsets[i].x, now_y + sensor_offsets[i].y};

        float scos = lagTrig.cos_m * mountTrigs[i].cos_m - lagTrig.sin_m  * mountTrigs[i].sin_m;
        float ssin = lagTrig.sin_m * mountTrigs[i].cos_m + lagTrig.cos_m  * mountTrigs[i].sin_m;
        // Validify sensors

        // Case #1: Sensor disabled
        if (disabled_sensors[i]) {
            valid_sensors[i] = false;
            sensor_status[i] = SENSOR_DISABLED;
            continue;
        }
        // Case #2: Invalid reading
        if (sensor_readings_mm[i] > 2000) {
            valid_sensors[i] = false;
            sensor_status[i] = SENSOR_OUT_OF_RANGE;
            continue;
        }
        if (sensor_readings_mm[i] < 10) {
            valid_sensors[i] = false;
            sensor_status[i] = SENSOR_OUT_OF_RANGE;
            continue;
        }
        if (i == DISTSENSORS::BACK && sensor_readings_mm[i] < 200) {
            valid_sensors[i] = false;
            sensor_status[i] = SENSOR_OUT_OF_RANGE;
            continue;
        }
        if (i == DISTSENSORS::FRONT && sensor_readings_mm[i] < 200 && sensor_object_sizes[i] < 25) {
            valid_sensors[i] = false;
            sensor_status[i] = SENSOR_OUT_OF_RANGE;
            continue;
        }
        // Case #3: Invalid confidence
        if (sensor_readings_mm[i] > 200 && sensor_confs[i] < CONFIDENCE_THRESHOLD)  {
            valid_sensors[i] = false;
            sensor_status[i] = SENSOR_LOW_CONFIDENCE;
            continue;
        }
        // Case #4: Disqualifying intersection with obstacles

        // Test for intersections
        if (disabling_line_obstacles != nullptr) {
            for (auto line : *disabling_line_obstacles) {
                if (intersect_line(sCoord, line, MAX_RANGE, scos, ssin) < MAX_RANGE) {
                    valid_sensors[i] = false;
                    sensor_status[i] = SENSOR_OBSTACLE;
                    break;
                }
            }
        }
        if (!valid_sensors[i]) continue;

        if (disabling_circle_obstacles != nullptr) {
            for (auto circle : *disabling_circle_obstacles) {
                if (intersect_circle(sCoord, circle, MAX_RANGE, scos, ssin) < MAX_RANGE) {
                    valid_sensors[i] = false;
                    sensor_status[i] = SENSOR_OBSTACLE;
                    break;
                }
            }
        }
        if (!valid_sensors[i]) continue;

        active_sensors += 1.0f; // Increment valid sensors
    }
    
    // Calculate sensor trig
    std::array<Trig, SENSOR_COUNT> sensor_trigs;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (valid_sensors[i]) {
            
            // Calculate sensor trig
            sensor_trigs[i] = {std::cosf(lagTheta + sensor_mounts[i].theta), std::sinf(lagTheta + sensor_mounts[i].theta)};
            Coord sensor_coord = {now_x + sensor_offsets[i].x, now_y + sensor_offsets[i].y};

            // Check angle between ray and wall only when ray hits wall
            if (get_intersection_full(sensor_coord, sensor_trigs[i], i).second) {
                // Compute cosine^2 between the sensor ray and the wall
                int wall_index = 0;
                for (int k = 0; k < 4; k++) {
                    if (intersect_line(sensor_coord, walls[k], 10000.0f, sensor_trigs[i].cos_m, sensor_trigs[i].sin_m) < 10000.0f) {
                        wall_index = k;
                        break;
                    }
                }

                float cos_sqr = 0.0f;
                // Bottom or Top wall
                if (wall_index == 0 || wall_index == 2) cos_sqr = sensor_trigs[i].cos_m * sensor_trigs[i].cos_m;
                // Left or Right wall
                else cos_sqr = 1 - (sensor_trigs[i].cos_m * sensor_trigs[i].cos_m);

                if (cos_sqr > WALL_ANGLE_COS_SQR_THRESHOLD) {
                    valid_sensors[i] = false;
                    sensor_status[i] = SENSOR_WALL_ANGLE;
                    active_sensors -= 1.0f;
                }
            }
        }
    }

    // Log all sensor lines once every check has run, so each line carries its final status
    if (mclLogType == SDCARD) {
        LogData sLog[SENSOR_COUNT];
        for (int i = 0; i < SENSOR_COUNT; i++) {
            sLog[i].type = LogType::SENSOR;
            sLog[i].n = 8;
            sLog[i].v[0] = sensor_readings_mm[i];
            sLog[i].v[1] = log_sx[i];
            sLog[i].v[2] = log_sy[i];
            sLog[i].v[3] = log_ray[i];
            sLog[i].v[4] = sensor_confs[i];
            sLog[i].v[5] = sensor_object_sizes[i];
            sLog[i].v[6] = sensor_object_velocities[i];
            sLog[i].v[7] = sensor_status[i];
        }
        log_mutex.take();
        for (int i = 0; i < SENSOR_COUNT; i++) log_queue.push(sLog[i]);
        log_mutex.give();
    }

    // Calculate sigma
    float inv_sigmas[SENSOR_COUNT]; // Calculate inv_sigmas along the way
    float sensor_count_multiplier = (active_sensors > 0) ? std::sqrtf(active_sensors * SENSOR_COUNT_SCALING) : 1.0f;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (valid_sensors[i]) {
            // Sigma in inches: <= 200mm -> 0.787 inch ; > 200mm -> %5 reading inch
            float sigma = (sensor_readings_mm[i] <= 200) ? DIST_SENS_BELOW_200MM_STDEV : (sensor_readings_inch[i] * DIST_SENS_ABOVE_200MM_MULTIPLIER);
            if (sensor_readings_mm[i] > 200) {
                float safe_conf = std::max((float)sensor_confs[i], 1.0f);
                sigma *= CONFIDENCE_SCALING_BASE / safe_conf;
            }

            // Sensor count dynamic scaling
            sigma *= sensor_count_multiplier;
            inv_sigmas[i] = 1.0f / sigma;
        }
    }

    // Process particles
    auto& derefP = *particles_ptr;

    // --- Corridor culling, step 1: a box around every particle that will cast rays this tick ---
    // Calculate valid particles along the way
    auto robot_pos = chassis->getPose();

    float box_x_min = 1e9f, box_x_max = -1e9f;
    float box_y_min = 1e9f, box_y_max = -1e9f;
    log_valid_particles = 0;
    for (int i = 0; i < PARTICLE_COUNT; i++) {
        const auto& p = derefP[i];
        // Eliminate particles that are too far from the robot's current position or outside the field boundaries
        if (std::abs(p.pose.x) > PARTICLE_VALID_BOUND || std::abs(p.pose.y) > PARTICLE_VALID_BOUND) {
            valid_particles[i] = false;
            continue;
        }
        float diff_x = robot_pos.x - p.pose.x;
        float diff_y = robot_pos.y - p.pose.y;
        float diff_sqr = diff_x * diff_x + diff_y * diff_y;
        if (diff_sqr > MAX_DIFF_SQR) {
            valid_particles[i] = false;
            continue;
        }

        valid_particles[i] = true;
        log_valid_particles++;

        box_x_min = std::min(box_x_min, p.pose.x);
        box_x_max = std::max(box_x_max, p.pose.x);
        box_y_min = std::min(box_y_min, p.pose.y);
        box_y_max = std::max(box_y_max, p.pose.y);
    }

    // --- Corridor culling, step 2: per sensor, turn the box into a corridor and list what's inside ---
    // If every particle was gated the box is empty, no rays will be cast, and there's nothing to build.
    if (box_x_min <= box_x_max) {
        for (int j = 0; j < SENSOR_COUNT; j++) {
            if (!valid_sensors[j]) continue;
            const Trig& ray = sensor_trigs[j];

            // Ray origins are particle positions shifted by this sensor's mount offset
            float xs[2] = {box_x_min + sensor_offsets[j].x, box_x_max + sensor_offsets[j].x};
            float ys[2] = {box_y_min + sensor_offsets[j].y, box_y_max + sensor_offsets[j].y};

            // Rotate the box's 4 corners into ray coordinates; their extremes bound every ray origin
            Corridor c = {1e9f, -1e9f, 1e9f, -1e9f};
            for (float x : xs) {
                for (float y : ys) {
                    float u =  ray.cos_m * x + ray.sin_m * y;
                    float v = -ray.sin_m * x + ray.cos_m * y;
                    c.u_min = std::min(c.u_min, u);
                    c.u_max = std::max(c.u_max, u);
                    c.v_min = std::min(c.v_min, v);
                    c.v_max = std::max(c.v_max, v);
                }
            }

            build_candidates(j, ray, c);
        }
    }

    // Main particle loop: cast rays and update weights
    for (int i = 0; i < PARTICLE_COUNT; i++) {

        if (!valid_particles[i]) {
            derefP[i].weight = OUT_OF_BOUNDS_WEIGHT;
            continue;
        }

        auto& p = derefP[i];
        for (int j = 0; j < SENSOR_COUNT; j++) {
            if (!valid_sensors[j]) continue;

            auto& s_trig = sensor_trigs[j];

            // Transform Sensor Mount to World Space
            // (Standard 2D Rotation: x' = x*cos - y*sin, y' = x*sin + y*cos)
            float sx = p.pose.x + sensor_offsets[j].x;
            float sy = p.pose.y + sensor_offsets[j].y;

            Coord sCoord = {sx, sy};

            // Check for goal base intersection first
            auto [p_dist, hit_wall] = get_intersection_culled(sCoord, s_trig, j);

            // Calculate difference between predicted and actual sensor reading
            float diff = sensor_readings_inch[j] - p_dist;

            // Apply wall sigma scaling
            float z = std::abs(diff) * inv_sigmas[j];
            if (!hit_wall) z *= NON_WALL_Z_MULTIPLIER;

            // Gaussian LUT process
            float lut_idx_f = z * GAUSSIAN_LUT_MULTIPLIER;
            int lut_idx = (int)(lut_idx_f);

            // Interpolate Gaussian LUT
            float gauss;
            if (lut_idx < GAUSSIAN_LUT_RES - 1) {
                float frac = lut_idx_f - lut_idx;
                gauss = gaussian_lut[lut_idx] * (1.0f - frac) + gaussian_lut[lut_idx + 1] * frac;
            } else if (lut_idx < GAUSSIAN_LUT_RES) {
                gauss = gaussian_lut[lut_idx];
            } else {
                gauss = 0.0f;
            }

            float sensor_weight;
            if (hit_wall && diff > LONG_READING_TOLERANCE_THRESHOLD) sensor_weight = (gauss + LONG_READING_TOLERANCE) * LONG_READING_SCALE;
            else sensor_weight = gauss + FAULT_TOLERANCE;

            p.weight *= sensor_weight;
        }
    }
}

void MclTracking::resample() {
    // Refresh noise
    noise_idx = gen() & NOISE_MASK;
    
    auto& particles = *particles_ptr;
    auto& new_gen = *new_gen_ptr;

    // Calculate the total weight of all particles
    float total_weight = 0.0f;
    for (const auto& p : particles) {
        total_weight += p.weight;
    }

    // Average step distance
    float step = total_weight * INV_PARTICLE_COUNT;

    // Generate one random starting point inside the first gap
    std::uniform_real_distribution<float> starter(0.0f, step);
    float currPos = starter(gen);

    float cumWeight = particles[0].weight; // Cumulative weight
    int index = 0;  // particle index

    for (int m = 0; m < PARTICLE_COUNT; ++m) {
        // Walk down until reach target
        while (index < PARTICLE_COUNT-1 && currPos > cumWeight) {
            index++;
            cumWeight += particles[index].weight;
        }

        // Select particle at current position
        Particle selected = particles[index];
        selected.pose.x += next_noise() * DIST_RESAMPLE_STDEV;
        selected.pose.y += next_noise() * DIST_RESAMPLE_STDEV;
        selected.weight = 1.0f;

        new_gen[m] = selected;
        currPos += step;    // Increment currPos
    }
    std::swap(particles_ptr, new_gen_ptr);
}

std::pair<Pose, float> MclTracking::get_estimate() {
    float x = 0, y = 0;
    float total_weight = 0;

    auto& particles = *particles_ptr;
    for (int count = 0; count < PARTICLE_COUNT; count++) {
        const auto& p = particles[count];
        
        // Multiply each coordinate by the particle's weight
        x += p.pose.x * p.weight;
        y += p.pose.y * p.weight;

        total_weight += p.weight;

        // Log - Log Particle Positions
        if (mclLogType == SDCARD && count % LOG_RATIO == 0) {
            LogData pLog;
            pLog.type = LogType::PARTICLE;
            pLog.n = 2;
            pLog.v[0] = p.pose.x;
            pLog.v[1] = p.pose.y;

            log_mutex.take();
            log_queue.push(pLog);
            log_mutex.give();
        }
    }

    float total_weight_inv = (total_weight > 0) ? 1.0f / total_weight : 0.0f;

    // If weights collapse, reset around odom pose
    if (total_weight < 1e-20f) {
        auto pose = chassis->getPose();
        reseed(pose.x, pose.y, pose.theta, CRITICAL_RESAMPLE_STDEV);
        return {rawMcl, NAN};
    }

    // Normalize weights for next iteration
    float weight_sqr_sum = 0.0f;
    for (auto& p : particles) {
        p.weight *= total_weight_inv;
        weight_sqr_sum += p.weight * p.weight;
    }

    return {{
        x * total_weight_inv, 
        y * total_weight_inv, 
        rawMcl.theta
    }, 1.0f/weight_sqr_sum};
}

Pose MclTracking::updateMcl() {

    if (pose_requested.exchange(false)) {
        PoseRequest r = pose_request;
        reseed(r.x, r.y, r.vex_theta, r.spread);
    }

    // Update sensor disability
    for (int i = 0; i < SENSOR_COUNT; i++) {
        auto& t = disableTimers[i];
        if (t.timeoutMs < 1.0f || t.timeIsUp()) disabled_sensors[i] = false;
        else disabled_sensors[i] = true;
    }

    predict();  // Update position
    update_weights(); // Log sensor

    auto estimate = get_estimate(); // Log particles
    updateSpread(estimate.first);  // vexsim: for vexsim's logger (main.cpp)
#ifdef VEXSIM
    {
        auto& particles = *particles_ptr;
        vexsim::draw_clear("particles");
        for (int i = 0; i < PARTICLE_COUNT; i += 16) {
            vexsim::draw_point("particles", particles[i].pose.x, particles[i].pose.y, vexsim::Color::violet, 4);
        }
        vexsim::draw_clear("spread");
        vexsim::draw_ellipse("spread", estimate.first.x, estimate.first.y, 2 * spread.x, 2 * spread.y, 0,
                             vexsim::Color::blue);
    }
#endif
    log_ess = estimate.second;
    log_collapsed = std::isnan(estimate.second);
    log_resampled = false;

    // Skip resampling and updating rawMcl if estimate is NaN (weights collapsed)
    if (!std::isnan(estimate.second)) {
        // Prevent resampling during rotations at a single point
        float distSinceResample = std::hypotf(estimate.first.x - lastResamplePose.x, estimate.first.y - lastResamplePose.y);

        if ((estimate.second < CRITICAL_RESAMPLE_THRESHOLD) || (estimate.second < RESAMPLE_THRESHOLD && distSinceResample > MIN_DIST_FROM_RESAMPLE && latest_speed < MAX_VELO_RESAMPLE)) {
            resample();
            lastResamplePose = estimate.first;
            log_resampled = true;
        }

        rawMcl = estimate.first;

        // Sync to chassis
        if (autoSync) updateBotPose();
    }

    // Regenerate noise pool
    for (int i = 0; i < REGEN_PT; i++) {
        regen_noise();
    }

    // Log general position
    if (mclLogType == SDCARD) {
        logMcl();
    }

    return estimate.first;
}

void MclTracking::reseed(float x, float y, float vex_theta, float resample_variance) {
    float std_theta = vexToStd(vex_theta);
    std::normal_distribution<float> x_dist(x, resample_variance);
    std::normal_distribution<float> y_dist(y, resample_variance);

    this->lastImuTheta = vexToStd(this->chassis->getPose().theta);
    // Verticle / DT
    this->last_vertical_reading = (vertical_tracking_wheel != nullptr) ? vertical_tracking_wheel->get_position()*0.01f : getDTWheelDegrees();
    // Horizontal / NULL
    this->last_horizontal_reading = (horizontal_tracking_wheel != nullptr) ? -horizontal_tracking_wheel->get_position()*0.01f : 0.0f;
    this->latest_speed = 0.0f;

    auto& particles = *particles_ptr;
    for (auto& p : particles) {
        p.pose = {x_dist(gen), y_dist(gen)};
        p.weight = 1.0f;
    }

    rawMcl = {x, y, std_theta};
    set_pose_count++;
    step_x = step_y = step_theta = 0.0f;
}

void MclTracking::set_pose(float x, float y, float vex_theta, float resample_variance) {
    // Before startTracking() nothing else touches the particles: apply it now
    if (MclTrackingTask == nullptr) {
        reseed(x, y, vex_theta, resample_variance);
        return;
    }
    // Otherwise hand it to the MCL task (applied within one tick, 30 ms)
    pose_request = {x, y, vex_theta, resample_variance};
    pose_requested = true;
}

void MclTracking::uniform_reset() {
    std::uniform_real_distribution<float> x_dist(FIELD_NEG_HALF_LENGTH, FIELD_HALF_LENGTH);
    std::uniform_real_distribution<float> y_dist(FIELD_NEG_HALF_LENGTH, FIELD_HALF_LENGTH);

    this->lastImuTheta = vexToStd(this->chassis->getPose().theta);
    // Verticle / DT
    this->last_vertical_reading = (vertical_tracking_wheel != nullptr) ? vertical_tracking_wheel->get_position()*0.01f : getDTWheelDegrees();
    // Horizontal / NULL
    this->last_horizontal_reading = (horizontal_tracking_wheel != nullptr) ? -horizontal_tracking_wheel->get_position()*0.01f : 0.0f;
    this->latest_speed = 0.0f;

    auto& particles = *particles_ptr;
    for (auto& p : particles) {
        p.pose = {x_dist(gen), y_dist(gen)};
        p.weight = 1.0f;
    }

    rawMcl = {0, 0, lastImuTheta};
    set_pose_count++;
}

void MclTracking::updateBotPose() {

    if (!syncing) {DIST_SYNC_PROP = 0.0f; return;}
    
    if (std::abs(log_d_vert) > 0.03f) DIST_SYNC_PROP = DIST_SYNC_PROP_DRIVING;
    else DIST_SYNC_PROP = DIST_SYNC_PROP_IDLE;

    lemlib::Pose odomPose = chassis->getPose();

    // Interpolate target x
    float newX = odomPose.x + DIST_SYNC_PROP * (rawMcl.x - odomPose.x);
    float newY = odomPose.y + DIST_SYNC_PROP * (rawMcl.y - odomPose.y);
    chassis->setPose(newX, newY, odomPose.theta);
}

void MclTracking::startTracking() {
    if (MclTrackingTask == nullptr) {

        MclTrackingTask = new pros::Task([this](){
            while (true) {
                this->t.reset();

                this->updateMcl();

                // Log on brain
                if (mclLogType == SCREEN) {
                    pros::lcd::print(5, "MCL Calculation Time: %f", t.elapsed());
                }
            
                mspt = (std::abs(log_d_vert) > 0.03f) ? MSPT_DRIVING : MSPT_IDLE;
                inv_mspt = 1.0f / mspt;
                float left = mspt - t.elapsed();
                if (left < MIN_PAUSE) pros::delay(MIN_PAUSE);
                else pros::delay(round(left));
            }
        });
    }
}

void MclTracking::stopTracking() {
    if (MclTrackingTask != nullptr) { MclTrackingTask->remove(); delete MclTrackingTask; MclTrackingTask = nullptr; }
}

void MclTracking::stopSyncing() {
    syncing = false;
}

void MclTracking::startSyncing() {
    syncing = true;
}

void MclTracking::logMcl() {
    // Inside step()
    float sum_sq_diff_x = 0, sum_sq_diff_y = 0;

    auto& particles = *particles_ptr;

    for (int i = 0; i < PARTICLE_COUNT; i++) {
        const auto& p = particles[i];

        sum_sq_diff_x += (p.pose.x - rawMcl.x)*(p.pose.x - rawMcl.x);
        sum_sq_diff_y += (p.pose.y - rawMcl.y)*(p.pose.y - rawMcl.y);
        
    }

    // Calculate standard deviation
    float std_dev_x = std::sqrtf(sum_sq_diff_x * INV_PARTICLE_COUNT);
    float std_dev_y = std::sqrtf(sum_sq_diff_y * INV_PARTICLE_COUNT);

    // Time + MCL pose
    LogData pLog;
    pLog.type = LogType::POSE;
    pLog.n = 4;
    pLog.v[0] = mclLogTimer.elapsed(TimeUnit::SECOND);
    pLog.v[1] = rawMcl.x;
    pLog.v[2] = rawMcl.y;
    pLog.v[3] = rawMcl.theta;

    // Stats line: spread first (as before), then chassis, odometry and filter state (format at the top of this file)
    lemlib::Pose chassis_pose = chassis->getPose();
    lemlib::Pose chassis_speed = lemlib::getSpeed();
    int pin_mask = 0;
    for (int k = 0; k < 12; k++) if (cup_and_pin_disabled[k]) pin_mask |= 1 << k;
    int base_mask = 0;
    for (int k = 0; k < 4; k++) if (alliance_base_scored[k]) base_mask |= 1 << k;

    const float stats[] = {
        std_dev_x, std_dev_y,
        chassis_pose.x, chassis_pose.y, chassis_pose.theta,
        chassis_speed.x, chassis_speed.y, chassis_speed.theta,
        log_d_vert, log_d_horiz, log_d_theta,
        last_vertical_reading, last_horizontal_reading, lastImuTheta,
        log_ess, (float)log_resampled, (float)log_collapsed, (float)log_valid_particles,
        DIST_SYNC_PROP, (float)pin_mask, (float)base_mask,
        (float)set_pose_count, (float)log_marker, t.elapsed()
    };
    static_assert(sizeof(stats) / sizeof(stats[0]) <= LOG_MAX_VALUES, "too many stats values for LogData");
    LogData sLog;
    sLog.type = LogType::STATS;
    sLog.n = sizeof(stats) / sizeof(stats[0]);
    for (int k = 0; k < sLog.n; k++) sLog.v[k] = stats[k];

    // Log to Queue (Zero Blocking)
    log_mutex.take();
    log_queue.push(pLog);
    log_queue.push(sLog);
    log_mutex.give();
}

void MclTracking::setLogMarker(int marker) {
    log_marker = marker;
}

void MclTracking::setDrift(float verticalDriftPerSec, float horizontalDriftPerSec) {
    this->vertical_drift = verticalDriftPerSec / (1000.0f * inv_mspt);
    this->horizontal_drift = horizontalDriftPerSec / (1000.0f * inv_mspt);
}

void MclTracking::enableSens(int sens) {
    if (sens < 0 || sens > SENSOR_COUNT-1) return;
    disableTimers[sens].hardReset(0);
}

void MclTracking::disableSens(int sens) {
    if (sens < 0 || sens > SENSOR_COUNT-1) return;
    disableTimers[sens].hardReset(1e20f);
}

void MclTracking::disableSensFor(int sens, float ms) {
    if (sens < 0 || sens > SENSOR_COUNT-1) return;
    disableTimers[sens].hardReset(ms);
}

void MclTracking::setObstacles(std::vector<Line_>* newLineObstaclesPtr, std::vector<Circle>* newCirleObstaclesPtr) {
    disabling_line_obstacles = newLineObstaclesPtr;
    disabling_circle_obstacles = newCirleObstaclesPtr;
}

void MclTracking::setPinAndCupDisability(int index, bool disabled) {
    cup_and_pin_disabled[index] = disabled;
#ifdef VEXSIM
    // vexsim: the field's pin or cup leaves with the robot, as MCL's map says (its mechanisms
    // pick nothing up); the as-logged field lets it (examples/fields/1239e_six_bar_as_logged.yaml)
    vexsim::set_element("pin or cup " + std::to_string(index), !disabled);
#endif
}

void MclTracking::setAllianceBaseScored(int index, bool scored) {
    alliance_base_scored[index] = scored;
#ifdef VEXSIM
    vexsim::set_element("scored alliance base " + std::to_string(index), scored);  // vexsim: as above
#endif
}

void MclTracking::startAsyncLogger() {
    if (asyncLogTask == nullptr) {
        asyncLogTask = new pros::Task([this]() {
            while (true) {
                std::queue<LogData> local_queue;

                // Lock once, swap the contents, and unlock immediately
                log_mutex.take();
                if (!log_queue.empty()) {
                    std::swap(log_queue, local_queue);
                }
                log_mutex.give();

                if (!local_queue.empty()) {
                    // Process the entire batch completely outside the lock
                    while (!local_queue.empty()) {
                        LogData data = local_queue.front();
                        local_queue.pop();
                        
                        if (data.type == LogType::POSE) {
                            *mclLog << data.v[0] << "\n";            // time line
                            write_values(*mclLog, data.v + 1, 3);    // pose line
                        } else {
                            write_values(*mclLog, data.v, data.n);   // sensor, particle and stats lines
                        }
                    }
                } else {
                    // Sleep to prevent CPU hogging when queue is empty
                    pros::delay(MIN_PAUSE); 
                }
            }
        });
    }
}

void MclTracking::stopAsyncLogger() {
    if (asyncLogTask != nullptr) {
        asyncLogTask->remove(); 
        delete asyncLogTask; 
        asyncLogTask = nullptr; 
    }
}

float MclTracking::getDTWheelDegrees() {
    if (dt == nullptr || dt->leftMotors == nullptr || dt->rightMotors == nullptr) return 0.0f;

    double sum = 0;
    int count = 0;
    for (pros::MotorGroup* side : {dt->leftMotors, dt->rightMotors}) {
        std::vector<double> pos = side->get_position_all();
        std::vector<pros::MotorGears> gears = side->get_gearing_all();
        std::vector<pros::MotorUnits> units = side->get_encoder_units_all();
        for (size_t i = 0; i < pos.size(); i++) {
            if (std::isinf(pos[i])) continue;  // unplugged motor returns PROS_ERR_F
            double motorDeg = (units[i] == pros::MotorUnits::rotations) ? pos[i] * 360.0 : pos[i];
            double motorRpm = (gears[i] == pros::MotorGears::green) ? 200.0 : 600.0;
            sum += motorDeg * dt->rpm / motorRpm;  // motor degrees -> wheel degrees
            count++;
        }
    }
    return count > 0 ? static_cast<float>(sum / count) : 0.0f;
}

// vexsim: the particles' spread around an estimate: their standard deviation in x and y (in),
// for vexsim's logger (main.cpp).
void MclTracking::updateSpread(Pose around) {
    float sum_x = 0, sum_y = 0;
    auto& particles = *particles_ptr;
    for (int i = 0; i < PARTICLE_COUNT; i++) {
        const auto& p = particles[i].pose;
        sum_x += (p.x - around.x) * (p.x - around.x);
        sum_y += (p.y - around.y) * (p.y - around.y);
    }
    spread = {std::sqrtf(sum_x * INV_PARTICLE_COUNT), std::sqrtf(sum_y * INV_PARTICLE_COUNT)};
}

Coord MclTracking::getSpread() {
    return spread;
}

Pose MclTracking::getRawMcl() {
    return rawMcl;
}

MclTracking::~MclTracking() {
    stopTracking();
    stopAsyncLogger();
}