#include "app_day4.h"

#include "app.h"
#include "app_config.h"
#include "motor_control.h"
#include "nav_config.h"
#include "ssd1306.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define DRIVE_TICK_MS 10U
#define SCAN_STALE_STOP_MS 280U
#define SCAN_TIMEOUT_MS 650U
#define PLAN_TIMEOUT_MS 3500U
#define PLAN_RETRY_MS 250U
#define BLOCKED_SCAN_CONFIRMATIONS 2U
#define REPLAN_OBSTACLE_MS 350U
#define GOTO_TIMEOUT_MS 45000U
#define EXIT_PAUSE_MS 1500U
#define STALL_TIMEOUT_MS 1200U
#define OVERSPEED_FAULT_TICKS 6U
#define GOTO_FORWARD_STOP_M 0.23f
#define MIN_AHEAD_RAYS 2U
#define RANGE_REACTION_S 0.20f
#define RANGE_BRAKING_MPS2 0.80f
/* Steering at the linear speed ceiling still needs headroom on the outer wheel. */
#define WHEEL_SPEED_LIMIT_MPS (NAV_DRIVE_MAX_MM_S / 1000.0f + 0.05f)
/* Empirical steady-state fit on chassis (n=6611): duty ~= 0.235 + 0.640 * v. */
#define WHEEL_FF_OFFSET 0.23f
#define WHEEL_FF_SLOPE 0.66f
#define WHEEL_MAX_DUTY 0.78f
#define WHEEL_MAX_ACCEL_MPS2 1.80f
#define WHEEL_MAX_DUTY_STEP 0.10f
#define WHEEL_MIN_TARGET_MPS 0.015f
#define WHEEL_MOTION_MPS 0.012f
#define WHEEL_STILL_MPS 0.025f
#define WHEEL_STALL_TARGET_MPS 0.05f
#define WHEEL_STALL_DUTY 0.45f
#define WHEEL_PID_INTEGRAL_LIMIT 0.09f
#define WHEEL_PID_STARTUP_INTEGRAL_LIMIT 0.15f
#define WHEEL_PID_OUTPUT_LIMIT 0.30f

typedef struct {
    MazeScan points;
    NavPose odometry;
    uint32_t session;
} ScanSample;

typedef struct {
    NavWaypoint waypoints[NAV_MAX_WAYPOINTS];
    uint32_t count;
    uint32_t request;
    uint32_t revision;
} Plan;

typedef struct {
    NavPose odometry;
    NavPose pose;
    NavWaypoint waypoint;
    float goal_x;
    float goal_y;
    MazeSettings settings;
    uint32_t session;
    uint32_t request;
    uint32_t replan_revision;
    uint32_t path_index;
    uint8_t has_waypoint;
    RobotMode mode;
} PlannerInput;

typedef struct {
    NavPose transform;
    uint32_t session;
    uint32_t blocked_request;
    NavWaypoint blocked_waypoint;
    uint32_t mapped_scans;
    uint32_t icp_updates;
    uint8_t grid_index;
} PlannerOutput;

typedef struct {
    MazeClearance clearance;
    uint32_t stamp_ms;
    uint32_t session;
    uint8_t grid_index;
} ScanSafety;

typedef struct {
    NavPid pid;
    float measured;
    float slewed_target;
    float last_duty;
    int8_t direction;
    uint32_t last_motion_ms;
} WheelControl;

osMutexId_t I2cMutex;
volatile uint32_t command_queue_drops;
volatile RobotDiagnostics robot_diagnostics;
static osMessageQueueId_t Q_Lidar, Q_Cmd, Q_Scan, Q_Path;
static osSemaphoreId_t ImuSemaphore;
static PlannerInput planner_input;
static PlannerOutput planner_output;
static ScanSafety scan_safety;
/* Lower-priority producers write the inactive buffers. DriveTask consumes the
   published indices without blocking or holding interrupts off while sampling. */
static NavDwaGrid local_map[2], local_scan[2];
static MazeScan filtered_view;
static NavPose filtered_view_pose;
#define ODOM_HISTORY_SIZE 32U
typedef struct {
    NavPose pose;
    uint32_t stamp_ms;
    uint32_t session;
} OdometrySample;
static OdometrySample odometry_history[ODOM_HISTORY_SIZE];
static uint32_t odometry_cursor;
static uint8_t map_packet_index;
static uint8_t map_packets[2][MAZE_GRID_CELLS / 4U];
static uint32_t map_packet_session;
static uint32_t command_generation;
static uint32_t stop_pending;
static uint16_t speed_limit_mm_s = NAV_DRIVE_MAX_MM_S;
static const DriveTuning default_drive = {
    NAV_DRIVE_DEFAULT_MM_S, NAV_DRIVE_DEFAULT_KP_MILLI,
    NAV_DRIVE_DEFAULT_KI_MILLI, NAV_DRIVE_DEFAULT_KD_MILLI
};
static RobotControlStatus control_status = {
    .settings = { MAZE_STEP_DEFAULT_MM, MAZE_INFLATION_DEFAULT_MM, 8U }
};
static MazeMap maze_map;
static MazeExplorer explorer;
static MazeMatcher matcher;
static const NavGeometry geometry = {
    NAV_WHEEL_DIAMETER_M, NAV_WHEEL_TRACK_M, NAV_ENCODER_EDGES_PER_WHEEL_REV
};

static uint32_t lock(void)
{
    const uint32_t saved = __get_PRIMASK();
    __disable_irq();
    return saved;
}

static void unlock(uint32_t saved)
{
    __set_PRIMASK(saved);
}

static uint8_t auto_leg(RobotMode mode)
{
    return mode == ROBOT_EXPLORE || mode == ROBOT_RETURN;
}

static uint8_t moving(RobotMode mode)
{
    return mode == ROBOT_GOTO || auto_leg(mode);
}

static NavPose transform_pose(NavPose pose, NavPose transform)
{
    const float c = cosf(transform.heading_rad), s = sinf(transform.heading_rad);
    return (NavPose){ transform.x_m + c * pose.x_m - s * pose.y_m,
                      transform.y_m + s * pose.x_m + c * pose.y_m,
                      Nav_NormalizeRadians(pose.heading_rad + transform.heading_rad) };
}

static void LidarTask(void *argument)
{
    (void)argument;
    AppLidarBlock block = { 0U, 0U };
    for (;;) {
        const osStatus_t status = osMessageQueueGet(Q_Lidar, &block, NULL, 1U);
        App_LidarTaskStep(status == osOK, block.sequence, block.half);
    }
}

static void ImuTask(void *argument)
{
    (void)argument;
    for (;;) {
        if (osSemaphoreAcquire(ImuSemaphore, osWaitForever) == osOK) {
            App_ImuTaskStep();
        }
    }
}

static void CommTask(void *argument)
{
    (void)argument;
    for (;;) {
        App_CommTaskStep();
        osDelay(1U);
    }
}

static uint8_t remaining_route_changed(const Plan *candidate, const Plan *published, uint32_t index)
{
    if (index >= published->count || candidate->count != published->count - index) return 1U;
    for (uint32_t i = 0U; i < candidate->count; ++i) {
        const NavWaypoint next = candidate->waypoints[i];
        const NavWaypoint previous = published->waypoints[index + i];
        if (next.x_m != previous.x_m || next.y_m != previous.y_m || next.terminal != previous.terminal) {
            return 1U;
        }
    }
    return 0U;
}

static void PlannerTask(void *argument)
{
    (void)argument;
    PlannerOutput output = {0};
    uint32_t planned_request = 0U;
    uint32_t attempted_request = 0U, last_attempt = 0U;
    uint32_t replanned_revision = 0U, last_review = 0U, revision = 0U;
    MazePoint published_target = {0};
    uint8_t published_frontier = 0U;
    RobotMode previous_leg = ROBOT_IDLE;
    uint32_t watched_request = 0U;
    NavWaypoint watched_waypoint = {0};
    unsigned blocked_scans = 0U;
    float prev_scan_heading = 0.0f;
    uint32_t prev_scan_ms = 0U;
    uint8_t has_prev_scan = 0U;
    ScanSample sample;
    Plan plan;
    static Plan published_plan;
    for (;;) {
        if (osMessageQueueGet(Q_Scan, &sample, NULL, osWaitForever) != osOK) {
            continue;
        }
        const uint32_t saved = lock();
        const PlannerInput input = planner_input;
        unlock(saved);
        const uint32_t now = HAL_GetTick();
        if (!auto_leg(input.mode) || sample.session != input.session ||
            now - sample.points.stamp_ms > SCAN_TIMEOUT_MS) {
            continue;
        }
        if (input.session != output.session) {
            Maze_Reset(&maze_map, &matcher);
            output = (PlannerOutput){ .session = input.session };
            planned_request = 0U;
            attempted_request = 0U;
            previous_leg = ROBOT_IDLE;
            replanned_revision = 0U;
            blocked_scans = 0U;
            has_prev_scan = 0U;
        }
        if (input.mode != previous_leg) {
            explorer = (MazeExplorer){0};
            published_frontier = 0U;
            previous_leg = input.mode;
        }

        const float scan_dtheta = has_prev_scan ?
            fabsf(Nav_NormalizeRadians(sample.odometry.heading_rad - prev_scan_heading)) : 0.0f;
        const uint32_t scan_dt_ms = has_prev_scan ? (sample.points.stamp_ms - prev_scan_ms) : 0U;
        const float scan_rate_rps = (has_prev_scan && scan_dt_ms >= 30U && scan_dt_ms <= 400U) ?
            (scan_dtheta * 1000.0f / (float)scan_dt_ms) : 0.0f;
        prev_scan_heading = sample.odometry.heading_rad;
        prev_scan_ms = sample.points.stamp_ms;
        has_prev_scan = 1U;

        NavPose scan_pose = transform_pose(sample.odometry, output.transform);
        if (!Maze_PoseWithinArena(&scan_pose)) continue;
        /* Register against the previous map before inserting this revolution. */
        uint8_t icp_ok = 0U;
        if (output.mapped_scans >= 3U && Maze_MatchScanToMap(&maze_map, &matcher, &sample.points, &scan_pose)) {
            const float angle = Nav_NormalizeRadians(scan_pose.heading_rad -
                                                    sample.odometry.heading_rad);
            const NavPose rotated = transform_pose(sample.odometry, (NavPose){ 0.0f, 0.0f, angle });
            output.transform = (NavPose){ scan_pose.x_m - rotated.x_m,
                                          scan_pose.y_m - rotated.y_m, angle };
            ++output.icp_updates;
            icp_ok = 1U;
        }
        /* Skip permanent map writes for fast, motion-skewed scans (>1.8 rad/s) that failed ICP alignment. */
        if (output.mapped_scans < 10U || icp_ok || scan_rate_rps <= 1.8f) {
            Maze_UpdateMapWithInflation(&maze_map, &sample.points, &scan_pose,
                                        input.settings.inflation_mm);
            ++output.mapped_scans;
        }
        const NavPose current = transform_pose(input.odometry, output.transform);
        NavPose plan_pose = current;
        if (Maze_PoseWithinArena(&plan_pose)) {
            const float arena_max = (float)MAZE_ARENA_MM / 1000.0f;
            plan_pose.x_m = fminf(arena_max, fmaxf(0.0f, plan_pose.x_m));
            plan_pose.y_m = fminf(arena_max, fmaxf(0.0f, plan_pose.y_m));
        }
        output.grid_index ^= 1U;
        Maze_LocalMap(&maze_map, &current, &local_map[output.grid_index]);
        if (input.request != watched_request || input.waypoint.x_m != watched_waypoint.x_m ||
            input.waypoint.y_m != watched_waypoint.y_m) {
            watched_request = input.request;
            watched_waypoint = input.waypoint;
            blocked_scans = 0U;
            output.blocked_request = 0U;
        }
        if (input.has_waypoint && Maze_SegmentBlocked(&maze_map, &plan_pose, &input.waypoint)) {
            if (blocked_scans < BLOCKED_SCAN_CONFIRMATIONS) ++blocked_scans;
            if (blocked_scans >= BLOCKED_SCAN_CONFIRMATIONS) {
                output.blocked_request = input.request;
                output.blocked_waypoint = input.waypoint;
            }
        } else {
            blocked_scans = 0U;
            output.blocked_request = 0U;
        }
        const uint8_t next_packet = map_packet_index ^ 1U;
        for (unsigned byte = 0U; byte < sizeof(map_packets[0]); ++byte) {
            uint8_t packed = 0U;
            for (unsigned i = 0U; i < 4U; ++i) {
                const unsigned index = 4U * byte + i;
                const int8_t odds = maze_map.occupancy[index];
                const uint8_t cell = odds >= 3 ? 2U :
                    (Maze_CellInflated(&maze_map, index) ? 3U : (odds < 0 ? 1U : 0U));
                packed |= (uint8_t)(cell << (i * 2U));
            }
            map_packets[next_packet][byte] = packed;
        }
        const uint32_t output_lock = lock();
        map_packet_index = next_packet;
        map_packet_session = output.session;
        planner_output = output;
        if (input.session == planner_input.session &&
            (filtered_view.stamp_ms == 0U ||
             (int32_t)(sample.points.stamp_ms - filtered_view.stamp_ms) >= 0)) {
            filtered_view = sample.points;
            filtered_view_pose = scan_pose;
        }
        unlock(output_lock);

        const uint8_t pending = planned_request != input.request;
        const uint8_t retry = pending &&
            (attempted_request != input.request || now - last_attempt >= PLAN_RETRY_MS);
        const uint8_t review = !pending && published_frontier && now - last_review >= NAV_FRONTIER_REVIEW_MS;
        const uint8_t local_replan = !pending && input.replan_revision != 0U &&
            input.replan_revision == published_plan.revision &&
            input.replan_revision != replanned_revision && now - last_attempt >= PLAN_RETRY_MS;
        if (retry || review || local_replan) {
            attempted_request = input.request;
            if (local_replan) replanned_revision = input.replan_revision;
            last_attempt = last_review = now;
            plan.request = input.request;
            /* Return uses the same goal-first search and may explore around a new wall. */
            plan.count = Maze_PlanRoute(&maze_map, &explorer, &input.settings, &plan_pose,
                                        input.goal_x, input.goal_y, 1U, now,
                                        plan.waypoints, NAV_MAX_WAYPOINTS);
            const uint8_t frontier_changed = !explorer.has_target ||
                explorer.target.x_m != published_target.x_m || explorer.target.y_m != published_target.y_m;
            const uint8_t replace_route = local_replan &&
                (plan.count == 0U || remaining_route_changed(&plan, &published_plan, input.path_index));
            if ((retry && plan.count != 0U) || replace_route ||
                (review && (frontier_changed || plan.count == 0U))) {
                /* An empty replacement stops DriveTask and leaves scan-based retries active. */
                plan.revision = ++revision;
                (void)osMessageQueueReset(Q_Path);
                if (osMessageQueuePut(Q_Path, &plan, 0U, 0U) == osOK) {
                    published_plan = plan;
                    planned_request = plan.count ? input.request : 0U;
                    published_frontier = plan.count != 0U && explorer.has_target;
                    published_target = explorer.target;
                }
            }
        }
    }
}

static void reset_pid(NavPid *pid)
{
    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->initialized = 0U;
}

static void tune_wheel(NavPid *pid, const DriveTuning *tuning)
{
    pid->kp = tuning->kp_milli / 1000.0f;
    pid->ki = tuning->ki_milli / 1000.0f;
    pid->kd = tuning->kd_milli / 1000.0f;
    reset_pid(pid);
}

static float wheel_duty(WheelControl *wheel, float target, uint32_t now, float dt)
{
    if (fabsf(target) < WHEEL_MIN_TARGET_MPS) {
        reset_pid(&wheel->pid);
        wheel->slewed_target = 0.0f;
        wheel->last_duty = 0.0f;
        wheel->last_motion_ms = now;
        wheel->direction = 0;
        return 0.0f;
    }
    /* Only slew-limit acceleration away from zero; braking, slowing, and reversals drop immediately. */
    if (wheel->slewed_target * target < 0.0f) {
        wheel->slewed_target = 0.0f;
        wheel->last_duty = 0.0f;
    }
    if (fabsf(target) > fabsf(wheel->slewed_target)) {
        const float max_step = WHEEL_MAX_ACCEL_MPS2 * dt;
        const float delta = target - wheel->slewed_target;
        wheel->slewed_target = fabsf(delta) <= max_step ?
            target : wheel->slewed_target + copysignf(max_step, delta);
        if (wheel->direction == 0 && fabsf(wheel->slewed_target) < WHEEL_MIN_TARGET_MPS) {
            wheel->slewed_target = copysignf(fminf(fabsf(target), WHEEL_MIN_TARGET_MPS), target);
        }
    } else {
        wheel->slewed_target = target;
    }
    const float target_speed = fabsf(wheel->slewed_target);
    const int8_t direction = wheel->slewed_target > 0.0f ? 1 : -1;
    if (direction != wheel->direction) {
        reset_pid(&wheel->pid);
        wheel->last_duty = 0.0f;
        wheel->last_motion_ms = now;
        wheel->direction = direction;
    }
    const float measured_speed = direction * wheel->measured;
    wheel->pid.integral_limit = fabsf(wheel->measured) < WHEEL_MOTION_MPS ?
        WHEEL_PID_STARTUP_INTEGRAL_LIMIT : WHEEL_PID_INTEGRAL_LIMIT;
    const float feedforward = WHEEL_FF_OFFSET + WHEEL_FF_SLOPE * target_speed;
    const float correction = Nav_PidStep(&wheel->pid, target_speed - measured_speed, dt);
    const float raw_duty = direction * fminf(WHEEL_MAX_DUTY, fmaxf(0.0f, feedforward + correction));
    float signed_duty = raw_duty;
    /* Only slew-limit increasing drive magnitude in the same direction; never delay duty reduction. */
    if (wheel->last_duty * raw_duty >= 0.0f && fabsf(raw_duty) > fabsf(wheel->last_duty)) {
        const float duty_diff = raw_duty - wheel->last_duty;
        if (fabsf(duty_diff) > WHEEL_MAX_DUTY_STEP) {
            signed_duty = wheel->last_duty + copysignf(WHEEL_MAX_DUTY_STEP, duty_diff);
        }
    }
    wheel->last_duty = signed_duty;
    /* Keep the timeout cleared outside sustained drive without forward encoder feedback. */
    if (target_speed < WHEEL_STALL_TARGET_MPS || fabsf(signed_duty) < WHEEL_STALL_DUTY ||
        measured_speed >= WHEEL_MOTION_MPS) {
        wheel->last_motion_ms = now;
    }
    return signed_duty;
}

static void request_path(PlannerInput *input, Plan *path, uint32_t *index,
                         uint32_t *requested_at, uint32_t now)
{
    ++input->request;
    input->has_waypoint = 0U;
    path->count = 0U;
    *index = 0U;
    *requested_at = now;
}

static uint8_t button_pressed(uint32_t now)
{
    static GPIO_PinState idle;
    static uint32_t change_ms;
    static uint8_t initialized, raw_previous, debounced;
    const GPIO_PinState level = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13);
    if (!initialized) {
        /* The board button must be released when powering up. */
        idle = level;
        raw_previous = debounced = 0U;
        initialized = 1U;
    }
    const uint8_t raw = level != idle;
    if (raw != raw_previous) {
        raw_previous = raw;
        change_ms = now;
    }
    if (raw != debounced && now - change_ms >= 25U) {
        debounced = raw;
        return debounced;
    }
    return 0U;
}

static void DriveTask(void *argument)
{
    (void)argument;
    PlannerInput input = {
        .odometry = { 0.0f, 0.0f, NAV_START_HEADING_RAD },
        .settings = { MAZE_STEP_DEFAULT_MM, MAZE_INFLATION_DEFAULT_MM, 8U }
    };
    AppNavCommand maze = {
        .x_mm = NAV_BENCH_START_X_MM, .y_mm = NAV_BENCH_START_Y_MM,
        .exit_x_mm = NAV_BENCH_EXIT_X_MM, .exit_y_mm = NAV_BENCH_EXIT_Y_MM,
        .heading_rad = NAV_BENCH_HEADING_RAD
    };
    RobotDiagnostics diagnostics = {0};
    Plan path = {0};
    NavLineTracker goto_line = {0};
    NavRoutePoint maze_origin = {0};
    NavDwaState dwa = {0};
    uint32_t dwa_stamp = 0U, local_blocked_since = 0U;
    DriveTuning tuning = default_drive;
    WheelControl left = { .pid = { .integral_limit = WHEEL_PID_INTEGRAL_LIMIT, .output_limit = WHEEL_PID_OUTPUT_LIMIT } };
    tune_wheel(&left.pid, &tuning);
    WheelControl right = left;
    uint32_t wake = osKernelGetTickCount();
    uint32_t previous_ms = HAL_GetTick();
    uint32_t index = 0U, requested_at = 0U, started_at = 0U, at_exit = 0U;
    uint32_t blocked_since = 0U;
    uint8_t overspeed_ticks = 0U;
    const uint8_t default_arena = NAV_BENCH_CONFIGURED &&
        Maze_InArena((float)maze.x_mm / 1000.0f, (float)maze.y_mm / 1000.0f) &&
        Maze_InArena((float)maze.exit_x_mm / 1000.0f, (float)maze.exit_y_mm / 1000.0f) &&
        (maze.x_mm != maze.exit_x_mm || maze.y_mm != maze.exit_y_mm);
    uint8_t maze_configured = default_arena, has_map = 0U, gyro_previous_valid = 0U;
    if (maze_configured) {
        input.mode = ROBOT_READY;
    }
    uint8_t link_required = 0U;
    float gyro_previous = 0.0f;

    for (;;) {
        const uint32_t now = HAL_GetTick();
        const uint32_t elapsed = now - previous_ms;
        previous_ms = now;
        const float dt = fmaxf((float)elapsed / 1000.0f, 0.001f);
        const uint32_t saved = lock();
        const PlannerOutput output = planner_output;
        const ScanSafety safety = scan_safety;
        const uint16_t speed_cap = speed_limit_mm_s;
        const uint32_t generation = command_generation;
        const uint32_t stop = stop_pending;
        stop_pending = 0U;
        unlock(saved);

        int32_t left_edges, right_edges;
        Motor_TakeEncoderDeltas(&left_edges, &right_edges);
        const float meters_per_count = Nav_DegreesToRadians(180.0f) * geometry.wheel_diameter_m /
                                       geometry.encoder_edges_per_wheel_rev;
        left.measured += 0.35f * ((float)left_edges * meters_per_count / dt - left.measured);
        right.measured += 0.35f * ((float)right_edges * meters_per_count / dt - right.measured);
        const float wheel_delta = (float)(right_edges - left_edges) *
                                  meters_per_count / geometry.wheel_track_m;
        float gyro;
        uint8_t fresh;
        App_GetNavigationHeading(&gyro, &fresh);
        const float gyro_delta = Nav_NormalizeRadians(gyro - gyro_previous);
        const uint8_t fuse_gyro = fresh && gyro_previous_valid && fabsf(gyro_delta) < 0.25f;
        const float fused_heading = input.odometry.heading_rad +
                                    0.75f * gyro_delta + 0.25f * wheel_delta;
        Nav_UpdateOdometry(&input.odometry, left_edges, right_edges, dt, &geometry,
                           fuse_gyro, fused_heading);
        gyro_previous = gyro;
        gyro_previous_valid = fresh;
        input.pose = output.session == input.session && input.session != 0U ?
            transform_pose(input.odometry, output.transform) : input.odometry;

        AppNavCommand command;
        uint8_t got_command = 0U;
        const uint8_t button = button_pressed(now);
        if (stop || (button && (moving(input.mode) || input.mode == ROBOT_AT_EXIT))) {
            const AppNavCommand stop_command = { .type = APP_NAV_STOP };
            if (!stop) {
                (void)AppDay4_PostCommand(&stop_command);
            }
            input.mode = ROBOT_STOPPED;
            diagnostics.fault = ROBOT_FAULT_NONE;
        } else if (button && maze_configured) {
            command = (AppNavCommand){ .type = APP_NAV_START, .generation = generation };
            got_command = 1U;
        } else {
            while (osMessageQueueGet(Q_Cmd, &command, NULL, 0U) == osOK) {
                if (command.generation == generation) {
                    got_command = 1U;
                    break;
                }
            }
        }
        const uint8_t configurable = !moving(input.mode) && input.mode != ROBOT_AT_EXIT;
        const uint8_t still = fabsf(left.measured) < WHEEL_STILL_MPS &&
                              fabsf(right.measured) < WHEEL_STILL_MPS;
        AppCommandResult result = configurable ? APP_COMMAND_UNAVAILABLE : APP_COMMAND_BUSY;
        uint8_t yaw_changed = 0U;
        if (got_command && command.type == APP_NAV_ZERO && !moving(input.mode) &&
            input.mode != ROBOT_AT_EXIT) {
            input.session = 0U;
            has_map = 0U;
            input.pose = input.odometry = (NavPose){ 0.0f, 0.0f, NAV_START_HEADING_RAD };
            input.mode = maze_configured ? ROBOT_READY : ROBOT_IDLE;
            diagnostics.fault = ROBOT_FAULT_NONE;
            diagnostics.exit_ms = diagnostics.return_ms = 0U;
            result = APP_COMMAND_OK;
        }
        if (got_command && command.type == APP_NAV_MAZE && !moving(input.mode) &&
            input.mode != ROBOT_AT_EXIT) {
            maze = command;
            maze_configured = 1U;
            has_map = 0U;
            input.session = 0U;
            input.mode = ROBOT_READY;
            diagnostics.fault = ROBOT_FAULT_NONE;
            result = APP_COMMAND_OK;
        }
        if (got_command && command.type == APP_NAV_SETTINGS && configurable) {
            input.settings = command.settings;
            input.session = 0U;
            has_map = 0U;
            result = APP_COMMAND_OK;
        }
        if (got_command && command.type == APP_NAV_DRIVE) {
            if (configurable && still) {
                tuning = command.drive;
                tune_wheel(&left.pid, &tuning);
                tune_wheel(&right.pid, &tuning);
                result = APP_COMMAND_OK;
            } else {
                result = APP_COMMAND_BUSY;
            }
        }
        if (got_command && command.type == APP_NAV_LIDAR) {
            if (configurable && still) {
                yaw_changed = command.lidar_yaw_cdeg != control_status.lidar_yaw_cdeg;
                if (yaw_changed) {
                    input.session = 0U;
                    has_map = 0U;
                }
                result = APP_COMMAND_OK;
            } else {
                result = APP_COMMAND_BUSY;
            }
        }
        if (got_command && command.type == APP_NAV_GOAL && configurable && maze_configured) {
            if (maze.x_mm == command.x_mm && maze.y_mm == command.y_mm) {
                result = APP_COMMAND_INVALID;
            } else {
                maze.exit_x_mm = command.x_mm;
                maze.exit_y_mm = command.y_mm;
                input.session = 0U;
                has_map = 0U;
                result = APP_COMMAND_OK;
            }
        }
        if (got_command && command.type == APP_NAV_GOTO && !moving(input.mode) &&
            input.mode != ROBOT_AT_EXIT) {
            input.session = 0U;
            has_map = 0U;
            input.pose = input.odometry;
            index = 0U;
            path.count = Nav_GenerateDay4Route(input.pose.x_m, input.pose.y_m,
                (float)command.x_mm / 1000.0f, (float)command.y_mm / 1000.0f,
                path.waypoints, NAV_MAX_WAYPOINTS);
            if (path.count != 0U) {
                Nav_BeginLine(&goto_line, (NavRoutePoint){ input.pose.x_m, input.pose.y_m },
                              &path.waypoints[0], input.pose.heading_rad);
            }
            input.mode = ROBOT_GOTO;
            diagnostics.exit_ms = diagnostics.return_ms = 0U;
            diagnostics.fault = ROBOT_FAULT_NONE;
            started_at = now;
            link_required = App_BluetoothIsLive();
            result = APP_COMMAND_OK;
        }
        if (got_command && command.type == APP_NAV_START && maze_configured &&
            !moving(input.mode) && input.mode != ROBOT_AT_EXIT) {
            static uint32_t next_session;
            input.session = ++next_session;
            input.pose = input.odometry = (NavPose){ (float)maze.x_mm / 1000.0f,
                (float)maze.y_mm / 1000.0f, maze.heading_rad };
            input.mode = ROBOT_EXPLORE;
            input.goal_x = (float)maze.exit_x_mm / 1000.0f;
            input.goal_y = (float)maze.exit_y_mm / 1000.0f;
            input.replan_revision = 0U;
            dwa = (NavDwaState){0};
            dwa_stamp = local_blocked_since = 0U;
            diagnostics.fault = ROBOT_FAULT_NONE;
            diagnostics.exit_ms = diagnostics.return_ms = 0U;
            started_at = now;
            has_map = 1U;
            link_required = 0U;
            request_path(&input, &path, &index, &requested_at, now);
            result = APP_COMMAND_OK;
        }
        if ((input.mode == ROBOT_AT_EXIT && now - at_exit >= EXIT_PAUSE_MS) ||
            (got_command && command.type == APP_NAV_RETURN && has_map && !moving(input.mode))) {
            input.mode = ROBOT_RETURN;
            input.goal_x = (float)maze.x_mm / 1000.0f;
            input.goal_y = (float)maze.y_mm / 1000.0f;
            dwa = (NavDwaState){0};
            dwa_stamp = local_blocked_since = 0U;
            diagnostics.fault = ROBOT_FAULT_NONE;
            started_at = now;
            link_required = 0U;
            request_path(&input, &path, &index, &requested_at, now);
            if (got_command && command.type == APP_NAV_RETURN) result = APP_COMMAND_OK;
        }
        if (auto_leg(input.mode)) {
            if (input.has_waypoint && output.session == input.session &&
                output.blocked_request == input.request &&
                output.blocked_waypoint.x_m == input.waypoint.x_m &&
                output.blocked_waypoint.y_m == input.waypoint.y_m) {
                input.replan_revision = path.revision;
            }
            static Plan update;
            if (osMessageQueueGet(Q_Path, &update, NULL, 0U) == osOK &&
                update.request == input.request) {
                const uint8_t same_segment = input.has_waypoint && update.count != 0U &&
                    input.waypoint.x_m == update.waypoints[0].x_m &&
                    input.waypoint.y_m == update.waypoints[0].y_m &&
                    input.waypoint.terminal == update.waypoints[0].terminal;
                path = update;
                index = 0U;
                maze_origin = (NavRoutePoint){ input.pose.x_m, input.pose.y_m };
                if (!same_segment) {
                    input.has_waypoint = 0U;
                    dwa_stamp = 0U;
                }
                if (update.count == 0U) {
                    requested_at = now;
                    dwa = (NavDwaState){0};
                    local_blocked_since = 0U;
                }
            }
        }
        /* A return detour can still be exploring. Boost only a route to the start. */
        const uint8_t known_return = input.mode == ROBOT_RETURN && path.count != 0U &&
                                     path.waypoints[path.count - 1U].terminal;
        const uint16_t effective_speed = Nav_DriveSpeedLimit(tuning.speed_mm_s, speed_cap, known_return);
        float v = 0.0f, w = 0.0f;
        const float maze_forward_m = fminf(safety.clearance.nose_m, safety.clearance.forward_m);
        const uint32_t mission_limit = auto_leg(input.mode) ?
            APP_MAZE_MISSION_TIMEOUT_MS : GOTO_TIMEOUT_MS;
        input.has_waypoint = 0U;
        if (moving(input.mode)) {
            const float overspeed_limit = fmaxf(0.85f, effective_speed / 1000.0f + 0.38f);
            if (fmaxf(fabsf(left.measured), fabsf(right.measured)) > overspeed_limit) {
                if (overspeed_ticks < OVERSPEED_FAULT_TICKS) ++overspeed_ticks;
            } else {
                overspeed_ticks = 0U;
            }
            if (elapsed > 60U) {
                diagnostics.fault = ROBOT_FAULT_TIMING;
            } else if (auto_leg(input.mode) && !Maze_PoseWithinArena(&input.pose)) {
                diagnostics.fault = ROBOT_FAULT_TRACKING;
            } else if (overspeed_ticks >= OVERSPEED_FAULT_TICKS) {
                diagnostics.fault = ROBOT_FAULT_ENCODER;
            } else if (safety.clearance.point_count < 24U ||
                       now - safety.stamp_ms > SCAN_TIMEOUT_MS) {
                if (now - started_at > 1000U) {
                    diagnostics.fault = ROBOT_FAULT_LIDAR;
                }
            } else if (link_required && !App_BluetoothIsLive()) {
                diagnostics.fault = ROBOT_FAULT_LINK;
            } else if (mission_limit != 0U && now - started_at >= mission_limit) {
                diagnostics.fault = ROBOT_FAULT_TIMEOUT;
            } else if (now - safety.stamp_ms > SCAN_STALE_STOP_MS) {
                /* Wait safely for the next scan revolution before faulting F1. */
                v = w = 0.0f;
            } else if (index >= path.count) {
                if (!auto_leg(input.mode) ||
                    (mission_limit != 0U && now - requested_at >= PLAN_TIMEOUT_MS)) {
                    diagnostics.fault = ROBOT_FAULT_PLANNING;
                }
            } else {
                const uint8_t is_maze = auto_leg(input.mode);
                NavLineStatus status;
                if (is_maze) {
                    NavRoutePoint lookahead;
                    float terminal_remaining;
                    const uint32_t last_index = index;
                    status = Nav_PathLookahead(&input.pose, maze_origin, path.waypoints, path.count,
                                               &index, &lookahead, &terminal_remaining);
                    if (status == NAV_LINE_DRIVING) {
                        input.has_waypoint = 1U;
                        input.waypoint = path.waypoints[index];
                        if (output.session == input.session && safety.session == input.session) {
                            if (dwa_stamp == 0U || now - dwa_stamp >= NAV_DWA_UPDATE_MS || index != last_index) {
                                const unsigned radius_cm = input.settings.inflation_mm / 10U;
                                const uint8_t dwa_clearance_cm = radius_cm == 0U ? 15U :
                                    (uint8_t)(radius_cm <= 14U ? 13U : (radius_cm - 1U > 16U ? 16U : radius_cm - 1U));
                                const NavDwaInput local = {
                                    .pose = input.pose, .odometry = input.odometry, .lookahead = lookahead,
                                    .terminal_remaining_m = terminal_remaining,
                                    .max_linear_mps = safety.clearance.ahead_count >= MIN_AHEAD_RAYS ?
                                        effective_speed / 1000.0f : fminf(0.12f, effective_speed / 1000.0f),
                                    .v_mps = 0.5f * (left.measured + right.measured),
                                    .w_rps = (right.measured - left.measured) / geometry.wheel_track_m,
                                    .front_m = maze_forward_m, .nearest_m = safety.clearance.nearest_m,
                                    .left_m = safety.clearance.left_m, .right_m = safety.clearance.right_m,
                                    .min_clearance_cm = dwa_clearance_cm,
                                    .map = &local_map[output.grid_index], .live = &local_scan[safety.grid_index]
                                };
                                const uint8_t blocked = Nav_ComputeDwa(&local, &dwa);
                                dwa_stamp = now;
                                if (!blocked) local_blocked_since = 0U;
                                else if (!local_blocked_since) local_blocked_since = now;
                                else if (now - local_blocked_since >= REPLAN_OBSTACLE_MS) {
                                    input.replan_revision = path.revision;
                                }
                            }
                            v = dwa.v_mps;
                            w = dwa.w_rps;
                        }
                    } else {
                        /* Lookahead has already advanced the last waypoint index. */
                        index = path.count - 1U;
                        input.waypoint = path.waypoints[index];
                        dwa_stamp = local_blocked_since = 0U;
                    }
                } else {
                    input.has_waypoint = 1U;
                    input.waypoint = path.waypoints[index];
                    const float tolerance = input.waypoint.terminal ? NAV_POSITION_TOLERANCE_M : 0.035f;
                    status = Nav_TrackLine(&goto_line, &input.pose, tolerance,
                                           effective_speed / 1000.0f, &v, &w);
                    if (status == NAV_LINE_OFF_COURSE) diagnostics.fault = ROBOT_FAULT_TRACKING;
                }
                if (status == NAV_LINE_ARRIVED) {
                    input.has_waypoint = 0U;
                    ++index;
                    if (index == path.count) {
                        if (!input.waypoint.terminal) {
                            request_path(&input, &path, &index, &requested_at, now);
                        } else if (input.mode == ROBOT_EXPLORE) {
                            diagnostics.exit_ms = now - started_at;
                            at_exit = now;
                            input.mode = ROBOT_AT_EXIT;
                        } else {
                            if (input.mode == ROBOT_RETURN) {
                                diagnostics.return_ms = now - started_at;
                            }
                            input.mode = ROBOT_DONE;
                        }
                    } else if (input.mode == ROBOT_GOTO) {
                        Nav_BeginLine(&goto_line,
                                      (NavRoutePoint){ input.waypoint.x_m, input.waypoint.y_m },
                                      &path.waypoints[index], input.pose.heading_rad);
                    }
                }
            }
        }

        const float half_track = 0.5f * geometry.wheel_track_m;
        if (auto_leg(input.mode)) {
            /* The most recent filtered scan can stop a cached DWA command. */
            if (v > 0.0f && maze_forward_m <= NAV_DWA_FORWARD_STOP_M) v = 0.0f;
            if (safety.clearance.nearest_m < NAV_DWA_TURN_STOP_M) v = w = 0.0f;
        } else if (input.mode == ROBOT_GOTO) {
            uint8_t obstacle = 0U;
            if (fabsf(w) > 0.85f) {
                v = 0.0f;
            }
            /* Missing rays along the wagon's nose do not establish an open corridor. */
            if (v > 0.0f && safety.clearance.ahead_count < MIN_AHEAD_RAYS) {
                v = w = 0.0f;
            }
            if (v > 0.0f && safety.clearance.forward_m < 0.45f) {
                const float reduction = fmaxf(0.30f, (safety.clearance.forward_m -
                                                      GOTO_FORWARD_STOP_M) / 0.22f);
                v *= reduction;
            }
            if (v > 0.0f) {
                const float margin = fmaxf(0.0f, safety.clearance.forward_m - GOTO_FORWARD_STOP_M);
                const float braking_limit = RANGE_BRAKING_MPS2 *
                    (sqrtf(RANGE_REACTION_S * RANGE_REACTION_S + 2.0f * margin / RANGE_BRAKING_MPS2) -
                     RANGE_REACTION_S);
                /* Keep a positive demand until the obstacle check below records a block. */
                v = fminf(v, fmaxf(0.001f, braking_limit));
            }
            if (v > 0.0f && (safety.clearance.forward_count < 3U ||
                             safety.clearance.forward_m < GOTO_FORWARD_STOP_M ||
                             v < WHEEL_MIN_TARGET_MPS)) {
                v = 0.0f;
                w = 0.0f;
                obstacle = 1U;
            }
            if (v > 0.0f) {
                /* Keep both wheels driving forward, including during LiDAR slowdown. */
                const float steer_limit = fmaxf(0.0f, v - WHEEL_MIN_TARGET_MPS - 0.001f) / half_track;
                w = fminf(steer_limit, fmaxf(-steer_limit, w));
            }
            if (fabsf(w) > 0.05f && (safety.clearance.nearest_m < MAZE_TURN_STOP_M ||
                (w > 0.0f ? safety.clearance.left_count : safety.clearance.right_count) < 3U)) {
                v = w = 0.0f;
                obstacle = 1U;
            }
            if (!obstacle) {
                blocked_since = 0U;
            } else if (blocked_since == 0U) {
                blocked_since = now;
            } else if (now - blocked_since >= 1200U) {
                diagnostics.fault = ROBOT_FAULT_OBSTACLE;
            }
        } else {
            blocked_since = 0U;
        }

        float left_target = v - w * half_track;
        float right_target = v + w * half_track;
        const float peak = fmaxf(fabsf(left_target), fabsf(right_target));
        if (peak > WHEEL_SPEED_LIMIT_MPS) {
            left_target *= WHEEL_SPEED_LIMIT_MPS / peak;
            right_target *= WHEEL_SPEED_LIMIT_MPS / peak;
        }
        /* When LiDAR forward-stop is active while still rolling forward, forbid any forward wheel drive. */
        if (auto_leg(input.mode) && maze_forward_m <= NAV_DWA_FORWARD_STOP_M &&
            left.measured + right.measured > 2.0f * WHEEL_STILL_MPS) {
            if (left_target > 0.0f) left_target = 0.0f;
            if (right_target > 0.0f) right_target = 0.0f;
        }
        /* Keep pure in-place turns (v <= 0) symmetric so slew-ramping never creates forward bias. */
        if (v <= 0.0f && left_target * right_target < 0.0f &&
            (left.slewed_target * left_target <= 0.0f || right.slewed_target * right_target <= 0.0f)) {
            left.slewed_target = right.slewed_target = 0.0f;
            left.last_duty = right.last_duty = 0.0f;
        }
        float left_duty = wheel_duty(&left, left_target, now, dt);
        float right_duty = wheel_duty(&right, right_target, now, dt);
        if (moving(input.mode) && (now - left.last_motion_ms >= STALL_TIMEOUT_MS ||
                                   now - right.last_motion_ms >= STALL_TIMEOUT_MS)) {
            diagnostics.fault = ROBOT_FAULT_ENCODER;
        }
        if (diagnostics.fault != ROBOT_FAULT_NONE) {
            input.mode = ROBOT_FAULT;
            input.has_waypoint = 0U;
        }
        if (!moving(input.mode)) {
            overspeed_ticks = 0U;
            left_duty = right_duty = 0.0f;
            (void)wheel_duty(&left, 0.0f, now, dt);
            (void)wheel_duty(&right, 0.0f, now, dt);
        }

        diagnostics.pose = input.pose;
        diagnostics.left_mps = left.measured;
        diagnostics.right_mps = right.measured;
        diagnostics.mode = input.mode;
        diagnostics.mapped_scans = output.session == input.session ? output.mapped_scans : 0U;
        diagnostics.icp_updates = output.session == input.session ? output.icp_updates : 0U;
        const uint32_t motor_lock = lock();
        if (stop_pending || (left_duty == 0.0f && right_duty == 0.0f)) {
            Motor_Stop();
            left_duty = right_duty = 0.0f;
        } else {
            Motor_SetDuty(left_duty, right_duty);
        }
        diagnostics.left_duty = left_duty;
        diagnostics.right_duty = right_duty;
        robot_diagnostics = diagnostics;
        input.path_index = index;
        planner_input = input;
        control_status.settings = input.settings;
        control_status.start_x_mm = maze.x_mm;
        control_status.start_y_mm = maze.y_mm;
        control_status.exit_x_mm = maze.exit_x_mm;
        control_status.exit_y_mm = maze.exit_y_mm;
        control_status.start_heading_rad = maze.heading_rad;
        control_status.configured = maze_configured;
        control_status.has_map = input.session != 0U;
        control_status.has_waypoint = input.has_waypoint;
        control_status.waypoint = input.waypoint;
        control_status.lidar_live = safety.clearance.point_count >= 24U &&
                                    now - safety.stamp_ms <= SCAN_TIMEOUT_MS;
        control_status.forward_m = safety.clearance.forward_m;
        control_status.nearest_m = safety.clearance.nearest_m;
        control_status.drive = tuning;
        control_status.effective_speed_mm_s = effective_speed;
        if (yaw_changed && generation == command_generation) {
            control_status.lidar_yaw_cdeg = command.lidar_yaw_cdeg;
            scan_safety = (ScanSafety){0};
            filtered_view.stamp_ms = 0U;
        }
        if (got_command && generation == command_generation) {
            ++control_status.result_id;
            control_status.command = command.type;
            control_status.result = result;
        }
        odometry_history[odometry_cursor % ODOM_HISTORY_SIZE] =
            (OdometrySample){ input.odometry, now, input.session };
        ++odometry_cursor;
        unlock(motor_lock);
        wake += DRIVE_TICK_MS;
        if (osDelayUntil(wake) != osOK) {
            wake = osKernelGetTickCount();
            osDelay(1U);
        }
    }
}

static void DisplayTask(void *argument)
{
    (void)argument;
    static const char *const labels[] = {
        "IDLE", "READY", "GOTO", "EXPLORE", "AT EXIT", "RETURN", "DONE", "STOPPED", "FAULT"
    };
    OLED_Init();
    for (;;) {
        RobotDiagnostics data;
        AppDay4_GetDiagnostics(&data);
        char line[32];
        (void)snprintf(line, sizeof(line), "%s F:%u", labels[data.mode], (unsigned)data.fault);
        OLED_ShowLine(0U, line);
        (void)snprintf(line, sizeof(line), "X:%ld Y:%ld",
                       (long)lroundf(data.pose.x_m * 100.0f), (long)lroundf(data.pose.y_m * 100.0f));
        OLED_ShowLine(1U, line);
        (void)snprintf(line, sizeof(line), "L:%ld R:%ld",
                       (long)lroundf(data.left_mps * 100.0f), (long)lroundf(data.right_mps * 100.0f));
        OLED_ShowLine(2U, line);
        (void)snprintf(line, sizeof(line), "MAP:%lu ICP:%lu",
                       (unsigned long)data.mapped_scans, (unsigned long)data.icp_updates);
        OLED_ShowLine(3U, line);
        (void)snprintf(line, sizeof(line), "OUT:%lu RT:%lu",
                       (unsigned long)(data.exit_ms / 100U), (unsigned long)(data.return_ms / 100U));
        OLED_ShowLine(4U, line);
        int32_t left_count, right_count;
        Motor_GetEncoderCounts(&left_count, &right_count);
        (void)snprintf(line, sizeof(line), "E:%ld %ld", (long)left_count, (long)right_count);
        OLED_ShowLine(5U, line);
        osDelay(100U);
    }
}

void AppDay4_Init(void)
{
    static const osMutexAttr_t attr = { .name = "I2cBus", .attr_bits = osMutexPrioInherit };
    if (osKernelInitialize() != osOK) {
        Error_Handler();
    }
    Q_Lidar = osMessageQueueNew(4U, sizeof(AppLidarBlock), NULL);
    Q_Cmd = osMessageQueueNew(6U, sizeof(AppNavCommand), NULL);
    Q_Scan = osMessageQueueNew(2U, sizeof(ScanSample), NULL);
    Q_Path = osMessageQueueNew(1U, sizeof(Plan), NULL);
    ImuSemaphore = osSemaphoreNew(1U, 0U, NULL);
    I2cMutex = osMutexNew(&attr);
    if (!Q_Lidar || !Q_Cmd || !Q_Scan || !Q_Path || !ImuSemaphore || !I2cMutex) {
        Error_Handler();
    }
}

void AppDay4_Start(void)
{
    static const osThreadAttr_t lidar = { .name = "Lidar", .priority = osPriorityHigh,
                                         .stack_size = 2304U };
    static const osThreadAttr_t imu = { .name = "IMU", .priority = osPriorityAboveNormal,
                                       .stack_size = 1536U };
    static const osThreadAttr_t comm = { .name = "Comms", .priority = osPriorityNormal,
                                        .stack_size = 2304U };
    static const osThreadAttr_t drive = { .name = "Drive", .priority = osPriorityRealtime,
                                         .stack_size = 2560U };
    static const osThreadAttr_t planner = { .name = "Planner", .priority = osPriorityBelowNormal,
                                           .stack_size = 4352U };
    static const osThreadAttr_t oled = { .name = "OLED", .priority = osPriorityLow,
                                        .stack_size = 1536U };
    if (!osThreadNew(LidarTask, NULL, &lidar) || !osThreadNew(ImuTask, NULL, &imu) ||
        !osThreadNew(CommTask, NULL, &comm) || !osThreadNew(DriveTask, NULL, &drive) ||
        !osThreadNew(PlannerTask, NULL, &planner) || !osThreadNew(DisplayTask, NULL, &oled) ||
        osKernelStart() != osOK) {
        Error_Handler();
    }
}

uint8_t AppDay4_PostCommand(const AppNavCommand *command)
{
    const uint32_t saved = lock();
    if (command->type == APP_NAV_STOP) {
        ++command_generation;
        stop_pending = 1U;
        Motor_Stop();
        ++control_status.result_id;
        control_status.command = APP_NAV_STOP;
        control_status.result = APP_COMMAND_OK;
        unlock(saved);
        return 1U;
    }
    AppNavCommand tagged = *command;
    tagged.generation = command_generation;
    unlock(saved);
    if (osMessageQueuePut(Q_Cmd, &tagged, 0U, 0U) == osOK) {
        return 1U;
    }
    ++command_queue_drops;
    AppDay4_ReportCommand(command->type, APP_COMMAND_QUEUE_FULL);
    return 0U;
}

uint8_t AppDay4_LidarNotifyFromISR(uint32_t sequence, uint8_t half)
{
    const AppLidarBlock block = { sequence, half };
    return osMessageQueuePut(Q_Lidar, &block, 0U, 0U) == osOK;
}

uint8_t AppDay4_ImuSignalFromISR(void)
{
    return osSemaphoreRelease(ImuSemaphore) == osOK;
}

void AppDay4_PublishScan(const MazeScan *scan)
{
#if APP_LIDAR_CABLE_FILTER
    static MazeSelfEchoHistory self_echo_history;
#endif
    MazeScan filtered;
    const uint32_t config_lock = lock();
    const int16_t yaw = control_status.lidar_yaw_cdeg;
    const PlannerInput input = planner_input;
    NavPose scan_pose = input.odometry;
    for (unsigned i = 0U; i < ODOM_HISTORY_SIZE && i < odometry_cursor; ++i) {
        const OdometrySample entry =
            odometry_history[(odometry_cursor - 1U - i) % ODOM_HISTORY_SIZE];
        if (entry.session == input.session &&
            (int32_t)(scan->stamp_ms - entry.stamp_ms) >= 0) {
            scan_pose = entry.pose;
            break;
        }
    }
    const uint8_t is_maze = auto_leg(input.mode);
    const PlannerOutput output = planner_output;
    unlock(config_lock);
    Maze_FilterScan(scan, &filtered);
    filtered.yaw_cdeg = yaw;
#if APP_LIDAR_CABLE_FILTER
    Maze_SuppressSelfEcho(scan, &scan_pose, input.session, &self_echo_history, &filtered);
#endif
    const MazeClearance clearance = Maze_Clearance(&filtered);
    const uint8_t scan_grid_index = scan_safety.grid_index ^ 1U;
    if (is_maze) Maze_LocalScan(&filtered, &scan_pose, &local_scan[scan_grid_index]);
    const uint32_t saved = lock();
    if (yaw != control_status.lidar_yaw_cdeg || input.session != planner_input.session) {
        unlock(saved);
        return;
    }
    scan_safety = (ScanSafety){ clearance, scan->stamp_ms, is_maze ? input.session : 0U, scan_grid_index };
    unlock(saved);
    if (!is_maze) {
        const NavPose pose = input.session != 0U && output.session == input.session ?
            transform_pose(scan_pose, output.transform) : scan_pose;
        const uint32_t view_lock = lock();
        if (input.session == planner_input.session && !auto_leg(planner_input.mode) &&
            filtered.yaw_cdeg == control_status.lidar_yaw_cdeg) {
            filtered_view = filtered;
            filtered_view_pose = pose;
        }
        unlock(view_lock);
    } else if (clearance.point_count >= 24U) {
        ScanSample sample = { filtered, scan_pose, input.session };
        if (osMessageQueuePut(Q_Scan, &sample, 0U, 0U) != osOK) {
            ScanSample expired;
            (void)osMessageQueueGet(Q_Scan, &expired, NULL, 0U);
            (void)osMessageQueuePut(Q_Scan, &sample, 0U, 0U);
        }
    }
}

uint8_t AppDay4_ReadFilteredScan(MazeScan *scan, NavPose *pose)
{
    const uint32_t saved = lock();
    const uint8_t fresh = filtered_view.stamp_ms != 0U &&
                          HAL_GetTick() - filtered_view.stamp_ms <= SCAN_TIMEOUT_MS;
    if (fresh) {
        *scan = filtered_view;
        *pose = filtered_view_pose;
    }
    unlock(saved);
    return fresh;
}

void AppDay4_GetDiagnostics(RobotDiagnostics *out)
{
    const uint32_t saved = lock();
    *out = robot_diagnostics;
    unlock(saved);
}

void AppDay4_GetControlStatus(RobotControlStatus *out)
{
    const uint32_t saved = lock();
    *out = control_status;
    unlock(saved);
}

void AppDay4_ReportCommand(AppNavCommandType type, AppCommandResult result)
{
    const uint32_t saved = lock();
    ++control_status.result_id;
    control_status.command = type;
    control_status.result = result;
    unlock(saved);
}

uint32_t AppDay4_ReadMapRows(uint8_t first_row, uint8_t *rows)
{
    if (first_row >= MAZE_GRID_SIDE || (first_row & 1U) != 0U) {
        return 0U;
    }
    const uint32_t saved = lock();
    const uint32_t session = map_packet_session == planner_input.session ?
                             map_packet_session : 0U;
    if (session != 0U) {
        memcpy(rows, map_packets[map_packet_index] + first_row * (MAZE_GRID_SIDE / 4U),
               MAZE_GRID_SIDE / 2U);
    }
    unlock(saved);
    return session;
}

void AppDay4_SetSpeedLimit(float speed_mps)
{
    const uint16_t clamped = (uint16_t)lroundf(
        fminf(NAV_DRIVE_MAX_MM_S, fmaxf(NAV_DRIVE_MIN_MM_S, speed_mps * 1000.0f)));
    const uint32_t saved = lock();
    speed_limit_mm_s = clamped;
    unlock(saved);
}

uint8_t AppDay4_IsNavigationConfigured(void)
{
    return Motor_IsReady();
}
