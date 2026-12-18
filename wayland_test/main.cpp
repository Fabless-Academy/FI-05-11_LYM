#include <cstdio>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cerrno>
#include <ctime>
#include <signal.h>
#include <sys/stat.h>
#include <wayland-client.h>
#include <GLES2/gl2.h>

#include "wayland_egl.h"
#include "nc_opengl_ttf_font.h"
#include "dashboard.h"
#include "road_geometry.h"

static Font font;
static gl_font_program font_program;
static bool graphics_ready = false;
static constexpr int CAMERA_FRAME_WIDTH = 886;
static constexpr int CAMERA_FRAME_HEIGHT = 500;
static constexpr size_t CAMERA_FRAME_BYTES =
    CAMERA_FRAME_WIDTH * CAMERA_FRAME_HEIGHT * 3;
static unsigned char camera_frame[CAMERA_FRAME_BYTES];
static FILE *video_pipe = nullptr;
static OpticalFlowMetrics flow_metrics = {};
static double video_duration_seconds = 0.0;
static std::chrono::steady_clock::time_point video_start_time;
static bool video_clock_started = false;
static const char *LOG_DIRECTORY = "/mnt/user_data/applications/log";
static FILE *flow_log_file = nullptr;
static char flow_log_date[9] = {};
static std::chrono::steady_clock::time_point last_log_time;
static bool has_logged_metrics = false;
static bool flow_logging_failed = false;
static const std::chrono::seconds LOG_INTERVAL(1);
static const std::chrono::seconds ROAD_GEOMETRY_INTERVAL(1);
static const float ROAD_GEOMETRY_ALPHA = 0.25f;
static OpticalFlowRoadGeometry road_geometry = {
    225.0f, 320.0f, 217.0f, 320.0f, 320.0f, 192.0f, 448.0f, 0.0f, 1
};
static std::chrono::steady_clock::time_point last_geometry_estimate;
static bool has_estimated_geometry = false;
static bool geometry_failure_reported = false;

static const char *VIDEO_PATH = "/mnt/user_data/videos/Crash_Drive.mp4";
static const char *FFMPEG_PATH = "/mnt/user_data/applications/misc/ffmpeg";
static const char *VIDEO_COMMAND =
    "LD_LIBRARY_PATH=/mnt/user_data/applications/misc/lib "
    "/mnt/user_data/applications/misc/ffmpeg "
    "-nostdin -hide_banner -loglevel error -re -stream_loop -1 "
    "-i /mnt/user_data/videos/Crash_Drive.mp4 -an "
    "-vf scale=886:500 -pix_fmt rgb24 -f rawvideo pipe:1";

static double probe_video_duration()
{
    char command[256];
    std::snprintf(command, sizeof(command),
                  "LD_LIBRARY_PATH=/mnt/user_data/applications/misc/lib "
                  "%s -nostdin -hide_banner -i %s 2>&1",
                  FFMPEG_PATH, VIDEO_PATH);

    FILE *probe = popen(command, "r");
    if (!probe) {
        perror("ERROR: Probing video duration");
        return 0.0;
    }

    char line[512];
    double duration_seconds = 0.0;
    while (fgets(line, sizeof(line), probe)) {
        const char *duration = std::strstr(line, "Duration: ");
        if (!duration) {
            continue;
        }

        int hours;
        int minutes;
        double seconds;
        if (std::sscanf(duration, "Duration: %d:%d:%lf",
                        &hours, &minutes, &seconds) == 3) {
            duration_seconds = hours * 3600.0 + minutes * 60.0 + seconds;
            break;
        }
    }

    int status = pclose(probe);
    if (status == -1) {
        perror("ERROR: Waiting for video duration probe");
    }
    if (duration_seconds <= 0.0) {
        fprintf(stderr, "WARNING: Could not determine video duration\n");
    }
    return duration_seconds;
}

static unsigned int get_video_position_seconds()
{
    if (!video_clock_started) {
        return 0;
    }

    double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - video_start_time).count();
    if (video_duration_seconds > 0.0) {
        elapsed = std::fmod(elapsed, video_duration_seconds);
    }
    return static_cast<unsigned int>(elapsed);
}

static bool open_daily_flow_log(const struct tm &local_time)
{
    char date[9];
    if (std::strftime(date, sizeof(date), "%Y%m%d", &local_time) == 0) {
        fprintf(stderr, "ERROR: Failed to format flow log date\n");
        return false;
    }

    if (flow_log_file && std::strcmp(date, flow_log_date) == 0) {
        return true;
    }

    if (flow_log_file) {
        if (std::fclose(flow_log_file) != 0) {
            perror("ERROR: Closing previous flow log");
        }
        flow_log_file = nullptr;
    }

    if (mkdir(LOG_DIRECTORY, 0755) != 0 && errno != EEXIST) {
        perror("ERROR: Creating flow log directory");
        return false;
    }

    struct stat directory_stat;
    if (stat(LOG_DIRECTORY, &directory_stat) != 0) {
        perror("ERROR: Checking flow log directory");
        return false;
    }
    if (!S_ISDIR(directory_stat.st_mode)) {
        fprintf(stderr, "ERROR: Flow log path is not a directory: %s\n",
                LOG_DIRECTORY);
        return false;
    }

    char path[512];
    int path_length = std::snprintf(path, sizeof(path),
                                    "%s/optical_flow_%s.csv",
                                    LOG_DIRECTORY, date);
    if (path_length < 0 || static_cast<size_t>(path_length) >= sizeof(path)) {
        fprintf(stderr, "ERROR: Flow log path is too long\n");
        return false;
    }

    struct stat file_stat;
    bool needs_header = false;
    if (stat(path, &file_stat) == 0) {
        needs_header = file_stat.st_size == 0;
    } else if (errno == ENOENT) {
        needs_header = true;
    } else {
        perror("ERROR: Checking flow log file");
        return false;
    }

    flow_log_file = std::fopen(path, "a");
    if (!flow_log_file) {
        perror("ERROR: Opening flow log file");
        return false;
    }

    if (needs_header &&
        std::fprintf(flow_log_file,
            "timestamp_local,video_position_s,"
            "left_mean_px_per_frame,left_median_px_per_frame,left_p90_px_per_frame,"
            "left_mean_dx_px_per_frame,left_mean_dy_px_per_frame,"
            "center_mean_px_per_frame,center_median_px_per_frame,center_p90_px_per_frame,"
            "center_mean_dx_px_per_frame,center_mean_dy_px_per_frame,"
            "right_mean_px_per_frame,right_median_px_per_frame,right_p90_px_per_frame,"
            "right_mean_dx_px_per_frame,right_mean_dy_px_per_frame,"
            "motion_index_px_per_frame,virtual_rpm\n") < 0) {
        perror("ERROR: Writing flow log header");
        std::fclose(flow_log_file);
        flow_log_file = nullptr;
        return false;
    }

    if (std::fflush(flow_log_file) != 0) {
        perror("ERROR: Flushing flow log header");
        std::fclose(flow_log_file);
        flow_log_file = nullptr;
        return false;
    }

    std::memcpy(flow_log_date, date, sizeof(flow_log_date));
    fprintf(stderr, "Flow log: %s\n", path);
    return true;
}

static void log_flow_metrics_if_due(unsigned int video_position_seconds,
                                    const OpticalFlowMetrics &metrics)
{
    if (!metrics.ready || flow_logging_failed) {
        return;
    }

    const std::chrono::steady_clock::time_point now =
        std::chrono::steady_clock::now();
    if (has_logged_metrics && now - last_log_time < LOG_INTERVAL) {
        return;
    }

    const std::chrono::system_clock::time_point wall_now =
        std::chrono::system_clock::now();
    const std::time_t wall_time =
        std::chrono::system_clock::to_time_t(wall_now);
    struct tm local_time;
    if (!localtime_r(&wall_time, &local_time)) {
        fprintf(stderr, "ERROR: Failed to convert flow log timestamp\n");
        flow_logging_failed = true;
        return;
    }

    if (!open_daily_flow_log(local_time)) {
        flow_logging_failed = true;
        return;
    }

    long milliseconds = static_cast<long>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            wall_now.time_since_epoch()).count() % 1000);
    char timestamp[40];
    char date_and_time[32];
    if (std::strftime(date_and_time, sizeof(date_and_time),
                      "%Y-%m-%dT%H:%M:%S", &local_time) == 0) {
        fprintf(stderr, "ERROR: Failed to format flow log timestamp\n");
        flow_logging_failed = true;
        return;
    }
    std::snprintf(timestamp, sizeof(timestamp), "%s.%03ld",
                  date_and_time, milliseconds);

    const OpticalFlowRoiMetric &left = metrics.roi[1];
    const OpticalFlowRoiMetric &center = metrics.roi[2];
    const OpticalFlowRoiMetric &right = metrics.roi[3];
    int result = std::fprintf(flow_log_file,
        "%s,%u,"
        "%.6f,%.6f,%.6f,%.6f,%.6f,"
        "%.6f,%.6f,%.6f,%.6f,%.6f,"
        "%.6f,%.6f,%.6f,%.6f,%.6f,"
        "%.6f,%d\n",
        timestamp, video_position_seconds,
        left.mean, left.median, left.p90, left.mean_x, left.mean_y,
        center.mean, center.median, center.p90, center.mean_x, center.mean_y,
        right.mean, right.median, right.p90, right.mean_x, right.mean_y,
        metrics.motion_index, metrics.virtual_rpm);
    if (result < 0 || std::fflush(flow_log_file) != 0) {
        perror("ERROR: Writing flow log row");
        std::fclose(flow_log_file);
        flow_log_file = nullptr;
        flow_logging_failed = true;
        return;
    }

    last_log_time = now;
    has_logged_metrics = true;
}

static bool read_camera_frame()
{
    size_t bytes_read = 0;
    while (bytes_read < CAMERA_FRAME_BYTES) {
        size_t count = fread(camera_frame + bytes_read, 1,
                             CAMERA_FRAME_BYTES - bytes_read, video_pipe);
        if (count == 0) {
            if (ferror(video_pipe)) {
                perror("ERROR: Reading video frame");
            } else {
                fprintf(stderr, "ERROR: Video stream ended unexpectedly\n");
            }
            return false;
        }
        bytes_read += count;
    }
    return true;
}

static void update_road_geometry_if_due(const unsigned char *rgb_frame)
{
    const std::chrono::steady_clock::time_point now =
        std::chrono::steady_clock::now();
    if (has_estimated_geometry &&
        now - last_geometry_estimate < ROAD_GEOMETRY_INTERVAL) {
        return;
    }

    last_geometry_estimate = now;
    has_estimated_geometry = true;
    OpticalFlowRoadGeometry candidate = {};
    if (!road_geometry_estimate(rgb_frame, CAMERA_FRAME_WIDTH,
                                CAMERA_FRAME_HEIGHT, &candidate) ||
        candidate.confidence < 0.35f) {
        if (!geometry_failure_reported) {
            fprintf(stderr,
                    "Road geometry: no reliable lane pair; retaining current ROI\n");
            geometry_failure_reported = true;
        }
        return;
    }

    geometry_failure_reported = false;
    if (road_geometry.confidence <= 0.0f) {
        road_geometry = candidate;
    } else {
        road_geometry.horizon_y += ROAD_GEOMETRY_ALPHA *
            (candidate.horizon_y - road_geometry.horizon_y);
        road_geometry.vanishing_x += ROAD_GEOMETRY_ALPHA *
            (candidate.vanishing_x - road_geometry.vanishing_x);
        road_geometry.vanishing_y += ROAD_GEOMETRY_ALPHA *
            (candidate.vanishing_y - road_geometry.vanishing_y);
        road_geometry.left_horizon_x += ROAD_GEOMETRY_ALPHA *
            (candidate.left_horizon_x - road_geometry.left_horizon_x);
        road_geometry.right_horizon_x += ROAD_GEOMETRY_ALPHA *
            (candidate.right_horizon_x - road_geometry.right_horizon_x);
        road_geometry.left_bottom_x += ROAD_GEOMETRY_ALPHA *
            (candidate.left_bottom_x - road_geometry.left_bottom_x);
        road_geometry.right_bottom_x += ROAD_GEOMETRY_ALPHA *
            (candidate.right_bottom_x - road_geometry.right_bottom_x);
        road_geometry.confidence = candidate.confidence;
        road_geometry.valid = 1;
    }

    if (!optical_flow_set_road_geometry(&road_geometry)) {
        fprintf(stderr, "ERROR: Rejected estimated road geometry\n");
        return;
    }

    fprintf(stderr,
            "Road geometry updated: horizon %.1f, vanishing point %.1f/%.1f, "
            "lane bottom %.1f..%.1f, confidence %.2f\n",
            road_geometry.horizon_y, road_geometry.vanishing_x,
            road_geometry.vanishing_y,
            road_geometry.left_bottom_x, road_geometry.right_bottom_x,
            road_geometry.confidence);
}

static void close_video_pipe()
{
    if (video_pipe) {
        int status = pclose(video_pipe);
        video_pipe = nullptr;
        if (status == -1) {
            perror("ERROR: Waiting for video decoder");
        } else if (status != 0) {
            fprintf(stderr, "ERROR: Video decoder exited with status %d\n", status);
        }
    }
}

static void signal_handler(int sig)
{
    (void)sig;
    nc_wayland_request_exit();
}

static void render(void *data, struct wl_callback *callback, uint32_t time)
{
    (void)time;

    struct window *win = static_cast<struct window *>(data);

    if (callback) {
        wl_callback_destroy(callback);
    }

    win->callback = nullptr;

    if (!win->configured || !graphics_ready) {
        return;
    }

    int width = win->geometry.width > 0 ? win->geometry.width : WINDOW_WIDTH;
    int height = win->geometry.height > 0 ? win->geometry.height : WINDOW_HEIGHT;

    bool video_ready = false;
    if (video_pipe) {
        if (read_camera_frame()) {
            if (!video_clock_started) {
                video_start_time = std::chrono::steady_clock::now();
                video_clock_started = true;
            }
            update_road_geometry_if_due(camera_frame);
            optical_flow_process(camera_frame, CAMERA_FRAME_WIDTH,
                                 CAMERA_FRAME_HEIGHT, &flow_metrics);
            video_ready = dashboard_update_camera_frame(
                camera_frame, CAMERA_FRAME_WIDTH, CAMERA_FRAME_HEIGHT) != 0;
            if (video_ready) {
                log_flow_metrics_if_due(get_video_position_seconds(), flow_metrics);
            }
        } else {
            close_video_pipe();
        }
    }

    dashboard_render(&font, font_program, width, height, video_ready,
                     get_video_position_seconds(),
                     static_cast<unsigned int>(video_duration_seconds),
                     &flow_metrics);
    nc_wayland_display_draw(win, (void *)render);
}

int main()
{
    signal(SIGINT, signal_handler);

    fprintf(stderr, "[1] Main started\n");

    struct display display_info{};
    struct window window_info{};

    window_info.display = &display_info;
    display_info.window = &window_info;
    window_info.window_size.width = WINDOW_WIDTH;
    window_info.window_size.height = WINDOW_HEIGHT;
    window_info.fullscreen = 1;
    window_info.opaque = 1;

    fprintf(stderr, "[2] Initializing Wayland\n");
    nc_wayland_display_init(&display_info, (void *)render);

    if (!display_info.display) {
        fprintf(stderr, "ERROR: Wayland initialization failed\n");
        return 1;
    }

    fprintf(stderr, "[3] Loading font\n");
    nc_opengl_load_font("misc/font/NotoSans-Regular.ttf", 38, &font);

    fprintf(stderr, "[4] Initializing font shader\n");
    nc_opengl_init_font_shader(&font_program);

    fprintf(stderr, "[5] Initializing camera video texture\n");
    if (!dashboard_init_camera_video(CAMERA_FRAME_WIDTH, CAMERA_FRAME_HEIGHT)) {
        nc_wayland_display_destroy(&display_info);
        return 1;
    }

    fprintf(stderr, "[6] Probing video duration\n");
    video_duration_seconds = probe_video_duration();

    fprintf(stderr, "[7] Starting MP4 playback from %s\n", VIDEO_PATH);
    video_pipe = popen(VIDEO_COMMAND, "r");
    if (!video_pipe) {
        perror("ERROR: Starting the video decoder");
    }

    graphics_ready = true;

    fprintf(stderr, "[8] Starting dashboard rendering\n");

    while (nc_wayland_is_running()) {
        if (wl_display_dispatch(display_info.display) == -1) {
            break;
        }
    }

    close_video_pipe();
    if (flow_log_file && std::fclose(flow_log_file) != 0) {
        perror("ERROR: Closing flow log");
    }
    flow_log_file = nullptr;
    dashboard_destroy_camera_video();

    fprintf(stderr, "[9] Destroying Wayland display\n");
    nc_wayland_display_destroy(&display_info);
    fprintf(stderr, "[10] Dashboard stopped\n");

    return 0;
}
