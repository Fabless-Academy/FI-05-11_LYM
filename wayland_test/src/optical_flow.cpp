#include "optical_flow.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace {

const int FLOW_WIDTH = 640;
const int FLOW_HEIGHT = 360;
const int FLOW_LEVELS = 3;
const int FLOW_STEP = 20;
const int FLOW_WINDOW_RADIUS = 4;
const int FLOW_ITERATIONS = 2;
const int ROI_COUNT = 5;
const float ROAD_HORIZON_RATIO = 0.625f;
const float ROAD_LEFT_EDGE_RATIO = 0.30f;
const float ROAD_RIGHT_EDGE_RATIO = 0.70f;
const int MAX_SAMPLES =
    ((FLOW_WIDTH + FLOW_STEP - 1) / FLOW_STEP) *
    ((FLOW_HEIGHT + FLOW_STEP - 1) / FLOW_STEP);
const float METRIC_ALPHA = 0.2f;
const float RPM_ALPHA = 0.2f;
const int MIN_RPM = 0;
const int MAX_RPM = 6000;
const float MIN_MOTION = 0.25f;
const float MAX_MOTION = 2.8f;
const float SPEED_STOP_FLOW = 0.844f;
const float SPEED_LOW_FLOW = 1.321f;
const float SPEED_CRUISE_FLOW = 1.702f;
const float SPEED_TOP_FLOW = 3.313f;
const float SPEED_LOW_KPH = 30.0f;
const float SPEED_CRUISE_KPH = 110.0f;
const float SPEED_MAX_KPH = 120.0f;
const int SPEED_FILTER_WINDOW = 5;
const float SPEED_ALPHA = 0.05f;
const float APPROACH_MIN_FLOW_DELTA = 0.35f;
const float APPROACH_MIN_FLOW_RATIO = 1.5f;
const int APPROACH_DETECT_FRAMES = 3;
const int APPROACH_CLEAR_FRAMES = 5;
const OpticalFlowRoadGeometry DEFAULT_ROAD_GEOMETRY = {
    FLOW_HEIGHT * 0.625f, FLOW_WIDTH * 0.5f,
    FLOW_HEIGHT * 0.625f - 8.0f,
    FLOW_WIDTH * 0.5f, FLOW_WIDTH * 0.5f,
    FLOW_WIDTH * ROAD_LEFT_EDGE_RATIO,
    FLOW_WIDTH * ROAD_RIGHT_EDGE_RATIO,
    0.0f, 1
};

struct GrayImage {
    int width;
    int height;
    unsigned char pixels[FLOW_WIDTH * FLOW_HEIGHT];
};

struct FlowSample {
    int x;
    int y;
    float dx;
    float dy;
    float magnitude;
};

static GrayImage previous_pyramid[FLOW_LEVELS];
static GrayImage current_pyramid[FLOW_LEVELS];
static bool previous_ready = false;
static bool metrics_initialized = false;
static bool rpm_initialized = false;
static bool speed_initialized = false;
static OpticalFlowMetrics smoothed_metrics = {};
static float smoothed_rpm = static_cast<float>(MIN_RPM);
static float smoothed_speed_kph = 0.0f;
static OpticalFlowRoadGeometry road_geometry = DEFAULT_ROAD_GEOMETRY;
static float speed_target_history[SPEED_FILTER_WINDOW] = {};
static int speed_target_history_count = 0;
static int speed_target_history_index = 0;
static int approach_detect_frames = 0;
static int approach_clear_frames = 0;
static int crash_detect_frames = 0;
static int crash_clear_frames = 0;

static void make_gray_image(const unsigned char *rgb, int width, int height,
                            GrayImage *gray)
{
    gray->width = FLOW_WIDTH;
    gray->height = FLOW_HEIGHT;

    for (int y = 0; y < FLOW_HEIGHT; ++y) {
        int source_y = y * height / FLOW_HEIGHT;
        for (int x = 0; x < FLOW_WIDTH; ++x) {
            int source_x = x * width / FLOW_WIDTH;
            const unsigned char *pixel =
                rgb + (source_y * width + source_x) * 3;
            gray->pixels[y * FLOW_WIDTH + x] =
                static_cast<unsigned char>(
                    (77 * pixel[0] + 150 * pixel[1] + 29 * pixel[2]) >> 8);
        }
    }
}

static void make_pyramid(GrayImage pyramid[FLOW_LEVELS])
{
    for (int level = 1; level < FLOW_LEVELS; ++level) {
        const GrayImage &source = pyramid[level - 1];
        GrayImage &destination = pyramid[level];
        destination.width = source.width / 2;
        destination.height = source.height / 2;

        for (int y = 0; y < destination.height; ++y) {
            for (int x = 0; x < destination.width; ++x) {
                int source_index = (2 * y) * source.width + 2 * x;
                unsigned int sum =
                    source.pixels[source_index] +
                    source.pixels[source_index + 1] +
                    source.pixels[source_index + source.width] +
                    source.pixels[source_index + source.width + 1];
                destination.pixels[y * destination.width + x] =
                    static_cast<unsigned char>(sum / 4);
            }
        }
    }
}

static float sample_bilinear(const GrayImage &image, float x, float y)
{
    if (x < 0.0f || y < 0.0f ||
        x >= static_cast<float>(image.width - 1) ||
        y >= static_cast<float>(image.height - 1)) {
        return 0.0f;
    }

    int x0 = static_cast<int>(x);
    int y0 = static_cast<int>(y);
    float fx = x - x0;
    float fy = y - y0;
    int index = y0 * image.width + x0;
    float top = image.pixels[index] * (1.0f - fx) +
                image.pixels[index + 1] * fx;
    float bottom = image.pixels[index + image.width] * (1.0f - fx) +
                   image.pixels[index + image.width + 1] * fx;
    return top * (1.0f - fy) + bottom * fy;
}

static int find_roi(int x, int y)
{
    const float road_y = road_geometry.horizon_y;
    const float t = std::max(0.0f, std::min(
        1.0f, (y - road_y) / (FLOW_HEIGHT - 1.0f - road_y)));
    const float left_edge = road_geometry.left_horizon_x +
        (road_geometry.left_bottom_x - road_geometry.left_horizon_x) * t;
    const float right_edge = road_geometry.right_horizon_x +
        (road_geometry.right_bottom_x - road_geometry.right_horizon_x) * t;

    if (x < left_edge) {
        const float far_left_end = left_edge * 0.5f;
        return x < far_left_end ? 0 : 1;
    }
    if (x <= right_edge) {
        return 2;
    }
    const float far_right_start =
        right_edge + (FLOW_WIDTH - right_edge) * 0.5f;
    return x <= far_right_start ? 3 : 4;
}

static void estimate_flow(int x, int y, float *flow_x, float *flow_y)
{
    float dx = 0.0f;
    float dy = 0.0f;

    for (int level = FLOW_LEVELS - 1; level >= 0; --level) {
        const GrayImage &previous = previous_pyramid[level];
        const GrayImage &current = current_pyramid[level];
        float point_x = static_cast<float>(x) / (1 << level);
        float point_y = static_cast<float>(y) / (1 << level);

        if (level != FLOW_LEVELS - 1) {
            dx *= 2.0f;
            dy *= 2.0f;
        }

        for (int iteration = 0; iteration < FLOW_ITERATIONS; ++iteration) {
            float xx = 0.0f;
            float xy = 0.0f;
            float yy = 0.0f;
            float xt = 0.0f;
            float yt = 0.0f;
            int valid_samples = 0;

            for (int offset_y = -FLOW_WINDOW_RADIUS;
                 offset_y <= FLOW_WINDOW_RADIUS; ++offset_y) {
                for (int offset_x = -FLOW_WINDOW_RADIUS;
                     offset_x <= FLOW_WINDOW_RADIUS; ++offset_x) {
                    float px = point_x + offset_x;
                    float py = point_y + offset_y;
                    float warped_x = px + dx;
                    float warped_y = py + dy;

                    if (px < 1.0f || py < 1.0f ||
                        px >= previous.width - 1.0f ||
                        py >= previous.height - 1.0f ||
                        warped_x < 1.0f || warped_y < 1.0f ||
                        warped_x >= current.width - 1.0f ||
                        warped_y >= current.height - 1.0f) {
                        continue;
                    }

                    float gradient_x =
                        0.5f * (sample_bilinear(current, warped_x + 1.0f, warped_y) -
                                sample_bilinear(current, warped_x - 1.0f, warped_y));
                    float gradient_y =
                        0.5f * (sample_bilinear(current, warped_x, warped_y + 1.0f) -
                                sample_bilinear(current, warped_x, warped_y - 1.0f));
                    float difference =
                        sample_bilinear(current, warped_x, warped_y) -
                        sample_bilinear(previous, px, py);

                    xx += gradient_x * gradient_x;
                    xy += gradient_x * gradient_y;
                    yy += gradient_y * gradient_y;
                    xt += gradient_x * difference;
                    yt += gradient_y * difference;
                    ++valid_samples;
                }
            }

            float determinant = xx * yy - xy * xy;
            if (valid_samples < 36 || determinant < 1.0e-4f) {
                break;
            }

            float delta_x = (xy * yt - yy * xt) / determinant;
            float delta_y = (xy * xt - xx * yt) / determinant;
            dx += delta_x;
            dy += delta_y;

            if (std::fabs(delta_x) + std::fabs(delta_y) < 0.01f) {
                break;
            }
        }
    }

    *flow_x = dx;
    *flow_y = dy;
}

static float percentile(float *values, int count, float fraction)
{
    std::sort(values, values + count);
    float position = fraction * static_cast<float>(count - 1);
    int lower = static_cast<int>(position);
    int upper = std::min(lower + 1, count - 1);
    float blend = position - lower;
    return values[lower] * (1.0f - blend) + values[upper] * blend;
}

static float interpolate(float value, float input_start, float input_end,
                         float output_start, float output_end)
{
    float fraction = (value - input_start) / (input_end - input_start);
    fraction = std::max(0.0f, std::min(1.0f, fraction));
    return output_start + fraction * (output_end - output_start);
}

static float estimate_speed_kph(float center_flow_median)
{
    if (center_flow_median <= SPEED_STOP_FLOW) {
        return 0.0f;
    }
    if (center_flow_median <= SPEED_LOW_FLOW) {
        return interpolate(center_flow_median, SPEED_STOP_FLOW, SPEED_LOW_FLOW,
                           0.0f, SPEED_LOW_KPH);
    }
    if (center_flow_median <= SPEED_CRUISE_FLOW) {
        return interpolate(center_flow_median, SPEED_LOW_FLOW,
                           SPEED_CRUISE_FLOW, SPEED_LOW_KPH,
                           SPEED_CRUISE_KPH);
    }
    return interpolate(center_flow_median, SPEED_CRUISE_FLOW, SPEED_TOP_FLOW,
                       SPEED_CRUISE_KPH, SPEED_MAX_KPH);
}

static float filter_speed_target(float speed_target)
{
    speed_target_history[speed_target_history_index] = speed_target;
    speed_target_history_index =
        (speed_target_history_index + 1) % SPEED_FILTER_WINDOW;
    if (speed_target_history_count < SPEED_FILTER_WINDOW) {
        ++speed_target_history_count;
    }

    float sorted_targets[SPEED_FILTER_WINDOW];
    std::copy(speed_target_history,
              speed_target_history + speed_target_history_count,
              sorted_targets);
    std::sort(sorted_targets, sorted_targets + speed_target_history_count);
    return sorted_targets[speed_target_history_count / 2];
}

static void draw_pixel(unsigned char *rgb, int width, int height,
                       int x, int y, unsigned char red,
                       unsigned char green, unsigned char blue)
{
    if (x < 0 || y < 0 || x >= width || y >= height) {
        return;
    }
    unsigned char *pixel = rgb + (y * width + x) * 3;
    pixel[0] = red;
    pixel[1] = green;
    pixel[2] = blue;
}

static void draw_line(unsigned char *rgb, int width, int height,
                      int x0, int y0, int x1, int y1,
                      unsigned char red, unsigned char green,
                      unsigned char blue)
{
    int dx = std::abs(x1 - x0);
    int sx = x0 < x1 ? 1 : -1;
    int dy = -std::abs(y1 - y0);
    int sy = y0 < y1 ? 1 : -1;
    int error = dx + dy;

    while (true) {
        draw_pixel(rgb, width, height, x0, y0, red, green, blue);
        if (x0 == x1 && y0 == y1) {
            break;
        }
        int twice_error = 2 * error;
        if (twice_error >= dy) {
            error += dy;
            x0 += sx;
        }
        if (twice_error <= dx) {
            error += dx;
            y0 += sy;
        }
    }
}

static void draw_overlay(unsigned char *rgb, int width, int height,
                         const FlowSample *samples, int sample_count)
{
    const int road_y = static_cast<int>(std::lround(road_geometry.horizon_y));
    const int vanishing_x =
        static_cast<int>(std::lround(road_geometry.vanishing_x));
    const int left_horizon_x =
        static_cast<int>(std::lround(road_geometry.left_horizon_x));
    const int right_horizon_x =
        static_cast<int>(std::lround(road_geometry.right_horizon_x));
    const int left_x =
        static_cast<int>(std::lround(road_geometry.left_bottom_x));
    const int right_x =
        static_cast<int>(std::lround(road_geometry.right_bottom_x));
    const int bottom_y = FLOW_HEIGHT - 1;

    const auto map_x = [width](int x) {
        return x * width / FLOW_WIDTH;
    };
    const auto map_y = [height](int y) {
        return y * height / FLOW_HEIGHT;
    };

    draw_line(rgb, width, height, map_x(0), map_y(road_y),
              map_x(FLOW_WIDTH - 1), map_y(road_y), 255, 40, 40);
    draw_line(rgb, width, height, map_x(left_horizon_x), map_y(road_y),
              map_x(left_x), map_y(bottom_y), 0, 255, 0);
    draw_line(rgb, width, height, map_x(right_horizon_x), map_y(road_y),
              map_x(right_x), map_y(bottom_y), 0, 255, 0);
    draw_line(rgb, width, height, map_x(0), map_y(road_y),
              map_x(0), map_y(bottom_y), 0, 255, 0);
    draw_line(rgb, width, height, map_x(FLOW_WIDTH - 1), map_y(road_y),
              map_x(FLOW_WIDTH - 1), map_y(bottom_y), 0, 255, 0);
    const int vanishing_y =
        static_cast<int>(std::lround(road_geometry.vanishing_y));
    draw_line(rgb, width, height, map_x(vanishing_x - 5),
              map_y(vanishing_y), map_x(vanishing_x + 5),
              map_y(vanishing_y), 255, 0, 255);
    draw_line(rgb, width, height, map_x(vanishing_x),
              map_y(vanishing_y - 5), map_x(vanishing_x),
              map_y(vanishing_y + 5), 255, 0, 255);

    for (int i = 0; i < sample_count; i += 2) {
        const FlowSample &sample = samples[i];
        if (sample.y < road_y || sample.magnitude < 1.0f) {
            continue;
        }

        int start_x = map_x(sample.x);
        int start_y = map_y(sample.y);
        int end_x = map_x(static_cast<int>(sample.x + sample.dx * 2.0f));
        int end_y = map_y(static_cast<int>(sample.y + sample.dy * 2.0f));
        draw_line(rgb, width, height, start_x, start_y, end_x, end_y,
                  0, 255, 255);
    }
}

} // namespace

int optical_flow_process(unsigned char *rgb_frame, int frame_width,
                         int frame_height, OpticalFlowMetrics *metrics)
{
    if (!rgb_frame || !metrics || frame_width <= 0 || frame_height <= 0) {
        return 0;
    }

    make_gray_image(rgb_frame, frame_width, frame_height,
                    &current_pyramid[0]);
    make_pyramid(current_pyramid);

    if (!previous_ready) {
        std::memcpy(previous_pyramid, current_pyramid, sizeof(previous_pyramid));
        previous_ready = true;
        *metrics = smoothed_metrics;
        metrics->virtual_rpm = MIN_RPM;
        metrics->virtual_speed_kph = 0;
        metrics->ready = 0;
        draw_overlay(rgb_frame, frame_width, frame_height, NULL, 0);
        return 0;
    }

    float magnitudes[ROI_COUNT][MAX_SAMPLES];
    float center_band_magnitudes[3][MAX_SAMPLES];
    float magnitude_sums[ROI_COUNT] = {};
    float flow_x_sums[ROI_COUNT] = {};
    float flow_y_sums[ROI_COUNT] = {};
    int counts[ROI_COUNT] = {};
    int center_band_counts[3] = {};
    FlowSample samples[MAX_SAMPLES];
    int sample_count = 0;
    const int road_y = static_cast<int>(std::lround(road_geometry.horizon_y));
    const int road_height = FLOW_HEIGHT - road_y;
    const int center_upper_end = road_y + road_height / 3;
    const int center_middle_end = road_y + road_height * 2 / 3;

    int first_sample_y = FLOW_STEP / 2;
    if (first_sample_y < road_y) {
        int rows_to_skip =
            (road_y - first_sample_y + FLOW_STEP - 1) / FLOW_STEP;
        first_sample_y += rows_to_skip * FLOW_STEP;
    }

    for (int y = first_sample_y; y < FLOW_HEIGHT; y += FLOW_STEP) {
        for (int x = FLOW_STEP / 2; x < FLOW_WIDTH; x += FLOW_STEP) {
            float dx;
            float dy;
            estimate_flow(x, y, &dx, &dy);
            float magnitude = std::sqrt(dx * dx + dy * dy);
            int roi = find_roi(x, y);
            int index = counts[roi]++;

            magnitudes[roi][index] = magnitude;
            magnitude_sums[roi] += magnitude;
            flow_x_sums[roi] += dx;
            flow_y_sums[roi] += dy;
            if (roi == 2) {
                const int band = y < center_upper_end
                    ? 0 : (y < center_middle_end ? 1 : 2);
                center_band_magnitudes[band][center_band_counts[band]++] =
                    magnitude;
            }

            if (sample_count < MAX_SAMPLES) {
                samples[sample_count++] = {x, y, dx, dy, magnitude};
            }
        }
    }

    for (int roi = 0; roi < ROI_COUNT; ++roi) {
        if (counts[roi] == 0) {
            continue;
        }

        OpticalFlowRoiMetric current = {};
        current.mean = magnitude_sums[roi] / counts[roi];
        current.median = percentile(magnitudes[roi], counts[roi], 0.5f);
        current.p90 = percentile(magnitudes[roi], counts[roi], 0.9f);
        current.mean_x = flow_x_sums[roi] / counts[roi];
        current.mean_y = flow_y_sums[roi] / counts[roi];

        OpticalFlowRoiMetric &previous = smoothed_metrics.roi[roi];
        if (!metrics_initialized) {
            previous = current;
        } else {
            previous.mean = METRIC_ALPHA * current.mean +
                            (1.0f - METRIC_ALPHA) * previous.mean;
            previous.median = METRIC_ALPHA * current.median +
                              (1.0f - METRIC_ALPHA) * previous.median;
            previous.p90 = METRIC_ALPHA * current.p90 +
                           (1.0f - METRIC_ALPHA) * previous.p90;
            previous.mean_x = METRIC_ALPHA * current.mean_x +
                              (1.0f - METRIC_ALPHA) * previous.mean_x;
            previous.mean_y = METRIC_ALPHA * current.mean_y +
                              (1.0f - METRIC_ALPHA) * previous.mean_y;
        }
    }

    if (center_band_counts[0] > 0 && center_band_counts[1] > 0 &&
        center_band_counts[2] > 0) {
        const float upper_median = percentile(
            center_band_magnitudes[0], center_band_counts[0], 0.5f);
        const float middle_median = percentile(
            center_band_magnitudes[1], center_band_counts[1], 0.5f);
        const float lower_median = percentile(
            center_band_magnitudes[2], center_band_counts[2], 0.5f);
        if (!metrics_initialized) {
            smoothed_metrics.center_upper_median = upper_median;
            smoothed_metrics.center_middle_median = middle_median;
            smoothed_metrics.center_lower_median = lower_median;
        } else {
            smoothed_metrics.center_upper_median =
                METRIC_ALPHA * upper_median +
                (1.0f - METRIC_ALPHA) *
                    smoothed_metrics.center_upper_median;
            smoothed_metrics.center_middle_median =
                METRIC_ALPHA * middle_median +
                (1.0f - METRIC_ALPHA) *
                    smoothed_metrics.center_middle_median;
            smoothed_metrics.center_lower_median =
                METRIC_ALPHA * lower_median +
                (1.0f - METRIC_ALPHA) *
                    smoothed_metrics.center_lower_median;
        }
    }
    metrics_initialized = true;

    const float upper_flow = smoothed_metrics.center_upper_median;
    const float middle_flow = smoothed_metrics.center_middle_median;
    const float lower_flow = smoothed_metrics.center_lower_median;
    const bool approach_pattern =
        center_band_counts[0] > 0 && center_band_counts[1] > 0 &&
        upper_flow - middle_flow >= APPROACH_MIN_FLOW_DELTA &&
        upper_flow >= middle_flow * APPROACH_MIN_FLOW_RATIO;
    const bool crash_pattern =
        approach_pattern && center_band_counts[2] > 0 &&
        middle_flow - lower_flow >= APPROACH_MIN_FLOW_DELTA &&
        middle_flow >= lower_flow * APPROACH_MIN_FLOW_RATIO;
    const float center_roi_flow = smoothed_metrics.roi[2].median;
    const float right_roi_flow = smoothed_metrics.roi[3].median;
    const float far_right_roi_flow = smoothed_metrics.roi[4].median;
    const bool right_approach_pattern =
        counts[3] > 0 && counts[4] > 0 &&
        far_right_roi_flow - right_roi_flow >= APPROACH_MIN_FLOW_DELTA &&
        far_right_roi_flow >= right_roi_flow * APPROACH_MIN_FLOW_RATIO;
    const bool right_crash_pattern =
        right_approach_pattern && counts[2] > 0 &&
        right_roi_flow - center_roi_flow >= APPROACH_MIN_FLOW_DELTA &&
        right_roi_flow >= center_roi_flow * APPROACH_MIN_FLOW_RATIO;
    const float left_roi_flow = smoothed_metrics.roi[1].median;
    const float far_left_roi_flow = smoothed_metrics.roi[0].median;
    const bool left_approach_pattern =
        counts[0] > 0 && counts[1] > 0 &&
        far_left_roi_flow - left_roi_flow >= APPROACH_MIN_FLOW_DELTA &&
        far_left_roi_flow >= left_roi_flow * APPROACH_MIN_FLOW_RATIO;
    const bool left_crash_pattern =
        left_approach_pattern && counts[2] > 0 &&
        left_roi_flow - center_roi_flow >= APPROACH_MIN_FLOW_DELTA &&
        left_roi_flow >= center_roi_flow * APPROACH_MIN_FLOW_RATIO;
    if (approach_pattern || right_approach_pattern ||
        left_approach_pattern) {
        approach_detect_frames =
            std::min(approach_detect_frames + 1, APPROACH_DETECT_FRAMES);
        approach_clear_frames = 0;
        if (approach_detect_frames >= APPROACH_DETECT_FRAMES) {
            smoothed_metrics.approach_detected = 1;
        }
    } else {
        approach_detect_frames = 0;
        approach_clear_frames =
            std::min(approach_clear_frames + 1, APPROACH_CLEAR_FRAMES);
        if (approach_clear_frames >= APPROACH_CLEAR_FRAMES) {
            smoothed_metrics.approach_detected = 0;
        }
    }
    if (crash_pattern || right_crash_pattern || left_crash_pattern) {
        crash_detect_frames =
            std::min(crash_detect_frames + 1, APPROACH_DETECT_FRAMES);
        crash_clear_frames = 0;
        if (crash_detect_frames >= APPROACH_DETECT_FRAMES) {
            smoothed_metrics.crash_imminent = 1;
        }
    } else {
        crash_detect_frames = 0;
        crash_clear_frames =
            std::min(crash_clear_frames + 1, APPROACH_CLEAR_FRAMES);
        if (crash_clear_frames >= APPROACH_CLEAR_FRAMES) {
            smoothed_metrics.crash_imminent = 0;
        }
    }

    float motion_index = smoothed_metrics.roi[2].median;
    motion_index = std::max(0.0f, motion_index);

    float normalized = (motion_index - MIN_MOTION) /
                       (MAX_MOTION - MIN_MOTION);
    normalized = std::max(0.0f, std::min(1.0f, normalized));
    float target_rpm = MIN_RPM + normalized * (MAX_RPM - MIN_RPM);

    if (!rpm_initialized) {
        smoothed_rpm = static_cast<float>(MIN_RPM);
        rpm_initialized = true;
    }
    smoothed_rpm =
        RPM_ALPHA * target_rpm + (1.0f - RPM_ALPHA) * smoothed_rpm;
    smoothed_rpm = std::max(static_cast<float>(MIN_RPM),
                            std::min(static_cast<float>(MAX_RPM), smoothed_rpm));

    smoothed_metrics.motion_index = motion_index;
    smoothed_metrics.virtual_rpm =
        std::max(MIN_RPM, std::min(MAX_RPM, static_cast<int>(std::lround(smoothed_rpm))));
    float speed_target =
        filter_speed_target(estimate_speed_kph(motion_index));
    if (!speed_initialized) {
        smoothed_speed_kph = speed_target;
        speed_initialized = true;
    } else {
        smoothed_speed_kph =
            SPEED_ALPHA * speed_target +
            (1.0f - SPEED_ALPHA) * smoothed_speed_kph;
    }
    smoothed_speed_kph =
        std::max(0.0f, std::min(SPEED_MAX_KPH, smoothed_speed_kph));
    if (smoothed_speed_kph < 1.0f) {
        smoothed_speed_kph = 0.0f;
    }
    smoothed_metrics.virtual_speed_kph =
        static_cast<int>(std::lround(smoothed_speed_kph));
    smoothed_metrics.ready = 1;
    *metrics = smoothed_metrics;

    draw_overlay(rgb_frame, frame_width, frame_height, samples, sample_count);
    std::memcpy(previous_pyramid, current_pyramid, sizeof(previous_pyramid));
    return 1;
}

int optical_flow_set_road_geometry(
    const OpticalFlowRoadGeometry *geometry)
{
    if (!geometry || !geometry->valid ||
        !std::isfinite(geometry->horizon_y) ||
        !std::isfinite(geometry->vanishing_x) ||
        !std::isfinite(geometry->vanishing_y) ||
        !std::isfinite(geometry->left_horizon_x) ||
        !std::isfinite(geometry->right_horizon_x) ||
        !std::isfinite(geometry->left_bottom_x) ||
        !std::isfinite(geometry->right_bottom_x) ||
        !std::isfinite(geometry->confidence) ||
        geometry->horizon_y < 20.0f ||
        geometry->horizon_y > FLOW_HEIGHT - 20.0f ||
        geometry->vanishing_x < 0.0f ||
        geometry->vanishing_x >= FLOW_WIDTH ||
        geometry->vanishing_y < 0.0f ||
        geometry->vanishing_y >= FLOW_HEIGHT ||
        geometry->left_horizon_x < 0.0f ||
        geometry->left_horizon_x >= FLOW_WIDTH ||
        geometry->right_horizon_x < 0.0f ||
        geometry->right_horizon_x >= FLOW_WIDTH ||
        geometry->left_bottom_x < 0.0f ||
        geometry->left_bottom_x >= FLOW_WIDTH ||
        geometry->right_bottom_x < 0.0f ||
        geometry->right_bottom_x >= FLOW_WIDTH ||
        geometry->confidence < 0.0f ||
        geometry->confidence > 1.0f ||
        geometry->left_horizon_x >= geometry->right_horizon_x ||
        geometry->left_bottom_x >= geometry->right_bottom_x) {
        return 0;
    }

    road_geometry = *geometry;
    return 1;
}

void optical_flow_reset(void)
{
    previous_ready = false;
    metrics_initialized = false;
    rpm_initialized = false;
    speed_initialized = false;
    smoothed_metrics = {};
    smoothed_rpm = static_cast<float>(MIN_RPM);
    smoothed_speed_kph = 0.0f;
    road_geometry = DEFAULT_ROAD_GEOMETRY;
    std::fill(speed_target_history,
              speed_target_history + SPEED_FILTER_WINDOW, 0.0f);
    speed_target_history_count = 0;
    speed_target_history_index = 0;
    approach_detect_frames = 0;
    approach_clear_frames = 0;
    crash_detect_frames = 0;
    crash_clear_frames = 0;
}
