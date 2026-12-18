#include "road_geometry.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace {

const int ANALYSIS_WIDTH = 640;
const int ANALYSIS_HEIGHT = 360;
const int SAMPLE_STEP = 2;
const int MIN_LANE_Y = 135;
const int MAX_LANE_Y = 345;
const int SLOPE_COUNT = 33;
const float MIN_SLOPE = 0.14f;
const float SLOPE_STEP = 0.04f;
const float INLIER_DISTANCE = 3.5f;
const float NEUTRAL_CHANNEL_SPREAD = 22.0f;
const float MIN_NEUTRAL_BRIGHTNESS = 30.0f;
const float MAX_NEUTRAL_BRIGHTNESS = 215.0f;
const float MIN_NEUTRAL_RATIO = 0.55f;

struct LanePixel {
    int x;
    int y;
};

struct LaneLine {
    float slope;
    float intercept;
    float bottom_x;
    int inlier_count;
    int row_coverage;
};

static bool is_lane_color(const unsigned char *pixel)
{
    const int red = pixel[0];
    const int green = pixel[1];
    const int blue = pixel[2];
    const int brightest = std::max(red, std::max(green, blue));
    const int darkest = std::min(red, std::min(green, blue));
    const bool white = darkest >= 165 && brightest - darkest <= 55;
    const bool yellow =
        red >= 130 && green >= 110 && blue <= 125 &&
        red - blue >= 40 && green - blue >= 25;
    return white || yellow;
}

static bool fit_lane_line(const std::vector<LanePixel> &pixels,
                          bool left_side, LaneLine *line)
{
    const int bottom_y = ANALYSIS_HEIGHT - 1;
    std::vector<int> votes(SLOPE_COUNT * ANALYSIS_WIDTH, 0);

    for (const LanePixel &pixel : pixels) {
        const int distance_to_bottom = bottom_y - pixel.y;
        for (int slope_index = 0; slope_index < SLOPE_COUNT; ++slope_index) {
            const float slope = MIN_SLOPE + slope_index * SLOPE_STEP;
            const float bottom_x = left_side
                ? pixel.x - slope * distance_to_bottom
                : pixel.x + slope * distance_to_bottom;
            const int bin = static_cast<int>(std::lround(bottom_x));
            const bool plausible = left_side
                ? bin >= ANALYSIS_WIDTH * 0.10f &&
                      bin <= ANALYSIS_WIDTH * 0.49f
                : bin >= ANALYSIS_WIDTH * 0.51f &&
                      bin <= ANALYSIS_WIDTH * 0.90f;
            if (plausible) {
                ++votes[slope_index * ANALYSIS_WIDTH + bin];
            }
        }
    }

    int best_slope_index = -1;
    int best_bottom_x = -1;
    int best_votes = 0;
    for (int slope_index = 0; slope_index < SLOPE_COUNT; ++slope_index) {
        const int offset = slope_index * ANALYSIS_WIDTH;
        for (int x = 0; x < ANALYSIS_WIDTH; ++x) {
            if (votes[offset + x] > best_votes) {
                best_votes = votes[offset + x];
                best_slope_index = slope_index;
                best_bottom_x = x;
            }
        }
    }
    if (best_slope_index < 0 || best_votes < 10) {
        return false;
    }

    const float hough_slope = MIN_SLOPE + best_slope_index * SLOPE_STEP;
    const float signed_hough_slope = left_side ? -hough_slope : hough_slope;
    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_xx = 0.0;
    double sum_xy = 0.0;
    bool occupied_rows[ANALYSIS_HEIGHT] = {};
    int inlier_count = 0;
    int row_coverage = 0;

    for (const LanePixel &pixel : pixels) {
        const float expected_x = best_bottom_x +
            signed_hough_slope * (pixel.y - bottom_y);
        if (std::fabs(pixel.x - expected_x) > INLIER_DISTANCE) {
            continue;
        }

        ++inlier_count;
        const int row = pixel.y / 10;
        if (!occupied_rows[row]) {
            occupied_rows[row] = true;
            ++row_coverage;
        }
        sum_x += pixel.x;
        sum_y += pixel.y;
        sum_xx += static_cast<double>(pixel.y) * pixel.y;
        sum_xy += static_cast<double>(pixel.y) * pixel.x;
    }

    const double count = inlier_count;
    const double denominator = count * sum_xx - sum_y * sum_y;
    if (inlier_count < 18 || row_coverage < 7 ||
        std::fabs(denominator) < 1.0e-6) {
        return false;
    }

    line->slope = static_cast<float>(
        (count * sum_xy - sum_y * sum_x) / denominator);
    line->intercept = static_cast<float>((sum_x - line->slope * sum_y) / count);
    line->bottom_x =
        line->slope * bottom_y + line->intercept;
    line->inlier_count = inlier_count;
    line->row_coverage = row_coverage;
    if (left_side ? line->slope >= -0.08f : line->slope <= 0.08f) {
        return false;
    }
    return true;
}

static float neutral_pixel_ratio(const unsigned char *rgb_frame,
                                 int frame_width, int frame_height,
                                 const LaneLine &left_line,
                                 const LaneLine &right_line, int y)
{
    const float left_x = left_line.slope * y + left_line.intercept;
    const float right_x = right_line.slope * y + right_line.intercept;
    const float lane_width = right_x - left_x;
    if (lane_width < 24.0f) {
        return -1.0f;
    }

    const int margin = std::max(4, static_cast<int>(lane_width * 0.10f));
    const int start_x = std::max(0, static_cast<int>(std::ceil(left_x)) + margin);
    const int end_x = std::min(ANALYSIS_WIDTH - 1,
                               static_cast<int>(std::floor(right_x)) - margin);
    int total = 0;
    int neutral = 0;
    for (int x = start_x; x <= end_x; x += 4) {
        const int source_x = x * frame_width / ANALYSIS_WIDTH;
        const int source_y = y * frame_height / ANALYSIS_HEIGHT;
        const unsigned char *pixel =
            rgb_frame + (source_y * frame_width + source_x) * 3;
        const int brightest = std::max(
            pixel[0], std::max(pixel[1], pixel[2]));
        const int darkest = std::min(
            pixel[0], std::min(pixel[1], pixel[2]));
        ++total;
        if (brightest - darkest <= NEUTRAL_CHANNEL_SPREAD &&
            brightest >= MIN_NEUTRAL_BRIGHTNESS &&
            brightest <= MAX_NEUTRAL_BRIGHTNESS) {
            ++neutral;
        }
    }
    return total > 0 ? static_cast<float>(neutral) / total : -1.0f;
}

static bool find_neutral_region_end(const unsigned char *rgb_frame,
                                    int frame_width, int frame_height,
                                    const LaneLine &left_line,
                                    const LaneLine &right_line,
                                    float vanishing_y, float *horizon_y,
                                    float *neutral_confidence)
{
    const int bottom_scan_y = ANALYSIS_HEIGHT - 16;
    const int top_scan_y = std::max(
        MIN_LANE_Y, static_cast<int>(std::ceil(vanishing_y + 8.0f)));
    int last_neutral_y = -1;
    int first_low_y = -1;
    int low_row_count = 0;
    int neutral_rows = 0;
    float bottom_ratio = -1.0f;

    for (int y = bottom_scan_y; y >= top_scan_y; y -= 4) {
        const float ratio = neutral_pixel_ratio(
            rgb_frame, frame_width, frame_height, left_line, right_line, y);
        if (y == bottom_scan_y) {
            bottom_ratio = ratio;
        }
        if (ratio >= MIN_NEUTRAL_RATIO) {
            last_neutral_y = y;
            low_row_count = 0;
            ++neutral_rows;
            continue;
        }
        if (ratio < 0.0f) {
            continue;
        }
        if (low_row_count == 0) {
            first_low_y = y;
        }
        if (++low_row_count >= 3) {
            break;
        }
    }

    if (bottom_ratio < MIN_NEUTRAL_RATIO || last_neutral_y < 0 ||
        first_low_y < 0 || neutral_rows < 5) {
        return false;
    }

    const float boundary =
        0.5f * (last_neutral_y + first_low_y);
    if (boundary <= vanishing_y + 4.0f ||
        boundary >= ANALYSIS_HEIGHT - 20.0f) {
        return false;
    }
    *horizon_y = boundary;
    *neutral_confidence = std::min(
        1.0f, (bottom_ratio - MIN_NEUTRAL_RATIO + 0.25f) / 0.45f);
    return true;
}

} // namespace

int road_geometry_estimate(const unsigned char *rgb_frame,
                           int frame_width, int frame_height,
                           OpticalFlowRoadGeometry *geometry)
{
    if (!rgb_frame || !geometry || frame_width <= 0 || frame_height <= 0) {
        return 0;
    }
    geometry->valid = 0;
    geometry->confidence = 0.0f;

    std::vector<LanePixel> left_pixels;
    std::vector<LanePixel> right_pixels;
    left_pixels.reserve(4096);
    right_pixels.reserve(4096);

    for (int y = MIN_LANE_Y; y <= MAX_LANE_Y; y += SAMPLE_STEP) {
        const int source_y = y * frame_height / ANALYSIS_HEIGHT;
        for (int x = 0; x < ANALYSIS_WIDTH; x += SAMPLE_STEP) {
            const int source_x = x * frame_width / ANALYSIS_WIDTH;
            const unsigned char *pixel =
                rgb_frame + (source_y * frame_width + source_x) * 3;
            if (!is_lane_color(pixel)) {
                continue;
            }
            if (x < ANALYSIS_WIDTH / 2) {
                left_pixels.push_back({x, y});
            } else {
                right_pixels.push_back({x, y});
            }
        }
    }

    LaneLine left_line = {};
    LaneLine right_line = {};
    if (!fit_lane_line(left_pixels, true, &left_line) ||
        !fit_lane_line(right_pixels, false, &right_line)) {
        return 0;
    }

    const float slope_difference = left_line.slope - right_line.slope;
    if (std::fabs(slope_difference) < 0.1f) {
        return 0;
    }
    const float vanishing_y =
        (right_line.intercept - left_line.intercept) / slope_difference;
    const float vanishing_x =
        left_line.slope * vanishing_y + left_line.intercept;
    if (vanishing_y < ANALYSIS_HEIGHT * 0.12f ||
        vanishing_y > ANALYSIS_HEIGHT * 0.76f ||
        vanishing_x < ANALYSIS_WIDTH * 0.20f ||
        vanishing_x > ANALYSIS_WIDTH * 0.80f ||
        left_line.bottom_x < ANALYSIS_WIDTH * 0.08f ||
        right_line.bottom_x > ANALYSIS_WIDTH * 0.92f ||
        right_line.bottom_x - left_line.bottom_x < ANALYSIS_WIDTH * 0.20f) {
        return 0;
    }

    float horizon_y = 0.0f;
    float neutral_confidence = 0.0f;
    if (!find_neutral_region_end(rgb_frame, frame_width, frame_height,
                                 left_line, right_line, vanishing_y,
                                 &horizon_y, &neutral_confidence)) {
        return 0;
    }

    geometry->horizon_y = horizon_y;
    geometry->vanishing_x = vanishing_x;
    geometry->vanishing_y = vanishing_y;
    geometry->left_horizon_x =
        left_line.slope * horizon_y + left_line.intercept;
    geometry->right_horizon_x =
        right_line.slope * horizon_y + right_line.intercept;
    geometry->left_bottom_x = left_line.bottom_x;
    geometry->right_bottom_x = right_line.bottom_x;
    const float left_confidence = std::min(
        1.0f, left_line.inlier_count / 50.0f) *
        std::min(1.0f, left_line.row_coverage / 12.0f);
    const float right_confidence = std::min(
        1.0f, right_line.inlier_count / 50.0f) *
        std::min(1.0f, right_line.row_coverage / 12.0f);
    geometry->confidence = std::min(left_confidence, right_confidence) *
                           neutral_confidence;
    geometry->valid = 1;
    return 1;
}
