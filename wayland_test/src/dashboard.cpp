#include <GLES2/gl2.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include "dashboard.h"
#include "nc_opengl_init.h"
#include "nc_opengl_shader.h"

namespace {

struct Color {
    float r, g, b, a;
};

static constexpr float TEXT_SCALE = 0.75f;
static constexpr int CAMERA_X = 40;
static constexpr int CAMERA_Y = 350;
static constexpr int CAMERA_WIDTH = 886;
static constexpr int CAMERA_HEIGHT = 500;
static constexpr int WEATHER_CODE = 2;

static const Color C_BG       = {0.025f, 0.043f, 0.067f, 1.0f};
static const Color C_PANEL    = {0.065f, 0.090f, 0.125f, 1.0f};
static const Color C_PANEL2   = {0.085f, 0.115f, 0.155f, 1.0f};
static const Color C_BORDER   = {0.17f, 0.23f, 0.30f, 1.0f};
static const Color C_WHITE    = {0.93f, 0.96f, 0.99f, 1.0f};
static const Color C_MUTED    = {0.60f, 0.69f, 0.78f, 1.0f};
static const Color C_GREEN    = {0.15f, 0.88f, 0.58f, 1.0f};
static const Color C_BLUE     = {0.12f, 0.62f, 0.95f, 1.0f};
static const Color C_AMBER    = {0.96f, 0.69f, 0.25f, 1.0f};
static const Color C_RED      = {0.95f, 0.25f, 0.30f, 1.0f};

static GLuint camera_program = 0;
static GLuint camera_texture = 0;
static GLint camera_position_handle = -1;
static GLint camera_texcoord_handle = -1;
static GLint camera_texture_handle = -1;
static int camera_frame_width = 0;
static int camera_frame_height = 0;

static void fill_rect(int x, int y, int w, int h, const Color &c)
{
    if (w <= 0 || h <= 0) return;

    glEnable(GL_SCISSOR_TEST);
    glScissor(x, y, w, h);
    glClearColor(c.r, c.g, c.b, c.a);
    glClear(GL_COLOR_BUFFER_BIT);
    glDisable(GL_SCISSOR_TEST);
}

static void draw_camera_frame(int screen_width, int screen_height)
{
    const GLfloat x0 = 2.0f * CAMERA_X / screen_width - 1.0f;
    const GLfloat x1 = 2.0f * (CAMERA_X + CAMERA_WIDTH) / screen_width - 1.0f;
    const GLfloat y0 = 2.0f * CAMERA_Y / screen_height - 1.0f;
    const GLfloat y1 = 2.0f * (CAMERA_Y + CAMERA_HEIGHT) / screen_height - 1.0f;
    const GLfloat positions[] = {
        x0, y1, x0, y0, x1, y1, x1, y0
    };
    const GLfloat texcoords[] = {
        0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 1.0f, 1.0f
    };

    glUseProgram(camera_program);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, camera_texture);
    glUniform1i(camera_texture_handle, 0);

    glEnableVertexAttribArray(camera_position_handle);
    glEnableVertexAttribArray(camera_texcoord_handle);
    glVertexAttribPointer(camera_position_handle, 2, GL_FLOAT, GL_FALSE, 0, positions);
    glVertexAttribPointer(camera_texcoord_handle, 2, GL_FLOAT, GL_FALSE, 0, texcoords);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glDisableVertexAttribArray(camera_position_handle);
    glDisableVertexAttribArray(camera_texcoord_handle);

    glBindTexture(GL_TEXTURE_2D, 0);
    glUseProgram(0);
}

static void draw_text(Font *font, struct gl_font_program program,
                      const char *text, float x, float y, float scale,
                      const Color &color, int sw, int sh)
{
    float rgb[3] = {color.r, color.g, color.b};
    nc_opengl_draw_text(font, text, x, y, scale * TEXT_SCALE, rgb, sw, sh, program);
}

static void panel(int x, int y, int w, int h)
{
    fill_rect(x, y, w, h, C_BORDER);
    fill_rect(x + 2, y + 2, w - 4, h - 4, C_PANEL);
}

static void draw_circle(int center_x, int center_y, int radius,
                        const Color &color)
{
    for (int dy = -radius; dy <= radius; ++dy) {
        const int half_width = static_cast<int>(
            std::sqrt(radius * radius - dy * dy));
        fill_rect(center_x - half_width, center_y + dy,
                  half_width * 2 + 1, 1, color);
    }
}

static void draw_sun(int x, int y, const Color &color)
{
    draw_circle(x, y, 20, color);
    fill_rect(x - 2, y + 27, 4, 9, color);
    fill_rect(x - 2, y - 36, 4, 9, color);
    fill_rect(x - 35, y - 2, 9, 4, color);
    fill_rect(x + 26, y - 2, 9, 4, color);
    fill_rect(x - 25, y + 21, 7, 7, color);
    fill_rect(x + 18, y + 21, 7, 7, color);
    fill_rect(x - 25, y - 28, 7, 7, color);
    fill_rect(x + 18, y - 28, 7, 7, color);
}

static void draw_cloud(int x, int y, const Color &color)
{
    draw_circle(x + 25, y + 31, 16, color);
    draw_circle(x + 53, y + 40, 22, color);
    draw_circle(x + 81, y + 31, 17, color);
    fill_rect(x + 18, y + 14, 88, 21, color);
}

static void draw_weather_icon(int weather_code, int x, int y)
{
    const Color cloud_gray = {0.58f, 0.65f, 0.72f, 1.0f};
    const Color sun_yellow = {1.0f, 0.76f, 0.25f, 1.0f};
    const Color rain_blue = {0.25f, 0.73f, 0.96f, 1.0f};

    if (weather_code == 0) {
        draw_sun(x + 58, y + 46, sun_yellow);
    } else if (weather_code == 1 || weather_code == 2) {
        draw_sun(x + 88, y + 56, sun_yellow);
        draw_cloud(x, y, cloud_gray);
    } else if (weather_code == 3) {
        draw_cloud(x, y, cloud_gray);
    } else if (weather_code >= 50 && weather_code <= 59) {
        draw_cloud(x, y, cloud_gray);
        fill_rect(x + 35, y + 1, 4, 12, rain_blue);
        fill_rect(x + 61, y + 1, 4, 12, rain_blue);
        fill_rect(x + 87, y + 1, 4, 12, rain_blue);
    } else if (weather_code >= 70 && weather_code <= 79) {
        draw_cloud(x, y, cloud_gray);
        draw_circle(x + 37, y + 5, 4, C_WHITE);
        draw_circle(x + 63, y + 5, 4, C_WHITE);
        draw_circle(x + 89, y + 5, 4, C_WHITE);
    }
}

static void label(Font *font, struct gl_font_program p, const char *s,
                  int x, int y, int sw, int sh)
{
    draw_text(font, p, s, (float)x, (float)y, 0.85f, C_MUTED, sw, sh);
}

} // namespace

int dashboard_init_camera_video(int frame_width, int frame_height)
{
    if (frame_width <= 0 || frame_height <= 0) {
        fprintf(stderr, "ERROR: Invalid camera video frame size\n");
        return 0;
    }

    camera_program = nc_createProgram(vertexShaderSourceVideo,
                                      fragmentShaderSourceVideo);
    if (camera_program == 0) {
        fprintf(stderr, "ERROR: Failed to initialize camera video shader\n");
        return 0;
    }

    camera_position_handle = glGetAttribLocation(camera_program, "aPosition");
    camera_texcoord_handle = glGetAttribLocation(camera_program, "aTexCoord");
    camera_texture_handle = glGetUniformLocation(camera_program, "texture1");
    if (camera_position_handle < 0 || camera_texcoord_handle < 0 ||
        camera_texture_handle < 0) {
        fprintf(stderr, "ERROR: Failed to find camera video shader inputs\n");
        glDeleteProgram(camera_program);
        camera_program = 0;
        return 0;
    }

    camera_frame_width = frame_width;
    camera_frame_height = frame_height;
    glGenTextures(1, &camera_texture);
    if (camera_texture == 0) {
        fprintf(stderr, "ERROR: Failed to create camera video texture\n");
        glDeleteProgram(camera_program);
        camera_program = 0;
        return 0;
    }

    glBindTexture(GL_TEXTURE_2D, camera_texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, frame_width, frame_height, 0,
                 GL_RGB, GL_UNSIGNED_BYTE, NULL);
    glBindTexture(GL_TEXTURE_2D, 0);
    return 1;
}

int dashboard_update_camera_frame(const unsigned char *rgb_frame,
                                  int frame_width, int frame_height)
{
    if (!rgb_frame || frame_width != camera_frame_width ||
        frame_height != camera_frame_height || camera_texture == 0) {
        fprintf(stderr, "ERROR: Invalid camera video frame\n");
        return 0;
    }

    glBindTexture(GL_TEXTURE_2D, camera_texture);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, frame_width, frame_height,
                    GL_RGB, GL_UNSIGNED_BYTE, rgb_frame);
    glBindTexture(GL_TEXTURE_2D, 0);
    return 1;
}

void dashboard_destroy_camera_video(void)
{
    if (camera_texture != 0) {
        glDeleteTextures(1, &camera_texture);
        camera_texture = 0;
    }
    if (camera_program != 0) {
        glDeleteProgram(camera_program);
        camera_program = 0;
    }
}

void dashboard_render(Font *font, struct gl_font_program font_program,
                      int screen_width, int screen_height,
                      int camera_video_ready,
                      unsigned int video_position_seconds,
                      unsigned int video_duration_seconds,
                      const OpticalFlowMetrics *flow_metrics)
{
    const int sw = screen_width;
    const int sh = screen_height;

    glViewport(0, 0, sw, sh);
    glDisable(GL_DEPTH_TEST);
    glClearColor(C_BG.r, C_BG.g, C_BG.b, C_BG.a);
    glClear(GL_COLOR_BUFFER_BIT);

    // Layout uses a 1920x1080 reference canvas and scales to the actual window.
    const float sx = (float)sw / 1920.0f;
    const float sy = (float)sh / 1080.0f;

    // The current font renderer accepts pixel coordinates. Keep a 1920x1080
    // coordinate system for this first board prototype.
    (void)sx;
    (void)sy;

    // Header
    fill_rect(0, 1000, 1920, 80, C_PANEL);
    fill_rect(0, 998, 1920, 2, C_BORDER);
    draw_text(font, font_program, "APACHE6", 38, 1023, 1.55f, C_WHITE, sw, sh);
    draw_text(font, font_program, "| INTEGRATED DASHBOARD",
              210, 1028, 1.15f, C_MUTED, sw, sh);
    draw_text(font, font_program, "NATIVE WAYLAND UI",
              1510, 1030, 0.85f, C_BLUE, sw, sh);

    // Main camera / optical-flow area
    panel(18, 300, 930, 680);
    fill_rect(22, 304, 922, 672, {0.045f, 0.105f, 0.145f, 1.0f});
    draw_text(font, font_program, "FRONT CAMERA", 48, 930, 1.05f, C_WHITE, sw, sh);
    char video_time[48];
    unsigned int position_hours = video_position_seconds / 3600;
    unsigned int position_minutes = (video_position_seconds / 60) % 60;
    unsigned int position_remainder = video_position_seconds % 60;
    if (video_duration_seconds > 0) {
        unsigned int duration_hours = video_duration_seconds / 3600;
        unsigned int duration_minutes = (video_duration_seconds / 60) % 60;
        unsigned int duration_remainder = video_duration_seconds % 60;
        std::snprintf(video_time, sizeof(video_time),
                      "%02u:%02u:%02u / %02u:%02u:%02u",
                      position_hours, position_minutes, position_remainder,
                      duration_hours, duration_minutes, duration_remainder);
    } else {
        std::snprintf(video_time, sizeof(video_time),
                      "%02u:%02u:%02u / --:--:--",
                      position_hours, position_minutes, position_remainder);
    }
    draw_text(font, font_program, video_time, 650, 930, 0.82f,
              C_WHITE, sw, sh);
    draw_text(font, font_program,
              camera_video_ready ? "VIDEO PLAYBACK" : "VIDEO NOT AVAILABLE",
              48, 890, 0.82f, camera_video_ready ? C_GREEN : C_RED, sw, sh);

    fill_rect(CAMERA_X, CAMERA_Y, CAMERA_WIDTH, CAMERA_HEIGHT,
              {0.045f, 0.105f, 0.145f, 1.0f});
    if (camera_video_ready) {
        draw_camera_frame(sw, sh);
    } else {
        fill_rect(40, 700, 886, 150, {0.12f, 0.25f, 0.34f, 1.0f});
        fill_rect(70, 640, 826, 2, {0.40f, 0.57f, 0.64f, 1.0f});
        fill_rect(170, 352, 4, 290, C_GREEN);
        fill_rect(746, 352, 4, 290, C_GREEN);
        fill_rect(458, 352, 3, 270, {0.72f, 0.80f, 0.85f, 1.0f});
        fill_rect(458, 650, 3, 35, {0.72f, 0.80f, 0.85f, 1.0f});
        fill_rect(458, 700, 3, 35, {0.72f, 0.80f, 0.85f, 1.0f});
        draw_text(font, font_program, "VIDEO INPUT UNAVAILABLE",
                  250, 560, 1.05f, C_RED, sw, sh);
        draw_text(font, font_program, "CHECK /mnt/user_data/videos/Crash_Drive.mp4",
                  180, 520, 0.72f, C_MUTED, sw, sh);
    }

    // Camera status strip
    fill_rect(40, 310, 886, 32, C_PANEL2);
    char roi_text[128];
    std::snprintf(roi_text, sizeof(roi_text),
                  "ROI MED FL %.2f L %.2f C %.2f R %.2f FR %.2f",
                  flow_metrics ? flow_metrics->roi[0].median : 0.0f,
                  flow_metrics ? flow_metrics->roi[1].median : 0.0f,
                  flow_metrics ? flow_metrics->roi[2].median : 0.0f,
                  flow_metrics ? flow_metrics->roi[3].median : 0.0f,
                  flow_metrics ? flow_metrics->roi[4].median : 0.0f);
    draw_text(font, font_program, roi_text, 58, 319, 0.65f,
              camera_video_ready ? C_GREEN : C_MUTED, sw, sh);

    // Instrument cluster
    panel(965, 300, 355, 680);
    draw_text(font, font_program, "VEHICLE DATA", 995, 930, 1.0f, C_WHITE, sw, sh);

    draw_text(font, font_program, "VIRTUAL SPEED", 1000, 850, 0.82f, C_MUTED, sw, sh);
    char speed_text[16];
    std::snprintf(speed_text, sizeof(speed_text), "%d",
                  flow_metrics ? flow_metrics->virtual_speed_kph : 0);
    draw_text(font, font_program, speed_text, 1000, 735, 3.0f, C_WHITE, sw, sh);
    draw_text(font, font_program, "km/h", 1110, 745, 1.0f, C_MUTED, sw, sh);
    fill_rect(1000, 700, 285, 9, C_BORDER);
    int speed_bar_width = 0;
    if (flow_metrics) {
        speed_bar_width = static_cast<int>(
            285.0f * flow_metrics->virtual_speed_kph / 120.0f);
    }
    fill_rect(1000, 700, speed_bar_width, 9, C_BLUE);
    draw_text(font, font_program, "0", 1000, 675, 0.55f, C_MUTED, sw, sh);
    draw_text(font, font_program, "120", 1240, 675, 0.55f, C_MUTED, sw, sh);

    fill_rect(990, 660, 305, 2, C_BORDER);
    draw_text(font, font_program, "VIRTUAL RPM", 1000, 615, 0.82f, C_MUTED, sw, sh);
    char rpm_text[16];
    std::snprintf(rpm_text, sizeof(rpm_text), "%d",
                  flow_metrics ? flow_metrics->virtual_rpm : 0);
    draw_text(font, font_program, rpm_text, 1000, 520, 2.1f, C_WHITE, sw, sh);
    draw_text(font, font_program, "rpm", 1180, 530, 0.9f, C_MUTED, sw, sh);
    fill_rect(1000, 485, 285, 9, C_BORDER);
    int rpm_bar_width = 0;
    if (flow_metrics) {
        float rpm_fraction =
            flow_metrics->virtual_rpm / 6000.0f;
        rpm_fraction = std::max(0.0f, std::min(1.0f, rpm_fraction));
        rpm_bar_width = static_cast<int>(285.0f * rpm_fraction);
    }
    fill_rect(1000, 485, rpm_bar_width, 9, C_GREEN);
    char motion_text[32];
    std::snprintf(motion_text, sizeof(motion_text), "MOTION %.3f",
                  flow_metrics ? flow_metrics->motion_index : 0.0f);
    draw_text(font, font_program, motion_text, 1000, 455, 0.68f, C_MUTED, sw, sh);

    fill_rect(990, 425, 305, 2, C_BORDER);
    draw_text(font, font_program, "GEAR", 1000, 390, 0.82f, C_MUTED, sw, sh);
    const bool neutral = !flow_metrics || flow_metrics->virtual_speed_kph == 0;
    draw_text(font, font_program, neutral ? "N" : "D",
              1110, 325, 2.5f, C_WHITE, sw, sh);

    // Weather panel
    panel(1338, 650, 564, 330);
    draw_text(font, font_program, "WEATHER", 1370, 915, 1.0f, C_WHITE, sw, sh);
    draw_weather_icon(WEATHER_CODE, 1385, 760);
    draw_text(font, font_program, "6.7 C", 1370, 720, 2.1f, C_WHITE, sw, sh);
    draw_text(font, font_program, "PARTLY CLOUDY", 1370, 680, 0.82f, C_MUTED, sw, sh);
    draw_text(font, font_program, "HUMIDITY  70%", 1640, 850, 0.8f, C_MUTED, sw, sh);
    draw_text(font, font_program, "RAIN       0%", 1640, 800, 0.8f, C_MUTED, sw, sh);
    draw_text(font, font_program, "WIND    9.5 km/h", 1640, 750, 0.8f, C_MUTED, sw, sh);

    // Navigation panel
    panel(1338, 300, 564, 330);
    draw_text(font, font_program, "NAVIGATION  /  CURRENT LOCATION",
              1370, 565, 0.9f, C_WHITE, sw, sh);
    fill_rect(1360, 330, 520, 195, {0.09f, 0.15f, 0.19f, 1.0f});
    fill_rect(1400, 420, 440, 5, {0.24f, 0.34f, 0.39f, 1.0f});
    fill_rect(1570, 350, 5, 150, {0.24f, 0.34f, 0.39f, 1.0f});
    fill_rect(1480, 330, 5, 195, {0.24f, 0.34f, 0.39f, 1.0f});
    fill_rect(1360, 475, 520, 4, {0.24f, 0.34f, 0.39f, 1.0f});
    fill_rect(1535, 330, 4, 195, C_BLUE);
    draw_text(font, font_program, "MAP TILE / GPS TO BE CONNECTED",
              1420, 390, 0.72f, C_MUTED, sw, sh);

    // Bottom safety and vehicle status panels
    panel(18, 55, 930, 220);
    draw_text(font, font_program, "FORWARD SAFETY", 55, 220, 1.0f, C_RED, sw, sh);
    const bool approaching_vehicle =
        flow_metrics && flow_metrics->ready &&
        flow_metrics->approach_detected;
    const bool crash_imminent =
        flow_metrics && flow_metrics->ready &&
        flow_metrics->crash_imminent;
    draw_text(font, font_program,
              crash_imminent ? "CRASH IMMINENT WARNING"
                  : (approaching_vehicle ? "APPROACHING VEHICLE DETECTED"
                                         : "SAFE TO PROCEED"),
              55, 155, 1.05f,
              crash_imminent ? C_RED
                  : (approaching_vehicle ? C_AMBER : C_GREEN),
              sw, sh);
    draw_text(font, font_program, "CENTER + LEFT/RIGHT ROI FLOW PATTERN",
              55, 105, 0.75f, C_MUTED, sw, sh);

    panel(965, 55, 937, 220);
    draw_text(font, font_program, "VEHICLE STATUS", 1000, 220, 1.0f, C_WHITE, sw, sh);
    draw_text(font, font_program, "DOOR LOCK", 1010, 150, 0.82f, C_MUTED, sw, sh);
    draw_text(font, font_program, "ON", 1170, 150, 1.0f, C_GREEN, sw, sh);
    draw_text(font, font_program, "DOOR", 1320, 150, 0.82f, C_MUTED, sw, sh);
    draw_text(font, font_program, "CLOSED", 1430, 150, 1.0f, C_GREEN, sw, sh);
    draw_text(font, font_program, "MODE", 1630, 150, 0.82f, C_MUTED, sw, sh);
    draw_text(font, font_program, neutral ? "Neutral" : "Driving",
              1730, 150, 0.95f, neutral ? C_AMBER : C_GREEN, sw, sh);

    // Footer
    draw_text(font, font_program, "APACHE6 NATIVE DASHBOARD  |  WAYLAND + EGL + OPENGL ES 2.0",
              28, 18, 0.58f, C_MUTED, sw, sh);
}
