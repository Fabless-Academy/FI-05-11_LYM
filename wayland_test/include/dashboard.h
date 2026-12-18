#ifndef APACHE6_DASHBOARD_H
#define APACHE6_DASHBOARD_H

#include "nc_opengl_ttf_font.h"
#include "optical_flow.h"

#ifdef __cplusplus
extern "C" {
#endif

void dashboard_render(Font *font, struct gl_font_program font_program,
                      int screen_width, int screen_height,
                      int camera_video_ready,
                      unsigned int video_position_seconds,
                      unsigned int video_duration_seconds,
                      const OpticalFlowMetrics *flow_metrics);
int dashboard_init_camera_video(int frame_width, int frame_height);
int dashboard_update_camera_frame(const unsigned char *rgb_frame,
                                  int frame_width, int frame_height);
void dashboard_destroy_camera_video(void);

#ifdef __cplusplus
}
#endif

#endif
