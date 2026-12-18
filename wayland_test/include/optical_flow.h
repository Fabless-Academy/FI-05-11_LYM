#ifndef APACHE6_OPTICAL_FLOW_H
#define APACHE6_OPTICAL_FLOW_H

struct OpticalFlowRoiMetric {
    float mean;
    float median;
    float p90;
    float mean_x;
    float mean_y;
};

struct OpticalFlowRoadGeometry {
    float horizon_y;
    float vanishing_x;
    float vanishing_y;
    float left_horizon_x;
    float right_horizon_x;
    float left_bottom_x;
    float right_bottom_x;
    float confidence;
    int valid;
};

struct OpticalFlowMetrics {
    OpticalFlowRoiMetric roi[5];
    float motion_index;
    float center_upper_median;
    float center_middle_median;
    float center_lower_median;
    int virtual_rpm;
    int virtual_speed_kph;
    int approach_detected;
    int crash_imminent;
    int ready;
};

int optical_flow_process(unsigned char *rgb_frame, int frame_width,
                         int frame_height, OpticalFlowMetrics *metrics);
int optical_flow_set_road_geometry(
    const OpticalFlowRoadGeometry *geometry);
void optical_flow_reset(void);

#endif
