#ifndef APACHE6_ROAD_GEOMETRY_H
#define APACHE6_ROAD_GEOMETRY_H

#include "optical_flow.h"

int road_geometry_estimate(const unsigned char *rgb_frame,
                           int frame_width, int frame_height,
                           OpticalFlowRoadGeometry *geometry);

#endif
