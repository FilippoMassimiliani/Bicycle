#ifndef BICYCLE_IO_STRUCT_H
#define BICYCLE_IO_STRUCT_H

#include "chrono/core/ChVector3.h"
#include <cstdint>

struct ChronoInputStruct {
    int cmd = 0;
    float channel[50] = {};
};

struct ChronoStaticDataStruct {
    float frontWheelPos[3] = {};
    float rearWheelPos[3] = {};
};

struct ChronoOutputStruct {
    double time = 0.0;
    chrono::ChVector3d position;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    double steerPos = 0.0;
    double steering = 0.0;
    double rearTorque = 0.0;
    double frontOmega = 0.0;
    double rearOmega = 0.0;
    double frontFz = 0.0;
    double rearFz = 0.0;
    int32_t status = 0;
    float trackPos = 0.0f;
    double inputY = 0.0;
    double filteredY = 0.0;
    double actualY = 0.0;
};
#endif
