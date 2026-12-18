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
    double speed = 0.0;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    double inputSteer = 0.0;
    double outputSteer = 0.0;
    double SteerTorque = 0.0;
    double rearTorque = 0.0;
    double frontOmega = 0.0;
    double rearOmega = 0.0;
    int32_t status = 0;
    float trackPos = 0.0f;
    chrono::ChVector3d riderComInFrame = chrono::ChVector3d(0.0, 0.0, 0.0);
	double frontSlipAngle = 0.0;
	double frontCamber = 0.0;
	double frontLongitudinalSlip = 0.0;
	double frontFx = 0.0;
	double frontFy = 0.0;
	double frontFz = 0.0;
	double rearSlipAngle = 0.0;
	double rearCamber = 0.0;
	double rearLongitudinalSlip = 0.0;
	double rearFx = 0.0;
	double rearFy = 0.0;
	double rearFz = 0.0;
    double riderIxxComFrame = 0.0;
    double riderIyyComFrame = 0.0;
    double riderIzzComFrame = 0.0;
    double riderIxyComFrame = 0.0;
    double riderIxzComFrame = 0.0;
    double riderIyzComFrame = 0.0;
    double correctorTorque = 0.0;
};
#endif
