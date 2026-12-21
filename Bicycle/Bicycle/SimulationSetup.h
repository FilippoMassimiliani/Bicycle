#pragma once
#ifndef SIMULATIONSETUP_H
#define SIMULATIONSETUP_H

#include "Bicycle.h"
#include "BicycleController.h"
#include "Common/RealTimeTimer.h"
#include "chrono/physics/ChSystemSMC.h"


enum class SimStatus {
    OFF = 0,
    PAUSE = 1,
    RUNNING = 2,
    RESET = -1,
    SAFETY_STOP = -2
};
extern SimStatus simStatus;
extern bool resetExecuted;
extern bool resetRequired;
extern bool m_debug;
extern int rollReferenceMode;
extern double targetRoll;

// Oggetto bicicletta completo.
extern std::shared_ptr<Bicycle::Bicycle> m_bicycle;
extern std::shared_ptr<Bicycle::BicycleController> m_bicycleController;

extern chrono::ChVector3d initPosition;
extern chrono::ChQuaterniond initRot;

// ChSystem
extern std::shared_ptr<chrono::ChSystemSMC> m_system;
extern double step_size;  // DEFAULT 1e-3
extern RealtimeTimer realtime_timer;

extern Bicycle::RiderModel riderModel;
extern int rearWheelMode;
extern int steeringMode;
extern const double targetSpeed;

void CreateSystem();
void CreateBicycle();
void CreateController();
void ResetSimulation();
void LoadBicycleMotion();
void UpdateBicycleMotion(double time);
void ApplyInitialSpeed();
#endif
