#pragma once
#ifndef RIDERTEST_SIMULATIONSETUP_H
#define RIDERTEST_SIMULATIONSETUP_H

#include "RiderTest.h"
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

// Oggetto bicicletta completo.
extern std::shared_ptr<Bicycle::RiderTest> m_riderTest;

extern chrono::ChVector3d initPosition;
extern chrono::ChQuaterniond initRot;

// ChSystem
extern std::shared_ptr<chrono::ChSystemSMC> m_system;
extern double step_size;  // DEFAULT 1e-3
extern RealtimeTimer realtime_timer;

void CreateSystem();
void CreateRiderTest();
void ResetSimulation();
void LoadRiderMotion();
void UpdateRiderMotion(double time);
#endif
