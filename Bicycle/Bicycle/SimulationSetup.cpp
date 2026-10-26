#include "SimulationSetup.h"

#include "chrono/timestepper/ChAssemblyAnalysis.h"
#include "Common/Terrain.h"
#include "Common/utils/Diag.h"
#include "chrono/collision/ChCollisionModel.h"
#include "chrono/solver/ChIterativeSolver.h"

using namespace chrono;

SimStatus simStatus = SimStatus::OFF;
bool resetExecuted = false;
bool resetRequired = false;
bool m_debug = true;

std::shared_ptr<Bicycle::Bicycle> m_bicycle;

ChVector3d initPosition = ChVector3d(0.0, 0.0, 0.477);
ChQuaterniond initRot = ChQuaterniond(QUNIT);

std::shared_ptr<ChSystemSMC> m_system = std::make_shared<ChSystemSMC>();
double step_size = 1e-3;
RealtimeTimer realtime_timer = RealtimeTimer();

void CreateSystem() {
	
	m_system->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
	// Set gravitational acceleration to 9.81 m/s^2 on z-axis (vertical)
	m_system->SetGravitationalAcceleration(ChVector3d(0.0, 0.0, -9.81));

	/* // se non utilizzo più ChBodyBodyBushingSpherical, posso usare questo solver più veloce
	m_system->SetSolverType(chrono::ChSolver::Type::BARZILAIBORWEIN);
	m_system->GetSolver()->AsIterative()->SetMaxIterations(150);
    */

    m_system->SetSolverType(chrono::ChSolver::Type::SPARSE_QR);

	ChCollisionModel::SetDefaultSuggestedEnvelope(0);
	ChCollisionModel::SetDefaultSuggestedMargin(0);
	log_printf(L"System Initialized.");

}

void CreateBicycle() {
    m_bicycle = std::make_shared<Bicycle::Bicycle>();
    m_bicycle->Initialize(m_system, initPosition, initRot, step_size);
}

void ResetSimulation() {
    m_bicycle->SetPos(initPosition, initRot);
    m_system->DoAssembly(AssemblyLevel::POSITION, 20);

    int c = 0;
    while (c < 3) {
        m_terrain->Synchronize(m_system->GetChTime());
        m_bicycle->Synchronize(m_system->GetChTime(), *m_terrain);
        m_bicycle->Advance(step_size);
        m_terrain->Advance(step_size);
        m_system->DoStepDynamics(step_size);
        c++;
    }

    m_system->ResetNumSteps();
    m_system->GetTimestepper()->SetTime(0);
    m_system->SetChTime(0);
    m_bicycle->GetFrame()->ResetRollControl();
    m_bicycle->ResetSpeedControl();
	m_bicycle->GetRider()->ResetReference();
    currentPosition = m_bicycle->GetPos();
    forwardAxis = m_bicycle->GetRot().GetAxisX();
    tpCount = 0;
    positionOnTrack = 0;
    transponderEmergencyStop = false;
    log_printf(L"Reset completed.");
}
