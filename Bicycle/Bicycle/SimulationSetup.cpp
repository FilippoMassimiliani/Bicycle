#include "SimulationSetup.h"

#include "chrono/timestepper/ChAssemblyAnalysis.h"
#include "Common/Terrain.h"
#include "Common/utils/Diag.h"
#include "chrono/collision/ChCollisionModel.h"
#include <memory>

#include "chrono/timestepper/ChTimestepper.h"
#include "chrono/solver/ChDirectSolverLS.h"

using namespace chrono;

SimStatus simStatus = SimStatus::OFF;
bool resetExecuted = false;
bool resetRequired = false;
bool m_debug = true;
double initSpeed = 3.0;  // m/s

std::shared_ptr<Bicycle::Bicycle> m_bicycle;
std::shared_ptr<Bicycle::BicycleController> m_bicycleController;

ChVector3d initPosition = ChVector3d(0.0, 0.0, 0.470);
ChQuaterniond initRot = ChQuaterniond(QUNIT);

std::shared_ptr<ChSystemSMC> m_system = std::make_shared<ChSystemSMC>();
double step_size = 1e-3;
RealtimeTimer realtime_timer = RealtimeTimer();

void CreateSystem() {
	
	m_system->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
	// Set gravitational acceleration to 9.81 m/s^2 on z-axis (vertical)
	m_system->SetGravitationalAcceleration(ChVector3d(0.0, 0.0, -9.81));
	m_system->SetSolverType(chrono::ChSolver::Type::BARZILAIBORWEIN);
	m_system->GetSolver()->AsIterative()->SetMaxIterations(150);

    auto integrator =std::make_shared<chrono::ChTimestepperEulerImplicit>(m_system.get());
    integrator->SetMaxIters(1);
    integrator->SetAbsTolerances(1e-12);
    m_system->SetTimestepper(integrator);

	ChCollisionModel::SetDefaultSuggestedEnvelope(0);
	ChCollisionModel::SetDefaultSuggestedMargin(0);
	log_printf(L"System Initialized.");

}

void CreateBicycle() {
    m_bicycle = std::make_shared<Bicycle::Bicycle>();
    m_bicycle->Initialize(m_system, initPosition, initRot, step_size);
}
void CreateController() {
	m_bicycleController = std::make_shared<Bicycle::BicycleController>();
	m_bicycleController->Initialize(m_bicycle);
}

void ResetSimulation() {
    m_bicycle->SetPos(initPosition, initRot);
    m_bicycleController->ResetRollControl();
    m_system->DoAssembly(AssemblyLevel::POSITION, 20);

    for (int i = 0; i < 3; ++i) {
        m_system->DoStepDynamics(step_size);
    }

    m_system->ResetNumSteps();
    m_system->GetTimestepper()->SetTime(0);
    m_system->SetChTime(0);
    m_bicycleController->ResetRollControl();
    m_bicycleController->ResetSpeedControl();
	m_bicycle->GetRider()->ResetReference();
    ApplyInitialSpeed();
    currentPosition = m_bicycle->GetPos();
    forwardAxis = m_bicycle->GetRot().GetAxisX();
    tpCount = 0;
    positionOnTrack = 0;
    transponderEmergencyStop = false;
    log_printf(L"Reset completed.");
}
void ApplyInitialSpeed() {
    const auto frame = m_bicycle->GetFrame();
    const auto rider = m_bicycle->GetRider()->GetRider();
    const auto front = m_bicycle->GetFrontWheel();
    const auto rear = m_bicycle->GetRearWheel();

    // Velocità globale lungo la direzione longitudinale del telaio.
    const auto velocity = initSpeed * m_bicycle->GetRot().GetAxisX();

    frame->GetFrameBody()->SetLinVel(velocity);
    frame->GetSteeringBody()->SetLinVel(velocity);
    rider->SetLinVel(velocity);
    front->GetWheelBody()->SetLinVel(velocity);
    rear->GetWheelBody()->SetLinVel(velocity);

    // Nessuna rotazione iniziale di telaio, forcella e ciclista.
    frame->GetFrameBody()->SetAngVelLocal(chrono::VNULL);
    frame->GetSteeringBody()->SetAngVelLocal(chrono::VNULL);
    rider->SetAngVelLocal(chrono::VNULL);

    // Rotolamento iniziale delle ruote attorno al loro asse locale +Y.
    const double frontOmega = initSpeed / front->GetTire()->GetRadius();
    const double rearOmega = initSpeed / rear->GetTire()->GetRadius();
    front->GetWheelBody()->SetAngVelLocal( chrono::ChVector3d(0.0, frontOmega, 0.0));
    rear->GetWheelBody()->SetAngVelLocal( chrono::ChVector3d(0.0, rearOmega, 0.0));
    m_system->Update(false);
}
