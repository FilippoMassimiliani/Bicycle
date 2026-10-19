#include "Bicycle.h"

#include <stdexcept>
#include "chrono/core/ChGlobal.h"

namespace Bicycle {
void Bicycle::Initialize(std::shared_ptr<chrono::ChSystem> system,
                         const chrono::ChVector3d& startPos,
                         const chrono::ChQuaterniond& startRot) {
    const auto wheelFile = chrono::GetChronoDataFile("Bicycle/Bicycle_Wheel.json");
    const auto tireFile = chrono::GetChronoDataFile("Bicycle/Bicycle_FialaTire.json");
    m_frame = std::make_shared<BicycleFrame>();
    m_frame->Initialize(system, startPos, startRot);
    m_frontWheel = std::make_shared<BicycleWheel>("front");
    m_rearWheel = std::make_shared<BicycleWheel>("rear");
    m_frontWheel->Initialize(m_frame->GetSteeringBody(), m_frame->GetFrontWheelLocation(),
                             wheelFile, tireFile);
    m_rearWheel->Initialize(m_frame->GetFrameBody(), m_frame->GetRearWheelLocation(),
                            wheelFile, tireFile);
    m_frontWheel->SetWheelTorque(0.0);

    m_speedController.SetGains(100.0, 0.0, 0.0);
    m_speedController.Reset(m_frame->GetFrameBody()->GetFrameRefToAbs());
}

void Bicycle::Synchronize(double time, const chrono::vehicle::ChTerrain& terrain) {
    m_frontWheel->Synchronize(time, terrain);
    m_rearWheel->Synchronize(time, terrain);
}

void Bicycle::Advance(double step_size) {
	// Aggiorna il controllo del rollio prima di calcolare le forze sulle ruote.
    m_frame->UpdateRollControl();
    
    m_frontWheel->Advance(step_size);
    m_rearWheel->Advance(step_size);
}

void Bicycle::UpdateSteering(double steer) {
    m_frame->UpdateSteering(steer);
}

void Bicycle::SetWheelTorque(double torque) {
    m_rearWheel->SetWheelTorque(torque);
}

void Bicycle::SetTargetSpeed(double speed) {
    m_targetSpeed = speed;
}

void Bicycle::UpdateSpeedControl(double time, double step) {
    const auto& frame =
        m_frame->GetFrameBody()->GetFrameRefToAbs();

    const double requestedTorque =
        m_speedController.Advance(
            frame, m_targetSpeed, time, step);

    const double appliedTorque = std::clamp(
        requestedTorque,
        -m_maxBrakeTorque,
        m_maxDriveTorque);

    m_rearWheel->SetWheelTorque(appliedTorque);
}

void Bicycle::ResetSpeedControl() {
    m_speedController.Reset(
        m_frame->GetFrameBody()->GetFrameRefToAbs());

    m_targetSpeed = 0.0;
    m_rearWheel->SetWheelTorque(0.0);
}

void Bicycle::SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot) {
    m_frame->SetPos(pos, rot);

    const auto fork = m_frame->GetSteeringBody();

    m_frontWheel->SetPos(fork->TransformPointLocalToParent(m_frame->GetFrontWheelLocation()),fork->GetRot());
    m_rearWheel->SetPos(
        m_frame->GetFrameBody()->TransformPointLocalToParent(m_frame->GetRearWheelLocation()), rot);
}
}  // namespace Bicycle
