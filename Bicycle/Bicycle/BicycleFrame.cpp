#include "BicycleFrame.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "chrono/physics/ChBodyEasy.h"

using namespace chrono;

namespace Bicycle {
void BicycleFrame::Initialize(std::shared_ptr<ChSystem> system,
                              const chrono::ChVector3d& startPos,
                              const chrono::ChQuaterniond& startRot) {
    
    // Parametri provvisori: massa equivalente di telaio e ciclista.
    m_frameBody = std::make_shared<ChBodyEasyBox>(0.9, 0.12, 0.25, 1000, true, false);
    m_frameBody->SetName("bicycle_frame");
    m_frameBody->SetMass(10.0);
    m_frameBody->SetInertiaXX(ChVector3d(8.0, 12.0, 5.0));
    m_frameBody->SetPos(startPos);
    m_frameBody->SetRot(startRot);
    system->AddBody(m_frameBody);

    m_steeringBody = std::make_shared<ChBody>();
    m_steeringBody->SetName("bicycle_fork");
    m_steeringBody->SetMass(1.0);
    m_steeringBody->SetInertiaXX(ChVector3d(0.03, 0.03, 0.01));
    m_steeringBody->SetPos(m_frameBody->TransformPointLocalToParent(ChVector3d(0.55, 0, -0.45)));
    m_steeringBody->SetRot(startRot * QuatFromAngleY(-m_casterAngle));
    m_steeringBody->SetLinVel(m_frameBody->GetLinVel());
    m_steeringBody->EnableCollision(false);
    system->AddBody(m_steeringBody);

    m_steeringMotor = std::make_shared<ChLinkMotorRotationAngle>();
    m_steeringMotor->SetName("steering_position_motor");
    // Punto sul cannotto, a 0.30 m dal mozzo lungo Z della forcella.
    const auto pivot = m_steeringBody->TransformPointLocalToParent(ChVector3d(0, 0, 0.40));
    m_steeringMotor->Initialize(m_steeringBody,m_frameBody,ChFramed(pivot, m_steeringBody->GetRot()));
    m_steeringMotor->SetAngleFunction(std::make_shared<ChFunctionConst>(0.0));
    system->AddLink(m_steeringMotor);

    /*
    // Corpo per il vincolo del rollio: Y del telaio perpendiclare a Z.
    m_worldBody = std::make_shared<ChBody>();
    m_worldBody->SetName("roll_world_reference");
    m_worldBody->SetFixed(true);
    system->AddBody(m_worldBody);
    m_rollConstraint = std::make_shared<ChLinkMateOrthogonal>();
    m_rollConstraint->SetName("frame_roll_lock");
    // Un solo vincolo: Y del telaio perpendicolare a Z assoluto.
    // Restano liberi traslazioni, imbardata e beccheggio.
    m_rollConstraint->Initialize(m_frameBody, m_worldBody, true, VNULL, VNULL, VECT_Y, VECT_Z);
    system->AddLink(m_rollConstraint);
    */

	m_rollPID.SetGains(1700.0, 0.0, 400.0); // Kp, Kd, Ki
    m_rollPID.Reset();
}

void BicycleFrame::UpdateRollControl() {
    const double time = m_frameBody->GetSystem()->GetChTime();
    const double error = -GetRoll();

    double torque = m_rollPID.GetOutput(error, time);
    torque = std::clamp(torque, -m_maxRollTorque, m_maxRollTorque);

    m_frameBody->EmptyAccumulators();
    m_frameBody->AccumulateTorque(
        ChVector3d(torque, 0, 0),
        true
    );
}

void BicycleFrame::ResetRollControl() {
    m_rollPID.Reset();
    m_frameBody->EmptyAccumulators();
}

void BicycleFrame::SetPos(const ChVector3d& pos, const ChQuaterniond& rot) {
    UpdateSteering(0.0);
    m_frameBody->SetPos(pos);
    m_frameBody->SetRot(rot);
    m_frameBody->ForceToRest();
    m_frameBody->EmptyAccumulators();
    m_steeringBody->SetPos(m_frameBody->TransformPointLocalToParent(ChVector3d(0.55, 0, -0.45)));
    m_steeringBody->SetRot(rot * QuatFromAngleY(-m_casterAngle));
    m_steeringBody->ForceToRest();
    m_steeringBody->EmptyAccumulators();

	// Reset PID controller and clear any accumulated torques.
    ResetRollControl();
}

void BicycleFrame::UpdateSteering(double steer) {
    auto steerAngleFunction = std::make_shared<ChFunctionConst>(
        std::clamp(steer, -1.0, 1.0) * m_maxSteerAngle);
    m_steeringMotor->SetAngleFunction(steerAngleFunction);
}

ChVector3d BicycleFrame::GetPos() const {
    return m_frameBody->GetPos();
}
ChQuaterniond BicycleFrame::GetRot() const {
    return m_frameBody->GetRot();
}
// Chrono restituisce Cardan ZYX nell'ordine pitch, roll, yaw.
double BicycleFrame::GetRoll() const { return GetRot().GetCardanAnglesZYX().y(); }
double BicycleFrame::GetPitch() const { return GetRot().GetCardanAnglesZYX().x(); }
double BicycleFrame::GetYaw() const { return GetRot().GetCardanAnglesZYX().z(); }
}  // namespace Bicycle
