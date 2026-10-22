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
    m_frameBody = std::make_shared<ChBodyAuxRef>();
    m_frameBody->SetName("bicycle_frame");
    m_frameBody->SetMass(4.49);
    // Inerzia al COM del telaio, espressa negli assi locali.
    // Unità: kg*m^2
    m_frameBody->SetInertiaXX(ChVector3d(0.290, 0.476, 0.249));
    m_frameBody->SetInertiaXY(ChVector3d(0.0, -0.050, 0.0));
    m_frameBody->SetFrameCOMToRef(ChFramed(ChVector3d(-0.115, 0, 0), QUNIT));
	m_frameBody->SetFrameRefToAbs(ChFramed(startPos, startRot)); // EQUIVALENTE A:?
    system->AddBody(m_frameBody);

    m_steeringBody = std::make_shared<ChBodyAuxRef>();
    m_steeringBody->SetName("bicycle_fork");
    m_steeringBody->SetMass(2.27);
    // Inerzia al COM del gruppo forcella + manubrio,
    // espressa negli assi locali inclinati di -15.8 gradi.
    // Unità: kg*m^2
    m_steeringBody->SetInertiaXX(ChVector3d(0.095976, 0.069000, 0.041624));
    m_steeringBody->SetInertiaXY(ChVector3d(0.0, -0.011553, 0.0));
	m_steeringBody->SetFrameCOMToRef(ChFramed(ChVector3d(0.029, 0, 0.407), QUNIT));
    m_steeringBody->SetFrameRefToAbs(ChFramed(m_frameBody->GetFrameRefToAbs().TransformPointLocalToParent(ChVector3d(0.495, 0, -0.144)),startRot * QuatFromAngleY(-m_casterAngle)));
    m_steeringBody->SetLinVel(m_frameBody->GetLinVel());
    m_steeringBody->EnableCollision(false);
    system->AddBody(m_steeringBody);

    m_steeringMotor = std::make_shared<ChLinkMotorRotationAngle>();
    m_steeringMotor->SetName("steering_position_motor");
    // Punto sul cannotto, a 0.30 m dal mozzo lungo Z della forcella.
    const auto pivot = m_steeringBody->GetFrameRefToAbs().TransformPointLocalToParent(ChVector3d(0, 0, 0.30));
    m_steeringMotor->Initialize(m_steeringBody,m_frameBody,ChFramed(pivot, m_steeringBody->GetFrameRefToAbs().GetRot()));
    m_steeringMotor->SetAngleFunction(std::make_shared<ChFunctionConst>(0.0));
    system->AddLink(m_steeringMotor);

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

	m_frameBody->SetFrameRefToAbs(ChFrame<>{pos, rot});
    m_frameBody->ForceToRest();
    m_frameBody->EmptyAccumulators();
    m_steeringBody->SetFrameRefToAbs(ChFrame<>{m_frameBody->GetFrameRefToAbs().TransformPointLocalToParent(ChVector3d(0.495, 0, -0.144)), rot * QuatFromAngleY(-m_casterAngle)});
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
    return m_frameBody->GetFrameRefToAbs().GetPos();
}
ChQuaterniond BicycleFrame::GetRot() const {
    return m_frameBody->GetFrameRefToAbs().GetRot();
}
// Chrono restituisce Cardan ZYX nell'ordine pitch, roll, yaw.
double BicycleFrame::GetRoll() const { return GetRot().GetCardanAnglesZYX().y(); }
double BicycleFrame::GetPitch() const { return GetRot().GetCardanAnglesZYX().x(); }
double BicycleFrame::GetYaw() const { return GetRot().GetCardanAnglesZYX().z(); }
}  // namespace Bicycle
