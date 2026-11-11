#include "BicycleController.h"
#include "Bicycle.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/utils/ChCompositeInertia.h"

#include <algorithm>
#include <stdexcept>

namespace Bicycle {

void BicycleController::Initialize(std::shared_ptr<Bicycle> bicycle) {
    m_bicycle = bicycle;
    m_speedController.SetGains(100.0, 0.0, 0.0);
    m_rollPID.SetGains(1700.0, 0.0, 400.0);

    const auto frame = m_bicycle->GetFrame();
    const auto frameBody = frame->GetFrameBody();
    const auto frontWheelBody = m_bicycle->GetFrontWheel()->GetWheelBody();
    const auto rearWheelBody = m_bicycle->GetRearWheel()->GetWheelBody();
    const auto riderBody = m_bicycle->GetRider()->GetRider();
    const auto& rearHub = rearWheelBody->GetPos();
    const chrono::ChFramed rollReference(
        chrono::ChVector3d(rearHub.x(), rearHub.y(), 0.0),
        frameBody->GetFrameRefToAbs().GetRot());

    chrono::utils::CompositeInertia composite;
    const auto addBody = [&](chrono::ChBody& body) {
        composite.AddComponent(
            rollReference.TransformParentToLocal(body.GetFrameCOMToAbs()),
            body.GetMass(),
            body.GetInertia());
    };

    addBody(*frameBody);
    addBody(*frame->GetSteeringBody());
    addBody(*frontWheelBody);
    addBody(*rearWheelBody);
    addBody(*riderBody);

    const double rollInertia = composite.GetInertiaReference()(0, 0);
    const double gravity =
        frameBody->GetSystem()->GetGravitationalAcceleration().Length();
    constexpr double dampingTime = 60.0;  // s, scala per tarare il termine D
    m_riderKd = rollInertia / (riderBody->GetMass() * gravity * dampingTime);
    m_riderPID.SetGains(m_riderKp, 0.0, m_riderKd);

    ResetRollControl();
    ResetSpeedControl();
    ResetRiderControl();
}

void BicycleController::SetTargetSpeed(double speed) {
    m_targetSpeed = speed;
}

void BicycleController::UpdateSpeedControl(double time, double step) {
    const auto& frame =
        m_bicycle->GetFrame()->GetFrameBody()->GetFrameRefToAbs();

    const double requestedTorque =
        m_speedController.Advance(
            frame, m_targetSpeed, time, step);

    const double appliedTorque = std::clamp(
        requestedTorque,
        -m_maxBrakeTorque,
        m_maxDriveTorque);

    m_bicycle->SetWheelTorque(appliedTorque);
}

void BicycleController::UpdateRollControl(double time) {
    const double requestedTorque = m_rollPID.GetOutput(-m_bicycle->GetRoll(), time);
    const double appliedTorque = std::clamp(requestedTorque,-m_maxRollTorque,m_maxRollTorque);
    m_bicycle->SetRollTorque(appliedTorque);
}

void BicycleController::UpdateRiderControl(double time, double perturbation) {
    const double requestedComY = m_riderPID.GetOutput(m_bicycle->GetRoll(), time);
    const double appliedComY = std::clamp(
        requestedComY + perturbation, -m_ridermaxcomY, m_ridermaxcomY);
    m_bicycle->UpdateCom(appliedComY);
}

void BicycleController::ResetSpeedControl() {
    m_speedController.Reset(
        m_bicycle->GetFrame()->GetFrameBody()->GetFrameRefToAbs());

    m_targetSpeed = 0.0;
    m_bicycle->SetWheelTorque(0.0);
}
void BicycleController::ResetRollControl() {
    m_rollPID.Reset();
    m_bicycle->SetRollTorque(0.0);
}

void BicycleController::ResetRiderControl() {
    m_riderPID.Reset();
    m_bicycle->UpdateCom(0.0);
}
}  // namespace Bicycle
