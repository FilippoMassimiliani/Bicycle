#include "BicycleController.h"
#include "Bicycle.h"

#include <algorithm>
#include <stdexcept>

namespace Bicycle {

void BicycleController::Initialize(std::shared_ptr<Bicycle> bicycle) {
    m_bicycle = bicycle;
    m_speedController.SetGains(100.0, 0.0, 0.0);
    m_rollPID.SetGains(1700.0, 0.0, 400.0);
    ResetRollControl();
    ResetSpeedControl();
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
}  // namespace Bicycle
