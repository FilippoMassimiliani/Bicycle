#include "BicycleController.h"
#include "Bicycle.h"

#include <algorithm>
#include <stdexcept>

namespace Bicycle {
    double BicycleController::SpeedControllerAntiWindup::AdvanceAWU(const chrono::ChFrameMoving<>& frame,
        double target_speed, double time, double step, double minTorque, double maxTorque) {
        const double previousIntegral = m_erri;
        double requestedTorque = ChSpeedController::Advance(frame, target_speed, time, step);
        const double integralTorqueChange = m_Ki * (m_erri - previousIntegral);
        if ((requestedTorque < minTorque && integralTorqueChange < 0.0) ||
            (requestedTorque > maxTorque && integralTorqueChange > 0.0)) {
            m_erri = previousIntegral;
            requestedTorque -= integralTorqueChange;
        }
        return std::clamp(requestedTorque, minTorque, maxTorque);
    }

void BicycleController::Initialize(std::shared_ptr<Bicycle> bicycle) {
    m_bicycle = bicycle;
    m_speedController.SetGains(15.0, 2.0, 0.0);
    m_rollPID.SetGains(1700.0, 0.0, 400.0);
    ResetRollControl();
    ResetSpeedControl();
}

void BicycleController::SetTargetSpeed(double speed) {
    m_targetSpeed = speed;
}
void BicycleController::SetTargetRoll(double roll) {
    m_targetRoll = roll;
}

void BicycleController::UpdateSpeedControl(double time, double step) {
    const auto& frame = m_bicycle->GetFrame()->GetFrameBody()->GetFrameRefToAbs();
    const double appliedTorque = m_speedController.AdvanceAWU(frame, m_targetSpeed, time, step, -m_maxBrakeTorque, m_maxDriveTorque);
    m_bicycle->SetWheelTorque(appliedTorque);
}

void BicycleController::UpdateRollControl(double time) {
	const double error = m_targetRoll - m_bicycle->GetRoll();
    const double requestedTorque = m_rollPID.GetOutput(error, time);
    m_actualRollTorque = std::clamp(requestedTorque,-m_maxRollTorque,m_maxRollTorque);
    m_bicycle->SetRollTorque(m_actualRollTorque);
}

void BicycleController::ResetSpeedControl() {
    m_speedController.Reset(m_bicycle->GetFrame()->GetFrameBody()->GetFrameRefToAbs());

    m_targetSpeed = 0.0;
    m_bicycle->SetWheelTorque(0.0);
}
void BicycleController::ResetRollControl() {
    m_rollPID.Reset();
	m_targetRoll = 0.0;
    m_actualRollTorque = 0;
    m_bicycle->SetRollTorque(m_actualRollTorque);
}
}  // namespace Bicycle
