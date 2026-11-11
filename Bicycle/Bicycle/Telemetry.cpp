#include "Telemetry.h"
#include "SimulationSetup.h"

namespace Bicycle {
void Telemetry::GetTelemetry(ChronoOutputStruct& data, const std::shared_ptr<Bicycle>& bicycle) const {
    data.time = bicycle->GetChTime();
    data.position = bicycle->GetPos();
    data.roll = bicycle->GetRoll();
    data.pitch = bicycle->GetPitch();
    data.yaw = bicycle->GetYaw();
    data.outputSteer = bicycle->GetSteerAngle();
    data.rearTorque = bicycle->GetWheelTorque();
    data.frontOmega = bicycle->GetFrontWheelAngularSpeed();
    data.rearOmega = bicycle->GetRearWheelAngularSpeed();
    data.frontFz = bicycle->GetFrontTireForce().force.z();
    data.rearFz = bicycle->GetRearTireForce().force.z();
    data.status = static_cast<int32_t>(simStatus);
}

void Telemetry::GetStaticData(ChronoStaticDataStruct& data, const std::shared_ptr<Bicycle>& bicycle) const {
    const auto frame = bicycle->GetFrame();

	const auto front = frame->GetFrameBody()->GetFrameRefToAbs().TransformPointParentToLocal(
        frame->GetSteeringBody()->GetFrameRefToAbs().TransformPointLocalToParent
		(frame->GetFrontWheelLocation()));
    const auto rear = frame->GetRearWheelLocation();
    for (int i = 0; i < 3; ++i) {
        data.frontWheelPos[i] = static_cast<float>(front[i]);
        data.rearWheelPos[i] = static_cast<float>(rear[i]);
    }
}
}  // namespace Bicycle
