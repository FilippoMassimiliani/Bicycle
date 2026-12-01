#include "Telemetry.h"
#include "SimulationSetup.h"
#if 0
namespace Bicycle {
void Telemetry::GetTelemetry(ChronoOutputStruct& data, const std::shared_ptr<RiderTest>& ridertest) const {
    data.time = ridertest->GetChTime();
    data.position = ridertest->GetPos();
    data.roll = ridertest->GetRoll();
    data.pitch = ridertest->GetPitch();
    data.yaw = ridertest->GetYaw();
    data.status = static_cast<int32_t>(simStatus);
}

void Telemetry::GetStaticData(ChronoStaticDataStruct& data, const std::shared_ptr<RiderTest>& ridertest) const {
    const auto frame = ridertest->GetFrame();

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
#endif