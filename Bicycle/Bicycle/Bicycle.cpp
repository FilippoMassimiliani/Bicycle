#include "Bicycle.h"

#include "chrono/core/ChGlobal.h"

namespace Bicycle {

void Bicycle::Initialize(std::shared_ptr<chrono::ChSystem> system,
                         const chrono::ChVector3d& startPos,
                         const chrono::ChQuaterniond& startRot,
                         double step_size, 
                         int rearWheelMode,
                         int steeringMode, RiderModel riderModel) {
    const auto wheelFile = chrono::GetChronoDataFile("Bicycle/Bicycle_Wheel.json");
    const auto tireFile = chrono::GetChronoDataFile("Bicycle/Bicycle_Pac89Tire_T04.json");
	const auto riderFile = chrono::GetChronoDataFile("Bicycle/1_1_SkeletonData2_chrono_setup.json");
    const auto frameFile = chrono::GetChronoDataFile("Bicycle/Bicycle_Frame.json");
    m_frame = std::make_shared<BicycleFrame>();
    m_frame->Initialize(system, startPos, startRot, frameFile, steeringMode);
    m_frontWheel = std::make_shared<BicycleWheel>("front");
    m_frontWheel->Initialize(m_frame->GetSteeringBody(), m_frame->GetFrontWheelLocation(),
                             wheelFile, tireFile , 0);
    m_frontWheel->SetWheelTorque(0.0);
    m_rearWheel = std::make_shared<BicycleWheel>("rear");
    m_rearWheel->Initialize(m_frame->GetFrameBody(), m_frame->GetRearWheelLocation(),
                            wheelFile, tireFile, rearWheelMode);
    m_rider = CreateBicycleRider(riderModel);
    m_rider->Initialize(system, m_frame->GetFrameBody(), riderFile);
}

void Bicycle::InitializeJoints(const std::vector<chrono::ChFramed>& initialPoses) {
	m_rider->InitializeJoints(initialPoses);
}

void Bicycle::Synchronize(double time, const chrono::vehicle::ChTerrain& terrain) {
    m_frame->Synchronize(time);
    m_frontWheel->Synchronize(time, terrain);
    m_rearWheel->Synchronize(time, terrain);
	m_rider->Synchronize(time);
}

void Bicycle::Advance(double step_size) {
    m_frame->Advance();
    m_frontWheel->Advance(step_size);
    m_rearWheel->Advance(step_size);
	m_rider->Advance();
}

void Bicycle::UpdateSteering(double steer) {
    m_frame->UpdateSteering(steer);
}

void Bicycle::UpdateRearWheelAngle(double angle) {
	m_rearWheel->UpdateAngle(angle);
}

void Bicycle::UpdateRiderPose(const std::vector<chrono::ChFramed>& poses) {
	m_rider->UpdatePose(poses);
}

void Bicycle::SetWheelTorque(double torque) {
    m_rearWheel->SetWheelTorque(torque);
}
void Bicycle::SetRollTorque(double torque) {
	m_frame->SetRollTorque(torque);
}

void Bicycle::SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot) {
    m_frame->SetPos(pos, rot);

    const auto fork = m_frame->GetSteeringBody();

    m_frontWheel->SetPos(fork->GetFrameRefToAbs().TransformPointLocalToParent(m_frame->GetFrontWheelLocation()),fork->GetFrameRefToAbs().GetRot());
    m_rearWheel->SetPos(m_frame->GetFrameBody()->GetFrameRefToAbs().TransformPointLocalToParent(m_frame->GetRearWheelLocation()), rot);
	m_rider->SetPos(pos, rot);
}

void Bicycle::ResetReference() {
	m_frame->ResetReference();
	m_rider->ResetReference();  
	m_rearWheel->ResetReference();
	m_frontWheel->ResetReference();
}

}  // namespace Bicycle
