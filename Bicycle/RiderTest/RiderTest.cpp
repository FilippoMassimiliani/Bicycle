#include "RiderTest.h"

#include "chrono/core/ChGlobal.h"

using namespace chrono;

namespace Bicycle {

void RiderTest::Initialize(std::shared_ptr<chrono::ChSystem> system,
                           const chrono::ChVector3d& startPos,
                           const chrono::ChQuaterniond& startRot,
                           double step_size) {

	const auto riderFile = GetChronoDataFile("Bicycle/S02_Cycling1_SkeletonData5_chrono_setup.json");
    m_support = std::make_shared<RiderTestSupport>();
    m_support->Initialize(system, startPos, startRot);

    m_rider = std::make_shared<BicycleRider>();
    m_rider->Initialize(system, m_support->GetBody(), riderFile);
}

void RiderTest::InitializeJoints(const std::vector<chrono::ChFramed>& initialPoses) {
	m_rider->InitializeJoints(initialPoses);
}


void RiderTest::Synchronize(double time, const chrono::vehicle::ChTerrain& terrain) {
    m_support->Synchronize(time);
    m_rider->Synchronize(time);
}

void RiderTest::Advance(double step_size) {
    m_support->Advance();
	m_rider->Advance();
}
void RiderTest::UpdatePose(const std::vector<chrono::ChFramed>& poses) {
	m_rider->UpdatePose(poses);
}

void RiderTest::UpdateSupportPose(const chrono::ChFramed& pose) {
	m_support->UpdatePose(pose);
}

void RiderTest::SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot) {
	m_support->SetPos(pos, rot);
    m_rider->SetPos(pos, rot);
}
void RiderTest::ResetReference() {
    m_support->ResetReference();
    m_rider->ResetReference();
}
}  // namespace Bicycle
