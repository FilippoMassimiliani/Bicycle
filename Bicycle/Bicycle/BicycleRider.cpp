#include "BicycleRider.h"

#include <stdexcept>
#include <cmath>
#include "chrono/core/ChGlobal.h"
#include "chrono_vehicle/utils/ChUtilsJson.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace Bicycle {

void BicycleRider::LoadRiderConfig(const std::string& filename) {
    rapidjson::Document document;
    chrono::vehicle::ReadFileJSON(filename, document);

    m_mass = document["mass_kg"].GetDouble();
    m_filterOrder = document["position_filter_order"].GetUint();
    m_filterCutoffHz = document["position_filter_cutoff_hz"].GetDouble();
    m_inertia = chrono::vehicle::ReadVectorJSON(document["inertia_diagonal_kgm2"]);
    m_inertiaOff = chrono::vehicle::ReadVectorJSON(document["inertia_off_diagonal_kgm2"]);
    m_refInFrame = chrono::vehicle::ReadVectorJSON(document["ref_in_frame_m"]);
    m_comInRider = chrono::vehicle::ReadVectorJSON(document["com_in_rider_m"]);
}
void BicycleRider::Initialize(std::shared_ptr<ChSystem> system, std::shared_ptr<ChBody> support, double step) {
    LoadRiderConfig(chrono::GetChronoDataFile("Bicycle/Bicycle_Rider.json"));
	m_positionFilter.Config(m_filterOrder, step, m_filterCutoffHz);

    m_rider = std::make_shared<chrono::ChBodyAuxRef>();
    m_rider->SetName("rider");
    m_rider->SetMass(m_mass);
    m_rider->SetInertiaXX(m_inertia);
    m_rider->SetInertiaXY(m_inertiaOff);

    m_rider->SetFrameCOMToRef(chrono::ChFramed(m_comInRider, chrono::QUNIT));
    m_rider->SetFrameRefToAbs(chrono::ChFramed(support->GetFrameRefToAbs().TransformPointLocalToParent(m_refInFrame),
        support->GetFrameRefToAbs().GetRot()));
    m_rider->EnableCollision(false);
    system->Add(m_rider);

    //m_neutralComY = support->GetFrameRefToAbs().TransformPointParentToLocal(m_rider->GetPos()).y();
	m_riderMotor = std::make_shared<chrono::ChLinkMotorLinearPosition>();
	m_riderMotor->SetName("rider_motor");
	m_riderMotor->SetGuideConstraint(chrono::ChLinkMotorLinear::GuideConstraint::PRISMATIC);
    m_riderMotor->Initialize(m_rider, support, chrono::ChFramed(m_rider->GetFrameRefToAbs().GetPos(), 
        support->GetFrameRefToAbs().GetRot()*chrono::QuatFromAngleX(-chrono::CH_PI / 2.0)));

	m_riderMotorFunction = std::make_shared<chrono::ChFunctionSetpoint>();
    m_riderMotor->SetMotionFunction(m_riderMotorFunction);
	system->AddLink(m_riderMotor);
}
/*
void BicycleRider::UpdateSteering(double steer) {
    m_frame->UpdateSteering(steer);
}

void BicycleRider::UpdateSpeedControl(double time, double step) {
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

void BicycleRider::ResetSpeedControl() {
    m_speedController.Reset(
        m_frame->GetFrameBody()->GetFrameRefToAbs());

    m_targetSpeed = 0.0;
    m_rearWheel->SetWheelTorque(0.0);
}
*/
void BicycleRider::UpdateCom(double comY) {
	m_measuredComY = comY;
}
void BicycleRider::SetPos(const chrono::ChVector3d& pos,const chrono::ChQuaterniond& rot) {

    // pos e rot descrivono il REF del telaio nel mondo.
    const chrono::ChFramed frame(pos, rot);
    m_rider->SetFrameRefToAbs(chrono::ChFramed(frame.TransformPointLocalToParent(m_refInFrame),rot));
    m_rider->ForceToRest();
    m_rider->EmptyAccumulators();
    ResetReference();
}

void BicycleRider::Synchronize(double time) {
	m_time = time;
}
void BicycleRider::Advance() {
	m_filteredComY = m_positionFilter.Filter(m_measuredComY);
	m_riderMotorFunction->SetSetpoint(m_filteredComY, m_time);
}
void BicycleRider::ResetReference() {
    m_measuredComY = 0.0;
    m_filteredComY = 0.0;
    m_positionFilter.Reset();
    m_riderMotorFunction = std::make_shared<chrono::ChFunctionSetpoint>();
    m_riderMotorFunction->SetSetpoint(0.0, m_rider->GetSystem()->GetChTime());
    m_riderMotor->SetMotionFunction(m_riderMotorFunction);
}

ChVector3d BicycleRider::GetPos() const {
    return m_rider->GetFrameRefToAbs().GetPos();
}
ChQuaterniond BicycleRider::GetRot() const {
    return m_rider->GetFrameRefToAbs().GetRot();
}
// Chrono restituisce Cardan ZYX nell'ordine pitch, roll, yaw.
double BicycleRider::GetRoll() const { return GetRot().GetCardanAnglesZYX().y(); }
double BicycleRider::GetPitch() const { return GetRot().GetCardanAnglesZYX().x(); }
double BicycleRider::GetYaw() const { return GetRot().GetCardanAnglesZYX().z(); }

}  // namespace Bicycle
