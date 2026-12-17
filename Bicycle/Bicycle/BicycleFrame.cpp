#include "BicycleFrame.h"

#include <stdexcept>

#include "chrono/core/ChGlobal.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono_vehicle/utils/ChUtilsJSON.h"

using namespace chrono;

namespace Bicycle {
void BicycleFrame::LoadFrameConfig(const std::string& filename) {
    rapidjson::Document document;
    chrono::vehicle::ReadFileJSON(filename, document);
    const auto& frame = document["frame"];
    const auto& fork = document["fork"];
    m_frameMass = frame["mass_kg"].GetDouble();
    m_frameInertia = chrono::vehicle::ReadVectorJSON(frame["inertia_diagonal_kgm2"]);
    m_frameInertiaOff = chrono::vehicle::ReadVectorJSON(frame["inertia_off_diagonal_kgm2"]);
    m_frameComInRef = chrono::vehicle::ReadVectorJSON(frame["com_in_frame_m"]);
    m_rearWheelLocation = chrono::vehicle::ReadVectorJSON(frame["rear_axle_in_frame_m"]);
    m_seatInFrame = ChFramed(chrono::vehicle::ReadVectorJSON(frame["seat_ref_in_frame_m"]),
        chrono::vehicle::ReadQuaternionJSON(frame["seat_rot_in_frame_wxyz"]));
    m_forkMass = fork["mass_kg"].GetDouble();
    m_forkInertia = chrono::vehicle::ReadVectorJSON(fork["inertia_diagonal_kgm2"]);
    m_forkInertiaOff = chrono::vehicle::ReadVectorJSON(fork["inertia_off_diagonal_kgm2"]);
    m_forkComInRef = chrono::vehicle::ReadVectorJSON(fork["com_in_fork_m"]);
    m_forkRefInFrame = chrono::vehicle::ReadVectorJSON(fork["ref_in_frame_m"]);
    m_frontWheelLocation = chrono::vehicle::ReadVectorJSON(fork["front_axle_in_fork_m"]);
    m_steeringPivotInFork = chrono::vehicle::ReadVectorJSON(fork["steering_pivot_in_fork_m"]);
    m_casterAngle =fork["caster_angle_deg"].GetDouble() * chrono::CH_DEG_TO_RAD;
}
void BicycleFrame::Initialize(std::shared_ptr<ChSystem> system,
                              const chrono::ChVector3d& startPos,
                              const chrono::ChQuaterniond& startRot, 
                              const std::string& frameFile,
                              int controlMode) {
	LoadFrameConfig(chrono::GetChronoDataFile(frameFile));
    // Parametri provvisori: massa equivalente di telaio e ciclista.
    m_frameBody = std::make_shared<ChBodyAuxRef>();
    m_frameBody->SetName("bicycle_frame");
    m_frameBody->SetMass(m_frameMass);
    m_frameBody->SetInertiaXX(m_frameInertia);
    m_frameBody->SetInertiaXY(m_frameInertiaOff);
    m_frameBody->SetFrameCOMToRef(ChFramed(m_frameComInRef, QUNIT));
	m_frameBody->SetFrameRefToAbs(ChFramed(startPos, startRot));
    system->AddBody(m_frameBody);

    m_steeringBody = std::make_shared<ChBodyAuxRef>();
    m_steeringBody->SetName("bicycle_fork");
    m_steeringBody->SetMass(m_forkMass);
    m_steeringBody->SetInertiaXX(m_forkInertia);
    m_steeringBody->SetInertiaXY(m_forkInertiaOff);
	m_steeringBody->SetFrameCOMToRef(ChFramed(m_forkComInRef, QUNIT));
    m_steeringBody->SetFrameRefToAbs(ChFramed(m_frameBody->GetFrameRefToAbs().TransformPointLocalToParent(m_forkRefInFrame),startRot * QuatFromAngleY(-m_casterAngle)));
    m_steeringBody->SetLinVel(m_frameBody->GetLinVel());
    m_steeringBody->EnableCollision(false);
    system->AddBody(m_steeringBody);

    switch (controlMode) {
    case 0:
        m_steeringMotor = std::make_shared<ChLinkMotorRotationTorque>();
        m_steeringTorqueFunction = std::make_shared<ChFunctionConst>(0.0);
        m_steeringMotor->SetMotorFunction(m_steeringTorqueFunction);
        break;
    case 1:
        m_steeringMotor = std::make_shared<ChLinkMotorRotationAngle>();
        break;
    }
    m_steeringMotor->SetName("steering_motor");
    const auto pivot = m_steeringBody->GetFrameRefToAbs().TransformPointLocalToParent(m_steeringPivotInFork);
    m_steeringMotor->Initialize(m_steeringBody, m_frameBody,ChFramed(pivot,m_steeringBody->GetFrameRefToAbs().GetRot()));
    system->AddLink(m_steeringMotor);
    ResetReference();
}
void BicycleFrame::Synchronize(double time) {m_time = time;}

void BicycleFrame::Advance() {
    if (m_steeringFunction) { m_steeringFunction->SetSetpoint(m_steeringAngle, m_time); }
}

void BicycleFrame::ResetReference() {
    m_time = m_frameBody->GetSystem()->GetChTime();
    m_steeringAngle = 0.0;

    if (m_steeringTorqueFunction) { m_steeringTorqueFunction->SetConstant(0.0);}
    else {
        m_steeringFunction = std::make_shared<ChFunctionSetpoint>();
        m_steeringFunction->SetSetpoint( m_steeringAngle, m_time);
        m_steeringMotor->SetMotorFunction( m_steeringFunction);
    }
}
void BicycleFrame::SetRollTorque(double torque) {
    m_frameBody->EmptyAccumulators();
    m_frameBody->AccumulateTorque(ChVector3d(torque, 0, 0), true);
}

void BicycleFrame::SetPos(const ChVector3d& pos, const ChQuaterniond& rot) {
    //UpdateSteering(0.0);

    m_frameBody->SetFrameRefToAbs(ChFramed(pos, rot));
    m_frameBody->ForceToRest();
    m_frameBody->EmptyAccumulators();
    const ChFramed frameRef(m_frameBody->GetFrameRefToAbs());

    m_steeringBody->SetFrameRefToAbs(ChFramed(frameRef.TransformPointLocalToParent(m_forkRefInFrame),frameRef.GetRot() * QuatFromAngleY(-m_casterAngle)));
    m_steeringBody->ForceToRest();
    m_steeringBody->EmptyAccumulators();
	ResetReference();
}

void BicycleFrame::UpdateSteering(double angle) {
    m_steeringAngle = angle;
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
