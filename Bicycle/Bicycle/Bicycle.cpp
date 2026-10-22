#include "Bicycle.h"

#include <stdexcept>
#include <cmath>
#include "chrono/core/ChGlobal.h"
#include "chrono_vehicle/utils/ChUtilsJson.h"

namespace Bicycle {

void Bicycle::LoadRiderConfig(const std::string& filename) {
    rapidjson::Document document;
    chrono::vehicle::ReadFileJSON(filename, document);

	m_riderConfig.mass = document["mass_kg"].GetDouble();
	m_riderConfig.inertia = chrono::vehicle::ReadVectorJSON(document["inertia_diagonal_kgm2"]);
    m_riderConfig.inertiaoff = chrono::vehicle::ReadVectorJSON(document["inertia_off_diagonal_kgm2"]);
	m_riderConfig.refInFrame = chrono::vehicle::ReadVectorJSON(document["ref_in_frame_m"]);
    m_riderConfig.com = chrono::vehicle::ReadVectorJSON(document["com_in_rider_m"]);
	m_riderConfig.stiffness = document["lateral_stiffness_Nm"].GetDouble();
	m_riderConfig.damping = document["lateral_damping_Nms"].GetDouble();
   

}
void Bicycle::Initialize(std::shared_ptr<chrono::ChSystem> system,
                         const chrono::ChVector3d& startPos,
                         const chrono::ChQuaterniond& startRot) {
	LoadRiderConfig(chrono::GetChronoDataFile("Bicycle/Bicycle_Rider.json"));
    const auto wheelFile = chrono::GetChronoDataFile("Bicycle/Bicycle_Wheel.json");
    const auto tireFile = chrono::GetChronoDataFile("Bicycle/Bicycle_FialaTire.json");
    m_frame = std::make_shared<BicycleFrame>();
    m_frame->Initialize(system, startPos, startRot);
    m_frontWheel = std::make_shared<BicycleWheel>("front");
    m_rearWheel = std::make_shared<BicycleWheel>("rear");
    m_frontWheel->Initialize(m_frame->GetSteeringBody(), m_frame->GetFrontWheelLocation(),
                             wheelFile, tireFile);
    m_rearWheel->Initialize(m_frame->GetFrameBody(), m_frame->GetRearWheelLocation(),
                            wheelFile, tireFile);
    m_frontWheel->SetWheelTorque(0.0);

    m_speedController.SetGains(100.0, 0.0, 0.0);
    m_speedController.Reset(m_frame->GetFrameBody()->GetFrameRefToAbs());

	m_riderBody = std::make_shared<chrono::ChBodyAuxRef>();
	m_riderBody->SetName("rider");
	m_riderBody->SetMass(m_riderConfig.mass);
    m_riderBody->SetInertiaXX(m_riderConfig.inertia);
    m_riderBody->SetInertiaXY(m_riderConfig.inertiaoff);

    m_riderBody->SetFrameCOMToRef(chrono::ChFramed(m_riderConfig.com, chrono::QUNIT));
    m_riderBody->SetFrameRefToAbs(chrono::ChFramed(m_frame->GetFrameBody()->GetFrameRefToAbs().TransformPointLocalToParent(m_riderConfig.refInFrame),
        m_frame->GetFrameBody()->GetFrameRefToAbs().GetRot()));
	m_riderBody->EnableCollision(false);
	system->Add(m_riderBody);

	m_riderPrismatic = std::make_shared<chrono::ChLinkMatePrismatic>();
	// Inizializza il vincolo prismatico tra il corpo del rider e il telaio della bicicletta(ruotato per asse Z).
    m_riderPrismatic->Initialize(m_riderBody, m_frame->GetFrameBody(), 
        chrono::ChFramed(
            m_riderBody->GetFrameRefToAbs().GetPos(),
            m_frame->GetFrameBody()->GetFrameRefToAbs().GetRot() *
            chrono::QuatFromAngleX(-chrono::CH_PI / 2.0)));         //CONTROLLARE
	
    system->AddLink(m_riderPrismatic);

    // Elasticità massa lungo Y del telaio
    // Il riferimento della molla è distinto da quello della guida
    m_riderSpring =
        std::make_shared<chrono::ChLoadBodyBodyBushingSpherical>(
            m_riderBody,
            m_frame->GetFrameBody(),
            chrono::ChFramed(
                m_riderBody->GetFrameRefToAbs().GetPos(),
                m_frame->GetFrameBody()->GetFrameRefToAbs().GetRot()),
            chrono::ChVector3d(0, m_riderConfig.stiffness, 0),
            chrono::ChVector3d(0, m_riderConfig.damping, 0));

	m_riderLoads = std::make_shared<chrono::ChLoadContainer>();
	m_riderLoads->Add(m_riderSpring);
	system->Add(m_riderLoads);

}

void Bicycle::Synchronize(double time, const chrono::vehicle::ChTerrain& terrain) {
    m_frontWheel->Synchronize(time, terrain);
    m_rearWheel->Synchronize(time, terrain);
}

void Bicycle::Advance(double step_size) {
	// Aggiorna il controllo del rollio prima di calcolare le forze sulle ruote.
    m_frame->UpdateRollControl();
    
    m_frontWheel->Advance(step_size);
    m_rearWheel->Advance(step_size);
}

void Bicycle::UpdateSteering(double steer) {
    m_frame->UpdateSteering(steer);
}

void Bicycle::SetWheelTorque(double torque) {
    m_rearWheel->SetWheelTorque(torque);
}

void Bicycle::SetTargetSpeed(double speed) {
    m_targetSpeed = speed;
}

void Bicycle::UpdateSpeedControl(double time, double step) {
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

void Bicycle::ResetSpeedControl() {
    m_speedController.Reset(
        m_frame->GetFrameBody()->GetFrameRefToAbs());

    m_targetSpeed = 0.0;
    m_rearWheel->SetWheelTorque(0.0);
}

void Bicycle::SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot) {
    m_frame->SetPos(pos, rot);

    const auto fork = m_frame->GetSteeringBody();

    m_frontWheel->SetPos(fork->GetFrameRefToAbs().TransformPointLocalToParent(m_frame->GetFrontWheelLocation()),fork->GetFrameRefToAbs().GetRot());
    m_rearWheel->SetPos(m_frame->GetFrameBody()->GetFrameRefToAbs().TransformPointLocalToParent(m_frame->GetRearWheelLocation()), rot);

	m_riderBody->SetFrameRefToAbs(chrono::ChFramed(m_frame->GetFrameBody()->GetFrameRefToAbs().TransformPointLocalToParent(m_riderConfig.refInFrame),
		m_frame->GetFrameBody()->GetFrameRefToAbs().GetRot()));
    m_riderBody->ForceToRest();
    m_riderBody->EmptyAccumulators();

}

}  // namespace Bicycle
