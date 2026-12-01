#include "BicycleRider.h"

#include "chrono/core/ChGlobal.h"
#include "chrono_vehicle/utils/ChUtilsJson.h"
#include "chrono/physics/ChLinkMotionImposed.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace Bicycle {

void BicycleRider::LoadRiderConfig(const std::string& filename) {
    rapidjson::Document document;
    chrono::vehicle::ReadFileJSON(filename, document);

    const auto& names = document["names"];
    const auto& masses = document["mass_kg"];
    const auto& inertias = document["inertia_com_body_diag_kg_m2"];

    m_bodies.reserve(names.Size());

    for (rapidjson::SizeType i = 0; i < names.Size(); ++i) {
        auto body = std::make_shared<chrono::ChBodyAuxRef>();
        body->SetName(names[i].GetString());
        body->SetMass(masses[i].GetDouble());
        body->SetInertiaXX(chrono::vehicle::ReadVectorJSON(inertias[i]));
        body->SetInertiaXY(chrono::VNULL);
        // REF coincidente con il COM del segmento.
        body->SetFrameCOMToRef(chrono::ChFramed(chrono::VNULL, chrono::QUNIT));
        body->EnableCollision(false);
        m_bodies.push_back(body);
        m_system->AddBody(body);
        if (body->GetName() == "pelvis") {
            m_pelvis = body;}
    }
}
void BicycleRider::Initialize(std::shared_ptr<ChSystem> system, std::shared_ptr<ChBody> support, const std::string& riderFile) {

	m_system = system;
	m_support = support;
    LoadRiderConfig(riderFile);
}

void BicycleRider::InitializeJoints(const std::vector<chrono::ChFramed>& initialPoses) {

    const auto count = m_bodies.size();

    // Ricerca eseguita soltanto durante l'inizializzazione.
    const auto findIndex = [this](const std::string& name) -> int {
        for (std::size_t i = 0; i < m_bodies.size(); ++i) {
            if (m_bodies[i]->GetName() == name) {
                return static_cast<int>(i);}
        }};

    // -1 identifica il supporto esterno.
    m_parentIndices.assign(count, -1);

    const int pelvisIndex = findIndex("pelvis");
    m_pelvis = m_bodies[pelvisIndex];

    m_parentIndices[findIndex("trunk")] = pelvisIndex;
    m_parentIndices[findIndex("head_neck")] = findIndex("trunk");

    for (std::string side : {"left", "right"}) {
        m_parentIndices[findIndex(side + "_upper_arm")] = findIndex("trunk");
        m_parentIndices[findIndex(side + "_forearm")] = findIndex(side + "_upper_arm");
        m_parentIndices[findIndex(side + "_hand")] = findIndex(side + "_forearm");
        m_parentIndices[findIndex(side + "_thigh")] = pelvisIndex;
        m_parentIndices[findIndex(side + "_shank")] = findIndex(side + "_thigh");
        m_parentIndices[findIndex(side + "_foot")] = findIndex(side + "_shank");
    }

    m_initialPoses = initialPoses;
    m_poses = initialPoses;

	m_positionFunctions.resize(count);
    m_rotationFunctions.resize(count);
    m_jointInParentRef.resize(count);

    // Nel banco di prova il REF del supporto coincide con la sella.
    const chrono::ChFramed supportFrame( m_support->GetFrameRefToAbs());

    // Prima posizioniamo tutti i segmenti.
    // I loro REF coincidono con i rispettivi COM.
    for (std::size_t i = 0; i < count; ++i) { m_bodies[i]->SetFrameRefToAbs( supportFrame.TransformLocalToParent(initialPoses[i]));
        m_bodies[i]->ForceToRest();}

    // Poi creiamo i collegamenti.
    for (std::size_t i = 0; i < count; ++i) { const int parentIndex = m_parentIndices[i];
        std::shared_ptr<chrono::ChBody> parentBody = m_support;

        chrono::ChFramed parentPoseInSeat(chrono::VNULL, chrono::QUNIT);

        if (parentIndex >= 0) {
            parentBody = m_bodies[parentIndex];
            parentPoseInSeat = initialPoses[parentIndex];
        }

        // Il collegamento parte dal REF iniziale del segmento figlio,
        // coincidente con il suo COM.
        const chrono::ChFramed jointFrameInSeat = initialPoses[i];

        // Riferimento costante sul genitore.
        // Sul figlio il riferimento coincide con il REF del corpo.
        m_jointInParentRef[i] = parentPoseInSeat.TransformParentToLocal(jointFrameInSeat);

        const chrono::ChFramed jointFrameInWorld = supportFrame.TransformLocalToParent(jointFrameInSeat);
		auto positionFunction = std::make_shared<chrono::ChFunctionPositionSetpoint>();
        auto rotationFunction = std::make_shared<chrono::ChFunctionRotationSetpoint>();

        // Posizione e Rotazione relativa iniziale identità e velocità nulla.
		positionFunction->Reset(m_system->GetChTime());
        rotationFunction->Reset(m_system->GetChTime());

        auto joint = std::make_shared<chrono::ChLinkMotionImposed>();

        joint->SetName(m_bodies[i]->GetName() + "_joint");

        joint->Initialize( m_bodies[i], parentBody, jointFrameInWorld);

		joint->SetPositionFunction(positionFunction);
        joint->SetRotationFunction(rotationFunction);

        // I riferimenti coincidono inizialmente.
        // Advance aggiorna il loro movimento relativo.
        m_system->AddLink(joint);
        
        m_positionFunctions[i] = positionFunction;
        m_rotationFunctions[i] = rotationFunction;
    }
}

void BicycleRider::UpdatePose( const std::vector<chrono::ChFramed>& poses) {
    m_poses = poses;
}
void BicycleRider::SetPos(const chrono::ChVector3d& pos,const chrono::ChQuaterniond& rot) {

    // Posa del riferimento della sella nel mondo.
    const chrono::ChFramed supportFrame(pos, rot);
    for (std::size_t i = 0; i < m_bodies.size(); ++i) {
        m_bodies[i]->SetFrameRefToAbs(supportFrame.TransformLocalToParent(m_initialPoses[i]));
        m_bodies[i]->ForceToRest();
    }
    ResetReference();
}

void BicycleRider::Synchronize(double time) {
	m_time = time;
}
void BicycleRider::Advance() {
    for (std::size_t i = 0; i < m_bodies.size(); ++i) {
        const int parentIndex = m_parentIndices[i];

        // Riferimento sul genitore, espresso rispetto al supporto.
        chrono::ChFramed parentFrameInSeat = m_jointInParentRef[i];

        if (parentIndex >= 0) { parentFrameInSeat = m_poses[parentIndex].TransformLocalToParent(m_jointInParentRef[i]);
        }

        // Sul figlio il riferimento coincide con il REF del corpo.
        const chrono::ChFramed relativeFrame = parentFrameInSeat.TransformParentToLocal(m_poses[i]);

        m_positionFunctions[i]->SetSetpoint( relativeFrame.GetPos(), m_time);
        
        auto relativeRotation = relativeFrame.GetRot();
        relativeRotation.Normalize();

        m_rotationFunctions[i]->SetSetpoint(relativeRotation, m_time);
    }
}
void BicycleRider::ResetReference() {
	m_poses = m_initialPoses;
	m_time = m_system->GetChTime();

    for (auto& function : m_positionFunctions) {
		function->Reset(m_time);
    }
	for (auto& function : m_rotationFunctions) {
		function->Reset(m_time);
	}
}

chrono::ChVector3d BicycleRider::GetPos() const {
    return m_pelvis->GetFrameRefToAbs().GetPos();
}
chrono::ChQuaterniond BicycleRider::GetRot() const {
    return m_pelvis->GetFrameRefToAbs().GetRot();
}

// Chrono restituisce Cardan ZYX nell'ordine pitch, roll, yaw.
double BicycleRider::GetRoll() const { return GetRot().GetCardanAnglesZYX().y(); }
double BicycleRider::GetPitch() const { return GetRot().GetCardanAnglesZYX().x(); }
double BicycleRider::GetYaw() const { return GetRot().GetCardanAnglesZYX().z(); }

}  // namespace Bicycle
