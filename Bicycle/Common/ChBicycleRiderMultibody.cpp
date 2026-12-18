#include "ChBicycleRiderMultibody.h"

#include <stdexcept>

#include "chrono_vehicle/utils/ChUtilsJson.h"
#include "chrono/physics/ChLinkMotionImposed.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace Bicycle {

void ChBicycleRiderMultibody::LoadRiderConfig(const std::string& filename) {
    rapidjson::Document document;
    chrono::vehicle::ReadFileJSON(filename, document);

    const auto& names = document["names"];
    const auto& masses = document["mass_kg"];
    const auto& inertias = document["inertia_com_body_diag_kg_m2"];

    m_bodies.reserve(names.Size());

    for (rapidjson::SizeType i = 0; i < names.Size(); ++i) {
        auto body = std::make_shared<ChBodyAuxRef>();
        body->SetName(names[i].GetString());
        body->SetMass(masses[i].GetDouble());
        body->SetInertiaXX( chrono::vehicle::ReadVectorJSON(inertias[i]));
        body->SetInertiaXY(VNULL);
        // Il REF di ogni segmento coincide con il suo COM.
        body->SetFrameCOMToRef(ChFramed(VNULL, QUNIT));
        body->EnableCollision(false);
        m_bodies.push_back(body);
        m_system->AddBody(body);
    }

}
void ChBicycleRiderMultibody::Initialize(std::shared_ptr<ChSystem> system, std::shared_ptr<ChBody> support, const std::string& riderFile) {
    m_system = system;
    m_support = support;
    LoadRiderConfig(riderFile);
}

void ChBicycleRiderMultibody::InitializeJoints( const std::vector<ChFramed>& initialPoses) {

    const auto count = m_bodies.size();
    if (initialPoses.size() != count) throw std::invalid_argument("Rider pose count mismatch");

    // Ricerca eseguita soltanto all'inizializzazione.
    const auto findIndex = [this](const std::string& name) -> int {
        for (std::size_t i = 0; i < m_bodies.size(); ++i) {
            if (m_bodies[i]->GetName() == name) {
                return static_cast<int>(i);}
        }
        throw std::invalid_argument("Missing rider segment: " + name);
    };

    // -1 identifica il corpo del telaio.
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

    // REF del telaio nel mondo, distinto dal suo COM.
    const ChFramed frameRefToWorld( m_support->GetFrameRefToAbs());

    // Posiziona tutti i segmenti prima di creare i collegamenti.
    for (std::size_t i = 0; i < count; ++i) { m_bodies[i]->SetFrameRefToAbs( frameRefToWorld.TransformLocalToParent(initialPoses[i]));
        m_bodies[i]->ForceToRest();}

    for (std::size_t i = 0; i < count; ++i) { const int parentIndex = m_parentIndices[i];
        std::shared_ptr<ChBody> parentBody = m_support;
        ChFramed parentPoseInFrame(VNULL, QUNIT);

        if (parentIndex >= 0) {
            parentBody = m_bodies[parentIndex];
            parentPoseInFrame = initialPoses[parentIndex];
        }

        // Il riferimento sul figlio coincide con il suo REF/COM.
        m_jointInParentRef[i] = parentPoseInFrame.TransformParentToLocal(initialPoses[i]);

        const ChFramed jointFrameInWorld =frameRefToWorld.TransformLocalToParent(initialPoses[i]);
        auto positionFunction = std::make_shared<ChFunctionPositionSetpoint>();
        auto rotationFunction = std::make_shared<ChFunctionRotationSetpoint>();

        // I riferimenti del collegamento coincidono inizialmente.
        positionFunction->Reset(m_system->GetChTime());
        rotationFunction->Reset(m_system->GetChTime());

        auto joint = std::make_shared<ChLinkMotionImposed>();
        joint->SetName(m_bodies[i]->GetName() + "_joint");
        joint->Initialize(m_bodies[i],parentBody,jointFrameInWorld);
        joint->SetPositionFunction(positionFunction);
        joint->SetRotationFunction(rotationFunction);

        m_system->AddLink(joint);

        m_positionFunctions[i] = positionFunction;
        m_rotationFunctions[i] = rotationFunction;
    }
}

void ChBicycleRiderMultibody::UpdatePose( const std::vector<ChFramed>& poses) {
    if (poses.size() != m_bodies.size()) throw std::invalid_argument("Rider pose count mismatch");
    m_poses = poses;
}
void ChBicycleRiderMultibody::SetPos(const chrono::ChVector3d& pos,const chrono::ChQuaterniond& rot) {

    // pos e rot descrivono il REF del telaio nel mondo.
    const chrono::ChFramed frameRefToWorld(pos, rot);
    for (std::size_t i = 0; i < m_bodies.size(); ++i) {
        m_bodies[i]->SetFrameRefToAbs(frameRefToWorld.TransformLocalToParent(m_initialPoses[i]));
        m_bodies[i]->ForceToRest();
    }
    ResetReference();
}

void ChBicycleRiderMultibody::Synchronize(double time) {
	m_time = time;
}
void ChBicycleRiderMultibody::Advance() {
    for (std::size_t i = 0; i < m_bodies.size(); ++i) {
        const int parentIndex = m_parentIndices[i];

        ChFramed parentFrameInFrame = m_jointInParentRef[i];

        if (parentIndex >= 0) { parentFrameInFrame = m_poses[parentIndex].TransformLocalToParent(m_jointInParentRef[i]);
        }

        const ChFramed relativeFrame = parentFrameInFrame.TransformParentToLocal(m_poses[i]);

        m_positionFunctions[i]->SetSetpoint( relativeFrame.GetPos(), m_time);

        auto relativeRotation = relativeFrame.GetRot();
        relativeRotation.Normalize();

        m_rotationFunctions[i]->SetSetpoint(relativeRotation, m_time);
    }
}
void ChBicycleRiderMultibody::ResetReference() {
    m_poses = m_initialPoses;
    m_time = m_system->GetChTime();

    for (auto& function : m_positionFunctions) {
        function->Reset(m_time);
    }
    for (auto& function : m_rotationFunctions) {
        function->Reset(m_time);
    }
}

ChVector3d ChBicycleRiderMultibody::GetPos() const {
    return m_pelvis->GetFrameRefToAbs().GetPos();
}
ChQuaterniond ChBicycleRiderMultibody::GetRot() const {
    return m_pelvis->GetFrameRefToAbs().GetRot();
}
// Chrono restituisce Cardan ZYX nell'ordine pitch, roll, yaw.
double ChBicycleRiderMultibody::GetRoll() const { return GetRot().GetCardanAnglesZYX().y(); }
double ChBicycleRiderMultibody::GetPitch() const { return GetRot().GetCardanAnglesZYX().x(); }
double ChBicycleRiderMultibody::GetYaw() const { return GetRot().GetCardanAnglesZYX().z(); }
chrono::utils::CompositeInertia ChBicycleRiderMultibody::GetMassProperties() const {
    const chrono::ChFramed supportRefToAbs(m_support->GetFrameRefToAbs());
    chrono::utils::CompositeInertia properties;

    for (const auto& body : m_bodies) {
        properties.AddComponent(supportRefToAbs.TransformParentToLocal(body->GetFrameCOMToAbs()),
            body->GetMass(),body->GetInertia());
    }
    return properties;
}

}  // namespace Bicycle
