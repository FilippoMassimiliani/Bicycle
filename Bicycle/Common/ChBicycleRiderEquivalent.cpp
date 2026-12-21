#include "ChBicycleRiderEquivalent.h"
#include "ChBicycleRiderMultibody.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkMotionImposed.h"
#include "chrono_vehicle/utils/ChUtilsJson.h"
#include <stdexcept>

using namespace chrono;

namespace Bicycle {

void ChBicycleRiderEquivalent::Initialize(std::shared_ptr<ChSystem> system,
                                         std::shared_ptr<ChBody> support, const std::string& riderFile) {
    m_system = system;
    m_support = support;
    rapidjson::Document document;
    vehicle::ReadFileJSON(riderFile, document);
    const auto& masses = document["mass_kg"];
    const auto& inertias = document["inertia_com_body_diag_kg_m2"];
    if (masses.Empty() || masses.Size() != inertias.Size()) {
        throw std::invalid_argument("Invalid rider mass properties");
    }
    for (rapidjson::SizeType i = 0; i < masses.Size(); ++i) {
        m_masses.push_back(masses[i].GetDouble());
        m_inertias.emplace_back(vehicle::ReadVectorJSON(inertias[i]));
    }
}

utils::CompositeInertia ChBicycleRiderEquivalent::ComputeProperties(const std::vector<ChFramed>& poses) const {
    if (poses.size() != m_masses.size()) throw std::invalid_argument("Rider pose count mismatch");
    utils::CompositeInertia properties;
    for (std::size_t i = 0; i < poses.size(); ++i) {
        properties.AddComponent(poses[i], m_masses[i], m_inertias[i]);
    }
    return properties;
}

void ChBicycleRiderEquivalent::InitializeBody(const std::vector<ChFramed>& poses) {
    if (!m_bodies.empty()) throw std::logic_error("Rider already initialized");
    const auto properties = ComputeProperties(poses);
    m_initialCom = properties.GetCOM();
    m_targetCom = m_initialCom;
    auto body = std::make_shared<ChBodyAuxRef>();
    body->SetName("rider_equivalent");
    body->SetMass(properties.GetMass());
    body->SetInertia(properties.GetInertia());
    body->SetFrameCOMToRef(ChFramed(VNULL, QUNIT));
    const ChFramed supportFrame(m_support->GetFrameRefToAbs());
    body->SetFrameRefToAbs(supportFrame.TransformLocalToParent(ChFramed(m_initialCom, QUNIT)));
    body->EnableCollision(false);
    m_bodies.push_back(body);
    m_system->AddBody(body);
}

void ChBicycleRiderEquivalent::UpdatePose(const std::vector<ChFramed>& poses) {
    m_targetCom = ComputeProperties(poses).GetCOM();
}

void ChBicycleRiderEquivalent::SetPos(const ChVector3d& pos, const ChQuaterniond& rot) {
    m_bodies.at(0)->SetFrameRefToAbs(ChFramed(pos, rot).TransformLocalToParent(ChFramed(m_initialCom, QUNIT)));
    m_bodies.at(0)->ForceToRest();
    m_bodies.at(0)->EmptyAccumulators();
    ResetReference();
}

void ChBicycleRiderEquivalent::ResetReference() {
    m_time = m_system->GetChTime();
    m_targetCom = m_initialCom;
    if (m_motion) {
        // Clear the derivative history as well as the displacement.
        m_motion->Reset(m_time);
    }
}

utils::CompositeInertia ChBicycleRiderEquivalent::GetMassProperties() const {
    utils::CompositeInertia properties;
    const auto& body = m_bodies.at(0);
    const ChFramed supportFrame(m_support->GetFrameRefToAbs());
    properties.AddComponent(supportFrame.TransformParentToLocal(body->GetFrameCOMToAbs()),
                            body->GetMass(), body->GetInertia());
    return properties;
}

void ChBicycleRiderLateral::InitializeJoints(const std::vector<ChFramed>& poses) {
    InitializeBody(poses);
    auto motor = std::make_shared<ChLinkMotionImposed>();
    motor->SetName("rider_com_motion");
    // Both joint frames start at COM0, with axes parallel to the support REF.
    // The default rotation function keeps the rider aligned with the support.
    motor->Initialize(m_bodies[0], m_support, ChFramed(m_bodies[0]->GetFrameRefToAbs()));
    m_motion = std::make_shared<ChFunctionPositionSetpoint>();
    motor->SetPositionFunction(m_motion);
    m_system->AddLink(motor);
    ResetReference();
}

void ChBicycleRiderLateral::Advance() {
    m_motion->SetSetpoint(m_targetCom - m_initialCom, m_time);
}

void ChBicycleRiderFixed::InitializeJoints(const std::vector<ChFramed>& poses) {
    InitializeBody(poses);
    auto joint = std::make_shared<ChLinkMateFix>();
    joint->SetName("rider_fixed_joint");
    joint->Initialize(m_bodies[0], m_support);
    m_system->AddLink(joint);
}

std::shared_ptr<ChBicycleRider> CreateBicycleRider(RiderModel model) {
    switch (model) {
        case RiderModel::Multibody: return std::make_shared<ChBicycleRiderMultibody>();
        case RiderModel::Lateral: return std::make_shared<ChBicycleRiderLateral>();
        case RiderModel::Fixed: return std::make_shared<ChBicycleRiderFixed>();
    }
    throw std::invalid_argument("Unknown rider model");
}
}
