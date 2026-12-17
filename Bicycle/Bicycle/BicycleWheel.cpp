#include "BicycleWheel.h"

#include <cmath>
#include <filesystem>
#include <stdexcept>
#include "chrono/physics/ChSystem.h"
#include "chrono_vehicle/wheeled_vehicle/wheel/Wheel.h"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac89Tire.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkMotorRotationTorque.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace Bicycle {
BicycleWheel::BicycleWheel(const std::string& name) : m_name(name) {}

void BicycleWheel::Initialize(std::shared_ptr<ChBody> support,
                              const ChVector3d& location,
                              const std::string& wheelJson,
                              const std::string& tireJson,
                              int controlMode) {

    auto system = support->GetSystem();
    auto wheel = std::make_shared<Wheel>(wheelJson);
    auto tire = std::make_shared<Pac89Tire>(tireJson);
    tire->SetGammaLimit(30.0); //  INCREMENTARE

    m_wheelBody = std::make_shared<ChBody>();
    m_wheelBody->SetName(m_name + "_hub");
    // Solo mozzo: cerchio e pneumatico aggiungono autonomamente massa e inerzia.
    m_wheelBody->SetMass(0.1);
    m_wheelBody->SetInertiaXX(ChVector3d(0.0001, 0.0001, 0.0001));
    m_wheelBody->SetPos(support->GetFrameRefToAbs().TransformPointLocalToParent(location));
    m_wheelBody->SetRot(support->GetFrameRefToAbs().GetRot());
    m_wheelBody->SetLinVel(support->GetFrameRefToAbs().GetLinVel());
    m_wheelBody->EnableCollision(false);  // Contatto gestito soltanto dal pneumatico.
    system->AddBody(m_wheelBody);

    m_wheel = wheel;
    m_tire = tire;
    // ChWheel supporta chassis nullo per sistemi assemblati senza ChVehicle.
    m_wheel->Initialize(nullptr, m_wheelBody, VehicleSide::LEFT, 0.0);
    m_tire->Initialize(m_wheel);
    // Non impostare SetTire: ChTire e ChWheel si possiederebbero a vicenda.
    // I carichi sono trasferiti esplicitamente in Advance.

    /*
    m_torqueReference = std::make_shared<ChFunctionConst>(0.0);
    m_wheelMotor = std::make_shared<ChLinkMotorRotationTorque>();
    m_wheelMotor->SetName(m_name + "_axle_torque");
    // Z del giunto lungo +Y della ruota; coppia positiva = marcia in avanti.
    const auto jointRot = support->GetFrameRefToAbs().GetRot() * QuatFromAngleX(-CH_PI_2);
    m_wheelMotor->Initialize(m_wheelBody, support, ChFramed(m_wheelBody->GetPos(), jointRot));
    m_wheelMotor->SetTorqueFunction(m_torqueReference);
    system->AddLink(m_wheelMotor);
    */

    switch (controlMode) {
    case 0:
        m_wheelMotor = std::make_shared<ChLinkMotorRotationTorque>();
        m_torqueReference = std::make_shared<ChFunctionConst>(0.0);
        m_wheelMotor->SetMotorFunction(m_torqueReference);
        break;

    case 1:
        m_wheelMotor = std::make_shared<ChLinkMotorRotationAngle>();
        m_angleReference = std::make_shared<ChFunctionSetpoint>();
        m_angleReference->SetSetpoint(m_wheelAngle, system->GetChTime());
        m_wheelMotor->SetMotorFunction(m_angleReference);
        break;
    }
    m_wheelMotor->SetName(m_name + "_axle_motor");
    m_wheelMotor->Initialize( m_wheelBody, support,ChFramed(m_wheelBody->GetPos(), support->GetFrameRefToAbs().GetRot() * QuatFromAngleX(-CH_PI_2)));
    system->AddLink(m_wheelMotor);
}

void BicycleWheel::SetPos(const ChVector3d& pos, const ChQuaterniond& rot) {
    //SetWheelTorque(0.0);
    m_wheelBody->SetPos(pos);
    m_wheelBody->SetRot(rot);
    m_wheelBody->ForceToRest();
    m_wheelBody->EmptyAccumulators();

    ResetReference();
}

void BicycleWheel::SetWheelTorque(double torque) {
    if (m_torqueReference) { 
        m_torqueReference->SetConstant(torque);
    }
}
void BicycleWheel::ResetReference() {
    m_wheelAngle = 0.0;
    if (m_angleReference) {
        m_angleReference = std::make_shared<ChFunctionSetpoint>();
        m_angleReference->SetSetpoint(0.0, m_wheelBody->GetSystem()->GetChTime());
        m_wheelMotor->SetMotorFunction(m_angleReference);
    }

    if (m_torqueReference) {
        m_torqueReference->SetConstant(0.0);
    }
}
void BicycleWheel::UpdateAngle(double angle) {
    m_wheelAngle = angle;
}
void BicycleWheel::Synchronize(double time, const ChTerrain& terrain) {
    m_tire->Synchronize(time, terrain);

    m_wheelBody->EmptyAccumulators();
}
void BicycleWheel::Advance(double step) {
	if (m_angleReference) {
		m_angleReference->SetSetpoint(m_wheelAngle, m_wheelBody->GetSystem()->GetChTime());
	}
    m_tire->Advance(step);
    // Gli accumulatori di questo corpo sono riservati al pneumatico.
    // La coppia motrice e' applicata dal motore e non viene cancellata qui.
    m_wheel->Synchronize(m_tire->ReportTireForce(nullptr));
}
ChVector3d BicycleWheel::GetPos() const {
    return m_wheelBody->GetPos();
}
ChVector3d BicycleWheel::GetTireForceContact() const {
    ChCoordsys<> contactFrame;
    return m_tire->ReportTireForceLocal(nullptr, contactFrame).force;
}
double BicycleWheel::GetAngularSpeed() const {
    return m_wheelBody->GetAngVelLocal().y();
}
}  // namespace Bicycle
