#ifndef BICYCLE_WHEEL_H
#define BICYCLE_WHEEL_H

#include <memory>
#include <string>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkMotorRotation.h"
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono_vehicle/ChTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.h"
#include "chrono_vehicle/wheeled_vehicle/ChTire.h"

namespace Bicycle {
// Stessa classe per entrambe le ruote: cambia solo il corpo di supporto.
class BicycleWheel {
  public:
    explicit BicycleWheel(const std::string& name);
    void Initialize(std::shared_ptr<chrono::ChBody> support,
                    const chrono::ChVector3d& location,
                    const std::string& wheelJson,
                    const std::string& tireJson,
                    int controlMode);
    // Riposiziona il corpo esistente senza reinizializzare cerchio e pneumatico.
    void SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot);
    void SetWheelTorque(double torque);
    void UpdateAngle(double angle);
	void ResetReference();
    double GetRotationSpeed() const { return m_wheelMotor->GetMotorAngleDt(); }
    double GetWheelTorque() const { return m_wheelMotor->GetMotorTorque(); }
    double GetSlipAngle() const { return m_tire->GetSlipAngle(); }
    double GetCamberAngle() const { return m_tire->GetCamberAngle(); }
    double GetLongitudinalSlip() const { return m_tire->GetLongitudinalSlip(); }

    void Synchronize(double time, const chrono::vehicle::ChTerrain& terrain);
    // Calcola e applica i carichi; NON integra il ChSystem.
    // Chiamare una volta per passo, dopo Synchronize e prima di DoStepDynamics.
    void Advance(double step);

    std::shared_ptr<chrono::ChBody> GetWheelBody() const { return m_wheelBody; }
    std::shared_ptr<chrono::vehicle::ChTire> GetTire() const { return m_tire; }
    chrono::ChVector3d GetPos() const;
    chrono::ChVector3d GetTireForceContact() const;
    double GetAngularSpeed() const;

  private:
    std::string m_name;
    std::shared_ptr<chrono::ChBody> m_wheelBody;
    std::shared_ptr<chrono::vehicle::ChWheel> m_wheel;
    std::shared_ptr<chrono::vehicle::ChTire> m_tire;
    std::shared_ptr<chrono::ChLinkMotorRotation> m_wheelMotor;
    std::shared_ptr<chrono::ChFunctionConst> m_torqueReference;
	std::shared_ptr<chrono::ChFunctionSetpoint> m_angleReference;

    double m_wheelAngle = 0.0;
    double m_time = 0.0;
};
}  // namespace Bicycle
#endif
