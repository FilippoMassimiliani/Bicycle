#ifndef BICYCLE_FRAME_H
#define BICYCLE_FRAME_H

#include <memory>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/physics/ChLinkMotorRotationTorque.h"
#include "chrono/physics/ChBodyAuxRef.h"

namespace Bicycle {
// Assi: X avanti, Y sinistra, Z alto. Quote in m, angoli in rad.
class BicycleFrame {
  public:
    void Initialize(std::shared_ptr<chrono::ChSystem> system,
                    const chrono::ChVector3d& startPos,
                    const chrono::ChQuaterniond& startRot);
    // Riposiziona telaio e forcella esistenti e azzera il moto.
    void SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot);
    // Comando normalizzato [-1, 1].
    void UpdateSteering(double steer);
	void SetRollTorque(double torque);
    double GetSteerAngle() const { return m_steeringMotor->GetMotorAngle(); }
    double GetSteerRate() const { return m_steeringMotor->GetMotorAngleDt(); }
    double GetSteerAcc() const { return m_steeringMotor->GetMotorAngleDt2(); }
    double GetSteerTorque() const { return m_steeringMotor->GetMotorTorque(); }


    std::shared_ptr<chrono::ChBody> GetFrameBody() const { return m_frameBody; }
    std::shared_ptr<chrono::ChBody> GetSteeringBody() const { return m_steeringBody; }
    chrono::ChVector3d GetRearWheelLocation() const { return { -0.495, 0.000, -0.144 }; }
    // La forcella ha il proprio centro nel mozzo anteriore.
    chrono::ChVector3d GetFrontWheelLocation() const { return {0, 0, 0}; }
    chrono::ChVector3d GetPos() const;
    chrono::ChQuaterniond GetRot() const;
    double GetRoll() const;
    double GetPitch() const;
    double GetYaw() const;

  private:
    std::shared_ptr<chrono::ChBodyAuxRef> m_frameBody;
    std::shared_ptr<chrono::ChBodyAuxRef> m_steeringBody;
    std::shared_ptr<chrono::ChLinkMotorRotationTorque> m_steeringMotor;
    double m_maxSteerAngle = 45.0 * chrono::CH_DEG_TO_RAD;

    // Inclinazione del cannotto rispetto alla verticale.
    double m_casterAngle = 15.8 * chrono::CH_DEG_TO_RAD;
};
}  // namespace Bicycle
#endif
