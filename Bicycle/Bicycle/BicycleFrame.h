#ifndef BICYCLE_FRAME_H
#define BICYCLE_FRAME_H

#include <memory>
#include <string>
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
	chrono::ChVector3d GetRearWheelLocation() const { return m_rearWheelLocation; } // In coordinate telaio.
	chrono::ChVector3d GetFrontWheelLocation() const { return m_frontWheelLocation; } // In coordinate fork.
    chrono::ChVector3d GetSteeringPivotInFork() const {return m_steeringPivotInFork;}
    chrono::ChVector3d GetPos() const;
    chrono::ChQuaterniond GetRot() const;
    double GetRoll() const;
    double GetPitch() const;
    double GetYaw() const;

  private:
    void LoadFrameConfig(const std::string& filename);
    std::shared_ptr<chrono::ChBodyAuxRef> m_frameBody;
    std::shared_ptr<chrono::ChBodyAuxRef> m_steeringBody;
    std::shared_ptr<chrono::ChLinkMotorRotationTorque> m_steeringMotor;
    double m_frameMass = 0.0;
    double m_maxSteerAngle = 0.0;
    chrono::ChVector3d m_frameInertia{ 0, 0, 0 };
    chrono::ChVector3d m_frameInertiaOff{ 0, 0, 0 };
    chrono::ChVector3d m_frameComInRef{ 0, 0, 0 };
    chrono::ChVector3d m_rearWheelLocation{ 0, 0, 0 };
    double m_forkMass = 0.0;
    chrono::ChVector3d m_forkInertia{ 0, 0, 0 };
    chrono::ChVector3d m_forkInertiaOff{ 0, 0, 0 };
    chrono::ChVector3d m_forkComInRef{ 0, 0, 0 };
    chrono::ChVector3d m_forkRefInFrame{ 0, 0, 0 };
    double m_casterAngle = 0.0;
    chrono::ChVector3d m_frontWheelLocation{ 0, 0, 0 };
    chrono::ChVector3d m_steeringPivotInFork{ 0, 0, 0 };
};
}  // namespace Bicycle
#endif
