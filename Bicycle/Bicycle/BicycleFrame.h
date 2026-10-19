#ifndef BICYCLE_FRAME_H
#define BICYCLE_FRAME_H

#include <memory>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/utils/ChControllers.h"

namespace Bicycle {
// Assi: X avanti, Y sinistra, Z alto. Quote in m, angoli in rad.
// Telaio e ciclista sono un solo corpo; la forcella e' un secondo corpo.
class BicycleFrame {
  public:
    void Initialize(std::shared_ptr<chrono::ChSystem> system,
                    const chrono::ChVector3d& startPos,
                    const chrono::ChQuaterniond& startRot);
    // Riposiziona telaio e forcella esistenti e azzera il moto, come nel bob.
    void SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot);
    // Comando normalizzato [-1, 1], come nel bob.
    void UpdateSteering(double steer);
    void UpdateRollControl();
	void ResetRollControl();
    double GetSteerAngle() const { return m_steeringMotor->GetMotorAngle(); }

    std::shared_ptr<chrono::ChBody> GetFrameBody() const { return m_frameBody; }
    std::shared_ptr<chrono::ChBody> GetSteeringBody() const { return m_steeringBody; }
    chrono::ChVector3d GetRearWheelLocation() const { return {-0.55, 0, -0.45}; }
    // La forcella ha il proprio centro nel mozzo anteriore.
    chrono::ChVector3d GetFrontWheelLocation() const { return {0, 0, 0}; }
    chrono::ChVector3d GetPos() const;
    chrono::ChQuaterniond GetRot() const;
    double GetRoll() const;
    double GetPitch() const;
    double GetYaw() const;

  private:
    std::shared_ptr<chrono::ChBody> m_frameBody;
    std::shared_ptr<chrono::ChBody> m_steeringBody;
    std::shared_ptr<chrono::ChLinkMotorRotationAngle> m_steeringMotor;
    double m_maxSteerAngle = 45.0 * chrono::CH_DEG_TO_RAD;

    // Inclinazione del cannotto rispetto alla verticale.
    double m_casterAngle = 18.0 * chrono::CH_DEG_TO_RAD;

    chrono::utils::ChControllerPID m_rollPID;
    double m_maxRollTorque = 500.0; // Nm: limite provvisorio da tarare
};
}  // namespace Bicycle
#endif
