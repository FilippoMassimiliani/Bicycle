#ifndef BICYCLE_H
#define BICYCLE_H

#include <string>
#include "BicycleFrame.h"
#include "BicycleWheel.h"
#include "BicycleRider.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono_vehicle/utils/ChSpeedController.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChBodyAuxRef.h"

namespace Bicycle {
// Bicicletta completa: il telaio contiene anche la forcella.
class Bicycle {
  public:
    void Initialize(std::shared_ptr<chrono::ChSystem> system,
                    const chrono::ChVector3d& startPos,
                    const chrono::ChQuaterniond& startRot,
                    double step_size);
    void Synchronize(double time, const chrono::vehicle::ChTerrain& terrain);
    void Advance(double step_size);
    void UpdateSteering(double steer);
    void UpdateCom(double comY);
    void SetWheelTorque(double torque);
    void SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot);
    void SetTargetSpeed(double speed);
	void UpdateSpeedControl(double time, double step);
	void ResetSpeedControl();

    chrono::ChVector3d GetPos() const { return m_frame->GetPos(); }
    chrono::ChQuaterniond GetRot() const { return m_frame->GetRot(); }
    // Velocita longitudinale del telaio in m/s, positiva in avanti.
    double GetSpeed() const {
        const auto body = m_frame->GetFrameBody();
        return chrono::Vdot(body->GetLinVel(), body->GetRot().GetAxisX());
    }
    double GetRoll() const { return m_frame->GetRoll(); }
    double GetPitch() const { return m_frame->GetPitch(); }
    double GetYaw() const { return m_frame->GetYaw(); }
    double GetSteerAngle() const { return m_frame->GetSteerAngle(); }
    double GetWheelTorque() const { return m_rearWheel->GetWheelTorque(); }
    double GetChTime() const { return m_frame->GetFrameBody()->GetSystem()->GetChTime(); }
    double GetFrontWheelAngularSpeed() const { return m_frontWheel->GetAngularSpeed(); }
    double GetRearWheelAngularSpeed() const { return m_rearWheel->GetAngularSpeed(); }
    chrono::vehicle::TerrainForce GetFrontTireForce() const { return m_frontWheel->GetTire()->ReportTireForce(nullptr); }
    chrono::vehicle::TerrainForce GetRearTireForce() const { return m_rearWheel->GetTire()->ReportTireForce(nullptr); }
    // Accesso ai componenti per la costruzione della sola geometria visuale.
    std::shared_ptr<BicycleFrame> GetFrame() const { return m_frame; }
    std::shared_ptr<BicycleWheel> GetFrontWheel() const { return m_frontWheel; }
    std::shared_ptr<BicycleWheel> GetRearWheel() const { return m_rearWheel; }
	std::shared_ptr<BicycleRider> GetRider() const { return m_rider; }

  private:
    std::shared_ptr<BicycleFrame> m_frame;
    std::shared_ptr<BicycleWheel> m_frontWheel;
    std::shared_ptr<BicycleWheel> m_rearWheel;
	std::shared_ptr<BicycleRider> m_rider;
	chrono::vehicle::ChSpeedController m_speedController;
	double m_targetSpeed = 0.0;  // m/s
	double m_maxDriveTorque = 50.0;  // Nm, limite provvisorio da tarare
	double m_maxBrakeTorque = 100.0;  // Nm, limite provvisorio da tarare


};
}  // namespace Bicycle
#endif
