#ifndef BICYCLE_H
#define BICYCLE_H

#include "BicycleFrame.h"
#include "BicycleWheel.h"
#include "Common/ChBicycleRider.h"
#include <vector>
#include "chrono/physics/ChBody.h"

namespace Bicycle {
// Bicicletta completa: il telaio contiene anche la forcella.
class Bicycle {
  public:
    void Initialize(std::shared_ptr<chrono::ChSystem> system,
                    const chrono::ChVector3d& startPos,
                    const chrono::ChQuaterniond& startRot,
                    double step_size, 
                    int rearWheelMode,
                    int steeringMode,
                    RiderModel riderModel = RiderModel::Multibody);
	void InitializeJoints(const std::vector<chrono::ChFramed>& initialPoses);
    void Synchronize(double time, const chrono::vehicle::ChTerrain& terrain);
    void Advance(double step_size);
    void UpdateSteering(double steer);
    void UpdateRearWheelAngle(double angle);
	void UpdateRiderPose(const std::vector<chrono::ChFramed>& poses);
    void SetWheelTorque(double torque);
	void SetRollTorque(double torque);
    void SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot);
    void ResetReference();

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
	std::shared_ptr<ChBicycleRider> GetRider() const { return m_rider; }

  private:
    std::shared_ptr<BicycleFrame> m_frame;
    std::shared_ptr<BicycleWheel> m_frontWheel;
    std::shared_ptr<BicycleWheel> m_rearWheel;
	std::shared_ptr<ChBicycleRider> m_rider;
};
}  // namespace Bicycle
#endif
