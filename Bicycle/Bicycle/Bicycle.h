#ifndef BICYCLE_H
#define BICYCLE_H

#include "BicycleFrame.h"
#include "BicycleWheel.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkTSDA.h"

namespace Bicycle {
// Bicicletta completa: il telaio contiene anche la forcella.
class Bicycle {
  public:
    void Initialize(std::shared_ptr<chrono::ChSystem> system,
                    const chrono::ChVector3d& startPos,
                    const chrono::ChQuaterniond& startRot);
    void Synchronize(double time, const chrono::vehicle::ChTerrain& terrain);
    void Advance(double step_size);
    void UpdateSteering(double steer);
    void SetWheelTorque(double torque);
    void SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot);

    chrono::ChVector3d GetPos() const { return m_frame->GetPos(); }
    chrono::ChQuaterniond GetRot() const { return m_frame->GetRot(); }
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

  private:
    std::shared_ptr<BicycleFrame> m_frame;
    std::shared_ptr<BicycleWheel> m_frontWheel;
    std::shared_ptr<BicycleWheel> m_rearWheel;
	//std::shared_ptr<ChBody> m_riderBody;
	//std::shared_ptr<ChLinkMatePrismatic> m_riderPrismatic;

};
}  // namespace Bicycle
#endif
