#ifndef RIRDERTEST_H
#define RIRDERTEST_H

#include "BicycleRider.h"
#include "RiderTestSupport.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystem.h"
#include "chrono_vehicle/ChTerrain.h"

namespace Bicycle {
// Bicicletta completa: il telaio contiene anche la forcella.
class RiderTest {
  public:
    void Initialize(std::shared_ptr<chrono::ChSystem> system,
                    const chrono::ChVector3d& startPos,
                    const chrono::ChQuaterniond& startRot,
                    double step_size);
    void InitializeJoints(const std::vector<chrono::ChFramed>& initialPoses);
    void Synchronize(double time, const chrono::vehicle::ChTerrain& terrain);
    void Advance(double step_size);
    void SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot);
	void UpdatePose(const std::vector<chrono::ChFramed>& poses);
    void UpdateSupportPose(const chrono::ChFramed& pose);
    void ResetReference();

    chrono::ChVector3d GetPos() const { return m_support->GetBody()->GetPos();}
    chrono::ChQuaterniond GetRot() const { return m_support->GetBody()->GetRot();}
    std::shared_ptr<chrono::ChBody> GetSupport() const { return m_support->GetBody();}
	std::shared_ptr<BicycleRider> GetRider() const { return m_rider; }

  private:
	std::shared_ptr<BicycleRider> m_rider;
    std::shared_ptr<RiderTestSupport> m_support;
};
}  // namespace Bicycle
#endif
