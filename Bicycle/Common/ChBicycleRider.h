#pragma once

#include <memory>
#include <string>
#include <vector>
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/utils/ChCompositeInertia.h"

namespace Bicycle {

enum class RiderModel { Multibody, Lateral, Fixed };

class ChBicycleRider {
  public:
    virtual ~ChBicycleRider() = default;
    virtual void Initialize(std::shared_ptr<chrono::ChSystem> system,
                            std::shared_ptr<chrono::ChBody> support,
                            const std::string& riderFile) = 0;
    virtual void InitializeJoints(const std::vector<chrono::ChFramed>& poses) = 0;
    virtual void UpdatePose(const std::vector<chrono::ChFramed>& poses) = 0;
    virtual void Synchronize(double time) = 0;
    virtual void Advance() = 0;
    virtual void SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot) = 0;
    virtual void ResetReference() = 0;
    virtual chrono::ChVector3d GetPos() const = 0;
    virtual chrono::ChQuaterniond GetRot() const = 0;
    virtual const std::vector<std::shared_ptr<chrono::ChBodyAuxRef>>& GetBodies() const = 0;
    virtual chrono::utils::CompositeInertia GetMassProperties() const = 0;
    std::shared_ptr<chrono::ChBodyAuxRef> GetBody(std::size_t index) const { return GetBodies().at(index); }
    double GetRoll() const { return GetRot().GetCardanAnglesZYX().y(); }
    double GetPitch() const { return GetRot().GetCardanAnglesZYX().x(); }
    double GetYaw() const { return GetRot().GetCardanAnglesZYX().z(); }
};

std::shared_ptr<ChBicycleRider> CreateBicycleRider(RiderModel model);
}
