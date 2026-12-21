#pragma once

#include "ChBicycleRider.h"
#include "chrono/functions/ChFunctionPositionSetpoint.h"

namespace Bicycle {

class ChBicycleRiderEquivalent : public ChBicycleRider {
  public:
    void Initialize(std::shared_ptr<chrono::ChSystem> system,
                    std::shared_ptr<chrono::ChBody> support, const std::string& riderFile) override;
    void UpdatePose(const std::vector<chrono::ChFramed>& poses) override;
    void Synchronize(double time) override { m_time = time; }
    void SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot) override;
    void ResetReference() override;
    chrono::ChVector3d GetPos() const override { return m_bodies.at(0)->GetPos(); }
    chrono::ChQuaterniond GetRot() const override { return m_bodies.at(0)->GetRot(); }
    const std::vector<std::shared_ptr<chrono::ChBodyAuxRef>>& GetBodies() const override { return m_bodies; }
    chrono::utils::CompositeInertia GetMassProperties() const override;

  protected:
    void InitializeBody(const std::vector<chrono::ChFramed>& poses);
    chrono::utils::CompositeInertia ComputeProperties(const std::vector<chrono::ChFramed>& poses) const;
    std::shared_ptr<chrono::ChSystem> m_system;
    std::shared_ptr<chrono::ChBody> m_support;
    std::vector<std::shared_ptr<chrono::ChBodyAuxRef>> m_bodies;
    std::vector<double> m_masses;
    std::vector<chrono::ChMatrix33d> m_inertias;
    chrono::ChVector3d m_initialCom;
    chrono::ChVector3d m_targetCom;
    double m_time = 0;
    std::shared_ptr<chrono::ChFunctionPositionSetpoint> m_motion;
};

// The historical Lateral selector now follows the COM along all three axes.
class ChBicycleRiderLateral final : public ChBicycleRiderEquivalent {
  public:
    void InitializeJoints(const std::vector<chrono::ChFramed>& poses) override;
    void Advance() override;
};

class ChBicycleRiderFixed final : public ChBicycleRiderEquivalent {
  public:
    void InitializeJoints(const std::vector<chrono::ChFramed>& poses) override;
    void UpdatePose(const std::vector<chrono::ChFramed>&) override {}
    void Advance() override {}
};
}
