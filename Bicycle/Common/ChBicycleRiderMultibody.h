#ifndef CH_BICYCLE_RIDER_MULTIBODY_H
#define CH_BICYCLE_RIDER_MULTIBODY_H

#include "ChBicycleRider.h"
#include <memory>
#include <string>
#include <vector>

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/functions/ChFunctionPositionSetpoint.h"
#include "chrono/functions/ChFunctionRotationSetpoint.h"
#include "chrono/utils/ChCompositeInertia.h"


namespace Bicycle {
    // Corpo del rider
    class ChBicycleRiderMultibody : public ChBicycleRider {
    public:
        void Initialize(std::shared_ptr<chrono::ChSystem> system, std::shared_ptr<chrono::ChBody> support, const std::string& riderFile);
		void InitializeJoints(const std::vector<chrono::ChFramed>& initialPoses);
        void UpdatePose(const std::vector<chrono::ChFramed>& poses);
        // measuredComY: coordinata Y del COM rispetto al REF del telaio,
        void Synchronize(double time);
		void Advance();
        void SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot);
        void ResetReference();

		//funzioni per il controllo della posizione del rider e del reset

        chrono::ChVector3d GetPos() const;
        chrono::ChQuaterniond GetRot() const;
        double GetRoll() const;
        double GetPitch() const;
        double GetYaw() const;

        std::shared_ptr<chrono::ChBodyAuxRef> GetBody(std::size_t index) const {return m_bodies.at(index);}
        const std::vector<std::shared_ptr<chrono::ChBodyAuxRef>>&GetBodies() const {return m_bodies;}
        chrono::utils::CompositeInertia GetMassProperties() const;

    private:
        void LoadRiderConfig(const std::string& filename);
        std::shared_ptr<chrono::ChSystem> m_system;
        std::shared_ptr<chrono::ChBody> m_support;
        std::vector<std::shared_ptr<chrono::ChBodyAuxRef>> m_bodies;
        std::shared_ptr<chrono::ChBodyAuxRef> m_pelvis;
        std::vector<chrono::ChFramed> m_initialPoses;
        std::vector<chrono::ChFramed> m_poses;
        std::vector<int> m_parentIndices;
        std::vector<chrono::ChFramed> m_jointInParentRef;
        std::vector<std::shared_ptr<chrono::ChFunctionPositionSetpoint>> m_positionFunctions;
        std::vector<std::shared_ptr<chrono::ChFunctionRotationSetpoint>> m_rotationFunctions;
        double m_time = 0.0;
    };
}  // namespace Bicycle
#endif
