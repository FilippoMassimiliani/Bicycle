#ifndef RIDERTEST_SUPPORT_H
#define RIDERTEST_SUPPORT_H

#include <memory>

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/physics/ChLinkMotionImposed.h"
#include "chrono/functions/ChFunctionPositionSetpoint.h"
#include "chrono/functions/ChFunctionRotationSetpoint.h"

namespace Bicycle {

    class RiderTestSupport {
    public:
        void Initialize( std::shared_ptr<chrono::ChSystem> system, const chrono::ChVector3d& startPos,const chrono::ChQuaterniond& startRot);
        // Posa relativa alla posa iniziale del supporto.
        void UpdatePose(const chrono::ChFramed& pose);
        void Synchronize(double time);
        void Advance();
        void SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot);
        void ResetReference();
        std::shared_ptr<chrono::ChBody> GetBody() const { return m_supportBody;}

    private:
        std::shared_ptr<chrono::ChBody> m_fixedReferenceBody;
        std::shared_ptr<chrono::ChBody> m_supportBody;
        std::shared_ptr<chrono::ChLinkMotionImposed> m_framemotion;
        std::shared_ptr<chrono::ChFunctionPositionSetpoint> m_positionFunction;
        std::shared_ptr<chrono::ChFunctionRotationSetpoint> m_rotationFunction;
        chrono::ChFramed m_pose{ chrono::VNULL, chrono::QUNIT };
        double m_time = 0.0;
    };

}  // namespace Bicycle

#endif