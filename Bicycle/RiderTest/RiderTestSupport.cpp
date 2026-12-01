#include "RiderTestSupport.h"

using namespace chrono;

namespace Bicycle {

    void RiderTestSupport::Initialize( std::shared_ptr<ChSystem> system, const ChVector3d& startPos, const ChQuaterniond& startRot) {

        // Riferimento fisso del banco.
        // Coincide inizialmente con il riferimento del supporto mobile.
        m_fixedReferenceBody = std::make_shared<ChBody>();
        m_fixedReferenceBody->SetName("rider_test_fixed_reference");
        m_fixedReferenceBody->SetPos(startPos);
        m_fixedReferenceBody->SetRot(startRot);
        m_fixedReferenceBody->SetFixed(true);
        m_fixedReferenceBody->EnableCollision(false);
        system->AddBody(m_fixedReferenceBody);

        // Supporto mobile al quale si collega il ciclista.
        m_supportBody = std::make_shared<ChBody>();
        m_supportBody->SetName("rider_test_support");
        m_supportBody->SetPos(startPos);
        m_supportBody->SetRot(startRot);
        m_supportBody->SetFixed(false);
        m_supportBody->EnableCollision(false);
        system->AddBody(m_supportBody);

        m_positionFunction = std::make_shared<ChFunctionPositionSetpoint>();
        m_rotationFunction = std::make_shared<ChFunctionRotationSetpoint>();

        ResetReference();

        // Movimento del supporto rispetto al riferimento fisso.
        m_framemotion = std::make_shared<ChLinkMotionImposed>();
        m_framemotion->SetName("support_motion");
        m_framemotion->Initialize( m_supportBody, m_fixedReferenceBody, ChFramed(startPos, startRot));
        m_framemotion->SetPositionFunction(m_positionFunction);
        m_framemotion->SetRotationFunction(m_rotationFunction);
        system->AddLink(m_framemotion);
    }

    void RiderTestSupport::UpdatePose(const ChFramed& pose) { m_pose = pose; }
    void RiderTestSupport::Synchronize(double time) { m_time = time; }
     
    void RiderTestSupport::Advance() {
        m_positionFunction->SetSetpoint( m_pose.GetPos(), m_time);
        m_rotationFunction->SetSetpoint( m_pose.GetRot(), m_time);
    }

    void RiderTestSupport::SetPos(const ChVector3d& pos,const ChQuaterniond& rot) {

        // Ricolloca il banco nella posa iniziale desiderata.
        m_fixedReferenceBody->SetPos(pos);
        m_fixedReferenceBody->SetRot(rot);

        m_supportBody->SetPos(pos);
        m_supportBody->SetRot(rot);
        m_supportBody->ForceToRest();
        m_supportBody->EmptyAccumulators();

        ResetReference();
    }

    void RiderTestSupport::ResetReference() {
        m_time = m_supportBody->GetSystem()->GetChTime();
        // Nessuno spostamento rispetto alla posa iniziale del banco.
        m_pose = ChFramed(VNULL, QUNIT);
        m_positionFunction->Reset(m_time);
        m_rotationFunction->Reset(m_time);
    }

}  // namespace Bicycle