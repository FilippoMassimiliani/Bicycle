#include "SimulationSetup.h"
#include <algorithm>
#include <memory>

#include "Common/Terrain.h"
#include "Common/utils/Diag.h"
#include "chrono/core/ChGlobal.h"
#include "chrono/core/ChBezierCurve.h"
#include "chrono_vehicle/utils/ChUtilsJson.h"
#include "chrono/functions/ChFunctionRotationSQUAD.h"
#include "chrono/timestepper/ChAssemblyAnalysis.h"
#include "chrono/timestepper/ChTimestepper.h"
#include "chrono/collision/ChCollisionModel.h"
#include "chrono/solver/ChDirectSolverLS.h"

using namespace chrono;

namespace {

    // true: telaio comandato dal JSON.
    // false: telaio mosso dalla dinamica.
    constexpr bool useRecordedFrameMotion = true;
    constexpr double motionSampleRateHz = 120.0;
    double motionDuration = 0.0;

    std::vector<ChFramed> initialPoses;
    std::vector<ChFramed> poses;

    std::vector<std::shared_ptr<ChBezierCurve>> comCurves;
    std::vector<std::shared_ptr<ChFunctionRotationSQUAD>> rotationCurves;

    std::shared_ptr<ChBezierCurve> seatPositionCurve;
    std::shared_ptr<ChFunctionRotationSQUAD> seatRotationCurve;

    ChFramed seatInFrame;
    ChFramed initialFramePoseInData;
}

SimStatus simStatus = SimStatus::OFF;
bool resetExecuted = false;
bool resetRequired = false;
bool m_debug = true;
double initSpeed = 3.0;  // m/s

std::shared_ptr<Bicycle::Bicycle> m_bicycle;
std::shared_ptr<Bicycle::BicycleController> m_bicycleController;

ChVector3d initPosition = ChVector3d(0.0, 0.0, 0.470);
ChQuaterniond initRot = ChQuaterniond(QUNIT);

std::shared_ptr<ChSystemSMC> m_system = std::make_shared<ChSystemSMC>();
double step_size = 1e-3;
RealtimeTimer realtime_timer = RealtimeTimer();

void CreateSystem() {
	
	m_system->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
	// Set gravitational acceleration to 9.81 m/s^2 on z-axis (vertical)
	m_system->SetGravitationalAcceleration(ChVector3d(0.0, 0.0, -9.81));
	m_system->SetSolverType(chrono::ChSolver::Type::BARZILAIBORWEIN);
	m_system->GetSolver()->AsIterative()->SetMaxIterations(150);

    auto integrator =std::make_shared<chrono::ChTimestepperEulerImplicit>(m_system.get());
    integrator->SetMaxIters(1);
    integrator->SetAbsTolerances(1e-12);
    m_system->SetTimestepper(integrator);

	ChCollisionModel::SetDefaultSuggestedEnvelope(0);
	ChCollisionModel::SetDefaultSuggestedMargin(0);
	log_printf(L"System Initialized.");

}

void CreateBicycle() {
    m_bicycle = std::make_shared<Bicycle::Bicycle>();
    m_bicycle->Initialize(m_system, initPosition, initRot, step_size);
    seatInFrame = m_bicycle->GetFrame()->GetSeatInFrame();
    const ChFramed initialSeatPoseInData(seatPositionCurve->Eval(0.0),seatRotationCurve->GetQuat(0.0));

    // REF del telaio nel mondo dell'acquisizione.
    initialFramePoseInData =initialSeatPoseInData.TransformLocalToParent(seatInFrame.GetInverse());

    // Pose iniziali dei segmenti nel REF del telaio.
    for (std::size_t i = 0; i < comCurves.size(); ++i) {
        const ChFramed initialPoseInSeat(comCurves[i]->Eval(0.0),rotationCurves[i]->GetQuat(0.0));
        initialPoses.push_back(seatInFrame.TransformLocalToParent(initialPoseInSeat));
    }

    poses = initialPoses;
    m_bicycle->InitializeJoints(initialPoses);
    m_bicycle->GetFrame()->SetMotionEnabled(useRecordedFrameMotion);
}
void CreateController() {
	m_bicycleController = std::make_shared<Bicycle::BicycleController>();
	m_bicycleController->Initialize(m_bicycle);
}

void ResetSimulation() {
    m_bicycle->SetPos(initPosition, initRot);
    m_bicycleController->ResetRollControl();
    m_system->DoAssembly(AssemblyLevel::POSITION, 20);

    for (int i = 0; i < 3; ++i) {
        m_system->DoStepDynamics(step_size);
    }

    m_system->ResetNumSteps();
    m_system->GetTimestepper()->SetTime(0);
    m_system->SetChTime(0);
	m_bicycle->ResetReference();
	poses = initialPoses;
    m_bicycleController->ResetRollControl();
    m_bicycleController->ResetSpeedControl();
    ApplyInitialSpeed();
    currentPosition = m_bicycle->GetPos();
    forwardAxis = m_bicycle->GetRot().GetAxisX();
    tpCount = 0;
    positionOnTrack = 0;
    transponderEmergencyStop = false;
    log_printf(L"Reset completed.");
}
void LoadBicycleMotion() {
    rapidjson::Document riderDocument;
    rapidjson::Document supportDocument;
    chrono::vehicle::ReadFileJSON(chrono::GetChronoDataFile("Bicycle/1_SkeletonData2_chrono_motion.json"),riderDocument);
    chrono::vehicle::ReadFileJSON(chrono::GetChronoDataFile("Bicycle/1_SkeletonData2_chrono_support_motion.json"),supportDocument);

    const auto& comSamples = riderDocument["com_support_m"];
    const auto& rotationSamples = riderDocument["rot_body_to_support_wxyz"];
    const auto& seatPositions = supportDocument["position_world_m"];
    const auto& seatRotations = supportDocument["rotation_support_to_world_wxyz"];

    const auto frameCount = comSamples.Size();
    const auto segmentCount = comSamples[0u].Size();

    motionDuration = static_cast<double>(frameCount - 1) / motionSampleRateHz;

    // Movimento mondiale del riferimento sella.
    std::vector<ChVector3d> seatPositionSamples;
    std::vector<ChQuaterniond> seatRotationSamples;

    for (rapidjson::SizeType k = 0;
        k < seatPositions.Size(); ++k) {
        seatPositionSamples.push_back( chrono::vehicle::ReadVectorJSON(seatPositions[k]));
        seatRotationSamples.push_back( chrono::vehicle::ReadQuaternionJSON(seatRotations[k]));
    }

    seatPositionCurve = std::make_shared<ChBezierCurve>(seatPositionSamples);
    seatRotationCurve = std::make_shared<ChFunctionRotationSQUAD>(seatRotationSamples);

    // Movimento dei segmenti rispetto alla sella.
    for (rapidjson::SizeType i = 0; i < segmentCount; ++i) {
        std::vector<ChVector3d> positions;
        std::vector<ChQuaterniond> rotations;

        for (rapidjson::SizeType k = 0;
            k < frameCount; ++k) {
            positions.push_back(chrono::vehicle::ReadVectorJSON(comSamples[k][i]));
            rotations.push_back(chrono::vehicle::ReadQuaternionJSON(rotationSamples[k][i]));
        }
        comCurves.push_back(std::make_shared<ChBezierCurve>(positions));
        rotationCurves.push_back(std::make_shared<ChFunctionRotationSQUAD>(rotations));
    }
}
void UpdateBicycleMotion(double time) {
    const double u = std::clamp(time / motionDuration, 0.0, 1.0);
    const ChFramed seatPoseInData(seatPositionCurve->Eval(u),seatRotationCurve->GetQuat(u));

    // Sella nel mondo × telaio nella sella.
    const ChFramed framePoseInData = seatPoseInData.TransformLocalToParent(seatInFrame.GetInverse());
    const ChFramed relativeFramePose = initialFramePoseInData.TransformParentToLocal(framePoseInData);
    m_bicycle->UpdateFramePose(relativeFramePose);

    for (std::size_t i = 0; i < poses.size(); ++i) {
        const ChFramed poseInSeat(comCurves[i]->Eval(u),rotationCurves[i]->GetQuat(u));
        poses[i] = seatInFrame.TransformLocalToParent(poseInSeat);
    }

    m_bicycle->UpdateRiderPose(poses);
}
void ApplyInitialSpeed() {
    const auto frame = m_bicycle->GetFrame();
    const auto rider = m_bicycle->GetRider();
    const auto front = m_bicycle->GetFrontWheel();
    const auto rear = m_bicycle->GetRearWheel();
    const double speed = useRecordedFrameMotion ? 0.0 : initSpeed;
    // Velocità globale lungo la direzione longitudinale del telaio.
    const auto velocity = speed * m_bicycle->GetRot().GetAxisX();

    frame->GetFrameBody()->SetLinVel(velocity);
    frame->GetSteeringBody()->SetLinVel(velocity);
    front->GetWheelBody()->SetLinVel(velocity);
    rear->GetWheelBody()->SetLinVel(velocity);

    // Nessuna rotazione iniziale di telaio, forcella e ciclista.
    frame->GetFrameBody()->SetAngVelLocal(chrono::VNULL);
    frame->GetSteeringBody()->SetAngVelLocal(chrono::VNULL);
    for (const auto& body : rider->GetBodies()) {
        body->SetLinVel(velocity);
        body->SetAngVelLocal(VNULL);
    }

    // Rotolamento iniziale delle ruote attorno al loro asse locale +Y.
    const double frontOmega = speed / front->GetTire()->GetRadius();
    const double rearOmega = speed / rear->GetTire()->GetRadius();
    front->GetWheelBody()->SetAngVelLocal( chrono::ChVector3d(0.0, frontOmega, 0.0));
    rear->GetWheelBody()->SetAngVelLocal( chrono::ChVector3d(0.0, rearOmega, 0.0));
    m_system->Update(false);
}
