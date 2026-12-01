#include "SimulationSetup.h"
#include <algorithm>

#include "Common/utils/Diag.h"
#include "Common/Terrain.h"
#include "chrono/collision/ChCollisionModel.h"
#include "chrono/timestepper/ChTimestepper.h"
#include "chrono/solver/ChDirectSolverLS.h"

#include "chrono/core/ChGlobal.h"
#include "chrono_vehicle/utils/ChUtilsJson.h"
#include "chrono/core/ChBezierCurve.h"
#include "chrono/functions/ChFunctionRotationSQUAD.h"


using namespace chrono;

namespace {
std::vector<ChFramed> initialPoses;
std::vector<ChFramed> poses;

std::vector<std::shared_ptr<ChBezierCurve>> comCurves;
std::vector<std::shared_ptr<ChFunctionRotationSQUAD>> rotationCurves;
std::shared_ptr<ChBezierCurve> supportPositionCurve;
std::shared_ptr<ChFunctionRotationSQUAD> supportRotationCurve;
ChFramed initialSupportPoseInData;

// Frequenza dell'acquisizione: da confermare per questo file.
constexpr double motionSampleRateHz = 120.0;
double motionDuration = 0.0;

}
SimStatus simStatus = SimStatus::OFF;
bool resetExecuted = false;
bool resetRequired = false;
bool m_debug = true;

std::shared_ptr<Bicycle::RiderTest> m_riderTest;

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

void CreateRiderTest() {
    m_riderTest = std::make_shared<Bicycle::RiderTest>();
    m_riderTest->Initialize(m_system, initPosition, initRot, step_size);
    m_riderTest->InitializeJoints(initialPoses);
}

void ResetSimulation() {
    m_riderTest->SetPos(initPosition, initRot);
    m_system->DoAssembly(AssemblyLevel::POSITION, 20);

    for (int i = 0; i < 3; ++i) {
        m_system->DoStepDynamics(step_size);
    }

    m_system->ResetNumSteps();
    m_system->GetTimestepper()->SetTime(0);
    m_system->SetChTime(0);
    m_riderTest->ResetReference();
	poses = initialPoses;
	currentPosition = m_riderTest->GetPos();
	forwardAxis = m_riderTest->GetRot().GetAxisX();
    tpCount = 0;
    positionOnTrack = 0;
    transponderEmergencyStop = false;
    log_printf(L"Reset completed.");
}

void LoadRiderMotion() {
    rapidjson::Document document;
    rapidjson::Document supportDocument;
    chrono::vehicle::ReadFileJSON(chrono::GetChronoDataFile("Bicycle/S02_Cycling1_SkeletonData5_chrono_support_motion.json"),supportDocument);
    chrono::vehicle::ReadFileJSON(chrono::GetChronoDataFile("Bicycle/S02_Cycling1_SkeletonData5_chrono_motion.json"),document);

	const auto& supportPositionsJson = supportDocument["position_world_m"];
	const auto& supportRotationsJson = supportDocument["rotation_support_to_world_wxyz"];
    const auto& comSamples = document["com_support_m"];
    const auto& rotationSamples = document["rot_body_to_support_wxyz"];

    const auto frameCount = comSamples.Size();
    const auto segmentCount = comSamples[0u].Size();

    motionDuration = static_cast<double>(frameCount - 1) /motionSampleRateHz;

    std::vector<ChVector3d> supportPositionSamples;
    std::vector<ChQuaterniond> supportRotationSamples;

    for (rapidjson::SizeType k = 0;
        k < supportPositionsJson.Size(); ++k) {

        supportPositionSamples.push_back(
            chrono::vehicle::ReadVectorJSON(
                supportPositionsJson[k]));

        supportRotationSamples.push_back(
            chrono::vehicle::ReadQuaternionJSON(
                supportRotationsJson[k]));
    }

    for (rapidjson::SizeType i = 0; i < segmentCount; ++i) {
        std::vector<ChVector3d> positions;
        std::vector<ChQuaterniond> rotations;

        for (rapidjson::SizeType k = 0; k < frameCount; ++k) {
            positions.push_back(chrono::vehicle::ReadVectorJSON( comSamples[k][i]));
            rotations.push_back(chrono::vehicle::ReadQuaternionJSON(rotationSamples[k][i]));
        }

        comCurves.push_back( std::make_shared<ChBezierCurve>(positions));
        rotationCurves.push_back( std::make_shared<ChFunctionRotationSQUAD>(rotations));
        initialPoses.push_back( ChFramed( comCurves[i]->Eval(0.0),rotationCurves[i]->GetQuat(0.0)));
    }

    supportPositionCurve = std::make_shared<ChBezierCurve>(supportPositionSamples);
    supportRotationCurve = std::make_shared<ChFunctionRotationSQUAD>(supportRotationSamples);
    initialSupportPoseInData = ChFramed(supportPositionCurve->Eval(0.0),supportRotationCurve->GetQuat(0.0));

    poses = initialPoses;
}

void UpdateRiderMotion(double time) {
    const double u = std::clamp(time / motionDuration, 0.0, 1.0);

	const ChFramed supportPoseInData(supportPositionCurve->Eval(u), supportRotationCurve->GetQuat(u));
	const ChFramed relativeSupportPose = initialSupportPoseInData.TransformParentToLocal(supportPoseInData);
    m_riderTest->UpdateSupportPose(relativeSupportPose);

    for (std::size_t i = 0; i < poses.size(); ++i) {
        poses[i] = ChFramed(comCurves[i]->Eval(u),rotationCurves[i]->GetQuat(u));
    }
    m_riderTest->UpdatePose(poses);
}

