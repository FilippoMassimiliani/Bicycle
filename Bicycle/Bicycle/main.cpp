#include "Telemetry.h"
#include "SimulationSetup.h"
#include "Common/Terrain.h"
#include "Visualization.h"
#include "Common/utils/Diag.h"
#include "Common/SharedMemory.h"
#include "IO_Struct.h"

#include <Windows.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace chrono;
using Bicycle::Telemetry;

bool pause = true;

void SimLoop(std::shared_ptr<Bicycle::Bicycle> bicycle,
             double& step_size) {
    const double time = m_system->GetChTime();
    m_terrain->Synchronize(time);
    bicycle->Synchronize(time, *m_terrain);
    m_bicycleController->SetTargetRoll(targetRoll);
    m_bicycleController->UpdateRollControl(time);
    bicycle->Advance(step_size);
    currentPosition = bicycle->GetPos();
    forwardAxis = bicycle->GetRot().GetAxisX();
    AdvanceTerrain();
    m_terrain->Advance(step_size);

    // Perform the integration step.
    //m_system->ForceUpdate();
    m_system->DoStepDynamics(step_size);

    const auto position = bicycle->GetPos();
    if (transponderEmergencyStop && simStatus == SimStatus::RUNNING) {
        simStatus = SimStatus::SAFETY_STOP;
        log_printf(L"Safety stop enabled.");
    }
}

void WriteHeader(std::ofstream& file) {
    file << "time,x,y,z,speed"
        << ",roll_deg,pitch_deg,yaw_deg"
        << ",inputSteer,outputSteer"
        << ",rear_torque,steer_torque"
        << ",front_omega_deg_s,rear_omega_deg_s"
        << ",rider_com_x_frame_m,rider_com_y_frame_m,rider_com_z_frame_m"
        << ",front_slip_angle_deg"
        << ",front_camber_deg"
        << ",front_longitudinal_slip"
        << ",front_Fx,front_Fy,front_Fz"
        << ",rear_slip_angle_deg"
        << ",rear_camber_deg"
        << ",rear_longitudinal_slip" 
        << ",rear_Fx,rear_Fy,rear_Fz"
        << ",rider_Ixx_com_frame_kg_m2"
        << ",rider_Iyy_com_frame_kg_m2"
        << ",rider_Izz_com_frame_kg_m2"
        << ",rider_Ixy_com_frame_kg_m2"
        << ",rider_Ixz_com_frame_kg_m2"
        << ",rider_Iyz_com_frame_kg_m2"
        << ",correctorTorque"
        << ",Targetrolldeg"
        << '\n';
}

void WriteData(std::ofstream& file, ChronoOutputStruct& output) {
    file << output.time << ','
        << output.position.x() << ','
        << output.position.y() << ','
        << output.position.z() << ','
        << output.speed << ','
        << output.roll * chrono::CH_RAD_TO_DEG << ','
        << output.pitch * chrono::CH_RAD_TO_DEG << ','
        << output.yaw * chrono::CH_RAD_TO_DEG << ','
        << output.inputSteer << ','
        << output.outputSteer << ','
        << output.rearTorque << ','
        << output.SteerTorque << ','
        << output.frontOmega * chrono::CH_RAD_TO_DEG << ','
        << output.rearOmega * chrono::CH_RAD_TO_DEG << ','
        << output.riderComInFrame.x() << ','
        << output.riderComInFrame.y() << ','
        << output.riderComInFrame.z() << ','
        << output.frontSlipAngle << ','
        << output.frontCamber << ','
        << output.frontLongitudinalSlip << ','
        << output.frontFx << ','
        << output.frontFy << ','
        << output.frontFz << ','
        << output.rearSlipAngle << ','
        << output.rearCamber << ','
        << output.rearLongitudinalSlip << ','
        << output.rearFx << ','
        << output.rearFy << ','
        << output.rearFz << ','
        << output.riderIxxComFrame << ','
        << output.riderIyyComFrame << ','
        << output.riderIzzComFrame << ','
        << output.riderIxyComFrame << ','
        << output.riderIxzComFrame << ','
        << output.riderIyzComFrame << ','
        << output.correctorTorque << ','
        << targetRoll * chrono::CH_RAD_TO_DEG
        << '\n';
}
void printHelp(const char* programName) {
    std::cout << "Usage: " << programName << " [options]\n\n"
        << "Options:\n"
        << "  --debug <true|false>  Enable or disable debug\n"
        << "  --WheelMode <0|1>     Set wheel mode\n"
        << "  --SteeringMode <0|1>  Set steering mode\n"
        << "  --RollMode <0|1>      Set roll mode\n"
		<< "  --RiderModel <Multibody|Fixed|Lateral>  Set rider model\n"
        << "  --help, -h           Show this help message\n";
}
int main(int argc, char* argv[]) {

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];

        if (arg == "--help" || arg == "-h") {
            printHelp(argv[0]);
            return 0;
        }

        if (arg != "--debug" &&
            arg != "--WheelMode" &&
            arg != "--SteeringMode" &&
            arg != "--RollMode" &&
            arg != "--RiderModel") {
            std::cerr << "Unknown argument: " << arg << '\n';
            return 1;
        }

        if (i + 1 >= argc) {
            std::cerr << "Missing value for " << arg << '\n';
            return 1;
        }

        std::string value = argv[++i];

        if (arg == "--debug") {
            if (value != "true" && value != "false") {
                std::cerr << "Invalid value for --debug: "
                    << value << '\n';
                return 1;
            }

            m_debug = (value == "true");
		}
		else if (arg == "--RiderModel") {
			if (value != "Multibody" && value != "Fixed" && value != "Lateral") {
				std::cerr << "Invalid value for --RiderModel: "
					<< value << '\n';
				return 1;
			}

			if (value == "Fixed") riderModel = Bicycle::RiderModel::Fixed;
			else if (value == "Lateral") riderModel = Bicycle::RiderModel::Lateral;
			else
			    riderModel = Bicycle::RiderModel::Multibody;
		}
        else {
            if (value != "0" && value != "1") {
                std::cerr << "Invalid value for " << arg
                    << ": " << value << '\n';
                return 1;
            }

            int mode = std::stoi(value);

            if (arg == "--WheelMode")
                rearWheelMode = mode;
            else if (arg == "--SteeringMode")
                steeringMode = mode;
            else if (arg == "--RollMode")
                rollReferenceMode = mode;
        }
    }
    std::cout << "\n========== Loaded Configuration ==========\n"
        << "Debug        : " << std::boolalpha << m_debug << '\n'
        << "WheelMode    : " << rearWheelMode << '\n'
        << "SteeringMode : " << steeringMode << '\n'
        << "RollMode     : " << rollReferenceMode << '\n'
        << "RiderModel   : ";

    switch (riderModel) {
    case Bicycle::RiderModel::Multibody:
        std::cout << "Multibody";
        break;

    case Bicycle::RiderModel::Fixed:
        std::cout << "Fixed";
        break;

    case Bicycle::RiderModel::Lateral:
        std::cout << "Lateral";
        break;

    default:
        std::cout << "Unknown";
        break;
    }

    std::cout << "\n==========================================\n\n" << std::noboolalpha;
    auto exePath = osGetModuleFullPath();
    auto exeDir = osGetDirPath(exePath);
    auto baseDir = osCombinePath(exeDir, L"..\\");
    osSetCurrentDir(exeDir);
    std::replace(baseDir.begin(), baseDir.end(), L'\\', L'/');
    if (!ends_with(baseDir, L'/')) baseDir.append(L"/");

    // Frequency file statistics.
    std::ofstream file_times;
    std::ofstream out_file;
    if (m_debug) {
        Bicycle::vis_type = ChVisualSystem::Type::IRRLICHT;
        file_times.open("Execution_times.txt");
        out_file.open("Out.txt");
        WriteHeader(out_file);
    } else {
        Bicycle::vis_type = ChVisualSystem::Type::NONE;
    }

    const std::wstring logPath = baseDir + L"chrono.log";
    log_set_file(logPath.c_str(), true);

    // Memoria condivisa di output, dati statici e input, come nel bob.
    ChronoOutputStruct outputData;
    SharedMemory shm("Local\\ChronoSHM_OUT", 1024);
    uint32_t packetID = 0;

    ChronoStaticDataStruct staticData;
    SharedMemory shmStatic("Local\\ChronoSHM_STATIC", 1024);
    uint32_t staticPacketID = 0;

    ChronoInputStruct inputData;
    SharedMemory shmInput("Local\\ChronoSHM_IN", 1024);
    uint32_t inPacketID = 0;
    uint32_t oldInPacketID = 0;

    // Comandi.
    int command = 0;
    const int NULL_CMD = 0;
    const int PAUSE_CMD = 1;
    const int RUNNING_CMD = 2;
    const int RESET_CMD = -1;
    const int EXIT_CMD = -2;

    Telemetry telemetry = Telemetry();

    // 1 - Create a Chrono physical system.
    CreateSystem();
    // 2 - Create a RigidTerrain from Wavefront OBJ files.
    CreateTerrain(m_system);
    LoadBicycleMotion();
    CreateBicycle();
	CreateController();
    Bicycle::CreateVisualization();

    telemetry.GetStaticData(staticData, m_bicycle);
    staticPacketID++;
    shmStatic.write(staticPacketID, staticData);

    double sysTime = 0.0;
    double tempoDiBuioComandi = 0.0;
    double steer = 0.0;
    double torque = 0.0;
    bool realtime = true;
    auto start = std::chrono::high_resolution_clock::now();
    auto end = start;
    std::chrono::microseconds elapsed{0};

    simStatus = SimStatus::PAUSE;
    SimLoop(m_bicycle, step_size);
    SimLoop(m_bicycle, step_size);
    SimLoop(m_bicycle, step_size);
    m_system->ResetNumSteps();
    m_system->GetTimestepper()->SetTime(0);
    m_system->SetChTime(0); 
    m_bicycle->ResetReference();
	UpdateBicycleMotion(0.0);
    m_bicycleController->ResetRollControl();
    m_bicycleController->ResetSpeedControl();
    ApplyInitialSpeed();
    telemetry.GetTelemetry(outputData, m_bicycle);
    realtime_timer.EnableRealtime(true);

    while (command != EXIT_CMD) {
        // Lettura shared memory controller.
        if (shmInput.read(inPacketID, inputData) && (oldInPacketID != inPacketID || inPacketID == 0)) {
            oldInPacketID = inPacketID;
            command = inputData.cmd;
            switch (command) {
                case NULL_CMD:
                    break;
                case PAUSE_CMD:
                    if (simStatus != SimStatus::PAUSE) {
                        simStatus = SimStatus::PAUSE;
                        pause = true;
                        resetExecuted = false;
                        log_printf(L"SimStatus = PAUSE");
                    }
                    break;
                case RUNNING_CMD:
                    if (simStatus == SimStatus::PAUSE) {
                        simStatus = SimStatus::RUNNING;
                        pause = false;
                        resetExecuted = false;
                        log_printf(L"START. SimStatus = RUNNING");
                    }
                    break;
                case RESET_CMD:
                    if (simStatus != SimStatus::RESET && !resetExecuted) {
                        resetRequired = true;
                        simStatus = SimStatus::RESET;
                        log_printf(L"SimStatus = RESET");
                    }
                    break;
                case EXIT_CMD:
                    simStatus = SimStatus::OFF;
                    log_printf(L"SimStatus = OFF");
                    break;
                default:
                    break;
            }
        }
        if (command == EXIT_CMD) break;

        end = std::chrono::high_resolution_clock::now();
        if (m_debug && simStatus == SimStatus::RUNNING) {
            elapsed = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
            file_times << elapsed.count() << '\n';
            WriteData(out_file, outputData);
        }

        if (!Bicycle::UpdateVisualization()) {
            command = EXIT_CMD;
            simStatus = SimStatus::OFF;
            break;
        }
        start = std::chrono::high_resolution_clock::now();

        // Spin in place to maintain soft real-time.
        realtime_timer.Spin(step_size);

        if (m_debug) {
            if ((GetAsyncKeyState(VK_ESCAPE) & 0x8000) && sysTime > tempoDiBuioComandi + 0.5) {
                command = EXIT_CMD;
                simStatus = SimStatus::OFF;
            }
            if ((GetAsyncKeyState(VK_SPACE) & 0x8000) && sysTime > tempoDiBuioComandi + 0.5) {
                tempoDiBuioComandi = sysTime;
                pause = !pause;
                simStatus = pause ? SimStatus::PAUSE : SimStatus::RUNNING;
                resetExecuted = false;
                log_printf(L"PAUSE");
            }
            if ((GetAsyncKeyState(VK_TAB) & 0x8000) && sysTime > tempoDiBuioComandi + 0.5) {
                tempoDiBuioComandi = sysTime;
                resetRequired = true;
                pause = true;
                simStatus = SimStatus::PAUSE;
                log_printf(L"Reset command.");
            }
            if ((GetAsyncKeyState(VK_CONTROL) & 0x8000) && sysTime > tempoDiBuioComandi + 0.5) {
                tempoDiBuioComandi = sysTime;
                realtime = !realtime;
                realtime_timer.EnableRealtime(realtime);
                log_printf(L"Realtime command.");
            }
            if ((GetAsyncKeyState('E') & 0x8000) && sysTime > tempoDiBuioComandi + 0.02) {
                steer = std::min(1.0, steer + 0.001);
            }
            if ((GetAsyncKeyState('R') & 0x8000) && sysTime > tempoDiBuioComandi + 0.02) {
                steer = std::max(-1.0, steer - 0.001);
            }
            if (!(GetAsyncKeyState('E') & 0x8000) && !(GetAsyncKeyState('R') & 0x8000) &&
                sysTime > tempoDiBuioComandi + 0.02) {
                if (steer > 0.0) steer = std::max(0.0, steer - 0.000);
                else if (steer < 0.0) steer = std::min(0.0, steer + 0.000);
            }
            //m_bicycle->UpdateSteering(steer);
            //m_bicycleController->SetTargetSpeed(0.0);
			//std::cout << "Steer: " << steer << ", Speed: " << m_bicycle->GetSpeed() << std::endl;
            //std::cout << "Steer angle :" << m_bicycle->GetSteerAngle() << std::endl;
        } else {
            steer = inputData.channel[0];
			//torque = inputData.channel[1];
            //m_bicycle->UpdateSteering(steer);
            //m_bicycle->SetWheelTorque(torque);
        }
        if (simStatus == SimStatus::RUNNING) {
            //m_bicycleController->UpdateSpeedControl(m_system->GetChTime(), step_size);
            UpdateBicycleMotion(m_system->GetChTime());

            if (rearWheelMode == 0) {
                m_bicycleController->SetTargetSpeed(targetSpeed);
                m_bicycleController->UpdateSpeedControl( m_system->GetChTime(), step_size);
            }

            SimLoop(m_bicycle, step_size);
        }

        telemetry.GetTelemetry(outputData, m_bicycle);
        outputData.trackPos = positionOnTrack;
		outputData.speed = m_bicycle->GetSpeed();
        outputData.inputSteer = m_bicycle->GetFrame()->GetSteerReference() * chrono::CH_RAD_TO_DEG;;
		outputData.outputSteer = std::atan2(std::sin(m_bicycle->GetSteerAngle()),std::cos(m_bicycle->GetSteerAngle())) * chrono::CH_RAD_TO_DEG;
		outputData.SteerTorque = m_bicycle->GetFrame()->GetSteerTorque();
        const auto riderProperties = m_bicycle->GetRider()->GetMassProperties();
        outputData.riderComInFrame = riderProperties.GetCOM();
        const auto riderInertia = riderProperties.GetInertia();
        outputData.riderIxxComFrame = riderInertia(0, 0);
        outputData.riderIyyComFrame = riderInertia(1, 1);
        outputData.riderIzzComFrame = riderInertia(2, 2);
        outputData.riderIxyComFrame = riderInertia(0, 1);
        outputData.riderIxzComFrame = riderInertia(0, 2);
        outputData.riderIyzComFrame = riderInertia(1, 2);
		outputData.frontSlipAngle = m_bicycle->GetFrontWheel()->GetSlipAngle() * chrono::CH_RAD_TO_DEG;
		outputData.frontCamber = m_bicycle->GetFrontWheel()->GetCamberAngle() * chrono::CH_RAD_TO_DEG;
		outputData.frontLongitudinalSlip = m_bicycle->GetFrontWheel()->GetLongitudinalSlip();
		outputData.frontFx = m_bicycle->GetFrontWheel()->GetTireForceContact().x();
		outputData.frontFy = m_bicycle->GetFrontWheel()->GetTireForceContact().y();
		outputData.frontFz = m_bicycle->GetFrontWheel()->GetTireForceContact().z();
		outputData.rearSlipAngle = m_bicycle->GetRearWheel()->GetSlipAngle() * chrono::CH_RAD_TO_DEG;
		outputData.rearCamber = m_bicycle->GetRearWheel()->GetCamberAngle() * chrono::CH_RAD_TO_DEG;
		outputData.rearLongitudinalSlip = m_bicycle->GetRearWheel()->GetLongitudinalSlip();
		outputData.rearFx = m_bicycle->GetRearWheel()->GetTireForceContact().x();
		outputData.rearFy = m_bicycle->GetRearWheel()->GetTireForceContact().y();
		outputData.rearFz = m_bicycle->GetRearWheel()->GetTireForceContact().z();
        outputData.correctorTorque = m_bicycleController->GetRollTorque();
        shm.write(packetID, outputData);
        packetID++;
        sysTime += step_size;
		if (outputData.time >= 8.0 && m_debug) {
			simStatus = SimStatus::OFF;
			command = EXIT_CMD;
		}

        if (resetRequired) {
            resetRequired = false;
            ResetSimulation();
            steer = 0.0;
            torque = 0.0;
            pause = true;
            simStatus = SimStatus::PAUSE;
            telemetry.GetTelemetry(outputData, m_bicycle);
            telemetry.GetStaticData(staticData, m_bicycle);
            staticPacketID++;
            shmStatic.write(staticPacketID, staticData);
            resetExecuted = true;
        }
    }

    if (m_debug) {
        file_times.close();
        out_file.close();
    }
    log_printf(L"Simulation ended - file closed.");
    return 0;
}
