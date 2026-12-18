#include "Visualization.h"
#include "SimulationSetup.h"
#include "Common/utils/Diag.h"

#include <memory>
#include "chrono_irrlicht/ChVisualSystemIrrlicht.h"
#include <chrono>
#include <cmath>
#include <stdexcept>
#include "chrono_vehicle/utils/ChUtilsJSON.h"
#include "chrono/core/ChGlobal.h"
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"

using namespace chrono;

namespace Bicycle {
ChVisualSystem::Type vis_type = ChVisualSystem::Type::IRRLICHT;
namespace {
std::unique_ptr<irrlicht::ChVisualSystemIrrlicht> vis;
std::chrono::steady_clock::time_point nextRenderTime;
void AddTube(const std::shared_ptr<ChBody>& body, const ChVector3d& a, const ChVector3d& b,
             double radius, const ChColor& color) {
    ChLineSegment segment(a, b);
    auto shape = std::make_shared<ChVisualShapeCylinder>(radius, segment.GetLength());
    shape->SetColor(color);
    body->AddVisualShape(shape, segment.GetFrame());
}

void AddWheelVisuals(const BicycleWheel& wheel) {
    const auto body = wheel.GetWheelBody();
    const double radius = wheel.GetTire()->GetRadius();
    const double halfWidth = wheel.GetTire()->GetWidth() / 2.0;
    const double centerRadius = radius - halfWidth;
    auto mesh = std::make_shared<ChTriangleMeshConnected>();
    // Toro attorno all'asse Y: pneumatico cavo, senza file di mesh esterni.
    const auto point = [=](double theta, double phi) {
        const double r = centerRadius + halfWidth * std::cos(phi);
        return ChVector3d(r * std::cos(theta), halfWidth * std::sin(phi), r * std::sin(theta));
    };
    constexpr int segments = 64;
    constexpr int sides = 12;
    for (int i = 0; i < segments; ++i) {
        for (int j = 0; j < sides; ++j) {
            const double t0 = CH_2PI * i / segments;
            const double t1 = CH_2PI * (i + 1) / segments;
            const double p0 = CH_2PI * j / sides;
            const double p1 = CH_2PI * (j + 1) / sides;
            const auto a = point(t0, p0);
            const auto b = point(t1, p0);
            const auto c = point(t1, p1);
            const auto d = point(t0, p1);
            mesh->AddTriangle(a, c, b);
            mesh->AddTriangle(a, d, c);
        }
    }
    auto tireShape = std::make_shared<ChVisualShapeTriangleMesh>();
    tireShape->SetMesh(mesh);
    tireShape->SetColor(ChColor(0.09f, 0.10f, 0.12f));
    tireShape->SetMutable(false);
    body->AddVisualShape(tireShape);

    const ChColor metal(0.65f, 0.70f, 0.75f);
    const double rimRadius = radius - 2 * halfWidth;
    for (int i = 0; i < 32; ++i) {
        const double a = CH_2PI * i / 32;
        const double b = CH_2PI * (i + 1) / 32;
        AddTube(body, ChVector3d(rimRadius * std::cos(a), 0, rimRadius * std::sin(a)),
                ChVector3d(rimRadius * std::cos(b), 0, rimRadius * std::sin(b)), 0.006, metal);
        if (i % 2 == 0)
            AddTube(body, VNULL, ChVector3d(rimRadius * std::cos(a), 0, rimRadius * std::sin(a)),
                    0.0025, metal);
    }
    AddTube(body, ChVector3d(0, -0.045, 0), ChVector3d(0, 0.045, 0), 0.025, metal);
}

void AddRiderVisuals(const ChBicycleRider& rider) {
    for (const auto& body : rider.GetBodies()) {
        const double mass = body->GetMass();
        const auto inertia = body->GetInertiaXX();

        // Cilindro equivalente con asse longitudinale Z.
        // Le dimensioni servono soltanto alla visualizzazione.
        const double radius =
            std::sqrt(2.0 * inertia.z() / mass);

        const double length =
            std::sqrt(
                12.0 * inertia.x() / mass -
                3.0 * radius * radius);

        auto shape =
            std::make_shared<ChVisualShapeCylinder>(radius, length);

        ChColor color(0.65f, 0.65f, 0.70f);

        if (body->GetName().find("left_") == 0) {
            color = ChColor(0.15f, 0.45f, 0.85f);
        }
        else if (body->GetName().find("right_") == 0) {
            color = ChColor(0.90f, 0.40f, 0.15f);
        }

        shape->SetColor(color);

        // Forma centrata nel REF del segmento, coincidente con il COM.
        // Il cilindro segue posizione e orientamento del corpo.
        body->AddVisualShape(shape);
    }
}

void AddBicycleVisuals(const BicycleFrame& frame, const BicycleWheel& front, const BicycleWheel& rear) {
	const auto filename = GetChronoDataFile("Bicycle/Bicycle_Frame.json");
    rapidjson::Document document;
	chrono::vehicle::ReadFileJSON(filename, document);
	const auto& visual = document["visualization"];
	const auto& frameVisual = visual["frame"];
	const auto& forkVisual = visual["fork"];

    const auto crank = chrono::vehicle::ReadVectorJSON(frameVisual["bottom_bracket_in_frame_m"]);
    const auto seatTubeTop = chrono::vehicle::ReadVectorJSON(frameVisual["seat_tube_top_in_frame_m"]);
    const auto saddleCenter = chrono::vehicle::ReadVectorJSON(frameVisual["saddle_center_in_frame_m"]);
    const auto saddleDimensions = chrono::vehicle::ReadVectorJSON(frameVisual["saddle_dimensions_m"]);

    const double rearStayRadius =frameVisual["rear_stay_radius_m"].GetDouble();
    const double mainTubeRadius = frameVisual["main_tube_radius_m"].GetDouble();
    const double headTubeRadius =frameVisual["head_tube_radius_m"].GetDouble();
    const double seatpostRadius =frameVisual["seatpost_radius_m"].GetDouble();
    const double headTopZ = forkVisual["head_top_z_m"].GetDouble();
    const double bladeOffsetY = forkVisual["blade_offset_y_m"].GetDouble();
    const double bladeTopZ = forkVisual["blade_top_z_m"].GetDouble();
    const double bladeRadius = forkVisual["blade_radius_m"].GetDouble();
    const double steererTopZ = forkVisual["steerer_top_z_m"].GetDouble();
    const double steererRadius = forkVisual["steerer_radius_m"].GetDouble();
    const double stemLength = forkVisual["stem_length_m"].GetDouble();
    const double stemRadius = forkVisual["stem_radius_m"].GetDouble();
    const double handlebarWidth = forkVisual["handlebar_width_m"].GetDouble();
    const double handlebarRadius = forkVisual["handlebar_radius_m"].GetDouble();

    const auto body = frame.GetFrameBody();
	const auto fork = frame.GetSteeringBody();
    const auto rearAxle = frame.GetRearWheelLocation();
    const auto frontAxleInFork = frame.GetFrontWheelLocation();
    const auto pivotInFork = frame.GetSteeringPivotInFork();
    const auto forkPointInFrame = [&](const ChVector3d& point) {
        return body->GetFrameRefToAbs().TransformPointParentToLocal(
            fork->GetFrameRefToAbs().TransformPointLocalToParent(point));
        };
    const auto pivot = forkPointInFrame(pivotInFork);
    const auto head = forkPointInFrame(ChVector3d(0, 0, headTopZ));

    // Sostituzione della scatola visiva: masse, inerzie e collisioni sono invariate.
    if (body->GetVisualModel()) body->GetVisualModel()->Clear();
    const ChColor blue(0.08f, 0.38f, 0.78f);
    const ChColor dark(0.12f, 0.14f, 0.18f);

    AddTube(body, rearAxle, crank, rearStayRadius, blue);
    AddTube(body, rearAxle, seatTubeTop, rearStayRadius, blue);
    AddTube(body, crank, seatTubeTop, mainTubeRadius, blue);
    AddTube(body, seatTubeTop, head, mainTubeRadius, blue);
    AddTube(body, crank, head, mainTubeRadius, blue);
    AddTube(body, head, pivot, headTubeRadius, blue);

    auto seat = std::make_shared<ChVisualShapeBox>(saddleDimensions.x(),saddleDimensions.y(),saddleDimensions.z());

    seat->SetColor(dark);
    body->AddVisualShape(seat, ChFramed(saddleCenter));
    AddTube(body, seatTubeTop, saddleCenter, seatpostRadius, dark);

    // Geometria solidale al REF della forcella.
    for (double y : {-bladeOffsetY, bladeOffsetY}) {
        const auto bladeBottom =frontAxleInFork + ChVector3d(0, y, 0);
        const ChVector3d bladeTop(0, y, bladeTopZ);
        AddTube(fork, bladeBottom, bladeTop, bladeRadius, dark);
    }
    const ChVector3d steererTop(0, 0, steererTopZ);
    AddTube(fork, pivotInFork, steererTop, steererRadius, dark);
    // Attacco manubrio lungo X della forcella.
    const ChVector3d handlebarCenter(stemLength, 0, steererTopZ);
    AddTube(fork, steererTop, handlebarCenter, stemRadius, dark);
    const ChVector3d halfHandlebar(0, handlebarWidth / 2.0, 0);
    AddTube(fork,handlebarCenter - halfHandlebar,handlebarCenter + halfHandlebar,handlebarRadius,dark);
    AddWheelVisuals(front);
    AddWheelVisuals(rear);
}
}  // namespace

void CreateVisualization() {
    if (vis_type != ChVisualSystem::Type::IRRLICHT) return;
    auto& bicycle = *m_bicycle;
    AddBicycleVisuals(*bicycle.GetFrame(), *bicycle.GetFrontWheel(), *bicycle.GetRearWheel());
    AddRiderVisuals(*bicycle.GetRider());
    vis = std::make_unique<irrlicht::ChVisualSystemIrrlicht>();
    vis->AttachSystem(m_system.get());
    vis->SetDriverType(irr::video::EDT_OPENGL);
    vis->SetWindowSize(1280, 800);
    vis->SetWindowTitle("Bicycle - modello minimo");
    vis->SetCameraVertical(CameraVerticalDir::Z);
    vis->Initialize();
    // numero di intervalli 200 distanza tra le linee: 1 metro
    vis->AddGrid(1.0, 1.0, 500, 500,chrono::ChCoordsys<>(chrono::ChVector3d(0, 0, 0.01),chrono::QUNIT),chrono::ChColor(0.25f, 0.25f, 0.25f));
    if (!vis->GetDevice()) throw std::runtime_error("Impossibile inizializzare Irrlicht");
    vis->AddTypicalLights();
    vis->AddCamera(bicycle.GetPos() + ChVector3d(-2.8, 0.0, 1.8), bicycle.GetPos());
    nextRenderTime = std::chrono::steady_clock::now();
    log_printf(L"Visualization created.");
}

bool UpdateVisualization() {
    if (vis_type != ChVisualSystem::Type::IRRLICHT || !vis) return true;
    if (!vis->Run()) return false;
    const auto now = std::chrono::steady_clock::now();
    if (now < nextRenderTime) return true;
    nextRenderTime = now + std::chrono::microseconds(16667);
    const auto& bicycle = *m_bicycle;
    // Camera solidale alla direzione del telaio, centrata sulla bicicletta.
    const auto target = bicycle.GetPos();
    vis->SetCameraPosition(target + bicycle.GetRot().Rotate(ChVector3d(-2.8, 0.0, 1.8)));
    vis->SetCameraTarget(target);
    vis->BeginScene(true, true, ChColor(0.82f, 0.88f, 0.94f));
    vis->Render();
    vis->EndScene();
    return true;
}
}  // namespace Bicycle
