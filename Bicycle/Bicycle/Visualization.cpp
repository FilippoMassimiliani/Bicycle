#include "Visualization.h"
#include "SimulationSetup.h"
#include "Common/utils/Diag.h"

#include <memory>
#include "chrono_irrlicht/ChVisualSystemIrrlicht.h"
#include <chrono>
#include <cmath>
#include <stdexcept>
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

void AddBicycleVisuals(const BicycleFrame& frame, const BicycleWheel& front, const BicycleWheel& rear) {
    const auto body = frame.GetFrameBody();
    // Sostituzione della scatola visiva: masse, inerzie e collisioni sono invariate.
    if (body->GetVisualModel()) body->GetVisualModel()->Clear();
    const ChColor blue(0.08f, 0.38f, 0.78f);
    const ChColor dark(0.12f, 0.14f, 0.18f);
    const ChVector3d rearAxle(-0.495, 0.000, -0.144);
    const ChVector3d crank(-0.10, 0, -0.194);
    const ChVector3d saddle(-0.229, 0, 0.289);

    // Centro della scatola che rappresenta la sella.
    const ChVector3d saddleCenter(-0.264, 0, 0.4995);
    const auto fork = frame.GetSteeringBody();

    const auto forkPointInFrame = [&](const ChVector3d& point) {
        return body->GetFrameRefToAbs().TransformPointParentToLocal(
            fork->GetFrameRefToAbs().TransformPointLocalToParent(point));
        };

    const auto pivot = forkPointInFrame(ChVector3d(0, 0, 0.30));
    const auto head = forkPointInFrame(ChVector3d(0, 0, 0.43));
    AddTube(body, rearAxle, crank, 0.018, blue);
    AddTube(body, rearAxle, saddle, 0.018, blue);
    AddTube(body, crank, saddle, 0.025, blue);
    AddTube(body, saddle, head, 0.025, blue);
    AddTube(body, crank, head, 0.025, blue);
    AddTube(body, head, pivot, 0.03, blue);
    auto seat = std::make_shared<ChVisualShapeBox>(0.24, 0.15, 0.045);
    seat->SetColor(dark);
    body->AddVisualShape(seat, ChFramed(saddleCenter));

    // Reggisella: prosegue dal nodo del telaio fino dentro la sella.
    AddTube(body, saddle, saddleCenter, 0.012, dark);

    for (double y : {-0.045, 0.045})
        AddTube(fork, ChVector3d(0, y, 0), ChVector3d(0, y, 0.35), 0.014, dark);
    // Prolungamento del cannotto.
    AddTube(fork, ChVector3d(0, 0, 0.30), ChVector3d(0, 0, 0.56), 0.018, dark);
    // Attacco manubrio.
    AddTube(fork,ChVector3d(0, 0, 0.56),ChVector3d(0.08, 0, 0.56),0.015, dark);

    // Barra manubrio larga 420 mm.
    AddTube(fork,ChVector3d(0.08, -0.21, 0.56),ChVector3d(0.08, 0.21, 0.56),0.015, dark);

    AddWheelVisuals(front);
    AddWheelVisuals(rear);
}
}  // namespace

void CreateVisualization() {
    if (vis_type != ChVisualSystem::Type::IRRLICHT) return;
    auto& bicycle = *m_bicycle;
    AddBicycleVisuals(*bicycle.GetFrame(), *bicycle.GetFrontWheel(), *bicycle.GetRearWheel());
    vis = std::make_unique<irrlicht::ChVisualSystemIrrlicht>();
    vis->AttachSystem(m_system.get());
    vis->SetDriverType(irr::video::EDT_OPENGL);
    vis->SetWindowSize(1280, 800);
    vis->SetWindowTitle("Bicycle - modello minimo");
    vis->SetCameraVertical(CameraVerticalDir::Z);
    vis->Initialize();
    vis->AddGrid(
        1.0, 1.0,      // distanza tra le linee: 1 metro
        200, 200,      // numero di intervalli
        chrono::ChCoordsys<>(
            chrono::ChVector3d(0, 0, 0.01),
            chrono::QUNIT
        ),
        chrono::ChColor(0.25f, 0.25f, 0.25f)
    );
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
