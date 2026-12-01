#include "Visualization.h"
#include "SimulationSetup.h"
#include "Common/utils/Diag.h"

#include <chrono>
#include <cmath>
#include <memory>

#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono_irrlicht/ChVisualSystemIrrlicht.h"

using namespace chrono;

namespace Bicycle {

ChVisualSystem::Type vis_type = ChVisualSystem::Type::IRRLICHT;

namespace {

std::unique_ptr<irrlicht::ChVisualSystemIrrlicht> vis;
std::chrono::steady_clock::time_point nextRenderTime;

void AddRiderVisuals() {
    const auto rider = m_riderTest->GetRider();

    for (const auto& body : rider->GetBodies()) {
        const double mass = body->GetMass();
        const auto inertia = body->GetInertiaXX();

        // Cilindro equivalente con asse longitudinale Z.
        // Queste dimensioni servono soltanto alla visualizzazione.
        const double radius = std::sqrt(2.0 * inertia.z() / mass);
        const double length = std::sqrt( 12.0 * inertia.x() / mass - 3.0 * radius * radius);
        auto shape = std::make_shared<ChVisualShapeCylinder>( radius, length);
        ChColor color(0.65f, 0.65f, 0.70f);

        if (body->GetName().find("left_") == 0) {
            color = ChColor(0.15f, 0.45f, 0.85f);
        }
        else if (body->GetName().find("right_") == 0) {
            color = ChColor(0.90f, 0.40f, 0.15f);
        }

        shape->SetColor(color);

        // Forma centrata nel REF del corpo, coincidente con il COM.
        // L'asse del cilindro coincide con Z locale del segmento.
        body->AddVisualShape(shape);
    }
}

}  // namespace

void CreateVisualization() {
    if (vis_type != ChVisualSystem::Type::IRRLICHT) {
        return;
    }

    AddRiderVisuals();

    const auto support = m_riderTest->GetSupport();

    // Nasconde soltanto la geometria dei corpi fissi del terreno.
    // Il terreno fisico e il supporto rimangono nel sistema.
    for (const auto& body : m_system->GetBodies()) {
        if (body->IsFixed() && body != support) {
            const auto model = body->GetVisualModel();

            if (model) {
                for (const auto& instance :
                    model->GetShapeInstances()) {
                    instance.first->SetVisible(false);
                }
            }
        }
    }

    vis = std::make_unique<irrlicht::ChVisualSystemIrrlicht>();

    vis->AttachSystem(m_system.get());
    vis->SetDriverType(irr::video::EDT_OPENGL);
    vis->SetWindowSize(1280, 800);
    vis->SetWindowTitle("RiderTest");
    vis->SetCameraVertical(CameraVerticalDir::Z);
    vis->Initialize();
    vis->AddTypicalLights();
    const ChFramed supportFrame( support->GetFrameRefToAbs());
    const auto target = supportFrame.TransformPointLocalToParent( ChVector3d(0.35, 0.0, 0.15));
    const auto cameraPosition = supportFrame.TransformPointLocalToParent( ChVector3d(2.4, -2.4, 1.5));
    vis->AddCamera(cameraPosition, target);
    vis->AddGrid( 0.25,0.25, 20, 20, ChCoordsys<>( ChVector3d(0.0, 0.0, 0.01), QUNIT), ChColor(0.55f, 0.55f, 0.55f));
    nextRenderTime = std::chrono::steady_clock::now();
    log_printf(L"RiderTest visualization created.");
}

bool UpdateVisualization() {
    if (vis_type != ChVisualSystem::Type::IRRLICHT ||
        !vis) {
        return true;
    }

    if (!vis->Run()) {
        return false;
    }

    const auto now = std::chrono::steady_clock::now();

    if (now < nextRenderTime) {
        return true;
    }
    nextRenderTime = now + std::chrono::microseconds(16667);
    vis->BeginScene( true,true,ChColor(0.82f, 0.88f, 0.94f));
    vis->Render();
    vis->EndScene();
    return true;
}

}  // namespace Bicycle