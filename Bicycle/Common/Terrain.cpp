#include "Terrain.h"
#include "Common/utils/Diag.h"
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include "chrono/physics/ChBody.h"

std::shared_ptr<RigidTerrain> m_terrain;
std::shared_ptr <Transponder> transponder;
int tpCount = 0;
bool transponderEmergencyStop = false;
chrono::ChVector3d currentPosition = chrono::ChVector3d(0,0,0);
chrono::ChVector3d forwardAxis = chrono::ChVector3d(1, 0, 0);
float positionOnTrack = 0;

std::string track = "Cortina";
std::vector<std::shared_ptr<RigidTerrain::Patch>> patches;
using namespace chrono;

//std::shared_ptr<RigidTerrain::Patch> CreatePatch(std::string meshFile) {
//    
//}
void AdvanceTerrain() {
    
    if (tpCount > 10) {
        tpCount = 0;

        if (transponder->CalcPointOnLine(currentPosition)) {

            ChVector3d point;
            ChVector3d tangent;

            transponder->GetNormPosition(positionOnTrack);
            transponder->GetActualPoint(point);
            transponder->GetTangentVector(tangent);


            
            double dot = tangent.Dot(forwardAxis);
            double mag = tangent.Length() * forwardAxis.Length();

            double angle_rad = std::acos(dot / mag);
            double angle_deg = angle_rad * CH_RAD_TO_DEG;

            //transponderEmergencyStop = abs(angle_deg) > 30;

            //std::cout << "------------------------------------\n";
            //std::cout << "Angle = " << angle_deg << std::endl;
            //std::cout << "Norm pos = " << pos << std::endl;
            //std::cout << "BOB pos = " << currentPosition << std::endl;
            //std::cout << "point = " << point << std::endl;
            //std::cout << "Tangent = " << tangent << std::endl;

        }


    }
    tpCount++;
}

void CreateTerrain(std::shared_ptr<ChSystem> sys) {
    
    
    if (m_terrain) {
        m_terrain.reset();
        log_printf(L"Old Terrain Deleted");
    }



	m_terrain = std::make_shared<RigidTerrain>(sys.get());
    

    ChQuaterniond rotTerrain;
    rotTerrain = QuatFromAngleX(0);
    //rotTerrain = QuatFromAngleZ(-CH_PI_2);
    auto coordsys = ChCoordsys(ChVector3(0.0, 0.0, 0.0), rotTerrain);
    
    
    auto patch_mat = chrono_types::make_shared<ChContactMaterialSMC>();
    
    /*
    std::string folderPath = GetChronoDataFile("vehicle/terrain/Cortina/");
    
        
    
    for (int i = 1; i < 21; i++) {
        auto patch = m_terrain->AddPatch(patch_mat, coordsys, folderPath + "split" + std::to_string(i) + ".obj", true, 0.0, true);
    
        std::cout << "added " << folderPath + "split" + std::to_string(i) + ".obj" << std::endl;
        patches.push_back(patch);
        patch->Initialize();
        patch->SetColor(ChColor(1.0, 1.0, 0.0)); //  color display
    
        
    }
    */
	// test per patch singolo
    patches.clear();

    auto patch = m_terrain->AddPatch(
        patch_mat,
        coordsys,
        200.0,   // lunghezza [m]
        200.0,   // larghezza [m]
        1.0      // spessore [m]
    );

    patch->SetColor(ChColor(0.7f, 0.7f, 0.7f));
    patches.push_back(patch);
	// fine test patch singolo
    
    //std::string meshName = "vehicle/terrain/" + track + "/mesh.obj";
    //m_terrain->AddPatch(patch_mat, coordsys, GetChronoDataFile(meshName), true, 0.0, true);
    
    //m_terrain = std::make_shared<RigidTerrain>(sys.get(), GetChronoDataFile("vehicle/terrain/RigidPlane.json"));

    m_terrain->Initialize();
    
    log_printf(L"Terrain Initialized");

    transponder = std::make_shared<Transponder>(track, rotTerrain);

    log_printf(L"Transponder Initialized");

}

