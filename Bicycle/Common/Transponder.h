#pragma once 
#include <vector>
#include "chrono_vehicle/driver/ChPathFollowerDriver.h"
#include "chrono/core/ChBezierCurve.h"


namespace chrono {
namespace vehicle {
class Transponder {
  private:
    
    int previousPointIndex = 0;
    int nextPointIdx = 1;
    double t_prev = 0.0;

    std::vector<chrono::ChVector3d> leggiTraiettoria(std::string txtPath, bool& lineFound);
    ChVector3d tangentVector = ChVector3d(0, 0, 0);
    ChVector3d actualPointOnLine;
    float trackPosition = 0;
  public:
    Transponder(std::string trackname, ChQuaterniond terrainRot);
    ~Transponder() { std::cout << "Transponder eliminato\n"; }
    /* void updateGraphics(std::shared_ptr<ChVehicleVisualSystem> vis) {
        // Update sentinel and target location markers for the path-follower controller.
        // tieni attivo sempre il path follower per la % di pista e il beacon
        vis->UpdateVisualModel(sentinelID, ChFrame<>(PF->GetSteeringController().GetSentinelLocation()));
        vis->UpdateVisualModel(targetID, ChFrame<>(PF->GetSteeringController().GetTargetLocation()));

        if (firstApx == true) {
            for (size_t i = 0; i < minimaPt.size(); ++i) {
                int idtmp = apexID[i];
                vis->UpdateVisualModel(idtmp, ChFrame<>(minimaPt[i]));

                idtmp = entryID[i];
                vis->UpdateVisualModel(idtmp, ChFrame<>(inizioCurvaPt[i]));

                idtmp = exitID[i];
                vis->UpdateVisualModel(idtmp, ChFrame<>(fineCurvaPt[i]));
            }
            firstApx = false;
            std::cout << "apx graph ok \n";
        }

    };*/
    bool CalcPointOnLine(ChVector3d& pos);
    // Uniformo a struttura ChWheeledVehicle
    void Syncronize(double time);
    // dati transponder
    
    
    

    // sstd::shared_ptr<ChVehicleVisualSystem> vis;
    bool firstApx = true;
    
    std::vector<chrono::ChVector3d> linePts;
    
    std::string trackName;


    bool hasTP = true;
    void GetActualPoint(ChVector3d& point) {
        point = actualPointOnLine;
    }
    void GetTangentVector(ChVector3d& tangent) {
        tangent = tangentVector;
    }
    void GetNormPosition(float& pos) {
        pos = trackPosition;
    }
};

}  // end namespace vehicle
}  // end namespace chrono