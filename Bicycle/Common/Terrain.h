#ifndef TERRAIN_H
#define TERRAIN_H
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono/physics/ChSystem.h"
#include "Common/Transponder.h"


using namespace chrono::vehicle;

extern std::shared_ptr<RigidTerrain> m_terrain;
extern std::shared_ptr <Transponder> transponder;
extern std::string track;
extern int tpCount;
extern bool transponderEmergencyStop;
extern float positionOnTrack;
extern chrono::ChVector3d currentPosition;
extern chrono::ChVector3d forwardAxis;
void CreateTerrain(std::shared_ptr<chrono::ChSystem> sys);
void AdvanceTerrain();
#endif 

