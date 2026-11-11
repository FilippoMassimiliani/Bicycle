#ifndef BICYCLE_CONTROLLER_H
#define BICYCLE_CONTROLLER_H

#include <memory>
#include "Bicycle.h"
#include "chrono_vehicle/utils/ChSpeedController.h"
#include "chrono/utils/ChControllers.h"

namespace Bicycle {
// Bicicletta completa: il telaio contiene anche la forcella.
class BicycleController {
  public:
    void Initialize(std::shared_ptr<Bicycle> bicycle);
    void SetTargetSpeed(double speed);
	void UpdateSpeedControl(double time, double step);
	void UpdateRiderControl(double time, double perturbation);
	void UpdateRollControl(double time);
	void ResetSpeedControl();
	void ResetRollControl();
	void ResetRiderControl();

  private:
	  std::shared_ptr<Bicycle> m_bicycle;
	chrono::vehicle::ChSpeedController m_speedController;
	chrono::utils::ChControllerPID m_rollPID;
	chrono::utils::ChControllerPID m_riderPID;
	double m_targetSpeed = 0.0;  // m/s
	double m_maxDriveTorque = 50.0;  // Nm, limite provvisorio da tarare
	double m_maxBrakeTorque = 100.0;  // Nm, limite provvisorio da tarare
	double m_maxRollTorque = 0.0; // Nm, limite provvisorio da tarare
	double m_ridermaxcomY = 0.10; // m, limite del comando laterale
	double m_riderKp = 0.7;  // m/rad
	double m_riderKd = 0.0;  // m*s/rad, calcolato in Initialize
};
}  // namespace Bicycle
#endif
