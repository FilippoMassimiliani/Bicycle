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
	void SetTargetRoll(double roll);
	void UpdateRollControl(double time);
	void ResetSpeedControl();
	void ResetRollControl();
	double GetRollTorque() { return m_actualRollTorque; }

  private:
	  class SpeedControllerAntiWindup : public chrono::vehicle::ChSpeedController {
		public: double AdvanceAWU(const chrono::ChFrameMoving<>& frame, double target_speed, double time, double step, double minTorque, double maxTorque);
	  };
	std::shared_ptr<Bicycle> m_bicycle;
	SpeedControllerAntiWindup m_speedController;
	chrono::utils::ChControllerPID m_rollPID;
	double m_targetSpeed = 0.0;  // m/s
	double m_targetRoll = 0.0;   // rad
	double m_maxDriveTorque = 200.0;  // Nm, limite provvisorio da tarare
	double m_maxBrakeTorque = 0.0;  // Nm, limite provvisorio da tarare
	double m_maxRollTorque = 200.0; // Nm, limite provvisorio da tarare
	double m_actualRollTorque = 0;
};
}  // namespace Bicycle
#endif
