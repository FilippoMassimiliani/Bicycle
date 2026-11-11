#ifndef BICYCLE_RIDER_H
#define BICYCLE_RIDER_H

#include <memory>
#include <string>

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/utils/ChFilters.h"

namespace Bicycle {
    // Corpo del rider
    class BicycleRider {
    public:
        void Initialize(std::shared_ptr<chrono::ChSystem> system, std::shared_ptr<chrono::ChBody> support, double step);
        // measuredComY: coordinata Y del COM rispetto al REF del telaio,
        void Synchronize(double time);
		void Advance();
        void SetPos(const chrono::ChVector3d& pos, const chrono::ChQuaterniond& rot);
        void UpdateCom(double comY);
        void ResetReference();

		//funzioni per il controllo della posizione del rider e del reset

        chrono::ChVector3d GetPos() const;
        chrono::ChQuaterniond GetRot() const;
        double GetRoll() const;
        double GetPitch() const;
        double GetYaw() const;
        double GetLateralSpeed() const { return m_riderMotor->GetMotorPosDt(); }
        double GetLateralAcc() const { return m_riderMotor->GetMotorPosDt2(); }
        double GetMeasuredComY() const { return m_measuredComY; }
        double GetFilteredComY() const { return m_riderMotorFunction->GetSetpoint(); }
        // Accesso ai componenti per la costruzione della sola geometria visuale.
        std::shared_ptr<chrono::ChBodyAuxRef> GetRider() const { return m_rider; }

    private:
        void LoadRiderConfig(const std::string& filename);

        double m_mass = 0.0;
        chrono::ChVector3d m_inertia{ 0, 0, 0 };
        chrono::ChVector3d m_inertiaOff{ 0, 0, 0 };
        chrono::ChVector3d m_refInFrame{ 0, 0, 0 };
        chrono::ChVector3d m_comInRider{ 0, 0, 0 };

        std::shared_ptr<chrono::ChBodyAuxRef> m_rider;
		std::shared_ptr<chrono::ChLinkMotorLinearPosition> m_riderMotor;
		std::shared_ptr<chrono::ChFunctionSetpoint> m_riderMotorFunction;
		chrono::utils::ChButterworthLowpass m_positionFilter;

        unsigned int m_filterOrder = 2;
        double m_filterCutoffHz = 0.0;

        // Tempo e stato del comando.
        double m_time = 0.0;
        double m_measuredComY = 0.0;
        double m_filteredComY = 0.0;
    };
}  // namespace Bicycle
#endif
