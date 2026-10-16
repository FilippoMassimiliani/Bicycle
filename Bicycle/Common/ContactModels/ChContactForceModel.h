#ifndef ChContactForceModel_H
#define ChContactForceModel_H

#include "chrono/physics/ChForce.h"
#include "chrono/physics/ChMarker.h"
#include "chrono/utils/ChFilters.h"

using namespace chrono;


class ChContactForceModel {
	/* Modello di forza di contatto SMC con legge di forza lineare
		- Forza normale: F_n = k_n * d + c_n * v_n
		- Forza di attrito: F_t = - mu * |F_n| * sign(v_t)


	*/
protected:
	const double m_minDepth = 0.2;
	const ChVector3d ray = ChVector3d(0.0, 0.0, -0.7); // Vettore lanciato verso il basso per il calcolo del contatto
	double m_normalStiffness = 0;
	double m_normalDamping = 0;

	double m_MU = 0;

	double depth = 0;
	double prevDepth = 0;
	ChVector3d normal;

	bool hit = false;

	double eps = 0.002;
	double w_d = 0.0;

	double slipAngle = 0;

	std::shared_ptr<chrono::ChForce> m_normalForce;
	std::shared_ptr<chrono::ChForce> m_tangFrictionForce;
	std::shared_ptr<chrono::ChForce> m_latFrictionForce;

	std::shared_ptr<ChMarker> marker;

	void Attach(ChBody& body, ChVector3d& position, ChQuaterniond& rotation);

	bool GetDepthAndNormal();
	bool GetDepthAndNormal(std::vector<std::shared_ptr<ChBody>>& patches);
	virtual void ComputeFrictionForce();
	void ComputeSlipAngle();

	std::vector<double> penetrationSpeedVec;

	const int numFilterPoints = 15;
	/// <summary>
	/// DEBUG
	/// </summary>
	bool m_debug = false;
	std::ofstream file;

public:
	
	enum Type {
		BRAGHIN,
		SCHLEINITZ,
		//KONG
		FRICTION
	};
	ChContactForceModel();

	void SetName(const std::string name);

	void Initialize(ChBody& body, ChVector3d rel_position, ChQuaterniond rel_rotation);


	void SetNormalStiffness(double stiffness) { m_normalStiffness = stiffness; };
	double GetNormalStiffness() const { return m_normalStiffness; };
	
	void SetNormalDamping(double damping) { m_normalDamping = damping; };
	double GetNormalDamping() const { return m_normalDamping; };
	
	void SetMU(double mu) {
		m_MU = mu;
	};

	std::shared_ptr<ChMarker> GetMarker() const { return marker; };
	double GetMU() const { return m_MU; };
	
	std::shared_ptr<chrono::ChForce> GetNormalForce() const { return m_normalForce; };

	void Advance(double step_size);
	void Advance(double step_size, std::vector<std::shared_ptr<ChBody>>& patches);
	double GetSlipAngle() { return slipAngle; }

	bool IsInContact() { return depth > 0; }

	double GetNormalForceMod() { return m_normalForce->GetMforce(); }
	double GetTangForce() { return m_tangFrictionForce->GetRelForce().x(); }
	double GetLatForce() { return m_latFrictionForce->GetRelForce().y(); }

	bool TerrainIntercepted() { return hit; }

	void EnableDebugOutput(bool enable);
};


#endif 
