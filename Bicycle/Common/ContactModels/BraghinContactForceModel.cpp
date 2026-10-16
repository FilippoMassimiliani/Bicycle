#include "BraghinContactForceModel.h"


void BraghinContactForceModel::ComputeFrictionForce() {
	

	double xComponent = -m_MU * m_normalForce->GetMforce() * std::cos(slipAngle);
	double yComponent = abs(C1 * m_normalForce->GetMforce() * C2 * atan(C3 * slipAngle));

	
	m_tangFrictionForce->SetMforce(std::abs(xComponent));
	m_tangFrictionForce->SetRelDir((xComponent >= 0.0) ? VECT_X : -VECT_X);

	m_latFrictionForce->SetMforce(yComponent);
	m_latFrictionForce->SetRelDir((-slipAngle >= 0.0) ? VECT_Y : -VECT_Y);
}