#include "SchleinitzContactForceModel.h"


SchleinitzContactForceModel::SchleinitzContactForceModel(bool isFront)
{
	m_isFront = isFront;
}

void SchleinitzContactForceModel::ComputeFrictionForce() {
	

	double xComponent = -m_MU * m_normalForce->GetMforce() * std::cos(slipAngle);
	double yComponent = abs(cost * m_normalForce->GetMforce() * sin(0.024 * atan(By * slipAngle - 0.99 * (By * slipAngle - atan(By * slipAngle)))));

	//std::cout << "My Slip Angle: " << slipAngle << " x: " << xComponent << " y: " << yComponent << std::endl;
	m_tangFrictionForce->SetMforce(std::abs(xComponent));
	m_tangFrictionForce->SetRelDir((xComponent >= 0.0) ? VECT_X : -VECT_X);

	m_latFrictionForce->SetMforce(yComponent);
	m_latFrictionForce->SetRelDir((-slipAngle >= 0.0) ? VECT_Y : -VECT_Y);
}