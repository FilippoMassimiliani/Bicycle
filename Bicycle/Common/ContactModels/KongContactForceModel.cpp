#include "KongContactForceModel.h"
#include "chrono/physics/ChSystem.h"


void KongContactForceModel::ComputeFrictionForce() {
	
	//double xComponent = -m_MU * m_normalForce->GetMforce() * std::cos(slipAngle);
	//
	//ChVector3d markerVel = marker->GetAbsCoordsysDt().pos;
	//markerVel = marker->GetBody()->GetLinVel();
	//
	//double FN = m_normalForce->GetMforce();
	//
	//double yComponent = (C1 / float(1.0 - C2 * float(std::exp(-C3 * FN))) *
	//	std::pow(float(markerVel.Length()), -C4)) *
	//	FN *
	//	sin(C5 * atan(C6 * slipAngle - C7 * (C6 * slipAngle - atan(C6 * slipAngle))));
	//
	////std::cout << "My Slip Angle: " << slipAngle << " x: " << xComponent << " y: "<< yComponent << std::endl;
	//
	//m_frictionForce->SetMforce(std::sqrt(xComponent * xComponent + yComponent * yComponent));
	//m_frictionForce->SetRelDir(ChVector3d(xComponent, std::copysign(1.0, slipAngle) * yComponent, 0.0).GetNormalized());


	// Stefano 

	// Kong model
	//FB1->SetMforce(
	//	(-0.000094965f / float(1.0 - 31.593 * float(std::exp(-0.32872 * (FN1_k + FN1_r)))) *
	//		std::pow(float(mspeed1.Length()), -0.37927f)) *
	//	(FN1_k + FN1_r) *
	//	sin(0.051524 * atan(33.255 * alpha - 0.99 * (33.255 * alpha - atan(33.255 * alpha)))));
	//
}

