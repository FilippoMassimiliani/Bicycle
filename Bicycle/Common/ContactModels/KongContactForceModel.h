#ifndef KongContactForceModel_H
#define KongContactForceModel_H

#include "ChContactForceModel.h"


class KongContactForceModel : public ChContactForceModel {

private:
	void ComputeFrictionForce() override;

	// Kong model Formula Lateral Friction 
	// (C1 / float(1.0 - C2 * float(std::exp(-C3 * FN))) *
	// std::pow(mspeed1.Length(), -C4))*
	// FN*
	// 	sin(C5 * atan(C6 * alpha - C7 * (C6 * alpha - atan(C6 * alpha))))


	double C1 = -0.000094965;
	double C2 = 31.593;
	double C3 = 0.32872;
	double C4 = 0.37927;
	double C5 = 0.051524;
	double C6 = 33.255;
	double C7 = 0.99;
};


#endif 
