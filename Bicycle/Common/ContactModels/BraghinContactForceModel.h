#ifndef BraghinContactForceModel_H
#define BraghinContactForceModel_H

#include "ChContactForceModel.h"


class BraghinContactForceModel : public ChContactForceModel {
	
private:
	void ComputeFrictionForce() override;

	// Braghin formula parameters
	// lateral Friction = abs(C1 * m_normalForce->GetMforce() *C2 * atan(C3 * slipAngle));
	double C1 = 0.5;
	double C2 = 2.0 / CH_PI;
	double C3 = 50.0;
	

};


#endif 
