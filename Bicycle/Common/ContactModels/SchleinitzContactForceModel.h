#ifndef SchleinitzContactForceModel_H
#define SchleinitzContactForceModel_H

#include "ChContactForceModel.h"


class SchleinitzContactForceModel : public ChContactForceModel {
public:
	SchleinitzContactForceModel(bool isFront = false);
private:
	void ComputeFrictionForce() override;
	bool m_isFront = false;
	double cost = 2.577;
	double By = 10522 / (0.024 * 2.577);
};


#endif 
