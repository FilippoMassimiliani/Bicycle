#include "ChContactForceModel.h"
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include "chrono/physics/ChSystem.h"

ChContactForceModel::ChContactForceModel()  {
	marker = std::make_shared<ChMarker>();
	m_normalForce = std::make_shared<ChForce>();
	
	m_latFrictionForce = std::make_shared<ChForce>();
	m_tangFrictionForce = std::make_shared<ChForce>();

	normal = ChVector3d(0, 0, 1);

	
}
void ChContactForceModel::Initialize(ChBody& body, ChVector3d rel_position, ChQuaterniond rel_rotation) {
	Attach(body, rel_position, rel_rotation);
	
	
	
	
}

void ChContactForceModel::SetName(const std::string name) {
	marker->SetName(name + "_Marker");
	
}
void ChContactForceModel::Attach(ChBody& body, ChVector3d& position, ChQuaterniond& rotation) {
	
	
	body.AddMarker(marker);
	marker->ImposeRelativeTransform(ChFramed(position, rotation));

	body.AddForce(m_normalForce);
	m_normalForce->SetMode(chrono::ChForce::FORCE);
	m_normalForce->SetVrelpoint(marker->GetPos());
	m_normalForce->SetMforce(0.0);

	body.AddForce(m_latFrictionForce);
	m_latFrictionForce->SetMode(chrono::ChForce::FORCE);
	m_latFrictionForce->SetVrelpoint(marker->GetPos());
	m_latFrictionForce->SetMforce(0.0);

	body.AddForce(m_tangFrictionForce);
	m_tangFrictionForce->SetMode(chrono::ChForce::FORCE);
	m_tangFrictionForce->SetVrelpoint(marker->GetPos());
	m_tangFrictionForce->SetMforce(0.0);

	
	
}
inline double Sigmoid(double x) {
	// 0.5*(1+tanh(x)) come da paper
	return 0.5 * (1.0 + std::tanh(x));
}

// softplus per clamp smooth >=0
inline double SoftPlus(double x, double beta) {
	// beta più grande => più simile a max(0,x)
	
	double bx = beta * x;
	if (bx > 50.0) return x;              // ~lineare
	if (bx < -50.0) return 0.0;           // ~0
	return std::log1p(std::exp(bx)) / beta;
}
bool ChContactForceModel::GetDepthAndNormal(std::vector<std::shared_ptr<ChBody>>& patches) {

	ChVector3d from = marker->GetAbsFrame().GetPos() + marker->GetAbsFrame().TransformDirectionLocalToParent(ChVector3d(0, 0, m_minDepth));
	ChVector3d to = from + marker->GetAbsFrame().TransformDirectionLocalToParent(ray);

	chrono::ChCollisionSystem::ChRayhitResult result;


	int c = 0;
	while (c < patches.size()) {

		auto box = patches[c]->GetCollisionModel()->GetBoundingBox();
		ChVector3d pos = marker->GetAbsFrame().GetPos();

		double diffMinX = pos.x() - box.min.x();
		double diffMinY = pos.y() - box.min.y();
		double diffMinZ = pos.z() - box.min.z();

		double diffMaxX = box.max.x() - pos.x();
		double diffMaxY = box.max.y() - pos.y();
		double diffMaxZ = box.max.z() - pos.z();

		const double Toll = -0.75;


		if (diffMaxX > Toll && diffMaxY > Toll && diffMaxZ > Toll &&
			diffMinX > Toll && diffMinY > Toll && diffMinZ > Toll) {

			hit = marker->GetBody()->GetSystem()->GetCollisionSystem()->RayHit(from, to, patches[c]->GetCollisionModel().get(), result);

			if(hit)
				break;
		}

		c++;
	}
	
	

	double dist = m_minDepth + 10.0 * eps;
	if (hit) {
		dist = result.dist_factor * ray.Length();
		normal = result.abs_hitNormal;
	}
	else {
		// tengo l’ultima normal valida per evitare salti
		// normal = lastNormal;
	}

	// depth geometrica
	double rawDepth = m_minDepth - dist; // >0 se in contatto
	// depth clamped a >=0 
	depth = std::max(0.0, rawDepth);

	// peso smooth: 0 lontano, 1 dentro/vicino
	// rawDepth = 0 alla soglia (dist==m_minDepth)
	// eps controlla quanto graduale è la transizione
	w_d = Sigmoid(rawDepth / eps);


	return hit;
}
bool ChContactForceModel::GetDepthAndNormal() {

	ChVector3d from = marker->GetAbsFrame().GetPos() + marker->GetAbsFrame().TransformDirectionLocalToParent(ChVector3d(0, 0, m_minDepth));
	ChVector3d to = from + marker->GetAbsFrame().TransformDirectionLocalToParent(ray);

	chrono::ChCollisionSystem::ChRayhitResult result;

	
	hit = marker->GetBody()->GetSystem()->GetCollisionSystem()->RayHit(from, to, result);


	double dist = m_minDepth + 10.0 * eps;
	if (hit) {
		dist = result.dist_factor * ray.Length();
		normal = result.abs_hitNormal;
	}
	else {
		// tengo l’ultima normal valida per evitare salti
		// normal = lastNormal;
	}

	// depth geometrica
	double rawDepth = m_minDepth - dist; // >0 se in contatto
	// depth clamped a >=0 
	depth = std::max(0.0, rawDepth);

	// peso smooth: 0 lontano, 1 dentro/vicino
	// rawDepth = 0 alla soglia (dist==m_minDepth)
	// eps controlla quanto graduale è la transizione
	w_d = Sigmoid(rawDepth / eps);


	return hit;
}
void ChContactForceModel::ComputeSlipAngle() {

	//ChVector3d sliderDir = marker->GetAbsCoordsys().rot.GetAxisX();  // slider direction in global frame
	//ChVector3d markerVel = marker->GetAbsCoordsysDt().pos;  // marker linear velocity
	
	ChVector3d markerVel = marker->GetAbsCoordsys().rot.RotateBack(marker->GetAbsCoordsysDt().pos);

	//slipAngle = atan2(sliderDir.y() * markerVel.x() - sliderDir.x() * markerVel.y(),
	//	sliderDir.y() * markerVel.y() + sliderDir.x() * markerVel.x());  // Compute slip angle

	slipAngle = atan2(markerVel.y(), markerVel.x());
	
}
void ChContactForceModel::ComputeFrictionForce() {
	
	const double N = m_normalForce->GetMforce();
	if (N <= 0.0) {
		m_tangFrictionForce->SetMforce(0.0);
		m_latFrictionForce->SetMforce(0.0);
		return;
	}

	// Velocità del marker in frame LOCALE del marker
	ChVector3d v_loc = marker->GetAbsCoordsys().rot.RotateBack(marker->GetAbsCoordsysDt().pos);

	// Considera solo piano di contatto (assumo XY) -> niente attrito in Z
	v_loc.z() = 0.0;

	const double v2 = v_loc.Length2();
	const double v_eps = 1e-8;

	if (v2 < v_eps) {
		// vicino a fermo: evita rumore/divisioni
		m_tangFrictionForce->SetMforce(0.0);
		m_latFrictionForce->SetMforce(0.0);
		return;
	}

	// Direzione opposta alla velocità (unitaria)
	ChVector3d dir_fric = (-v_loc).GetNormalized();

	// Modulo attrito Coulomb
	const double F = m_MU * N;

	// Componenti (scalari) lungo assi locali X e Y
	const double Fx = F * dir_fric.x();
	const double Fy = F * dir_fric.y();

	// Applica come due forze separate:
	// - una lungo X locale
	// - una lungo Y locale
	m_tangFrictionForce->SetMforce(std::abs(Fx));
	m_tangFrictionForce->SetRelDir((Fx >= 0.0) ? VECT_X : -VECT_X);

	m_latFrictionForce->SetMforce(std::abs(Fy));
	m_latFrictionForce->SetRelDir((Fy >= 0.0) ? VECT_Y : -VECT_Y);
}

void ChContactForceModel::Advance(double step_size, std::vector<std::shared_ptr<ChBody>>& patches) {


	bool contact = GetDepthAndNormal(patches);
	double penetrationSpeed = (depth - prevDepth) / step_size;
	prevDepth = depth;


	penetrationSpeedVec.push_back(penetrationSpeed);
	if (penetrationSpeedVec.size() > numFilterPoints) {
		penetrationSpeedVec.erase(penetrationSpeedVec.begin());
	}


	if (true) {
		ComputeSlipAngle();


		double sum = 0;
		for (double f : penetrationSpeedVec) {
			sum += f;
		}
		penetrationSpeed = sum / (double)penetrationSpeedVec.size();
		double normalDampingForce_raw = m_normalDamping * penetrationSpeed;
		double normalDampingForce = SoftPlus(normalDampingForce_raw, /*beta=*/50.0);
		double normalStiffnessForce = m_normalStiffness * depth;




		double normalForce_raw = normalStiffnessForce + normalDampingForce;

		double normalForce = SoftPlus(normalForce_raw, /*beta=*/50.0);
		normalForce *= w_d;

		m_normalForce->SetMforce(normalForce);

		m_normalForce->SetDir(normal);

		ComputeFrictionForce();
		

		
		if (m_debug)
		{
			//"PenetrationDepth\tPenetrationSpeed\tSlipAngle\tNormalStiffnessForce\tNormalDampingForce\tNormalForce\tTangentFrictionForce\tLatFrictionForce\n";

			file << depth;
			file << "\t";
			file << penetrationSpeed;
			file << "\t";
			file << slipAngle;
			file << "\t";
			file << normalStiffnessForce;
			file << "\t";
			file << normalDampingForce;
			file << "\t";
			file << normalForce;
			file << "\t";

			file << GetTangForce();
			file << "\t";
			file << GetLatForce();
			file << "\n";

			

		}

	}
	else {
		m_normalForce->SetMforce(0.0);
		m_latFrictionForce->SetMforce(0.0);
		m_tangFrictionForce->SetMforce(0.0);
		slipAngle = 0.0;
		prevDepth = 0;
	}
}
void ChContactForceModel::Advance(double step_size) {

	bool contact = GetDepthAndNormal();
	double penetrationSpeed = (depth - prevDepth) / step_size;
	prevDepth = depth;


	penetrationSpeedVec.push_back(penetrationSpeed);
	if (penetrationSpeedVec.size() > numFilterPoints) {
		penetrationSpeedVec.erase(penetrationSpeedVec.begin());
	}

	
	if (true) {
		ComputeSlipAngle();

		
		double sum = 0;
		for (double f : penetrationSpeedVec) {
			sum += f;
		}
		penetrationSpeed = sum / (double)penetrationSpeedVec.size();
		double normalDampingForce_raw = m_normalDamping * penetrationSpeed;
		double normalDampingForce = SoftPlus(normalDampingForce_raw, /*beta=*/50.0);
		double normalStiffnessForce = m_normalStiffness * depth; 

		
		
		
		double normalForce_raw = normalStiffnessForce + normalDampingForce;

		double normalForce = SoftPlus(normalForce_raw, /*beta=*/50.0);
		normalForce *= w_d;
		
		m_normalForce->SetMforce(normalForce);

		m_normalForce->SetDir(normal);
		
		ComputeFrictionForce();
		
		if (m_debug)
		{
			//"PenetrationDepth\tPenetrationSpeed\tSlipAngle\tNormalStiffnessForce\tNormalDampingForce\tNormalForce\tTangentFrictionForce\tLatFrictionForce\n";

			file << depth;
			file << "\t";
			file << penetrationSpeed;
			file << "\t";
			file << slipAngle;
			file << "\t";
			file << normalStiffnessForce;
			file << "\t";
			file << normalDampingForce;
			file << "\t";
			file << normalForce;
			file << "\t";

			file << GetTangForce();
			file << "\t";
			file << GetLatForce();
			file << "\n";
		}

	}
	else {
		m_normalForce->SetMforce(0.0);
		m_latFrictionForce->SetMforce(0.0);
		m_tangFrictionForce->SetMforce(0.0);
		slipAngle = 0.0;
		prevDepth = 0;
	}
}

void ChContactForceModel::EnableDebugOutput(bool enable) {
	m_debug = enable;
	if (m_debug) {
		file.open(marker->GetName() + ".txt");

		file << "PenetrationDepth\tPenetrationSpeed\tSlipAngle\tNormalStiffnessForce\tNormalDampingForce\tNormalForce\tTangentFrictionForce\tLatFrictionForce\n";
	}
}


