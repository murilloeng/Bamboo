#pragma once

//std
#include <cstdint>

namespace fea
{
	class Model;
}
namespace bamboo
{
	//applies the nodal loads of a Robot load case (call after frame)
	void loads(fea::Model&, uint32_t);
	//solves a load case and compares the displacements with the Robot results
	void solve(fea::Model&, uint32_t);
}
