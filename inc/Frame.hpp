#pragma once

//std
#include <cstdint>

namespace fea
{
	class Model;
}
namespace bamboo
{
	void frame(fea::Model&, uint32_t);
}