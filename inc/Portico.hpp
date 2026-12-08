#pragma once

namespace fea
{
	class Model;
}

namespace bamboo
{
	//builds the 1:3 scale bamboo portico recovered from the Robot model (data/portico/*.dat)
	void portico(fea::Model&);
}
