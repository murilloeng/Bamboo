//std
#include <cmath>
#include <string>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

//FEA
#include "FEA/inc/Model.hpp"
#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Draw/Engine.hpp"

//Bamboo
#include "Bamboo/inc/Frame.hpp"
#include "Bamboo/inc/FrameData.hpp"

int main(int argc, char** argv)
{
	try
	{
		const std::string option = argc > 1 ? argv[1] : "3";
		const uint32_t first = option == "all" ? 3 : std::stoul(option);
		const uint32_t last = option == "all" ? 9 : first;
		for(uint32_t load_case = first; load_case <= last; load_case++)
		{
			fea::Model model;
			bamboo::frame(model, load_case);
			if(option != "all") fea::draw::Engine(&model).start();
		}
	}
	catch(const std::exception& exception)
	{
		printf("%s\n", exception.what());
	}
	//return
	return EXIT_SUCCESS;
}
