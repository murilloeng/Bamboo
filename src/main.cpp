//std
#include <string>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

//FEA
#include "FEA/inc/Model.hpp"
#include "FEA/inc/Draw/Engine.hpp"

//Bamboo
#include "Bamboo/inc/Frame.hpp"
#include "Bamboo/inc/Analysis.hpp"

//usage: bamboo.out [case]
//  case: Robot load case number (3 to 9: Live Load 1 to 7) solved and drawn (default 3)
//        "all" solves every load case and prints the comparison with Robot, without drawing
int main(int argc, char** argv)
{
	try
	{
		const std::string option = argc > 1 ? argv[1] : "3";
		if(option == "all")
		{
			for(uint32_t number = 3; number <= 9; number++)
			{
				fea::Model model;
				bamboo::frame(model);
				bamboo::loads(model, number);
				bamboo::solve(model, number);
			}
		}
		else
		{
			fea::Model model;
			bamboo::frame(model);
			bamboo::loads(model, std::stoul(option));
			bamboo::solve(model, std::stoul(option));
			fea::draw::Engine(&model).start();
		}
	}
	catch(const std::exception& exception)
	{
		printf("%s\n", exception.what());
	}
	//return
	return EXIT_SUCCESS;
}
