//std
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

//FEA
#include "FEA/inc/Model.hpp"
#include "FEA/inc/Draw/Engine.hpp"

//Bamboo
#include "Bamboo/inc/Frame.hpp"

int main(void)
{
	try
	{
		//model
		fea::Model model;
		bamboo::frame(model);
		fea::draw::Engine(&model).start();
	}
	catch(const std::exception& exception)
	{
		printf("%s\n", exception.what());
	}
	//return
	return EXIT_SUCCESS;
}
