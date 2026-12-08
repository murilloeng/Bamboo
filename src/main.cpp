//std
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

//FEA


int main(void)
{
	try
	{
	}
	catch(const std::exception& exception)
	{
		printf("%s\n", exception.what());
	}
	//return
	return EXIT_SUCCESS;
}