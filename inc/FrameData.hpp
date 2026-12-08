#pragma once

//std
#include <cstdint>

namespace bamboo
{
	namespace data
	{
		struct Material
		{
			uint32_t label;
			const char* name;
			double E, G, nu, alpha, gamma, fy;
		};
		struct Section
		{
			double D, t, A, J, Iy, Iz;
			uint32_t label;
			const char* name;
		};
		struct Node
		{
			double x, y, z;
			uint32_t label;
		};
		struct Bar
		{
			double offset_1[3], offset_2[3];
			uint32_t label, node_1, node_2, section, material, release;
		};
		struct Case
		{
			uint32_t number;
			const char* name;
		};
		struct Load
		{
			double values[6];
			uint32_t case_number, node;
		};
		struct Result
		{
			double values[6];
			uint32_t case_number, node;
		};

		extern const Bar bars[145];
		extern const Case cases[9];
		extern const Node nodes[60];
		extern const Load loads[37];
		extern const Result results[480];
		extern const Section sections[9];
		extern const uint32_t supports[8];
		extern const Material materials[2];
	}
}