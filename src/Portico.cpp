//std
#include <map>
#include <cmath>
#include <array>
#include <string>
#include <vector>
#include <cstdio>
#include <stdexcept>

//sections
#include "Sections/inc/CHS.hpp"
#include "Sections/inc/Circle.hpp"

//materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//FEA
#include "FEA/inc/Model.hpp"
#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Mesh/Joints/Type.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Truss3D.hpp"
#include "FEA/inc/Boundary/Boundary.hpp"

//Bamboo
#include "Bamboo/inc/Portico.hpp"

/*
	Model of the 1:3 scale bamboo portico, read from the files in data/portico (extracted from the
	Robot model "2025 OFFSETS PORTICO MODELO ESCALA 1_3 DSc.rtd" by tools/robot_rtd.py).

	units: m, N, Pa

	modelling choices:
	- bamboo bars: Beam3D with CHS (tube) sections;
	- cables (steel, CABLE 1): Truss3D with a solid circular section;
	- bars with the Robot release "Rotulado-Rotulado" (rx, ry, rz free at node 1 and ry, rz free at
	  node 2): FEA has no end releases, and a bar pinned for bending at both ends carries axial
	  force only, so these are modelled as Truss3D (the torsion of the bar is lost, which is
	  irrelevant for a pinned bar);
	- rigid end offsets: the bar end is a new node at (node + offset) tied to the structural node by
	  a Rigid3D joint (offsets are global vectors, as in Robot);
	- supports: pinned (translations fixed, rotations free);
	- loads (12 Robot load cases) are not set up yet.
*/

namespace
{
	static FILE* open(const char* path)
	{
		FILE* file = fopen(path, "r");
		if(!file) throw std::runtime_error(std::string("Error: unable to open ") + path);
		return file;
	}
	static std::vector<std::string> lines(const char* path)
	{
		char line[1024];
		std::vector<std::string> list;
		FILE* file = open(path);
		while(fgets(line, sizeof(line), file)) if(line[0] != '#' && line[0] != '\n') list.push_back(line);
		fclose(file);
		return list;
	}
	struct Bar
	{
		uint32_t label, nodes[2], section, material, release;
		double gamma, offsets[2][3];
	};
}

namespace bamboo
{
	void portico(fea::Model& model)
	{
		//types
		typedef fea::mesh::nodes::DOF dof;
		typedef fea::mesh::joints::Type joint;
		typedef fea::mesh::elements::Type element;
		//data
		static std::map<uint32_t, sections::CHS> tubes;
		static std::map<uint32_t, sections::Circle> rods;
		static std::map<uint32_t, materials::Uniaxial> materials;
		std::map<uint32_t, uint32_t> nodes;
		std::vector<Bar> bars;
		//materials
		for(const std::string& line : lines("data/portico/materials.dat"))
		{
			char name[64];
			uint32_t label;
			double E, G, nu, alpha, gamma, fy;
			if(sscanf(line.c_str(), "%u %63s %lf %lf %lf %lf %lf %lf", &label, name, &E, &G, &nu, &alpha, &gamma, &fy) != 8)
				throw std::runtime_error("Error: bad line in materials.dat: " + line);
			materials[label].elastic_modulus(E);
			materials[label].poisson_ratio(nu);
			materials[label].yield_stress(fy);
			materials[label].specific_mass(gamma / 9.81);
		}
		//sections
		for(const std::string& line : lines("data/portico/sections.dat"))
		{
			char name[64];
			uint32_t label;
			double D, t, A, J, Iy, Iz;
			if(sscanf(line.c_str(), "%u %63s %lf %lf %lf %lf %lf %lf", &label, name, &D, &t, &A, &J, &Iy, &Iz) != 8)
				throw std::runtime_error("Error: bad line in sections.dat: " + line);
			if(t > 0)
			{
				tubes[label].diameter(D);
				tubes[label].thickness(t);
				tubes[label].compute();
			}
			else
			{
				rods[label].diameter(D);
				rods[label].compute();
			}
		}
		//nodes
		for(const std::string& line : lines("data/portico/nodes.dat"))
		{
			double x[3];
			uint32_t label;
			if(sscanf(line.c_str(), "%u %lf %lf %lf", &label, x + 0, x + 1, x + 2) != 4)
				throw std::runtime_error("Error: bad line in nodes.dat: " + line);
			nodes[label] = model.mesh()->nodes().size();
			model.mesh()->create_node(x);
		}
		//bars
		for(const std::string& line : lines("data/portico/elements.dat"))
		{
			Bar bar;
			if(sscanf(line.c_str(), "%u %u %u %u %u %u %lf %lf %lf %lf %lf %lf %lf", &bar.label, &bar.nodes[0], &bar.nodes[1],
				&bar.section, &bar.material, &bar.release, &bar.gamma, &bar.offsets[0][0], &bar.offsets[0][1], &bar.offsets[0][2],
				&bar.offsets[1][0], &bar.offsets[1][1], &bar.offsets[1][2]) != 13)
				throw std::runtime_error("Error: bad line in elements.dat: " + line);
			bars.push_back(bar);
		}
		for(const Bar& bar : bars)
		{
			//end nodes (with rigid offsets)
			std::array<uint32_t, 2> ends;
			for(uint32_t i = 0; i < 2; i++)
			{
				const double* o = bar.offsets[i];
				ends[i] = nodes.at(bar.nodes[i]);
				if(o[0] != 0 || o[1] != 0 || o[2] != 0)
				{
					const double* x = model.mesh()->node(ends[i])->position();
					const uint32_t index = model.mesh()->nodes().size();
					model.mesh()->create_node(x[0] + o[0], x[1] + o[1], x[2] + o[2]);
					model.mesh()->create_joint(joint::Rigid3D, {ends[i], index});
					ends[i] = index;
				}
			}
			//element
			const bool truss = bar.release != 0 || rods.count(bar.section);
			model.mesh()->create_element(truss ? element::Truss3D : element::Beam3D, {ends[0], ends[1]});
			fea::mesh::elements::Frame* frame = (fea::mesh::elements::Frame*) model.mesh()->elements().back();
			frame->material(&materials.at(bar.material));
			if(tubes.count(bar.section)) frame->section(&tubes.at(bar.section));
			else frame->section(&rods.at(bar.section));
			//orientation (tubes are axisymmetric: any axis normal to the bar)
			if(!truss)
			{
				const double* x1 = model.mesh()->node(ends[0])->position();
				const double* x2 = model.mesh()->node(ends[1])->position();
				const double t[] = {x2[0] - x1[0], x2[1] - x1[1], x2[2] - x1[2]};
				const double c = fabs(t[2]) / sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
				math::Vec3& s = ((fea::mesh::elements::Beam3D*) frame)->major_axis();
				if(c < 0.9) s = {-t[1], t[0], 0};
				else s = {0, -t[2], t[1]};
			}
		}
		//supports
		for(const std::string& line : lines("data/portico/supports.dat"))
		{
			uint32_t label;
			if(sscanf(line.c_str(), "%u", &label) != 1)
				throw std::runtime_error("Error: bad line in supports.dat: " + line);
			model.boundary()->create_support(nodes.at(label), dof::Translation_1);
			model.boundary()->create_support(nodes.at(label), dof::Translation_2);
			model.boundary()->create_support(nodes.at(label), dof::Translation_3);
		}
	}
}
