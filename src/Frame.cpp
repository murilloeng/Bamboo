//std
#include <map>
#include <cmath>
#include <array>
#include <vector>
#include <string>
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
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/StaticLinear.hpp"

//Bamboo
#include "Bamboo/inc/Frame.hpp"
#include "Bamboo/inc/FrameData.hpp"

//compare
static void compare(const fea::Model& model, uint32_t load_case)
{
	typedef fea::mesh::nodes::DOF dof;
	double u_fea = 0, u_robot = 0, error = 0;
	const dof dofs[] = {dof::Translation_1, dof::Translation_2, dof::Translation_3};
	for(const bamboo::data::Result& result : bamboo::data::results)
	{
		uint32_t index = 0;
		double a = 0, b = 0, d = 0;
		if(result.case_number != load_case) continue;
		while(bamboo::data::nodes[index].label != result.node) index++;
		for(uint32_t i = 0; i < 3; i++)
		{
			const double u = model.mesh()->node(index)->state(dofs[i]);
			a += u * u;
			b += result.values[i] * result.values[i];
			d += (u - result.values[i]) * (u - result.values[i]);
		}
		u_fea = fmax(u_fea, sqrt(a));
		u_robot = fmax(u_robot, sqrt(b));
		error = fmax(error, sqrt(d));
	}
	printf("case %u max |u|: FEA %7.3f mm, Robot %7.3f mm, max node difference %7.3f mm\n", load_case, 1e3 * u_fea, 1e3 * u_robot, 1e3 * error);
}

namespace bamboo
{
	void frame(fea::Model& model, uint32_t load_case)
	{
		//types
		typedef fea::mesh::nodes::DOF dof;
		typedef fea::mesh::joints::Type joint;
		typedef fea::mesh::elements::Type element;
		//data
		std::map<uint32_t, uint32_t> nodes;
		static std::map<uint32_t, sections::CHS> tubes;
		static std::map<uint32_t, sections::Circle> rods;
		static std::map<uint32_t, materials::Uniaxial> materials;
		//materials
		for(const data::Material& m : data::materials)
		{
			materials[m.label].yield_stress(m.fy);
			materials[m.label].poisson_ratio(m.nu);
			materials[m.label].elastic_modulus(m.E);
			materials[m.label].specific_mass(m.gamma / 9.81);
		}
		//sections
		for(const data::Section& section : data::sections)
		{
			if(section.t > 0)
			{
				tubes[section.label].diameter(section.D);
				tubes[section.label].thickness(section.t);
				tubes[section.label].compute();
			}
			else
			{
				rods[section.label].diameter(section.D);
				rods[section.label].compute();
			}
		}
		//nodes
		for(const data::Node& node : data::nodes)
		{
			nodes[node.label] = model.mesh()->nodes().size();
			model.mesh()->create_node(node.x, node.y, node.z);
		}
		//bars
		for(const data::Bar& bar : data::bars)
		{
			//end nodes
			std::array<uint32_t, 2> ends;
			const uint32_t labels[] = {bar.node_1, bar.node_2};
			const double* offsets[] = {bar.offset_1, bar.offset_2};
			for(uint32_t i = 0; i < 2; i++)
			{
				const double* o = offsets[i];
				ends[i] = nodes.at(labels[i]);
				if(o[0] != 0 || o[1] != 0 || o[2] != 0)
				{
					const double* x = model.mesh()->node(ends[i])->position();
					const uint32_t index = model.mesh()->nodes().size();
					model.mesh()->create_node(x[0] + o[0], x[1] + o[1], x[2] + o[2]);
					model.mesh()->create_joint(joint::Rigid3D, {ends[i], index});
					ends[i] = index;
				}
			}
			//elements: beams split into ns elements (Beam3D is a low order element), trusses kept whole
			const uint32_t ns = 4;
			const bool truss = bar.release != 0 || rods.count(bar.section);
			const double* x1 = model.mesh()->node(ends[0])->position();
			const double* x2 = model.mesh()->node(ends[1])->position();
			const double t[] = {x2[0] - x1[0], x2[1] - x1[1], x2[2] - x1[2]};
			const double x0[] = {x1[0], x1[1], x1[2]};
			for(uint32_t k = 0, n1 = ends[0], n2; k < (truss ? 1 : ns); k++, n1 = n2)
			{
				//node
				n2 = ends[1];
				if(!truss && k + 1 < ns)
				{
					n2 = model.mesh()->nodes().size();
					const double r = double(k + 1) / ns;
					model.mesh()->create_node(x0[0] + r * t[0], x0[1] + r * t[1], x0[2] + r * t[2]);
				}
				//element
				model.mesh()->create_element(truss ? element::Truss3D : element::Beam3D, {n1, n2});
				fea::mesh::elements::Frame* frame = (fea::mesh::elements::Frame*) model.mesh()->elements().back();
				frame->material(&materials.at(bar.material));
				if(tubes.count(bar.section)) frame->section(&tubes.at(bar.section));
				else frame->section(&rods.at(bar.section));
				//orientation
				if(!truss)
				{
					const double c = fabs(t[2]) / sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
					math::Vec3& s = ((fea::mesh::elements::Beam3D*) frame)->major_axis();
					if(c < 0.9) s = {-t[1], t[0], 0};
					else s = {0, -t[2], t[1]};
				}
			}
		}
		//supports
		for(const uint32_t label : data::supports)
		{
			model.boundary()->create_support(nodes.at(label), dof::Translation_1);
			model.boundary()->create_support(nodes.at(label), dof::Translation_2);
			model.boundary()->create_support(nodes.at(label), dof::Translation_3);
		}
		//loads
		std::vector<uint32_t> order;
		for(uint32_t i = 0; i < std::size(data::cases); i++)
		{
			if(data::cases[i].number == load_case) order.insert(order.begin(), i);
			else order.push_back(i);
		}
		if(data::cases[order[0]].number != load_case)
		{
			throw std::runtime_error("Error: load case " + std::to_string(load_case) + " not found!");
		}
		const dof dofs[] = {dof::Translation_1, dof::Translation_2, dof::Translation_3, dof::Rotation_1, dof::Rotation_2, dof::Rotation_3};
		for(uint32_t k = 0; k < order.size(); k++)
		{
			const uint32_t i = order[k];
			model.boundary()->create_load_case();
			fea::boundary::LoadCase* fea_case = model.boundary()->load_cases().back();
			for(const data::Load& load : data::loads)
			{
				if(load.case_number != data::cases[i].number) continue;
				for(uint32_t j = 0; j < 6; j++)
				{
					if(load.values[j] != 0) fea_case->create_load_node(nodes.at(load.node), dofs[j], load.values[j]);
				}
			}
			model.boundary()->create_load_combination(k, false, 1);
		}
		if(model.boundary()->load_cases()[0]->loads_nodes().empty())
		{
			throw std::runtime_error(std::string("Error: load case ") + data::cases[order[0]].name + " has no loads!");
		}
		//solver
		model.analysis()->solver_static_linear()->enable();
		model.analysis()->solver_static_linear()->silent(true);
		model.analysis()->solver_static_linear()->load_combination(0);
		model.analysis()->solver_static_linear()->watch_dof().node(nodes.at(49));
		model.analysis()->solver_static_linear()->watch_dof().dof(dof::Translation_3);
		//solve
		model.solve();
		compare(model, load_case);
	}
}
