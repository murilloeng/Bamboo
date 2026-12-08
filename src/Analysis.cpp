//std
#include <cmath>
#include <string>
#include <cstdio>
#include <stdexcept>
#include <filesystem>

//FEA
#include "FEA/inc/Model.hpp"
#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"
#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/StaticNonlinear.hpp"

//Bamboo
#include "Bamboo/inc/Analysis.hpp"
#include "Bamboo/inc/FrameData.hpp"

/*
	Load cases recovered from the Robot model: nodal forces only (no bar loads), in global axes.
	- 1 Modal and 2 DL1 have no loads in Robot (DL1 is empty: no self-weight), so they are not solved;
	- 3 to 9 Live Load 1 to 7: vertical nodal forces on the top nodes.

	Robot solved a linear (first order) analysis. FEA's StaticLinear solver is not implemented yet, so
	the cases are solved with StaticNonlinear in 10 load steps up to the full load; for these load
	levels the geometric nonlinearity is small, so the displacements should be close to Robot's.
*/

namespace
{
	//index of a node label in the mesh (frame creates data::nodes in order, before any offset node)
	static uint32_t node_index(uint32_t label)
	{
		for(uint32_t i = 0; i < std::size(bamboo::data::nodes); i++)
		{
			if(bamboo::data::nodes[i].label == label) return i;
		}
		throw std::runtime_error("Error: node " + std::to_string(label) + " not found!");
	}
	static const char* case_name(uint32_t number)
	{
		for(const bamboo::data::Case& c : bamboo::data::cases)
		{
			if(c.number == number) return c.name;
		}
		throw std::runtime_error("Error: load case " + std::to_string(number) + " not found!");
	}
}

namespace bamboo
{
	void loads(fea::Model& model, uint32_t number)
	{
		//data
		typedef fea::mesh::nodes::DOF dof;
		const dof dofs[] = {dof::Translation_1, dof::Translation_2, dof::Translation_3, dof::Rotation_1, dof::Rotation_2, dof::Rotation_3};
		//loads
		model.boundary()->create_load_case();
		fea::boundary::LoadCase* load_case = model.boundary()->load_cases().back();
		for(const data::Load& load : data::loads)
		{
			if(load.case_number != number) continue;
			for(uint32_t i = 0; i < 6; i++)
			{
				if(load.values[i] != 0) load_case->create_load_node(node_index(load.node), dofs[i], load.values[i]);
			}
		}
		if(load_case->loads_nodes().empty())
		{
			throw std::runtime_error(std::string("Error: load case ") + case_name(number) + " has no loads!");
		}
		model.boundary()->create_load_combination(model.boundary()->load_cases().size() - 1, false, 1);
	}

	void solve(fea::Model& model, uint32_t number)
	{
		//data
		typedef fea::mesh::nodes::DOF dof;
		const uint32_t apex = node_index(49);
		const std::string path = "results/" + std::to_string(number);
		fea::analysis::StaticNonlinear* solver = model.analysis()->solver_static_nonlinear();
		//setup
		solver->enable();
		solver->silent(true);
		solver->step_max(20);
		solver->step_size(1.00e-01);
		solver->watch_dof().node(apex);
		solver->watch_dof().dof(dof::Translation_3);
		solver->stop_criteria().load_max(1.00e+00);
		solver->load_combination(model.boundary()->load_combinations().size() - 1);
		solver->continuation().type(math::solvers::Continuation::Type::LoadControl);
		solver->stop_criteria().add_type(math::solvers::StopCriteria::Type::LoadLimitMaximum);
		//solve
		model.solve();
		//save
		std::filesystem::create_directories(path);
		model.save_results(path.c_str());
		solver->save((path + "/apex.txt").c_str(), {{apex, dof::Translation_1}, {apex, dof::Translation_2}, {apex, dof::Translation_3}});
		//compare with Robot
		double u_fea = 0, u_robot = 0, error = 0;
		const dof dofs[] = {dof::Translation_1, dof::Translation_2, dof::Translation_3};
		for(const data::Result& result : data::results)
		{
			if(result.case_number != number) continue;
			const fea::mesh::nodes::Node* node = model.mesh()->node(node_index(result.node));
			double a = 0, b = 0, d = 0;
			for(uint32_t i = 0; i < 3; i++)
			{
				const double u = node->state(dofs[i]);
				a += u * u;
				b += result.values[i] * result.values[i];
				d += (u - result.values[i]) * (u - result.values[i]);
			}
			u_fea = fmax(u_fea, sqrt(a));
			u_robot = fmax(u_robot, sqrt(b));
			error = fmax(error, sqrt(d));
		}
		const fea::mesh::nodes::Node* node = model.mesh()->node(apex);
		printf("%-26s max |u|: FEA %7.3f mm, Robot %7.3f mm, max node difference %7.3f mm | apex uz: FEA %7.3f mm\n", case_name(number),
			1e3 * u_fea, 1e3 * u_robot, 1e3 * error, 1e3 * node->state(dof::Translation_3));
	}
}
