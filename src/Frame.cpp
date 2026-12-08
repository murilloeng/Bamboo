//std
#include <map>
#include <cmath>
#include <array>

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
#include "Bamboo/inc/Frame.hpp"
#include "Bamboo/inc/PorticoData.hpp"

/*
	Model of the 1:3 scale bamboo portico, hard-coded in inc/PorticoData.hpp (extracted from the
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

namespace bamboo
{
	void frame(fea::Model& model)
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
		//materials
		for(const portico::Material& m : portico::materials)
		{
			materials[m.label].elastic_modulus(m.E);
			materials[m.label].poisson_ratio(m.nu);
			materials[m.label].yield_stress(m.fy);
			materials[m.label].specific_mass(m.gamma / 9.81);
		}
		//sections
		for(const portico::Section& s : portico::sections)
		{
			if(s.t > 0)
			{
				tubes[s.label].diameter(s.D);
				tubes[s.label].thickness(s.t);
				tubes[s.label].compute();
			}
			else
			{
				rods[s.label].diameter(s.D);
				rods[s.label].compute();
			}
		}
		//nodes
		for(const portico::Node& n : portico::nodes)
		{
			nodes[n.label] = model.mesh()->nodes().size();
			model.mesh()->create_node(n.x, n.y, n.z);
		}
		//bars
		for(const portico::Bar& bar : portico::bars)
		{
			//end nodes (with rigid offsets)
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
		for(const uint32_t label : portico::supports)
		{
			model.boundary()->create_support(nodes.at(label), dof::Translation_1);
			model.boundary()->create_support(nodes.at(label), dof::Translation_2);
			model.boundary()->create_support(nodes.at(label), dof::Translation_3);
		}
	}
}
