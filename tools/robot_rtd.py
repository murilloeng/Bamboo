#!/usr/bin/env python3
"""Extract nodes, bars, sections, materials, supports, releases, offsets and
node couplings from an Autodesk Robot .rtd file (OLE compound document).

The .rtd layout is undocumented; the table meanings below were reverse
engineered from "2025 OFFSETS PORTICO MODELO ESCALA 1_3 DSc.rtd" and checked
against the SAT wireframe export of the same structure.

usage: python3 robot_rtd.py model.rtd inc/FrameData.hpp src/FrameData.cpp

The tables are written as plain-text .dat files in a temporary folder and then
converted into C++: declarations in inc/FrameData.hpp, data in src/FrameData.cpp.
"""
import math, os, struct, sys
import olefile

class RTD:
	def __init__(self, path):
		self.ole = olefile.OleFileIO(path)
	def raw(self, name):
		return self.ole.openstream(name.split('/')).read()
	def table(self, name):
		d = self.raw(name)
		_, rs, hs, n = struct.unpack_from('<HHII', d)
		return [d[hs + i * rs: hs + (i + 1) * rs] for i in range(n)]
	def ints(self, name, fmt = '<i'):
		return [struct.unpack(fmt, r[:struct.calcsize(fmt)])[0] for r in self.table(name)]

def main(path, out):
	r = RTD(path)
	S, L = 'RV6STR/', 'RV6STR.003/'
	#labels (global label table: name + reference into the label database .003)
	names = r.raw(L + 'LnmNAM')[32:]
	def label_name(atr):
		_, off, ln, _ = struct.unpack('<iiii', atr)
		s = names[off - 1: off - 1 + ln]
		return s.decode('utf-16-le') if b'\0' in s else s.decode('latin1')
	lb_name = [label_name(a) for a in r.table(L + 'LnmATR')]
	lb_ref = r.ints(L + 'LBREC')
	#nodes
	node_label = r.ints(S + 'NDNUM')
	node_xyz = [struct.unpack('<3d', x) for x in r.table(S + 'NDCOR')]
	#elements (type 1000 = deleted records)
	el_label = r.ints(S + 'ELNUM')
	el_nodes = [struct.unpack('<ii', x) for x in r.table(S + 'ELDAT')]
	el_type = r.ints(S + 'ELTYP', '<h')
	el_mat = r.ints(S + 'ELA00')
	el_sec = r.ints(S + 'ELA01')
	el_off = r.ints(S + 'ELA02')
	el_rel = r.ints(S + 'ELA03')
	el_ang = r.ints(S + 'ELANG', '<d')
	#bars referenced by the DS records are not real bars: each one lies on top of a released
	#(pinned-pinned) bar and is tied to it through its own pair of coincident nodes. Robot's file
	#summary counts 145 bars, i.e. without them, so they and the DS records are dropped.
	ds = [struct.unpack('<4i', x) for x in r.table(S + 'DSREC')]
	ghost = {c - 1 for a, b, c, d in ds if a and b and c}
	active = [i for i in range(len(el_label)) if el_type[i] == 0 and i not in ghost]
	used_nodes = sorted({n for i in active for n in el_nodes[i]})
	#structure label lists -> global labels (1-based)
	sec_lbl = r.ints(S + 'SBREC.LBL')
	mat_lbl = r.ints(S + 'MAREC.LBL')
	off_lbl = r.ints(S + 'EXREC.LBL')
	rel_lbl = r.ints(S + 'RLREC.LBL')
	sup_lbl = r.ints(S + 'SUREC.LBL')
	#label database
	sec_dim = [struct.unpack('<33d', x[:264]) for x in r.table(L + 'SRDIM')]
	sec_dt = [struct.unpack('<2d', x[:16]) for x in r.table(L + 'SNDAT')]
	mat_dat = [struct.unpack('<6d', x) for x in r.table(L + 'MADAT')]
	off_vec = [struct.unpack('<6d', x) for x in r.table(L + 'EXCOR')]
	off_row = [struct.unpack('<ii', x)[1] for x in r.table(L + 'EXREC')]
	rel_flg = [struct.unpack('<Q', x)[0] for x in r.table(L + 'RLFLG')]
	sup_flg = r.ints(L + 'SUFLG', '<H')
	#default material: the only bamboo material attached to the structure
	default_mat = next(l for l in mat_lbl if l and lb_name[l - 1].upper().startswith('BAMBOO'))
	dofs = ['ux', 'uy', 'uz', 'rx', 'ry', 'rz']
	def free(flags, shift = 0):
		return ','.join(d for k, d in enumerate(dofs) if flags >> (k + shift) & 1) or '-'
	os.makedirs(out, exist_ok = True)
	#materials
	mats = sorted({mat_lbl[m - 1] if m else default_mat for m in (el_mat[i] for i in active)})
	with open(os.path.join(out, 'materials.dat'), 'w') as f:
		f.write('#label name E[Pa] G[Pa] nu alpha[1/K] gamma[N/m3] fy[Pa]\n')
		for l in mats:
			E, G, nu, a, g, fy = mat_dat[lb_ref[l - 1] - 1]
			f.write('%3d %-10s %.6e %.6e %.3f %.3e %.6e %.6e\n' % (l, lb_name[l - 1].replace(' ', '_'), E, G, nu, a, g, fy))
	#sections
	secs = sorted({sec_lbl[el_sec[i] - 1] for i in active})
	with open(os.path.join(out, 'sections.dat'), 'w') as f:
		f.write('#label name D[m] t[m](0=solid) A[m2] J[m4] Iy[m4] Iz[m4]\n')
		for l in secs:
			k = lb_ref[l - 1] - 1
			dm = sec_dim[k]
			D, t = sec_dt[k]
			f.write('%3d %-14s %.4f %.4f %.6e %.6e %.6e %.6e\n' % (l, lb_name[l - 1].replace(' ', '_'), D, t, dm[1], dm[4], dm[5], dm[6]))
	#nodes
	with open(os.path.join(out, 'nodes.dat'), 'w') as f:
		f.write('#label x[m] y[m] z[m]\n')
		for n in sorted(used_nodes, key = lambda n: node_label[n - 1]):
			f.write('%4d %+.6f %+.6f %+.6f\n' % ((node_label[n - 1],) + node_xyz[n - 1]))
	#elements
	with open(os.path.join(out, 'elements.dat'), 'w') as f:
		f.write('#label node_1 node_2 section material release gamma[rad] offset_1(dx dy dz) offset_2(dx dy dz) [m, global]\n')
		for i in sorted(active, key = lambda i: el_label[i]):
			a, b = el_nodes[i]
			sec = sec_lbl[el_sec[i] - 1]
			mat = mat_lbl[el_mat[i] - 1] if el_mat[i] else default_mat
			rel = rel_lbl[el_rel[i] - 1] if i < len(el_rel) and el_rel[i] else 0
			off = (0.0,) * 6
			if i < len(el_off) and el_off[i]:
				#the label reference indexes EXREC, whose second field is the EXCOR row: this reading matches
				#Robot's own results once the beams are subdivided (reading EXCOR directly gives 2.4x softer)
				off = off_vec[off_row[lb_ref[off_lbl[el_off[i] - 1] - 1] - 1] - 1]
			f.write('%4d %4d %4d %3d %3d %3d %+.4f' % (el_label[i], node_label[a - 1], node_label[b - 1], sec, mat, rel, el_ang[i]))
			f.write(' %+.4f %+.4f %+.4f %+.4f %+.4f %+.4f\n' % off)
	#releases
	with open(os.path.join(out, 'releases.dat'), 'w') as f:
		f.write('#label name free_dofs_node_1 free_dofs_node_2\n')
		for l in sorted({rel_lbl[el_rel[i] - 1] for i in active if i < len(el_rel) and el_rel[i]}):
			fl = rel_flg[lb_ref[l - 1] - 1]
			f.write('%3d %s %s %s\n' % (l, lb_name[l - 1], free(fl), free(fl, 6)))
	#supports
	with open(os.path.join(out, 'supports.dat'), 'w') as f:
		f.write('#node label free_dofs (all other dofs fixed)\n')
		for (n, _), l in zip([struct.unpack('<ii', x) for x in r.table(S + 'SUREC')], sup_lbl):
			f.write('%4d %s %s\n' % (node_label[n - 1], lb_name[l - 1], free(sup_flg[lb_ref[l - 1] - 1])))
	#load cases (names, Robot numbers)
	case_number = r.ints(S + 'LDNUM')
	case_names = r.raw(S + 'NMNAM')[32:]
	def case_name(atr):
		a, off, ln, _ = struct.unpack('<iiii', atr)
		return case_names[off - 1: off - 1 + ln].decode('utf-16-le').strip() if a else ''
	cases = [(k, case_number[k], case_name(x)) for k, x in enumerate(r.table(S + 'NMATR'))]
	cases = [c for c in cases if c[2]]
	with open(os.path.join(out, 'cases.dat'), 'w') as f:
		f.write('#number name\n')
		for _, n, name in cases:
			f.write('%d %s\n' % (n, name.replace(' ', '_')))
	#nodal loads: value in LDREC, case in LO1ATR, nodes as a bitset over the node records (LLATR -> LLDAT/LLTYP)
	words = [struct.unpack('<I', x)[0] for x in r.table(S + 'LLDAT')]
	words_index = r.ints(S + 'LLTYP')
	with open(os.path.join(out, 'loads.dat'), 'w') as f:
		f.write('#case node Fx Fy Fz Mx My Mz [N, N.m, global]\n')
		for x, o, l in zip(r.table(S + 'LDREC'), r.table(S + 'LO1ATR'), r.table(S + 'LLATR')):
			value = struct.unpack('<16d', x)[:6]
			case = case_number[struct.unpack('<4i', o)[3] - 1]
			_, first, count, _ = struct.unpack('<4i', l)
			for w in range(first - 1, first - 1 + count):
				bits = ~words[w] & 0xffffffff
				for b in range(32):
					if bits >> b & 1:
						f.write('%d %d %+.6e %+.6e %+.6e %+.6e %+.6e %+.6e\n' % ((case, node_label[32 * (words_index[w] - 1) + b]) + value))
	#Robot results: nodal displacements per case (LRA03 -> LRCOR), for comparison
	results = [struct.unpack('<6d', x) for x in r.table(S + 'LRCOR')]
	with open(os.path.join(out, 'results.dat'), 'w') as f:
		f.write('#case node ux uy uz rx ry rz [m, rad] (Robot, linear analysis)\n')
		for k, x in enumerate(r.table(S + 'LRA03')):
			first, count, _ = struct.unpack('<3i', x)
			if not first: continue
			for i in range(count):
				if i + 1 in used_nodes:
					f.write('%d %d %+.6e %+.6e %+.6e %+.6e %+.6e %+.6e\n' % ((case_number[k], node_label[i]) + results[first - 1 + i]))
	print('nodes %d, elements %d, sections %d, materials %d' % (len(used_nodes), len(active), len(secs), len(mats)))


def header(dat, hpp, cpp):
	"""write the extracted tables as C++: declarations in hpp and definitions in cpp"""
	def rows(name):
		return [l.split() for l in open(os.path.join(dat, name)) if not l.startswith('#') and l.strip()]
	def vec(v):
		return '{%s}' % ', '.join(v)
	def text(v):
		return '"%s"' % v.replace('_', ' ')
	structs, externs = [], []
	c = ['//Bamboo', '#include "Bamboo/inc/FrameData.hpp"', '', '//generated by tools/robot_rtd.py from',
		'//"2025 OFFSETS PORTICO MODELO ESCALA 1_3 DSc.rtd" (Robot)', '//units: m, N, Pa', '', 'namespace bamboo', '{', '\tnamespace data', '\t{']
	def block(struct, fields, name, data):
		#members: double first, then uint32_t (Material: label and name first)
		structs.append('\t\tstruct %s' % struct)
		structs.append('\t\t{')
		for f in fields: structs.append('\t\t\t%s;' % f)
		structs.append('\t\t};')
		externs.append('\t\textern const %s %s[%d];' % (struct, name, len(data)))
		c.append('\t\tconst %s %s[%d] = {' % (struct, name, len(data)))
		for d in data: c.append('\t\t\t{%s},' % ', '.join(d))
		c.append('\t\t};')
	block('Material', ['uint32_t label', 'const char* name', 'double E, G, nu, alpha, gamma, fy'], 'materials',
		[[r[0], text(r[1])] + r[2:8] for r in rows('materials.dat')])
	block('Section', ['double D, t, A, J, Iy, Iz', 'uint32_t label', 'const char* name'], 'sections',
		[r[2:8] + [r[0], text(r[1])] for r in rows('sections.dat')])
	block('Node', ['double x, y, z', 'uint32_t label'], 'nodes', [r[1:4] + [r[0]] for r in rows('nodes.dat')])
	block('Bar', ['double offset_1[3], offset_2[3]', 'uint32_t label, node_1, node_2, section, material, release'], 'bars',
		[[vec(r[7:10]), vec(r[10:13])] + r[:6] for r in rows('elements.dat')])
	block('Case', ['uint32_t number', 'const char* name'], 'cases', [[r[0], text(r[1])] for r in rows('cases.dat')])
	block('Load', ['double values[6]', 'uint32_t case_number, node'], 'loads', [[vec(r[2:8]), r[0], r[1]] for r in rows('loads.dat')])
	block('Result', ['double values[6]', 'uint32_t case_number, node'], 'results', [[vec(r[2:8]), r[0], r[1]] for r in rows('results.dat')])
	supports = [r[0] for r in rows('supports.dat')]
	externs.append('\t\textern const uint32_t supports[%d];' % len(supports))
	c.append('\t\tconst uint32_t supports[%d] = {%s};' % (len(supports), ', '.join(supports)))
	c += ['\t}', '}', '']
	#releases (all pinned-pinned: rx, ry, rz free at node 1 and ry, rz free at node 2) and supports
	#(pinned) are described in Frame.cpp
	order = ['bars', 'cases', 'nodes', 'loads', 'results', 'sections', 'supports', 'materials']
	externs.sort(key = lambda e: order.index(e.split()[3].split('[')[0]))
	h = ['#pragma once', '', '//std', '#include <cstdint>', '', 'namespace bamboo', '{', '\tnamespace data', '\t{'] + structs + [''] + externs + ['\t}', '}']
	open(hpp, 'w').write('\n'.join(h))
	open(cpp, 'w').write('\n'.join(c))

if __name__ == '__main__':
	import tempfile
	with tempfile.TemporaryDirectory() as dat:
		main(sys.argv[1], dat)
		header(dat, sys.argv[2], sys.argv[3])
