use crate::blueprint::{Blueprint, MountKind};
use crate::math::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

// Punk-scrap structural hollow square steel tube (80mm x 80mm, 3.5mm wall, scaled for readable game deflection):
// Real axial stiffness EA >> transverse bending stiffness 12*EI/L^3 so triangles are ~15-35x stiffer than cantilevers!
const EFFECTIVE_EA: f32 = 2_400_000.0; // [N] Axial rigidity (stretching/compressing a triangle strut is super stiff)
const EFFECTIVE_EI: f32 = 16_500.0;    // [N*m^2] Flexural rigidity (long unbraced cantilevers visibly sag & bounce!)
const EFFECTIVE_GJ: f32 = 12_500.0;    // [N*m^2] Torsional rigidity (unbraced ladder frames twist over ruts!)

const SECTION_AREA_M2: f32 = 0.001_07;
const SECTION_MODULUS_BEND_M3: f32 = 0.000_024;
const SECTION_MODULUS_TORSION_M3: f32 = 0.000_036;

// Baseline A500 structural steel-weld yield & ultimate fracture thresholds [Pa] before `weld_toughness` multiplier:
const BASE_YIELD_STRESS_PA: f32 = 260_000_000.0; // 260 MPa weld heat-affected zone yield
const BASE_BREAK_STRESS_PA: f32 = 385_000_000.0; // 385 MPa ultimate weld snap

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StrutTelemetry {
    pub strut_id: u32,
    /// Normalized combined axial + bending + torsion fiber stress relative to ultimate break [0.0 .. 1.5+]
    pub stress_ratio: f32,
    /// Signed axial tension (+) / compression (-) [N]
    pub axial_force_n: f32,
    /// Peak bending moment across the tube [N*m]
    pub bending_moment_nm: f32,
    pub broken: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NodeFlexState {
    pub node_id: u32,
    pub mass_kg: f32,
    pub rest_pos: Vec3,
    pub plastic_offset: Vec3,
    pub elastic_disp: Vec3,
    pub vel: Vec3,
    pub theta: Vec3,
    pub omega: Vec3,
    pub connected_to_cab: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FrameFlexSolver {
    pub nodes: Vec<NodeFlexState>,
    pub struts: Vec<StrutTelemetry>,
    pub cab_node_idx: usize,
    pub max_stress_ratio: f32,
    pub broken_count: usize,
    pub permanently_bent: bool,
}

impl FrameFlexSolver {
    pub fn from_blueprint(bp: &Blueprint) -> Self {
        let cab_node_id = bp
            .cab_mount()
            .map(|m| m.node_id)
            .or_else(|| bp.nodes.first().map(|n| n.id))
            .unwrap_or(1);

        let mut nodes: Vec<NodeFlexState> = bp
            .nodes
            .iter()
            .map(|n| NodeFlexState {
                node_id: n.id,
                mass_kg: 12.0,
                rest_pos: n.vec(),
                plastic_offset: Vec3::ZERO,
                elastic_disp: Vec3::ZERO,
                vel: Vec3::ZERO,
                theta: Vec3::ZERO,
                omega: Vec3::ZERO,
                connected_to_cab: true,
            })
            .collect();

        // Distribute strut & mounted organ masses onto nodes
        for s in &bp.struts {
            if let (Some(ia), Some(ib)) = (
                nodes.iter().position(|n| n.node_id == s.a),
                nodes.iter().position(|n| n.node_id == s.b),
            ) {
                let len = (nodes[ib].rest_pos - nodes[ia].rest_pos).length();
                let half_m = 0.5 * len * 28.0;
                nodes[ia].mass_kg += half_m;
                nodes[ib].mass_kg += half_m;
            }
        }
        for m in &bp.mounts {
            if let Some(idx) = nodes.iter().position(|n| n.node_id == m.node_id) {
                // Cab acts as the co-rotational anchor; non-cab masses load their mounting nodes!
                nodes[idx].mass_kg += m.kind.mass_kg();
            }
        }

        let cab_node_idx = nodes
            .iter()
            .position(|n| n.node_id == cab_node_id)
            .unwrap_or(0);

        let struts = bp
            .struts
            .iter()
            .map(|s| StrutTelemetry {
                strut_id: s.id,
                stress_ratio: 0.0,
                axial_force_n: 0.0,
                bending_moment_nm: 0.0,
                broken: false,
            })
            .collect();

        let mut solver = Self {
            nodes,
            struts,
            cab_node_idx,
            max_stress_ratio: 0.0,
            broken_count: 0,
            permanently_bent: false,
        };
        solver.recompute_connectivity(bp);
        solver
    }

    pub fn deformed_node_pos(&self, node_id: u32) -> Option<Vec3> {
        self.nodes
            .iter()
            .find(|n| n.node_id == node_id)
            .map(|n| n.rest_pos + n.plastic_offset + n.elastic_disp)
    }

    pub fn node_rotation(&self, node_id: u32) -> Vec3 {
        self.nodes
            .iter()
            .find(|n| n.node_id == node_id)
            .map(|n| n.theta)
            .unwrap_or(Vec3::ZERO)
    }

    pub fn is_node_connected(&self, node_id: u32) -> bool {
        self.nodes
            .iter()
            .find(|n| n.node_id == node_id)
            .map(|n| n.connected_to_cab)
            .unwrap_or(false)
    }

    /// Recompute BFS graph connectivity from the Sealed Biostasis Cab across unbroken struts.
    pub fn recompute_connectivity(&mut self, bp: &Blueprint) {
        for n in &mut self.nodes {
            n.connected_to_cab = false;
        }
        if self.nodes.is_empty() {
            return;
        }
        let start = self.cab_node_idx.min(self.nodes.len() - 1);
        self.nodes[start].connected_to_cab = true;
        let mut queue = VecDeque::new();
        queue.push_back(self.nodes[start].node_id);

        while let Some(curr_id) = queue.pop_front() {
            for (si, s) in bp.struts.iter().enumerate() {
                if self.struts.get(si).map(|st| st.broken).unwrap_or(false) {
                    continue;
                }
                let neighbor = if s.a == curr_id {
                    Some(s.b)
                } else if s.b == curr_id {
                    Some(s.a)
                } else {
                    None
                };
                if let Some(nid) = neighbor {
                    if let Some(node) = self.nodes.iter_mut().find(|n| n.node_id == nid) {
                        if !node.connected_to_cab {
                            node.connected_to_cab = true;
                            queue.push_back(nid);
                        }
                    }
                }
            }
        }
    }

    /// Step co-rotational 3D Euler-Bernoulli beam + axial truss dynamics in chassis local space.
    /// `ext_node_forces_local` holds suspension + crash contact forces per `self.nodes` index;
    /// `apparent_grav_local` is `(g_local - chassis_accel_local)` so hard landings & cornering G's flex the frame!
    pub fn step_elastic(
        &mut self,
        bp: &Blueprint,
        ext_node_forces_local: &[Vec3],
        apparent_grav_local: Vec3,
        dt: f32,
    ) {
        if !bp.tuning.frame_flex || self.nodes.len() <= 1 {
            self.max_stress_ratio = 0.0;
            for n in &mut self.nodes {
                n.elastic_disp = Vec3::ZERO;
                n.vel = Vec3::ZERO;
                n.theta = Vec3::ZERO;
                n.omega = Vec3::ZERO;
            }
            for st in &mut self.struts {
                if !st.broken {
                    st.stress_ratio = 0.0;
                }
            }
            return;
        }

        let toughness = bp.tuning.weld_toughness.clamp(0.30, 5.0);
        let yield_pa = BASE_YIELD_STRESS_PA * toughness;
        let break_pa = BASE_BREAK_STRESS_PA * toughness;

        const SUBSTEPS: usize = 6;
        let sub_dt = dt / (SUBSTEPS as f32);
        let n_len = self.nodes.len();
        let mut forces = vec![Vec3::ZERO; n_len];
        let mut moments = vec![Vec3::ZERO; n_len];
        let mut any_newly_broken = false;

        // Pre-map strut endpoint indices and check which struts belong to a closed structural triangle!
        let endpoints: Vec<Option<(usize, usize)>> = bp
            .struts
            .iter()
            .map(|s| {
                let ia = self.nodes.iter().position(|n| n.node_id == s.a)?;
                let ib = self.nodes.iter().position(|n| n.node_id == s.b)?;
                Some((ia, ib))
            })
            .collect();

        let mut adj = vec![vec![false; n_len]; n_len];
        for (si, ep) in endpoints.iter().enumerate() {
            if self.struts.get(si).map(|s| s.broken).unwrap_or(true) {
                continue;
            }
            if let Some((ia, ib)) = *ep {
                adj[ia][ib] = true;
                adj[ib][ia] = true;
            }
        }
        let in_triangle: Vec<bool> = endpoints
            .iter()
            .map(|ep| {
                let Some((ia, ib)) = *ep else { return false };
                (0..n_len).any(|k| k != ia && k != ib && adj[ia][k] && adj[ib][k])
            })
            .collect();

        for sub in 0..SUBSTEPS {
            for i in 0..n_len {
                if i == self.cab_node_idx || !self.nodes[i].connected_to_cab {
                    forces[i] = Vec3::ZERO;
                    moments[i] = Vec3::ZERO;
                    continue;
                }
                let ext = ext_node_forces_local.get(i).copied().unwrap_or(Vec3::ZERO);
                // Nodal inertial + gravitational load + structural damping
                forces[i] = apparent_grav_local * self.nodes[i].mass_kg + ext - self.nodes[i].vel * 165.0;
                moments[i] = -self.nodes[i].omega * 85.0;
            }

            let mut step_max_stress = 0.0_f32;

            for (si, ep) in endpoints.iter().enumerate() {
                let Some((ia, ib)) = *ep else { continue };
                if self.struts[si].broken {
                    self.struts[si].stress_ratio = 0.0;
                    continue;
                }

                let rest_a = self.nodes[ia].rest_pos + self.nodes[ia].plastic_offset;
                let rest_b = self.nodes[ib].rest_pos + self.nodes[ib].plastic_offset;
                let d0 = rest_b - rest_a;
                let l0 = d0.length().max(0.20);
                let axis0 = d0 * (1.0 / l0);

                let cur_a = rest_a + self.nodes[ia].elastic_disp;
                let cur_b = rest_b + self.nodes[ib].elastic_disp;
                let d_cur = cur_b - cur_a;
                let l_cur = d_cur.length().max(0.05);
                let axis_cur = d_cur * (1.0 / l_cur);

                // 1. Axial Truss Force (EA / L) — huge stiffness for triangulated trusses!
                let dl = l_cur - l0;
                let rel_v = self.nodes[ib].vel - self.nodes[ia].vel;
                let k_axial = (EFFECTIVE_EA / l0).min(2_600_000.0);
                let c_axial = 2_400.0;
                let f_axial_scalar = k_axial * dl + c_axial * rel_v.dot(axis_cur);
                let f_axial = axis_cur * f_axial_scalar;

                // 2. 3D Euler-Bernoulli Transverse Bending Shear & Moment (12*EI/L^3)
                // Notice how 1/L^3 makes long unbraced cantilevers dramatically softer than triangles!
                let rel_u = self.nodes[ib].elastic_disp - self.nodes[ia].elastic_disp;
                let rel_u_perp = rel_u - axis0 * rel_u.dot(axis0);
                let avg_theta = (self.nodes[ia].theta + self.nodes[ib].theta) * 0.5;
                let bend_deflection = rel_u_perp - avg_theta.cross(d0) * 0.5;

                let k_bend = (12.0 * EFFECTIVE_EI / (l0 * l0 * l0)).min(280_000.0);
                let rel_v_perp = rel_v - axis0 * rel_v.dot(axis0);
                let f_shear = bend_deflection * k_bend + rel_v_perp * 620.0;

                // End moments from transverse shear + relative joint rotation
                let d_theta = self.nodes[ib].theta - self.nodes[ia].theta;
                let twist_angle = d_theta.dot(axis0);
                let d_theta_bend = d_theta - axis0 * twist_angle;

                let k_rot_bend = (4.0 * EFFECTIVE_EI / l0).min(45_000.0);
                let k_twist = (EFFECTIVE_GJ / l0).min(35_000.0);

                let m_couple = d0.cross(f_shear) * 0.5;
                let m_diff = d_theta_bend * k_rot_bend + axis0 * (twist_angle * k_twist);

                forces[ia] += f_axial + f_shear;
                forces[ib] -= f_axial + f_shear;

                moments[ia] += m_couple + m_diff;
                moments[ib] += m_couple - m_diff;

                // 3. Combined Fiber Stress (Axial + Peak Root Bending + Torsion) on final substep.
                // Closed structural triangles carry load primarily as axial truss force with gusseted
                // secondary-bending relief, whereas unbraced cantilevers take 100% root bending stress!
                if sub + 1 == SUBSTEPS {
                    let bend_relief = if in_triangle[si] { 0.28 } else { 1.0 };
                    let peak_moment_nm = ((m_couple.length() + m_diff.length())
                        .max(f_shear.length() * l0 * 0.5))
                        * bend_relief;
                    let torsion_nm = (twist_angle * k_twist).abs() * bend_relief;
                    let sigma_pa = (f_axial_scalar.abs() / SECTION_AREA_M2)
                        + (peak_moment_nm / SECTION_MODULUS_BEND_M3)
                        + (torsion_nm / SECTION_MODULUS_TORSION_M3);
                    let ratio = sigma_pa / break_pa;

                    self.struts[si].axial_force_n = f_axial_scalar;
                    self.struts[si].bending_moment_nm = peak_moment_nm;
                    self.struts[si].stress_ratio = ratio;
                    step_max_stress = step_max_stress.max(ratio);

                    // Plastic Yield (permanent punk-scrap banana-frame bend!)
                    if bp.tuning.allow_fracture && sigma_pa > yield_pa {
                        let excess = ((sigma_pa - yield_pa) / break_pa).clamp(0.0, 0.25);
                        if ia != self.cab_node_idx {
                            let step_p = self.nodes[ia].elastic_disp * (excess * 0.18);
                            self.nodes[ia].plastic_offset =
                                clamp_vec_len(self.nodes[ia].plastic_offset + step_p, 0.45);
                            self.nodes[ia].elastic_disp -= step_p;
                        }
                        if ib != self.cab_node_idx {
                            let step_p = self.nodes[ib].elastic_disp * (excess * 0.18);
                            self.nodes[ib].plastic_offset =
                                clamp_vec_len(self.nodes[ib].plastic_offset + step_p, 0.45);
                            self.nodes[ib].elastic_disp -= step_p;
                        }
                        self.permanently_bent = true;
                    }

                    // Ultimate Weld Fracture!
                    if bp.tuning.allow_fracture && sigma_pa > break_pa {
                        self.struts[si].broken = true;
                        self.struts[si].stress_ratio = 1.25;
                        self.broken_count += 1;
                        any_newly_broken = true;
                    }
                }
            }

            // Semi-implicit integration of co-rotational node displacements & joint angles
            for i in 0..n_len {
                if i == self.cab_node_idx || !self.nodes[i].connected_to_cab {
                    self.nodes[i].elastic_disp = self.nodes[i].elastic_disp * 0.92;
                    self.nodes[i].vel = Vec3::ZERO;
                    self.nodes[i].omega = Vec3::ZERO;
                    continue;
                }
                let node = &mut self.nodes[i];
                let inv_m = 1.0 / node.mass_kg.max(10.0);
                let inv_j = 1.0 / (node.mass_kg * 0.18).max(3.5);

                node.vel += forces[i] * (inv_m * sub_dt);
                node.vel = clamp_vec_len(node.vel, 6.0);
                let dv = node.vel * sub_dt;
                node.elastic_disp += dv;
                node.elastic_disp = clamp_vec_len(node.elastic_disp, 0.48);

                node.omega += moments[i] * (inv_j * sub_dt);
                node.omega = clamp_vec_len(node.omega, 12.0);
                let dw = node.omega * sub_dt;
                node.theta += dw;
                node.theta = clamp_vec_len(node.theta, 0.55);
            }

            if sub + 1 == SUBSTEPS {
                self.max_stress_ratio = step_max_stress;
            }
        }

        if any_newly_broken {
            self.recompute_connectivity(bp);
        }
    }
}

#[inline]
fn clamp_vec_len(v: Vec3, max_len: f32) -> Vec3 {
    let l = v.length();
    if l > max_len && l > 1e-6 {
        v * (max_len / l)
    } else {
        v
    }
}

/// Static structural vulnerability heuristic for the Compromise Radar (checks average node degree / unbraced valence-1 cantilevers).
pub fn structural_rigidity_score(bp: &Blueprint) -> (f32, usize) {
    if bp.nodes.len() <= 1 || bp.struts.is_empty() {
        return (0.2, 0);
    }
    let mut degrees = vec![0usize; bp.nodes.len()];
    for s in &bp.struts {
        if let Some(ia) = bp.nodes.iter().position(|n| n.id == s.a) {
            degrees[ia] += 1;
        }
        if let Some(ib) = bp.nodes.iter().position(|n| n.id == s.b) {
            degrees[ib] += 1;
        }
    }
    // Count heavy leaf/degree-1 cantilever nodes holding mounts or long >1.25m single struts
    let mut unbraced_heavy_leaves = 0usize;
    for (idx, &deg) in degrees.iter().enumerate() {
        let nid = bp.nodes[idx].id;
        let has_heavy = bp
            .mounts
            .iter()
            .any(|m| m.node_id == nid && matches!(m.kind, MountKind::Weight | MountKind::Cab | MountKind::Motor));
        if deg <= 1 && has_heavy {
            unbraced_heavy_leaves += 1;
        }
    }
    let avg_deg = (degrees.iter().sum::<usize>() as f32) / (bp.nodes.len() as f32);
    // Triangulated spaceframe has avg_deg >= 2.7 and 0 unbraced heavy leaves
    let base = ((avg_deg - 1.2) / 1.8).clamp(0.15, 1.0);
    let penalty = (unbraced_heavy_leaves as f32) * 0.28;
    ((base - penalty).clamp(0.10, 1.0), unbraced_heavy_leaves)
}
