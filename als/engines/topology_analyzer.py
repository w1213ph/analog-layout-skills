"""Engine 3 — General Graph-Based Analog Topology & Layout Constraint Analyzer.

Inspired by ALIGN (graph/hierarchy extraction) and MAGICAL S3DET (graph-similarity
symmetry detection), implemented cleanly in pure Python with ZERO circuit-name or
instance-name hardcoding:

  * Parses any flattened SPICE/CDL `ParsedCircuit` (OTA, Bandgap, LDO, Comparator,
    Folded-Cascode, TIA, PPF, SAR preamp, etc.) strictly from device-pin bipartite
    graph structure and electrical parameters (model, W, L, nf, m, R, C, area).
  * Automatically extracts:
      1. Differential pairs & cross-coupled pairs
      2. Active differential loads (auto-tagged for paired zero-LOD ABBA)
      3. Multi-branch current mirrors with atomic unit quantization & integer ratios
      4. Cascode stacks with global intermediate-node fanout safety (`uncontacted_sd_eligible`)
      5. Ratioed resistor banks, BJT/diode 1:N arrays, and capacitor banks
         (explicitly distinguishing `DIFFERENTIAL_MATCHED_CAP` vs `SINGLE_ENDED_PARALLEL_CAP`)
      6. S3DET-style Weisfeiler-Lehman structural symmetry pairs & repeated isomorphic tiles
      7. Core vs. startup/auxiliary partitioning (prevents stray devices breaking symmetry)
      8. High-Z/sensitive nodes, differential net pairs, output-to-input isolation repulsion,
         well/substrate isolation walls, and decoupled multi-point power/guard-ring policy.
"""

from __future__ import annotations

import hashlib
import math
import re
from collections import defaultdict, deque
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

from ..device_semantics import normalize_mos_params
from ..plan_checker import FlattenedDevice, ParsedCircuit


_VDD_PAT = re.compile(r"^(?:A|D|IO)?V(?:DD|CC)\w*$", re.I)
_VSS_PAT = re.compile(r"^(?:A|D|IO)?V(?:SS|EE)\w*$|^(?:A|D)?GND\w*$|^0$|^SUB\w*$", re.I)
_CLK_PAT = re.compile(r"(?:^|_)(?:CLK|PHI\d*|RST|CK|LO[IQPN]?)(?:$|_)", re.I)


def _device_flavor(dev: FlattenedDevice) -> str:
    """Classify device physical family strictly from prefix + model string."""
    pfx = dev.prefix.upper()
    m = dev.model.lower()
    if pfx == "R" or any(k in m for k in ("res", "rpp", "rnp", "rnd", "rpd", "poly_r")):
        return "resistor"
    if pfx == "C" or any(k in m for k in ("mim", "mom", "cap", "cmim")):
        return "capacitor"
    if pfx == "Q" or any(k in m for k in ("pnp", "npn", "bjt")):
        return "bjt"
    if pfx == "D" or "dio" in m:
        return "diode"
    if pfx == "M" or len(dev.terminals) == 4:
        if m.startswith("p") or "pmos" in m or "pfet" in m or "pch" in m or "p18" in m or "p33" in m:
            return "pmos"
        return "nmos"
    return "other"


def _mos_dims(dev: FlattenedDevice, pdk: Optional[Any] = None) -> Tuple[float, float, int, int, float]:
    """Single canonical MOS dimension normalization delegated to `als.device_semantics`."""
    flv = _device_flavor(dev)
    return normalize_mos_params(dev.params, pdk=pdk, flavor=flv if flv in ("nmos", "pmos") else "nmos")


def _is_shorted_dummy(dev: FlattenedDevice, flavor: str) -> bool:
    vals = set(dev.terminals.values())
    if flavor in ("nmos", "pmos"):
        return len(vals) == 1
    if flavor in ("resistor", "capacitor", "diode"):
        return len(vals) == 1
    return False


def _quantize_unit_ratios(values: Sequence[float], tol: float = 0.08) -> Tuple[float, List[int]]:
    """Find a clean atomic unit value and integer counts for a list of positive sizes."""
    pos = [v for v in values if v > 0]
    if not pos:
        return 1.0, [1] * len(values)
    vmin = min(pos)
    # Try dividing vmin by 1, 2, 3, 4 to see if all sizes become clean integers
    for div in (1, 2, 3, 4):
        u = vmin / div
        ratios = [max(1, int(round(v / u))) for v in values]
        max_err = max(abs(v - r * u) / max(v, 1e-12) for v, r in zip(values, ratios))
        if max_err <= tol and sum(ratios) <= 64:
            # Reduce by GCD only if div > 1 made everything even
            g = ratios[0]
            for r in ratios[1:]:
                g = math.gcd(g, r)
            if g > 1:
                ratios = [r // g for r in ratios]
                u *= g
            return round(u, 4), ratios
    return round(vmin, 4), [max(1, int(round(v / vmin))) for v in values]


@dataclass
class FunctionalBlock:
    """A topology-recognized analog functional block ready for Engine 4 soft-module packing."""

    block_id: str
    block_type: str
    # diff_pair | active_load | cross_coupled | switch_bank | current_mirror | cascode_stack |
    # resistor_bank | cap_bank | bjt_array | gain_stage | auxiliary
    flavor: str  # pmos | nmos | resistor | capacitor | bjt | mixed
    devices: List[str]
    ratios: Dict[str, int] = field(default_factory=dict)
    unit_params: Dict[str, float] = field(default_factory=dict)
    matching_policy: str = "NONE"
    # 2D_COMMON_CENTROID | PAIRED_ZERO_LOD_ABBA | INTERDIGITATED_ABUTTED |
    # UNCONTACTED_CASCODE_ABUT | FOLDED_UNIFORM_ARRAY | CONCENTRATED_SINGLE_SIDE |
    # MIRRORED_TWIN_WINGS | NONE
    sd_sharing: bool = False
    requires_dummies: bool = False
    dummy_tie_net: str = ""
    symmetry_self: bool = False
    symmetric_partner_block: Optional[str] = None
    well_domain: str = "PSUB"  # PSUB | NW_AVDD | NW_ISOLATED | PASSIVE
    stage_index: int = 0  # signal-flow topological stage (0=input/bias, higher=output)
    is_auxiliary: bool = False
    nets: List[str] = field(default_factory=list)
    high_swing_output: bool = False
    local_guard_ring: bool = False


@dataclass
class BlockAffinity:
    """Physics-driven spatial attraction edge between two functional blocks."""

    block_a: str
    block_b: str
    kind: str  # REGEN_FEEDBACK_LOOP | TAIL_TO_DIFF | COMPENSATION_LOOP | PRECISION_SENSE_LOOP | HIGH_Z_CASCADE | SWITCH_TO_CORE
    weight: float
    max_dist_um: float
    shared_nets: List[str] = field(default_factory=list)


@dataclass
class AggressorVictimPair:
    """Electrical interference pair requiring spatial/port separation and routing repulsion."""

    aggressor_net: str
    victim_net: str
    kind: str  # CLOCK_TO_SENSITIVE | OUTPUT_TO_SENSITIVE | AUX_TO_SENSITIVE
    min_sep_um: float = 3.0


@dataclass
class NetConstraint:
    net: str
    role: str  # power | ground | diff_in | diff_out | regen | high_z | bias | clock | output | signal | cascode_internal
    hpwl_weight: float = 1.0
    preferred_layers: List[str] = field(default_factory=lambda: ["M1", "M2", "M3"])
    forbid_upper_layers: List[str] = field(default_factory=lambda: ["M5", "M6"])
    shield_requested: bool = False
    shield_net: str = ""
    diff_partner: Optional[str] = None
    fanout: int = 0
    estimated_current_mA: float = 0.05


@dataclass
class SymmetryConstraint:
    """Explicit topology-derived placement symmetry constraint (never blind geometric pairing!)."""

    kind: str  # SELF_AXIS | MIRROR_PAIR | COAXIAL_ADJACENT
    block_ids: List[str]
    weight: float = 1.0
    reason: str = ""


@dataclass
class TopologyAnalysis:
    top_cell: str
    cdl_sha256: str
    ports: List[str]
    power_nets: List[str]
    ground_nets: List[str]
    active_device_count: int
    existing_dummy_count: int
    blocks: List[FunctionalBlock]
    net_constraints: Dict[str, NetConstraint]
    diff_net_pairs: List[Tuple[str, str]]
    symmetry_device_pairs: List[Tuple[str, str]]
    isomorphic_tile_groups: List[List[str]]
    isolation_requirements: List[Dict[str, Any]]
    power_guard_policy: Dict[str, Any]
    cascode_uncontacted_nodes: List[str]
    block_affinities: List[BlockAffinity] = field(default_factory=list)
    aggressor_victim_pairs: List[AggressorVictimPair] = field(default_factory=list)
    symmetry_constraints: List[SymmetryConstraint] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def _infer_power_ground_nets(circuit: ParsedCircuit) -> Tuple[List[str], List[str]]:
    """Identify power/ground rails using BOTH bulk/body connectivity and standard supply cues."""
    bulk_counts_p: Dict[str, int] = defaultdict(int)
    bulk_counts_n: Dict[str, int] = defaultdict(int)
    for d in circuit.devices:
        flv = _device_flavor(d)
        if flv == "pmos" and "B" in d.terminals:
            bulk_counts_p[d.terminals["B"]] += 1
        elif flv == "nmos" and "B" in d.terminals:
            bulk_counts_n[d.terminals["B"]] += 1

    power_nets: Set[str] = set()
    ground_nets: Set[str] = set()
    for net in circuit.net_endpoints:
        if _VDD_PAT.match(net):
            power_nets.add(net)
        elif _VSS_PAT.match(net):
            ground_nets.add(net)

    # Purely graph-based fallback when supply names are non-standard (e.g. "SUP_HI", "RET_0"):
    if not power_nets and bulk_counts_p:
        top_p = max(bulk_counts_p.items(), key=lambda kv: kv[1])[0]
        if top_p not in ground_nets:
            power_nets.add(top_p)
    if not ground_nets and bulk_counts_n:
        top_n = max(bulk_counts_n.items(), key=lambda kv: kv[1])[0]
        if top_n not in power_nets:
            ground_nets.add(top_n)

    return sorted(power_nets), sorted(ground_nets)


def _wl_structural_signatures(
    active_devs: Sequence[FlattenedDevice],
    flavors: Dict[str, str],
    supply_nets: Set[str],
    rounds: int = 2,
) -> Tuple[Dict[str, str], Dict[str, str]]:
    """S3DET-inspired Weisfeiler-Lehman 2-hop pin-typed bipartite coloring (zero name reliance!)."""
    # Initial device color: (flavor, rounded_L_or_val, is_diode_connected)
    dev_col: Dict[str, str] = {}
    for d in active_devs:
        flv = flavors[d.inst_path]
        if flv in ("nmos", "pmos"):
            fw, l_um, nf, m, w_eff = _mos_dims(d)
            diode = d.terminals.get("G") == d.terminals.get("D")
            # Round W_eff to 2 sig figs so symmetric matched pairs collide identically
            dev_col[d.inst_path] = f"{flv}|L={round(l_um,2)}|W={round(w_eff,1)}|diode={int(diode)}"
        elif flv == "resistor":
            r_val = d.params.get("r") or d.params.get("l") or 0.0
            dev_col[d.inst_path] = f"res|{d.model.lower()}|{r_val:.2g}"
        elif flv == "capacitor":
            c_val = d.params.get("c") or d.params.get("w") or 0.0
            dev_col[d.inst_path] = f"cap|{d.model.lower()}|{c_val:.2g}"
        elif flv == "bjt":
            m_val = d.params.get("m", 1.0)
            dev_col[d.inst_path] = f"bjt|{d.model.lower()}|m={round(m_val,2)}"
        else:
            dev_col[d.inst_path] = f"{flv}|{d.model.lower()}"

    net_to_pins: Dict[str, List[Tuple[str, str]]] = defaultdict(list)
    for d in active_devs:
        for tname, net in d.terminals.items():
            if tname == "B":
                continue
            net_to_pins[net].append((d.inst_path, tname))

    net_col: Dict[str, str] = {}
    for net in net_to_pins:
        if net in supply_nets:
            net_col[net] = f"SUP:{net}"
        else:
            net_col[net] = f"NET:deg={len(net_to_pins[net])}"

    for _ in range(rounds):
        new_net_col: Dict[str, str] = {}
        for net, plist in net_to_pins.items():
            if net in supply_nets:
                new_net_col[net] = net_col[net]
            else:
                toks = sorted(f"{t}:{dev_col[dp]}" for dp, t in plist)
                h = hashlib.md5("|".join(toks).encode()).hexdigest()[:10]
                new_net_col[net] = f"N:{h}"
        net_col = new_net_col

        new_dev_col: Dict[str, str] = {}
        for d in active_devs:
            toks = sorted(
                f"{t}:{net_col.get(net, 'EXT')}"
                for t, net in d.terminals.items()
                if t != "B"
            )
            h = hashlib.md5(f"{dev_col[d.inst_path]}||{'|'.join(toks)}".encode()).hexdigest()[:10]
            new_dev_col[d.inst_path] = f"{flavors[d.inst_path]}:{h}"
        dev_col = new_dev_col

    return dev_col, net_col


def analyze_circuit_topology(
    circuit: ParsedCircuit,
    intent: Optional[Dict[str, Any]] = None,
    plan: Optional[Dict[str, Any]] = None,
) -> TopologyAnalysis:
    """Analyze ANY flattened SPICE/CDL circuit and synthesize complete layout constraints."""
    power_nets, ground_nets = _infer_power_ground_nets(circuit)
    power_set = set(power_nets)
    ground_set = set(ground_nets)
    supply_set = power_set | ground_set
    primary_vdd = power_nets[0] if power_nets else "VDD"
    primary_vss = ground_nets[0] if ground_nets else "VSS"

    flavors: Dict[str, str] = {d.inst_path: _device_flavor(d) for d in circuit.devices}
    active_devs: List[FlattenedDevice] = []
    dummy_devs: List[FlattenedDevice] = []
    for d in circuit.devices:
        if _is_shorted_dummy(d, flavors[d.inst_path]):
            dummy_devs.append(d)
        else:
            active_devs.append(d)

    # Parse frozen plan.json match_groups into a general data-driven lookup (ZERO circuit-name hardcoding!)
    plan_mgs: List[Dict[str, Any]] = []
    plan_slots_by_inst: Dict[str, int] = {}
    if isinstance(plan, dict):
        for mg_p in plan.get("match_groups", []) or []:
            if not isinstance(mg_p, dict) or not mg_p.get("name"):
                continue
            smap = {str(k): str(v) for k, v in (mg_p.get("symbol_map") or {}).items()}
            members_p = [str(m) for m in (mg_p.get("members") or list(smap.values()))]
            raw_rows = [str(r) for r in (mg_p.get("rows") or []) if str(r).strip()]
            clean_rows = [
                "".join(ch for ch in r if (not smap or ch in smap))
                for r in raw_rows
            ]
            clean_rows = [r for r in clean_rows if r]
            slots_map: Dict[str, int] = {}
            if clean_rows and smap:
                for sym, inst_n in smap.items():
                    cnt = sum(r.count(sym) for r in clean_rows)
                    if cnt > 0:
                        slots_map[inst_n] = cnt
                        plan_slots_by_inst[inst_n] = cnt
            plan_mgs.append({
                "name": str(mg_p["name"]),
                "members": members_p,
                "symbol_map": smap,
                "rows": clean_rows,
                "exact_unit_grid": bool(mg_p.get("exact_unit_grid", False)),
                "max_rms_ratio": float(mg_p["max_rms_ratio"]) if mg_p.get("max_rms_ratio") is not None else None,
                "max_cov_xy_delta_um2": float(mg_p["max_cov_xy_delta_um2"]) if mg_p.get("max_cov_xy_delta_um2") is not None else None,
                "max_centroid_err_um": (
                    float(mg_p["max_centroid_um"]) if mg_p.get("max_centroid_um") is not None
                    else (float(mg_p["max_centroid_err_um"]) if mg_p.get("max_centroid_err_um") is not None else None)
                ),
                "require_same_orientation": bool(mg_p.get("require_same_orientation", True)),
                "slots_by_inst": slots_map,
            })

    # Detect explicit single-finger MOS dummy pools in CDL so we never fold active nf=1 units into nf=2
    # when the source CDL already declares explicit nf=1 edge dummies for that (flavor, L) pool!
    explicit_nf1_dummy_pools: Set[Tuple[str, float]] = set()
    for dd in dummy_devs:
        flv_d = flavors[dd.inst_path]
        if flv_d in ("nmos", "pmos"):
            _, l_d, nf_d, m_d, _ = _mos_dims(dd)
            if nf_d == 1 and m_d == 1:
                explicit_nf1_dummy_pools.add((flv_d, round(l_d, 3)))

    dev_map: Dict[str, FlattenedDevice] = {d.inst_path: d for d in active_devs}
    mos_devs = [d for d in active_devs if flavors[d.inst_path] in ("nmos", "pmos")]

    # Global pin fanout per net across active devices + top ports
    net_fanout: Dict[str, int] = defaultdict(int)
    net_pin_roles: Dict[str, Set[str]] = defaultdict(set)
    net_devices: Dict[str, List[Tuple[str, str]]] = defaultdict(list)
    port_set = set(circuit.ports)
    for pt in circuit.ports:
        net_fanout[pt] += 1
        net_pin_roles[pt].add("PORT")
    for d in active_devs:
        flv = flavors[d.inst_path]
        for tname, net in d.terminals.items():
            if tname == "B":
                continue
            net_fanout[net] += 1
            net_pin_roles[net].add(f"{flv}.{tname}")
            net_devices[net].append((d.inst_path, tname))

    # Merge parallel identical-net active MOS units into logical electrical devices
    # (critical when CDL is already expanded into M1_u0..M1_u3 unit instances!)
    sig_groups: Dict[Tuple[str, str, str, str, str, str, float], List[FlattenedDevice]] = defaultdict(list)
    for d in mos_devs:
        fw, l_um, nf, m, w_eff = _mos_dims(d)
        key = (
            flavors[d.inst_path],
            d.model.lower(),
            d.terminals.get("D", ""),
            d.terminals.get("G", ""),
            d.terminals.get("S", ""),
            d.terminals.get("B", ""),
            round(l_um, 3),
        )
        sig_groups[key].append(d)

    # Logical MOS nodes representing each distinct electrical transistor (aggregating parallel units)
    @dataclass
    class _LogicalMos:
        lid: str
        flavor: str
        model: str
        d_net: str
        g_net: str
        s_net: str
        b_net: str
        l_um: float
        unit_fw_um: float
        unit_nf: int
        phys_units: int
        total_w_eff: float
        insts: List[str]

    logical_mos: List[_LogicalMos] = []
    plan_inst_quant: Dict[str, Tuple[float, int, int]] = {}  # inst -> (unit_fw, unit_nf, phys_slots)
    for idx, (key, grp) in enumerate(sorted(sig_groups.items(), key=lambda kv: sorted(x.inst_path for x in kv[1])[0])):
        flv, mdl, dn, gn, sn, bn, l_um = key
        dims = [_mos_dims(x) for x in grp]
        tot_w = round(sum(x[4] for x in dims), 4)
        # Derive exact physical unit quantization:
        #   1. Plan-declared slot matrix (slot_w = W_eff / plan_slots -> exact nf & fw preserving W_eff!)
        #   2. Explicit nf=1 CDL dummy pool (keep nf=1 so explicit nf=1 CDL dummies reconcile 1:1!)
        #   3. Default: fold even single-finger multiplicity (nf==1, m=2k) into k double-finger units (nf=2)
        phys_u = 0
        eff_nf = dims[0][2]
        eff_fw = dims[0][0]
        keep_nf1_pool = (flv, round(l_um, 3)) in explicit_nf1_dummy_pools
        for dev_x, (fw_x, l_x, nf_x, m_x, weff_x) in zip(grp, dims):
            p_slots = plan_slots_by_inst.get(dev_x.inst_path, 0)
            if p_slots > 0 and weff_x > 0:
                slot_w = weff_x / float(p_slots)
                if abs(slot_w - fw_x) <= 1e-3:
                    u_nf, u_fw = 1, fw_x
                elif fw_x > 0 and abs((slot_w / fw_x) - round(slot_w / fw_x)) <= 1e-3 and int(round(slot_w / fw_x)) >= 1:
                    u_nf, u_fw = int(round(slot_w / fw_x)), fw_x
                else:
                    u_nf, u_fw = max(1, nf_x), round(slot_w / max(1, nf_x), 4)
                plan_inst_quant[dev_x.inst_path] = (round(u_fw, 4), u_nf, p_slots)
                phys_u += p_slots
                eff_nf = u_nf
                eff_fw = round(u_fw, 4)
            elif nf_x == 1 and m_x >= 2 and m_x % 2 == 0 and not keep_nf1_pool:
                phys_u += m_x // 2
                eff_nf = 2
                eff_fw = fw_x
            else:
                phys_u += m_x
                eff_nf = nf_x
                eff_fw = fw_x
        logical_mos.append(
            _LogicalMos(
                lid=f"LMOS_{idx}",
                flavor=flv,
                model=mdl,
                d_net=dn,
                g_net=gn,
                s_net=sn,
                b_net=bn,
                l_um=l_um,
                unit_fw_um=eff_fw,
                unit_nf=eff_nf,
                phys_units=phys_u,
                total_w_eff=tot_w,
                insts=sorted(x.inst_path for x in grp),
            )
        )

    claimed_lids: Set[str] = set()
    blocks: List[FunctionalBlock] = []
    diff_net_pairs: List[Tuple[str, str]] = []
    cascode_uncontacted_nodes: List[str] = []
    blk_seq = 0

    def _next_id(prefix: str) -> str:
        nonlocal blk_seq
        blk_seq += 1
        return f"{prefix}_{blk_seq}"

    # Pure graph-based switching/clock net detection (works even on 100% obfuscated net names!):
    # A non-supply net is a switching/clock control net if it matches _CLK_PAT OR structurally drives
    # non-diode gates of >= 3 logical MOS spanning BOTH nmos and pmos (classic clocked tail + precharge).
    clock_nets: Set[str] = set()
    gate_flavors: Dict[str, Set[str]] = defaultdict(set)
    gate_lmos_cnt: Dict[str, int] = defaultdict(int)
    diode_nets: Set[str] = set()
    for m in logical_mos:
        if m.g_net == m.d_net:
            diode_nets.add(m.g_net)
        if m.g_net and m.g_net not in supply_set:
            gate_flavors[m.g_net].add(m.flavor)
            gate_lmos_cnt[m.g_net] += 1
    for net in circuit.net_endpoints:
        if net in supply_set or net in diode_nets:
            continue
        if _CLK_PAT.search(net):
            clock_nets.add(net)
        elif (
            net in port_set
            and len(gate_flavors.get(net, set())) >= 2
            and gate_lmos_cnt.get(net, 0) >= 3
            and not any(r.endswith(".D") or r.endswith(".S") for r in net_pin_roles.get(net, set()))
        ):
            clock_nets.add(net)

    # ------------------------------------------------------------------
    # 1. Cross-Coupled Pairs (A.G == B.D, B.G == A.D, A.S == B.S)
    # ------------------------------------------------------------------
    regen_nets: Set[str] = set()
    for i in range(len(logical_mos)):
        a = logical_mos[i]
        if a.lid in claimed_lids:
            continue
        for j in range(i + 1, len(logical_mos)):
            b = logical_mos[j]
            if b.lid in claimed_lids:
                continue
            if (
                a.flavor == b.flavor
                and a.model == b.model
                and abs(a.l_um - b.l_um) <= 0.02
                and (a.s_net == b.s_net or (a.s_net not in supply_set and b.s_net not in supply_set))
                and a.g_net == b.d_net
                and b.g_net == a.d_net
                and a.d_net != b.d_net
                and a.d_net not in supply_set
                and b.d_net not in supply_set
            ):
                claimed_lids.update([a.lid, b.lid])
                u_w, rats = _quantize_unit_ratios([a.total_w_eff, b.total_w_eff])
                tie = primary_vdd if a.flavor == "pmos" else primary_vss
                blocks.append(
                    FunctionalBlock(
                        block_id=_next_id("XCPL"),
                        block_type="cross_coupled",
                        flavor=a.flavor,
                        devices=a.insts + b.insts,
                        ratios={"A": max(1, a.phys_units), "B": max(1, b.phys_units)},
                        unit_params={"fw_um": a.unit_fw_um, "l_um": a.l_um, "nf": a.unit_nf, "physical_unit_count": a.phys_units + b.phys_units, "total_w_um": round(a.total_w_eff + b.total_w_eff, 4)},
                        matching_policy="PAIRED_ZERO_LOD_ABBA",
                        sd_sharing=True,
                        requires_dummies=True,
                        dummy_tie_net=tie,
                        symmetry_self=True,
                        well_domain="NW_AVDD" if a.flavor == "pmos" else "PSUB",
                        stage_index=1,
                        nets=sorted({a.d_net, a.g_net, a.s_net, b.d_net, b.g_net, b.s_net}),
                    )
                )
                regen_nets.update([a.d_net, b.d_net])
                pair = tuple(sorted([a.d_net, b.d_net]))
                if pair not in diff_net_pairs:
                    diff_net_pairs.append(pair)
                break

    # ------------------------------------------------------------------
    # 2. Differential Pairs (same flavor/model/L, shared non-supply S, distinct G)
    # ------------------------------------------------------------------
    diff_drain_pairs: List[Tuple[str, str, str]] = []  # (d_net_a, d_net_b, dp_block_id)
    for i in range(len(logical_mos)):
        a = logical_mos[i]
        if a.lid in claimed_lids or a.s_net in supply_set:
            continue
        for j in range(i + 1, len(logical_mos)):
            b = logical_mos[j]
            if b.lid in claimed_lids:
                continue
            if (
                a.flavor == b.flavor
                and a.model == b.model
                and abs(a.l_um - b.l_um) <= 0.02
                and a.s_net == b.s_net
                and a.g_net != b.g_net
                and a.d_net != b.d_net
                and a.g_net not in supply_set
                and b.g_net not in supply_set
                and 0.85 <= (a.total_w_eff / max(b.total_w_eff, 1e-6)) <= 1.18
            ):
                claimed_lids.update([a.lid, b.lid])
                tie = primary_vdd if a.flavor == "pmos" else primary_vss
                bid = _next_id("DIFF")
                n_units_each = max(1, a.phys_units, b.phys_units)
                blocks.append(
                    FunctionalBlock(
                        block_id=bid,
                        block_type="diff_pair",
                        flavor=a.flavor,
                        devices=a.insts + b.insts,
                        ratios={"P": a.phys_units, "N": b.phys_units},
                        unit_params={"fw_um": a.unit_fw_um, "l_um": a.l_um, "nf": a.unit_nf, "physical_unit_count": a.phys_units + b.phys_units, "total_w_um": round(a.total_w_eff + b.total_w_eff, 4)},
                        matching_policy="2D_COMMON_CENTROID",
                        sd_sharing=True,
                        requires_dummies=True,
                        dummy_tie_net=tie,
                        symmetry_self=True,
                        well_domain="NW_AVDD" if a.flavor == "pmos" else "PSUB",
                        stage_index=1,
                        nets=sorted({a.d_net, a.g_net, a.s_net, b.d_net, b.g_net, b.s_net}),
                    )
                )
                gp = tuple(sorted([a.g_net, b.g_net]))
                if gp not in diff_net_pairs:
                    diff_net_pairs.append(gp)
                diff_drain_pairs.append((a.d_net, b.d_net, bid))
                break

    # ------------------------------------------------------------------
    # 3. Active Differential Loads (2 MOS sharing non-clock S & G whose drains tie to diff-pair drains!)
    # ------------------------------------------------------------------
    for da_net, db_net, dp_bid in diff_drain_pairs:
        cands_a = [m for m in logical_mos if m.lid not in claimed_lids and m.d_net == da_net and m.g_net not in clock_nets]
        cands_b = [m for m in logical_mos if m.lid not in claimed_lids and m.d_net == db_net and m.g_net not in clock_nets]
        matched = False
        for a in cands_a:
            for b in cands_b:
                if (
                    a.lid != b.lid
                    and a.flavor == b.flavor
                    and a.model == b.model
                    and abs(a.l_um - b.l_um) <= 0.02
                    and a.s_net == b.s_net
                    and a.g_net == b.g_net
                    and 0.85 <= (a.total_w_eff / max(b.total_w_eff, 1e-6)) <= 1.18
                ):
                    claimed_lids.update([a.lid, b.lid])
                    tie = primary_vdd if a.flavor == "pmos" else primary_vss
                    n_each = max(1, a.phys_units, b.phys_units)
                    blocks.append(
                        FunctionalBlock(
                            block_id=_next_id("LOAD"),
                            block_type="active_load",
                            flavor=a.flavor,
                            devices=a.insts + b.insts,
                            ratios={"L": a.phys_units, "R": b.phys_units},
                            unit_params={"fw_um": a.unit_fw_um, "l_um": a.l_um, "nf": a.unit_nf, "physical_unit_count": a.phys_units + b.phys_units, "total_w_um": round(a.total_w_eff + b.total_w_eff, 4)},
                            matching_policy="PAIRED_ZERO_LOD_ABBA",
                            sd_sharing=True,
                            requires_dummies=True,
                            dummy_tie_net=tie,
                            symmetry_self=True,
                            well_domain="NW_AVDD" if a.flavor == "pmos" else "PSUB",
                            stage_index=2,
                            nets=sorted({a.d_net, a.g_net, a.s_net, b.d_net}),
                        )
                    )
                    matched = True
                    break
            if matched:
                break

    # ------------------------------------------------------------------
    # 3.5 Clocked Precharge / Reset Switch Banks (same flavor/model/L, shared clock gate & supply S)
    #     Prevents clocked precharge switches from being misclassified as current mirrors or split apart!
    # ------------------------------------------------------------------
    sw_buckets: Dict[Tuple[str, str, float, str, str], List[_LogicalMos]] = defaultdict(list)
    for m in logical_mos:
        if m.lid in claimed_lids or m.g_net not in clock_nets or m.s_net not in supply_set:
            continue
        sw_buckets[(m.flavor, m.model, round(m.l_um, 2), m.g_net, m.s_net)].append(m)

    for (flv, mdl, l_um, gn, sn), members in sorted(sw_buckets.items()):
        if len(members) >= 2:
            for m in members:
                claimed_lids.add(m.lid)
            tie = primary_vdd if flv == "pmos" else primary_vss
            u_w, rats = _quantize_unit_ratios([m.total_w_eff for m in members])
            ratio_map = {f"S{i}": r for i, r in enumerate(rats)}
            blocks.append(
                FunctionalBlock(
                    block_id=_next_id("SWCH"),
                    block_type="switch_bank",
                    flavor=flv,
                    devices=[inst for m in members for inst in m.insts],
                    ratios=ratio_map,
                    unit_params={
                        "fw_um": members[0].unit_fw_um,
                        "l_um": l_um,
                        "nf": members[0].unit_nf,
                        "unit_w_um": u_w,
                        "physical_unit_count": sum(m.phys_units for m in members),
                        "total_w_um": round(sum(m.total_w_eff for m in members), 4),
                    },
                    matching_policy="INTERDIGITATED_ABUTTED",
                    sd_sharing=True,
                    requires_dummies=True,
                    dummy_tie_net=tie,
                    symmetry_self=True,
                    well_domain="NW_AVDD" if flv == "pmos" else "PSUB",
                    stage_index=2,
                    nets=sorted({n for m in members for n in (m.d_net, m.g_net, m.s_net)}),
                )
            )

    # ------------------------------------------------------------------
    # 4. Multi-Branch Current Mirrors (same flavor/model/L/fw, common non-clock G & S)
    #    Run BEFORE solo cascode stacks so matched mirror loads (e.g. telescopic/folded
    #    cascode PMOS mirrors) stay paired instead of splitting into asymmetric solo stacks!
    # ------------------------------------------------------------------
    cm_buckets: Dict[Tuple[str, str, float, float, str, str], List[_LogicalMos]] = defaultdict(list)
    for m in logical_mos:
        if m.lid in claimed_lids or m.g_net in supply_set or m.g_net in clock_nets:
            continue
        cm_buckets[(m.flavor, m.model, round(m.l_um, 2), round(m.unit_fw_um, 2), m.g_net, m.s_net)].append(m)

    for (flv, mdl, l_um, _fw_u, gn, sn), members in sorted(cm_buckets.items()):
        has_diode = any(m.d_net == m.g_net for m in members)
        if len(members) >= 2 and (has_diode or sn in supply_set):
            for m in members:
                claimed_lids.add(m.lid)
            u_w, rats = _quantize_unit_ratios([m.total_w_eff for m in members])
            ratio_map = {f"B{i}": r for i, r in enumerate(rats)}
            tie = primary_vdd if flv == "pmos" else primary_vss
            # Check if any branch drives an output port
            drives_out = any(m.d_net in port_set and m.d_net not in supply_set and m.d_net != m.g_net for m in members)
            unit_params_cm = {
                "fw_um": members[0].unit_fw_um,
                "l_um": l_um,
                "nf": members[0].unit_nf,
                "unit_w_um": u_w,
                "physical_unit_count": sum(m.phys_units for m in members),
                "total_w_um": round(sum(m.total_w_eff for m in members), 4),
            }
            tot_phys_cm = sum(m.phys_units for m in members)
            has_odd_cm = any(m.phys_units % 2 == 1 for m in members)
            if flv == "pmos" and not has_odd_cm and tot_phys_cm > 10 and len(set(m.phys_units for m in members)) > 1:
                unit_params_cm["needs_dedicated_wpe_nwell"] = True
            blocks.append(
                FunctionalBlock(
                    block_id=_next_id("CMIR"),
                    block_type="current_mirror",
                    flavor=flv,
                    devices=[inst for m in members for inst in m.insts],
                    ratios=ratio_map,
                    unit_params=unit_params_cm,
                    matching_policy="2D_COMMON_CENTROID" if (len(members) == 2 and max(rats) >= 4) else "INTERDIGITATED_ABUTTED",
                    sd_sharing=True,
                    requires_dummies=True,
                    dummy_tie_net=tie,
                    symmetry_self=True,
                    well_domain="NW_AVDD" if flv == "pmos" else "PSUB",
                    stage_index=0 if not drives_out else 3,
                    nets=sorted({n for m in members for n in (m.d_net, m.g_net, m.s_net)}),
                    high_swing_output=drives_out,
                )
            )

    # Pre-scan schematic graph for legal fanout==2 uncontacted cascode nodes (independent of block grouping!)
    for bot in logical_mos:
        if bot.d_net in supply_set or bot.d_net in port_set:
            continue
        if net_fanout[bot.d_net] != 2:
            continue
        tops_u = [
            t for t in logical_mos
            if t.lid != bot.lid and t.flavor == bot.flavor and t.s_net == bot.d_net and t.d_net != bot.s_net
        ]
        if len(tops_u) == 1 and bot.d_net not in cascode_uncontacted_nodes:
            cascode_uncontacted_nodes.append(bot.d_net)

    # ------------------------------------------------------------------
    # 4.5 Matched Common-Gate Cascode Pairs (same flavor/model/L/fw, shared bias gate,
    #     distinct non-supply internal sources S1 != S2 -> e.g. telescopic / folded cascode!)
    # ------------------------------------------------------------------
    cg_buckets: Dict[Tuple[str, str, float, float, str], List[_LogicalMos]] = defaultdict(list)
    for m in logical_mos:
        if m.lid in claimed_lids or m.g_net in supply_set or m.g_net in clock_nets or m.s_net in supply_set:
            continue
        cg_buckets[(m.flavor, m.model, round(m.l_um, 2), round(m.unit_fw_um, 2), m.g_net)].append(m)

    for (flv, mdl, l_um, _fw_u, gn), members in sorted(cg_buckets.items()):
        if len(members) >= 2 and len({m.s_net for m in members}) >= 2:
            for m in members:
                claimed_lids.add(m.lid)
            u_w, rats = _quantize_unit_ratios([m.total_w_eff for m in members])
            ratio_map = {f"C{i}": r for i, r in enumerate(rats)}
            tie = primary_vdd if flv == "pmos" else primary_vss
            drives_out = any(m.d_net in port_set and m.d_net not in supply_set for m in members)
            blocks.append(
                FunctionalBlock(
                    block_id=_next_id("CASC"),
                    block_type="cascode_stack",
                    flavor=flv,
                    devices=[inst for m in members for inst in m.insts],
                    ratios=ratio_map,
                    unit_params={
                        "fw_um": members[0].unit_fw_um,
                        "l_um": l_um,
                        "nf": members[0].unit_nf,
                        "unit_w_um": u_w,
                        "physical_unit_count": sum(m.phys_units for m in members),
                        "total_w_um": round(sum(m.total_w_eff for m in members), 4),
                    },
                    matching_policy="INTERDIGITATED_ABUTTED",
                    sd_sharing=False,  # Distinct internal sources S1 != S2 -> no illegal S-sharing across pair!
                    requires_dummies=True,
                    dummy_tie_net=tie,
                    symmetry_self=True,
                    well_domain="NW_AVDD" if flv == "pmos" else "PSUB",
                    stage_index=2,
                    nets=sorted({n for m in members for n in (m.d_net, m.g_net, m.s_net)}),
                    high_swing_output=drives_out,
                )
            )

    # ------------------------------------------------------------------
    # 5. Solo Cascode Stacks (same flavor, M_bot.D == M_top.S, non-supply intermediate)
    # ------------------------------------------------------------------
    for bot in logical_mos:
        if bot.lid in claimed_lids or bot.d_net in supply_set:
            continue
        tops = [
            t for t in logical_mos
            if t.lid not in claimed_lids
            and t.lid != bot.lid
            and t.flavor == bot.flavor
            and t.s_net == bot.d_net
            and t.d_net != bot.s_net
        ]
        if len(tops) == 1:
            top = tops[0]
            mid_net = bot.d_net
            # Exact global fanout check (matches Fix #2 in Engine 1!)
            uncontacted_ok = (net_fanout[mid_net] == 2) and (mid_net not in port_set)
            if uncontacted_ok:
                cascode_uncontacted_nodes.append(mid_net)
            claimed_lids.update([bot.lid, top.lid])
            tie = primary_vdd if bot.flavor == "pmos" else primary_vss
            blocks.append(
                FunctionalBlock(
                    block_id=_next_id("CASC"),
                    block_type="cascode_stack",
                    flavor=bot.flavor,
                    devices=bot.insts + top.insts,
                    ratios={"BOT": max(1, bot.phys_units), "TOP": max(1, top.phys_units)},
                    unit_params={"fw_um": max(bot.unit_fw_um, top.unit_fw_um), "l_um": bot.l_um, "nf": bot.unit_nf, "physical_unit_count": bot.phys_units + top.phys_units, "total_w_um": round(bot.total_w_eff + top.total_w_eff, 4)},
                    matching_policy="UNCONTACTED_CASCODE_ABUT" if uncontacted_ok else "INTERDIGITATED_ABUTTED",
                    sd_sharing=True,
                    requires_dummies=True,
                    dummy_tie_net=tie,
                    symmetry_self=True,
                    well_domain="NW_AVDD" if bot.flavor == "pmos" else "PSUB",
                    stage_index=2,
                    nets=sorted({bot.s_net, bot.g_net, mid_net, top.g_net, top.d_net}),
                )
            )

    # ------------------------------------------------------------------
    # 5.5 Plan-Declared Matched MOS Groups (Zero Circuit Hardcoding!)
    #     Ensures any plan.json match_group of MOS devices stays united in ONE
    #     FunctionalBlock and carries exact 2D matrix, unit quantization, and
    #     moment/WPE metadata into Engine 4 & Auto-Synthesizer!
    # ------------------------------------------------------------------
    lmos_by_inst: Dict[str, _LogicalMos] = {inst_n: m for m in logical_mos for inst_n in m.insts}
    for pmg in plan_mgs:
        pm_mems = [m for m in pmg["members"] if m in lmos_by_inst]
        if len(pm_mems) < 2:
            continue
        pm_lmos = list({lmos_by_inst[m].lid: lmos_by_inst[m] for m in pm_mems}.values())
        if len({(m.flavor, round(m.l_um, 2)) for m in pm_lmos}) != 1:
            continue
        pm_set = set(pm_mems)
        hit_blks = [b for b in blocks if pm_set & set(b.devices)]
        target_blk: Optional[FunctionalBlock] = None
        if len(hit_blks) == 1 and pm_set.issubset(set(hit_blks[0].devices)):
            target_blk = hit_blks[0]
        elif len(hit_blks) == 1:
            # Absorb any remaining unclaimed plan members into the existing matched block
            target_blk = hit_blks[0]
            for lm in pm_lmos:
                if lm.lid not in claimed_lids:
                    claimed_lids.add(lm.lid)
                    for inst_n in lm.insts:
                        if inst_n not in target_blk.devices:
                            target_blk.devices.append(inst_n)
                    for n_k in (lm.d_net, lm.g_net, lm.s_net):
                        if n_k and n_k not in target_blk.nets:
                            target_blk.nets.append(n_k)
            target_blk.nets = sorted(set(target_blk.nets))
        elif len(hit_blks) == 0:
            # Plan explicitly pairs unclaimed MOS devices into one matched array!
            for lm in pm_lmos:
                claimed_lids.add(lm.lid)
            flv_p = pm_lmos[0].flavor
            tie_p = primary_vdd if flv_p == "pmos" else primary_vss
            drives_out_p = any(m.d_net in port_set and m.d_net not in supply_set and m.d_net != m.g_net for m in pm_lmos)
            target_blk = FunctionalBlock(
                block_id=_next_id("PMAT"),
                block_type="current_mirror",
                flavor=flv_p,
                devices=[inst for m in pm_lmos for inst in m.insts],
                ratios={f"M{i}": m.phys_units for i, m in enumerate(pm_lmos)},
                unit_params={
                    "fw_um": pm_lmos[0].unit_fw_um,
                    "l_um": pm_lmos[0].l_um,
                    "nf": pm_lmos[0].unit_nf,
                    "physical_unit_count": sum(m.phys_units for m in pm_lmos),
                    "total_w_um": round(sum(m.total_w_eff for m in pm_lmos), 4),
                },
                matching_policy="2D_COMMON_CENTROID" if len(pmg["rows"]) >= 2 else "INTERDIGITATED_ABUTTED",
                sd_sharing=(pm_lmos[0].unit_nf >= 2 and pm_lmos[0].unit_nf % 2 == 0),
                requires_dummies=True,
                dummy_tie_net=tie_p,
                symmetry_self=True,
                well_domain="NW_AVDD" if flv_p == "pmos" else "PSUB",
                stage_index=0 if not drives_out_p else 3,
                nets=sorted({n for m in pm_lmos for n in (m.d_net, m.g_net, m.s_net)}),
                high_swing_output=drives_out_p,
            )
            blocks.append(target_blk)

        if target_blk is not None:
            p_rows = pmg["rows"]
            n_pr = len(p_rows)
            n_pc = max((len(r) for r in p_rows), default=0)
            slot_fw_by_inst: Dict[str, float] = {}
            slot_nf_by_inst: Dict[str, int] = {}
            slot_cnt_by_inst: Dict[str, int] = {}
            for m_inst in pm_mems:
                if m_inst in plan_inst_quant:
                    ufw, unf, ucnt = plan_inst_quant[m_inst]
                    slot_fw_by_inst[m_inst] = ufw
                    slot_nf_by_inst[m_inst] = unf
                    slot_cnt_by_inst[m_inst] = ucnt
            tot_phys_pm = sum(slot_cnt_by_inst.values()) if slot_cnt_by_inst else sum(m.phys_units for m in pm_lmos)
            target_blk.unit_params["physical_unit_count"] = tot_phys_pm
            if slot_nf_by_inst:
                target_blk.unit_params["nf"] = next(iter(slot_nf_by_inst.values()))
            if slot_fw_by_inst:
                target_blk.unit_params["fw_um"] = next(iter(slot_fw_by_inst.values()))
            target_blk.ratios = {m_inst: slot_cnt_by_inst.get(m_inst, lmos_by_inst[m_inst].phys_units) for m_inst in pm_mems}
            target_blk.unit_params["plan_match"] = {
                "name": pmg["name"],
                "members": list(pm_mems),
                "rows": list(p_rows),
                "symbol_map": dict(pmg["symbol_map"]),
                "exact_unit_grid": bool(pmg["exact_unit_grid"]),
                "n_plan_rows": n_pr,
                "n_plan_cols": n_pc,
                "max_rms_ratio": pmg["max_rms_ratio"],
                "max_cov_xy_delta_um2": pmg["max_cov_xy_delta_um2"],
                "max_centroid_err_um": pmg["max_centroid_err_um"],
                "require_same_orientation": pmg["require_same_orientation"],
                "slot_fw_by_inst": slot_fw_by_inst,
                "slot_nf_by_inst": slot_nf_by_inst,
                "slot_count_by_inst": slot_cnt_by_inst,
            }
            if n_pr >= 2 or (pmg["max_rms_ratio"] is not None and pmg["max_rms_ratio"] <= 1.50 and tot_phys_pm >= 4):
                target_blk.matching_policy = "2D_COMMON_CENTROID"
            # Physics WPE flag: a multi-ratio (unequal member count) 2D PMOS matched array needs its own
            # vertically symmetric N-Well (d_y0, d_y1 <= d_x_edge) so outer vs center columns experience 0 WPE skew!
            cnt_vals = list(target_blk.ratios.values())
            if target_blk.flavor == "pmos" and (n_pr >= 2 or target_blk.matching_policy == "2D_COMMON_CENTROID") and len(set(cnt_vals)) > 1:
                target_blk.unit_params["needs_dedicated_wpe_nwell"] = True

    # ------------------------------------------------------------------
    # 5.6 Pure-Graph Differential Signal Propagation (BEFORE Step 6/7!)
    #     Promotes topologically isomorphic differential-pair drain pairs and
    #     propagates them through matched gate-driven / cascode stages so BOTH
    #     2nd-stage differential gain pairs and twin Miller caps are paired!
    # ------------------------------------------------------------------
    def _net_topo_sig(n_chk: str) -> Tuple[Tuple[str, str, int], ...]:
        cnt_t: Dict[Tuple[str, str], int] = defaultdict(int)
        for d_c in active_devs:
            dk_c = f"{flavors.get(d_c.inst_path, '')}:{d_c.model.lower()}"
            for tk_c, tn_c in d_c.terminals.items():
                if tn_c == n_chk:
                    cnt_t[(dk_c, tk_c)] += 1
        return tuple(sorted((k[0], k[1], v) for k, v in cnt_t.items()))

    existing_diff_flat = {n for pair in diff_net_pairs for n in pair}
    for da_n, db_n, _ in diff_drain_pairs:
        if (
            da_n and db_n and da_n != db_n
            and da_n not in supply_set and db_n not in supply_set
            and da_n not in existing_diff_flat and db_n not in existing_diff_flat
            and _net_topo_sig(da_n) == _net_topo_sig(db_n)
            and (da_n in port_set) == (db_n in port_set)
        ):
            dpair = tuple(sorted([da_n, db_n]))
            if dpair not in diff_net_pairs:
                diff_net_pairs.append(dpair)
                existing_diff_flat.update(dpair)

    propagated = True
    while propagated:
        propagated = False
        for na, nb in list(diff_net_pairs):
            ga_devs = [m_l for m_l in logical_mos if m_l.g_net == na]
            gb_devs = [m_l for m_l in logical_mos if m_l.g_net == nb]
            for da_m in ga_devs:
                da_d = da_m.d_net
                if not da_d or da_d in supply_set or da_d in existing_diff_flat:
                    continue
                cands_b = [
                    db_m for db_m in gb_devs
                    if db_m.flavor == da_m.flavor
                    and db_m.model == da_m.model
                    and abs(db_m.total_w_eff - da_m.total_w_eff) <= 1e-2
                    and abs(db_m.l_um - da_m.l_um) <= 1e-3
                    and db_m.s_net == da_m.s_net
                    and db_m.b_net == da_m.b_net
                    and db_m.d_net not in ("", da_d)
                    and db_m.d_net not in supply_set
                    and db_m.d_net not in existing_diff_flat
                ]
                if len(cands_b) == 1:
                    db_d = cands_b[0].d_net
                    if _net_topo_sig(da_d) == _net_topo_sig(db_d) and (da_d in port_set) == (db_d in port_set):
                        dpair = tuple(sorted([da_d, db_d]))
                        if dpair not in diff_net_pairs:
                            diff_net_pairs.append(dpair)
                            existing_diff_flat.update(dpair)
                            propagated = True
            sa_devs = [m_l for m_l in logical_mos if m_l.s_net == na]
            sb_devs = [m_l for m_l in logical_mos if m_l.s_net == nb]
            for da_m in sa_devs:
                da_d = da_m.d_net
                if not da_d or da_d in supply_set or da_d in existing_diff_flat:
                    continue
                cands_b = [
                    db_m for db_m in sb_devs
                    if db_m.flavor == da_m.flavor
                    and db_m.model == da_m.model
                    and abs(db_m.total_w_eff - da_m.total_w_eff) <= 1e-2
                    and abs(db_m.l_um - da_m.l_um) <= 1e-3
                    and db_m.g_net == da_m.g_net
                    and db_m.b_net == da_m.b_net
                    and db_m.d_net not in ("", da_d)
                    and db_m.d_net not in supply_set
                    and db_m.d_net not in existing_diff_flat
                ]
                if len(cands_b) == 1:
                    db_d = cands_b[0].d_net
                    if _net_topo_sig(da_d) == _net_topo_sig(db_d) and (da_d in port_set) == (db_d in port_set):
                        dpair = tuple(sorted([da_d, db_d]))
                        if dpair not in diff_net_pairs:
                            diff_net_pairs.append(dpair)
                            existing_diff_flat.update(dpair)
                            propagated = True

    diff_partner_pre: Dict[str, str] = {}
    for na, nb in diff_net_pairs:
        diff_partner_pre[na] = nb
        diff_partner_pre[nb] = na

    # ------------------------------------------------------------------
    # 5.7 Pure-Graph Paired Differential Gain Stages & Diff-Pair Diode Loads
    #     Prevents 2nd-stage differential CS amplifiers (e.g. XM_G1/XM_G2) from
    #     splitting into asymmetric solo blocks and keeps secondary diff-pair diode
    #     loads (e.g. CMFB XM_CML1/XM_CML2) paired as matched active loads!
    # ------------------------------------------------------------------
    for i in range(len(logical_mos)):
        a = logical_mos[i]
        if a.lid in claimed_lids or a.s_net not in supply_set or a.g_net == a.d_net:
            continue
        partner_g = diff_partner_pre.get(a.g_net)
        partner_d = diff_partner_pre.get(a.d_net)
        if not partner_g and not partner_d:
            continue
        for j in range(i + 1, len(logical_mos)):
            b = logical_mos[j]
            if b.lid in claimed_lids or b.g_net == b.d_net:
                continue
            if (
                a.flavor == b.flavor
                and a.model == b.model
                and abs(a.l_um - b.l_um) <= 0.02
                and a.s_net == b.s_net
                and a.b_net == b.b_net
                and 0.85 <= (a.total_w_eff / max(b.total_w_eff, 1e-6)) <= 1.18
                and (
                    (partner_g and b.g_net == partner_g and a.d_net != b.d_net)
                    or (partner_d and b.d_net == partner_d and a.g_net != b.g_net)
                )
            ):
                claimed_lids.update([a.lid, b.lid])
                tie = primary_vdd if a.flavor == "pmos" else primary_vss
                drives_out = (a.d_net in port_set and a.d_net not in supply_set) or (b.d_net in port_set and b.d_net not in supply_set)
                tot_u = a.phys_units + b.phys_units
                pol_dg = "2D_COMMON_CENTROID" if (a.phys_units == b.phys_units and tot_u >= 4 and tot_u % 2 == 0) else "PAIRED_ZERO_LOD_ABBA"
                blocks.append(
                    FunctionalBlock(
                        block_id=_next_id("DGAIN"),
                        block_type="gain_stage",
                        flavor=a.flavor,
                        devices=a.insts + b.insts,
                        ratios={"P": a.phys_units, "N": b.phys_units},
                        unit_params={
                            "fw_um": a.unit_fw_um,
                            "l_um": a.l_um,
                            "nf": a.unit_nf,
                            "physical_unit_count": tot_u,
                            "total_w_um": round(a.total_w_eff + b.total_w_eff, 4),
                            "is_diff_gain_pair": True,
                        },
                        matching_policy=pol_dg,
                        sd_sharing=True,
                        requires_dummies=True,
                        dummy_tie_net=tie,
                        symmetry_self=True,
                        well_domain="NW_AVDD" if a.flavor == "pmos" else "PSUB",
                        stage_index=3 if drives_out else 2,
                        nets=sorted({a.d_net, a.g_net, a.s_net, b.d_net, b.g_net, b.s_net}),
                        high_swing_output=drives_out,
                    )
                )
                break

    for da_net, db_net, dp_bid in diff_drain_pairs:
        cands_a = [m for m in logical_mos if m.lid not in claimed_lids and m.d_net == da_net and m.g_net == da_net and m.s_net in supply_set]
        cands_b = [m for m in logical_mos if m.lid not in claimed_lids and m.d_net == db_net and m.g_net == db_net and m.s_net in supply_set]
        matched_dl = False
        for a in cands_a:
            for b in cands_b:
                if (
                    a.lid != b.lid
                    and a.flavor == b.flavor
                    and a.model == b.model
                    and abs(a.l_um - b.l_um) <= 0.02
                    and a.s_net == b.s_net
                    and 0.85 <= (a.total_w_eff / max(b.total_w_eff, 1e-6)) <= 1.18
                ):
                    claimed_lids.update([a.lid, b.lid])
                    tie = primary_vdd if a.flavor == "pmos" else primary_vss
                    blocks.append(
                        FunctionalBlock(
                            block_id=_next_id("LOAD"),
                            block_type="active_load",
                            flavor=a.flavor,
                            devices=a.insts + b.insts,
                            ratios={"L": a.phys_units, "R": b.phys_units},
                            unit_params={
                                "fw_um": a.unit_fw_um,
                                "l_um": a.l_um,
                                "nf": a.unit_nf,
                                "physical_unit_count": a.phys_units + b.phys_units,
                                "total_w_um": round(a.total_w_eff + b.total_w_eff, 4),
                            },
                            matching_policy="PAIRED_ZERO_LOD_ABBA",
                            sd_sharing=True,
                            requires_dummies=True,
                            dummy_tie_net=tie,
                            symmetry_self=True,
                            well_domain="NW_AVDD" if a.flavor == "pmos" else "PSUB",
                            stage_index=2,
                            nets=sorted({a.d_net, a.g_net, a.s_net, b.d_net, b.g_net, b.s_net}),
                        )
                    )
                    matched_dl = True
                    break
            if matched_dl:
                break

    # ------------------------------------------------------------------
    # 6. Remaining Active MOS -> Gain Stage (output/power) vs. Auxiliary/Startup
    # ------------------------------------------------------------------
    # Identify core nets already touched by matched blocks (and diff-pair tail nets!)
    core_nets: Set[str] = set()
    diff_tail_nets: Set[str] = set()
    for blk in blocks:
        core_nets.update(n for n in blk.nets if n not in supply_set)
        if blk.block_type == "diff_pair":
            for dn in blk.devices:
                d_o = dev_map.get(dn)
                if d_o and d_o.terminals.get("S") and d_o.terminals["S"] not in supply_set:
                    diff_tail_nets.add(d_o.terminals["S"])

    aux_mos: List[_LogicalMos] = []
    for m in logical_mos:
        if m.lid in claimed_lids:
            continue
        claimed_lids.add(m.lid)
        drives_port = (m.d_net in port_set and m.d_net not in supply_set)
        is_diff_tail_switch = (m.d_net in diff_tail_nets and m.s_net in supply_set)
        is_large = (m.total_w_eff >= 15.0) or (len(m.insts) >= 2)
        touches_core = any(n in core_nets for n in (m.g_net, m.d_net, m.s_net) if n not in supply_set)
        if drives_port or is_diff_tail_switch or (is_large and touches_core):
            tie = primary_vdd if m.flavor == "pmos" else primary_vss
            n_u = max(1, m.phys_units)
            blocks.append(
                FunctionalBlock(
                    block_id=_next_id("TAIL" if is_diff_tail_switch else "GAIN"),
                    block_type="gain_stage",
                    flavor=m.flavor,
                    devices=list(m.insts),
                    ratios={"M": n_u},
                    unit_params={"fw_um": m.unit_fw_um, "l_um": m.l_um, "nf": m.unit_nf, "physical_unit_count": n_u, "total_w_um": m.total_w_eff},
                    matching_policy="INTERDIGITATED_ABUTTED",
                    sd_sharing=True,
                    requires_dummies=True,
                    dummy_tie_net=tie,
                    symmetry_self=True,
                    well_domain="NW_AVDD" if m.flavor == "pmos" else "PSUB",
                    stage_index=0 if is_diff_tail_switch else 3,
                    nets=sorted({m.d_net, m.g_net, m.s_net}),
                    high_swing_output=drives_port,
                )
            )
        else:
            aux_mos.append(m)

    if aux_mos:
        # Group auxiliary/startup devices cleanly by flavor so they never disrupt core symmetry!
        by_flv: Dict[str, List[_LogicalMos]] = defaultdict(list)
        for m in aux_mos:
            by_flv[m.flavor].append(m)
        for flv, mlst in sorted(by_flv.items()):
            tie = primary_vdd if flv == "pmos" else primary_vss
            blocks.append(
                FunctionalBlock(
                    block_id=_next_id("AUX"),
                    block_type="auxiliary",
                    flavor=flv,
                    devices=[inst for m in mlst for inst in m.insts],
                    ratios={f"U{i}": max(1, len(m.insts)) for i, m in enumerate(mlst)},
                    unit_params={"fw_um": mlst[0].unit_fw_um, "l_um": mlst[0].l_um, "nf": mlst[0].unit_nf, "physical_unit_count": sum(m.phys_units for m in mlst), "total_w_um": round(sum(m.total_w_eff for m in mlst), 4)},
                    matching_policy="NONE",
                    sd_sharing=False,
                    requires_dummies=False,
                    dummy_tie_net=tie,
                    symmetry_self=False,
                    well_domain="NW_AVDD" if flv == "pmos" else "PSUB",
                    stage_index=0,
                    is_auxiliary=True,
                    nets=sorted({n for m in mlst for n in (m.d_net, m.g_net, m.s_net)}),
                )
            )

    # ------------------------------------------------------------------
    # 7. Passive & BJT Banks (Resistors, Capacitors, BJTs) — Exact Per-Instance Unit Counts!
    # ------------------------------------------------------------------
    res_devs = [d for d in active_devs if flavors[d.inst_path] == "resistor"]
    if res_devs:
        by_rmdl: Dict[str, List[FlattenedDevice]] = defaultdict(list)
        for d in res_devs:
            by_rmdl[d.model.lower()].append(d)
        for mdl, rlst in sorted(by_rmdl.items()):
            # Preserve EXACT per-instance (w, l, m, s) unit counts — NEVER silently collapse 4:20 -> 1:5!
            inst_specs: Dict[str, Dict[str, Any]] = {}
            ratio_map: Dict[str, int] = {}
            ref_w, ref_l = 2.0, 10.0
            for idx_r, r in enumerate(rlst):
                rw = r.params.get("w") or r.params.get("segw") or 2e-6
                rl = r.params.get("l") or r.params.get("segl") or 10e-6
                w_um = rw * 1e6 if rw < 1e-3 else rw
                l_um = rl * 1e6 if rl < 1e-3 else rl
                if idx_r == 0:
                    ref_w, ref_l = w_um, l_um
                rm = max(1, int(round(r.params.get("m", r.params.get("mr", 1.0)))))
                rs = max(1, int(round(r.params.get("s", r.params.get("seg", 1.0)))))
                u_cnt = rm * rs
                ratio_map[r.inst_path] = u_cnt
                inst_specs[r.inst_path] = {
                    "w_um": round(w_um, 4),
                    "l_um": round(l_um, 4),
                    "m": rm,
                    "s": rs,
                    "unit_count": u_cnt,
                    "plus": r.terminals.get("PLUS", ""),
                    "minus": r.terminals.get("MINUS", ""),
                    "model": r.model,
                }
            # Order strictly by (unit_count, structural net signature) — ZERO reliance on instance name!
            ordered_r = sorted(
                rlst,
                key=lambda r: (
                    ratio_map[r.inst_path],
                    tuple(sorted(r.terminals.values())),
                    r.inst_path,
                ),
            )
            blocks.append(
                FunctionalBlock(
                    block_id=_next_id("RES"),
                    block_type="resistor_bank",
                    flavor="resistor",
                    devices=[r.inst_path for r in ordered_r],
                    ratios=ratio_map,
                    unit_params={
                        "unit_w_um": round(ref_w, 3),
                        "unit_l_um": round(ref_l, 3),
                        "total_units": int(sum(ratio_map.values())),
                        "instance_specs": inst_specs,
                    },
                    matching_policy="FOLDED_UNIFORM_ARRAY",
                    sd_sharing=False,
                    requires_dummies=True,
                    dummy_tie_net=primary_vss,
                    symmetry_self=True,
                    well_domain="PASSIVE",
                    stage_index=2,
                    nets=sorted({n for r in rlst for n in r.terminals.values()}),
                )
            )

    cap_devs = [d for d in active_devs if flavors[d.inst_path] == "capacitor"]
    if cap_devs:
        # Group capacitors by net-pair signature to distinguish:
        #   - SINGLE_ENDED_PARALLEL_CAP (all share same 2 nets -> e.g. Miller comp cap -> concentrate single-side!)
        #   - DIFFERENTIAL_MATCHED_CAP (symmetric pairs on diff nets -> mirrored twin wings or CC!)
        cap_by_nets: Dict[Tuple[str, str], List[FlattenedDevice]] = defaultdict(list)
        for c in cap_devs:
            tvals = sorted(c.terminals.values())
            k = (tvals[0], tvals[-1]) if len(tvals) >= 2 else (tvals[0], tvals[0])
            cap_by_nets[k].append(c)

        diff_net_flat = {n for pair in diff_net_pairs for n in pair}
        for (na, nb), clst in sorted(cap_by_nets.items()):
            cw = clst[0].params.get("w") or clst[0].params.get("wr") or 8e-6
            cl = clst[0].params.get("l") or clst[0].params.get("lr") or 8e-6
            cw_um = cw * 1e6 if cw < 1e-3 else cw
            cl_um = cl * 1e6 if cl < 1e-3 else cl
            cap_ratios: Dict[str, int] = {}
            cap_specs: Dict[str, Dict[str, Any]] = {}
            for c in clst:
                cm = max(1, int(round(c.params.get("m", c.params.get("mr", 1.0)))))
                rw = c.params.get("w") or c.params.get("wr") or 8e-6
                rl = c.params.get("l") or c.params.get("lr") or 8e-6
                cap_ratios[c.inst_path] = cm
                cap_specs[c.inst_path] = {
                    "w_um": round(rw * 1e6 if rw < 1e-3 else rw, 4),
                    "l_um": round(rl * 1e6 if rl < 1e-3 else rl, 4),
                    "unit_count": cm,
                    "plus": c.terminals.get("PLUS", na),
                    "minus": c.terminals.get("MINUS", nb),
                    "model": c.model,
                }
            total_u = sum(cap_ratios.values())
            is_diff_cap = (na in diff_net_flat) or (nb in diff_net_flat) or (len(cap_by_nets) >= 2 and any(
                (na in p or nb in p) for p in diff_net_pairs
            ))
            ordered_c = sorted(clst, key=lambda c: (cap_ratios[c.inst_path], c.inst_path))
            blocks.append(
                FunctionalBlock(
                    block_id=_next_id("CAP"),
                    block_type="cap_bank",
                    flavor="capacitor",
                    devices=[c.inst_path for c in ordered_c],
                    ratios=cap_ratios,
                    unit_params={
                        "unit_w_um": round(cw_um, 3),
                        "unit_l_um": round(cl_um, 3),
                        "total_units": int(total_u),
                        "instance_specs": cap_specs,
                    },
                    matching_policy="MIRRORED_TWIN_WINGS" if is_diff_cap else "CONCENTRATED_SINGLE_SIDE",
                    sd_sharing=False,
                    requires_dummies=is_diff_cap,
                    dummy_tie_net=primary_vss,
                    symmetry_self=is_diff_cap,
                    well_domain="PASSIVE",
                    stage_index=3,
                    nets=sorted({na, nb}),
                )
            )
        # Explicitly link twin differential capacitor banks (whose terminals are differential partner nets!)
        # into symmetric mirror partner pairs so Engine 4 places them at identical Y across X=0!
        cap_blks_created = [b for b in blocks if b.block_type == "cap_bank"]
        for ci in range(len(cap_blks_created)):
            ca = cap_blks_created[ci]
            if ca.symmetric_partner_block:
                continue
            for cj in range(ci + 1, len(cap_blks_created)):
                cb = cap_blks_created[cj]
                if cb.symmetric_partner_block:
                    continue
                if ca.unit_params.get("total_units") != cb.unit_params.get("total_units"):
                    continue
                if (
                    abs(float(ca.unit_params.get("unit_w_um", 0.0)) - float(cb.unit_params.get("unit_w_um", 0.0))) <= 0.05
                    and abs(float(ca.unit_params.get("unit_l_um", 0.0)) - float(cb.unit_params.get("unit_l_um", 0.0))) <= 0.05
                    and any(diff_partner_pre.get(na_k) in cb.nets for na_k in ca.nets)
                ):
                    ca.symmetric_partner_block = cb.block_id
                    cb.symmetric_partner_block = ca.block_id
                    ca.matching_policy = "MIRRORED_TWIN_WINGS"
                    cb.matching_policy = "MIRRORED_TWIN_WINGS"
                    ca.symmetry_self = False
                    cb.symmetry_self = False
                    break

    bjt_devs = [d for d in active_devs if flavors[d.inst_path] == "bjt"]
    if bjt_devs:
        bjt_ratios: Dict[str, int] = {}
        bjt_specs: Dict[str, Dict[str, Any]] = {}
        for q in bjt_devs:
            qu = max(1, int(round(q.params.get("m", q.params.get("area", 1.0)))))
            bjt_ratios[q.inst_path] = qu
            bjt_specs[q.inst_path] = {
                "unit_count": qu,
                "E": q.terminals.get("E", ""),
                "B": q.terminals.get("B", primary_vss),
                "C": q.terminals.get("C", primary_vss),
                "model": q.model,
            }
        # Order strictly by ascending unit count (e.g. m=1 reference ALWAYS first, independent of name!)
        ordered_q = sorted(bjt_devs, key=lambda q: (bjt_ratios[q.inst_path], q.terminals.get("E", ""), q.inst_path))
        blocks.append(
            FunctionalBlock(
                block_id=_next_id("BJT"),
                block_type="bjt_array",
                flavor="bjt",
                devices=[q.inst_path for q in ordered_q],
                ratios=bjt_ratios,
                unit_params={
                    "unit_w_um": 7.2,
                    "unit_h_um": 7.2,
                    "total_units": int(sum(bjt_ratios.values())),
                    "instance_specs": bjt_specs,
                },
                matching_policy="2D_COMMON_CENTROID",
                sd_sharing=False,
                requires_dummies=False,
                dummy_tie_net=primary_vss,
                symmetry_self=True,
                well_domain="PSUB",
                stage_index=1,
                nets=sorted({n for q in bjt_devs for n in q.terminals.values()}),
                local_guard_ring=True,
            )
        )

    # Tag resistor instances directly sharing non-supply nets with any BJT array (PTAT / sensing affinity!)
    bjt_sig_nets = {
        n for b in blocks if b.block_type == "bjt_array" for n in b.nets if n not in supply_set
    }
    if bjt_sig_nets:
        for b in blocks:
            if b.block_type == "resistor_bank":
                ispecs = b.unit_params.get("instance_specs", {})
                bjt_r = [
                    r_inst for r_inst, sp in ispecs.items()
                    if sp.get("plus") in bjt_sig_nets or sp.get("minus") in bjt_sig_nets
                ]
                b.unit_params["bjt_connected_instances"] = sorted(bjt_r)

    # ------------------------------------------------------------------
    # 8. S3DET-Style Structural Symmetry Pairs & Isomorphic Tile Detection
    # ------------------------------------------------------------------
    dev_sig, net_sig = _wl_structural_signatures(active_devs, flavors, supply_set, rounds=2)
    devs_by_sig: Dict[str, List[str]] = defaultdict(list)
    for dp, sg in dev_sig.items():
        devs_by_sig[sg].append(dp)

    symmetry_device_pairs: List[Tuple[str, str]] = []
    for sg, dl in sorted(devs_by_sig.items()):
        dl_sorted = sorted(dl)
        if len(dl_sorted) == 2:
            symmetry_device_pairs.append((dl_sorted[0], dl_sorted[1]))

    # Detect repeated isomorphic functional blocks (e.g., I/Q channels, multi-stage filter slices)
    blk_by_struct: Dict[Tuple[str, str, Tuple[int, ...]], List[str]] = defaultdict(list)
    for b in blocks:
        if b.is_auxiliary:
            continue
        k = (b.block_type, b.flavor, tuple(sorted(b.ratios.values())))
        blk_by_struct[k].append(b.block_id)
    isomorphic_tile_groups = [sorted(v) for v in blk_by_struct.values() if len(v) >= 2]
    for grp in isomorphic_tile_groups:
        if len(grp) == 2:
            bmap = {b.block_id: b for b in blocks}
            b0, b1 = bmap[grp[0]], bmap[grp[1]]
            if (not b0.symmetry_self) and (not b1.symmetry_self) and (not b0.symmetric_partner_block) and (not b1.symmetric_partner_block):
                b0.symmetric_partner_block = grp[1]
                b1.symmetric_partner_block = grp[0]

    # ------------------------------------------------------------------
    # 9. Net Classification, High-Z Detection, Shielding & M1-M3 Layer Policy
    #    (Differential signal propagation already ran in Step 5.6!)
    # ------------------------------------------------------------------
    diff_partner_map: Dict[str, str] = {}
    for na, nb in diff_net_pairs:
        diff_partner_map[na] = nb
        diff_partner_map[nb] = na

    # Upgrade pure 2-way stacked differential cascode pairs (e.g. Telescopic Cascode directly above a 2D quad
    # diff pair, where net_fanout == 2 on both differential nodes — NOT a 3-way folded summing node tied to a
    # wide 1-row current mirror!) from 1D ABBA to 2D Common-Centroid Quad (AB/BA -> exact 0% mirror parity & rmsR=1.0).
    for blk in blocks:
        phys_cnt = int(blk.unit_params.get("physical_unit_count") or 0)
        if (
            blk.block_type == "cascode_stack"
            and len(blk.ratios) == 2
            and len(set(blk.ratios.values())) == 1
            and phys_cnt >= 4
            and phys_cnt % 4 == 0
            and any(
                na in blk.nets and nb in blk.nets
                and sum(1 for other_b in blocks if na in other_b.nets and nb in other_b.nets) == 2
                for na, nb in diff_net_pairs
            )
        ):
            blk.matching_policy = "2D_COMMON_CENTROID"

    output_nets: Set[str] = set()
    for blk in blocks:
        if blk.high_swing_output:
            for n in blk.nets:
                if n in port_set and n not in supply_set and n not in diff_partner_map and n not in diode_nets:
                    pt_roles_b = net_pin_roles.get(n, set())
                    # NEVER mislabel a pure-gate bias/input port (e.g. VBIAS feeding a gain stage gate) as an output!
                    has_drv = any(r.endswith(".D") or r.endswith(".E") or r.endswith(".C") for r in pt_roles_b)
                    has_g = any(r.endswith(".G") for r in pt_roles_b)
                    if has_drv and not has_g:
                        output_nets.add(n)
    # General pure-graph single-ended output port detection (covers 5-T OTA, single-stage amp, folded cascode, etc.):
    # Any external port (non-supply, non-diff-pair, non-diode, non-clock) driven by MOS drain(s) and driving 0 internal MOS gates!
    for pt in port_set:
        if pt in supply_set or pt in diff_partner_map or pt in diode_nets or pt in clock_nets:
            continue
        pt_roles = net_pin_roles.get(pt, set())
        has_d = any(r.endswith(".D") for r in pt_roles)
        has_g = any(r.endswith(".G") for r in pt_roles)
        if has_d and not has_g:
            output_nets.add(pt)

    # Honor explicit user-declared net roles & diff pairs from intent.json when provided!
    intent_net_roles: Dict[str, str] = {}
    intent_av_extra: List[Tuple[str, str]] = []
    if isinstance(intent, dict):
        nr_cfg = intent.get("net_roles") or intent.get("nets") or {}
        if isinstance(nr_cfg, dict):
            for n_k, n_spec in nr_cfg.items():
                if isinstance(n_spec, str):
                    intent_net_roles[n_k] = n_spec.lower()
                elif isinstance(n_spec, dict):
                    if n_spec.get("role"):
                        r_low = str(n_spec["role"]).lower()
                        intent_net_roles[n_k] = r_low
                        if "output" in r_low:
                            output_nets.add(n_k)
                    for vic in n_spec.get("aggressor_to", []) or []:
                        intent_av_extra.append((n_k, str(vic)))
                    partner = n_spec.get("matched_with")
                    if partner:
                        gp = tuple(sorted([n_k, str(partner)]))
                        if gp not in diff_net_pairs:
                            diff_net_pairs.append(gp)
                            diff_partner_map[gp[0]] = gp[1]
                            diff_partner_map[gp[1]] = gp[0]
        for dp_item in intent.get("diff_pairs", []) or []:
            if isinstance(dp_item, (list, tuple)) and len(dp_item) == 2:
                gp = tuple(sorted([str(dp_item[0]), str(dp_item[1])]))
            elif isinstance(dp_item, dict) and dp_item.get("net_p") and dp_item.get("net_n"):
                gp = tuple(sorted([str(dp_item["net_p"]), str(dp_item["net_n"])]))
            else:
                continue
            if gp not in diff_net_pairs:
                diff_net_pairs.append(gp)
                diff_partner_map[gp[0]] = gp[1]
                diff_partner_map[gp[1]] = gp[0]

    net_constraints: Dict[str, NetConstraint] = {}
    for net in sorted(circuit.net_endpoints.keys()):
        roles = net_pin_roles.get(net, set())
        fo = net_fanout.get(net, 0)
        if net in power_set:
            nc = NetConstraint(
                net=net, role="power", hpwl_weight=1.5,
                preferred_layers=["M3", "M2", "M1"], forbid_upper_layers=["M5", "M6"],
                fanout=fo, estimated_current_mA=max(0.2, 0.05 * fo),
            )
        elif net in ground_set:
            nc = NetConstraint(
                net=net, role="ground", hpwl_weight=1.5,
                preferred_layers=["M3", "M2", "M1"], forbid_upper_layers=["M5", "M6"],
                fanout=fo, estimated_current_mA=max(0.2, 0.05 * fo),
            )
        elif net in cascode_uncontacted_nodes:
            nc = NetConstraint(
                net=net, role="cascode_internal", hpwl_weight=6.0,
                preferred_layers=["M1"], forbid_upper_layers=["M2", "M3", "M4", "M5", "M6"],
                fanout=fo, estimated_current_mA=0.05,
            )
        elif net in regen_nets:
            nc = NetConstraint(
                net=net,
                role="regen",
                hpwl_weight=9.5,
                preferred_layers=["M1", "M2"],
                forbid_upper_layers=["M4", "M5", "M6"],
                shield_requested=True,
                shield_net=primary_vss,
                diff_partner=diff_partner_map.get(net),
                fanout=fo,
                estimated_current_mA=0.12,
            )
        elif net in diff_partner_map:
            is_in = any(r.endswith(".G") for r in roles) and not any(r.endswith(".D") for r in roles)
            nc = NetConstraint(
                net=net,
                role="diff_in" if is_in else "diff_out",
                hpwl_weight=4.5,
                preferred_layers=["M1", "M2", "M3"],
                forbid_upper_layers=["M4", "M5", "M6"],
                shield_requested=True,
                shield_net=primary_vss,
                diff_partner=diff_partner_map[net],
                fanout=fo,
                estimated_current_mA=0.0 if is_in else 0.1,
            )
        elif net in clock_nets:
            nc = NetConstraint(
                net=net, role="clock", hpwl_weight=4.0,
                preferred_layers=["M2", "M3"], forbid_upper_layers=["M5", "M6"],
                shield_requested=True, shield_net=primary_vss, fanout=fo,
            )
        else:
            # High-Z detection: touches MOS drains + (gates or passive R/C), zero MOS sources, zero diode-G==D
            has_drain = any(r.endswith(".D") for r in roles)
            has_source = any(r.endswith(".S") for r in roles)
            has_gate_or_rc = any(r.endswith(".G") or r.startswith(("resistor.", "capacitor.")) for r in roles)
            is_diode_bias = any(
                m.g_net == net and m.d_net == net for m in logical_mos
            )
            if net in output_nets:
                nc = NetConstraint(
                    net=net, role="output", hpwl_weight=3.5,
                    preferred_layers=["M1", "M2", "M3", "M5"],
                    forbid_upper_layers=["M6"],
                    fanout=fo, estimated_current_mA=0.2,
                )
            elif is_diode_bias:
                nc = NetConstraint(
                    net=net, role="bias", hpwl_weight=2.0,
                    preferred_layers=["M1", "M2", "M3"],
                    forbid_upper_layers=["M4", "M5", "M6"],
                    fanout=fo, estimated_current_mA=0.05,
                )
            elif (has_drain or any(r.startswith(("resistor.", "capacitor.")) for r in roles)) and has_gate_or_rc and not has_source:
                nc = NetConstraint(
                    net=net, role="high_z", hpwl_weight=5.0,
                    preferred_layers=["M1", "M2", "M3"],
                    forbid_upper_layers=["M4", "M5", "M6"],
                    shield_requested=False,
                    fanout=fo, estimated_current_mA=0.05,
                )
            else:
                nc = NetConstraint(
                    net=net, role="signal", hpwl_weight=1.5,
                    preferred_layers=["M1", "M2", "M3"],
                    forbid_upper_layers=["M4", "M5", "M6"],
                    fanout=fo, estimated_current_mA=0.05,
                )
        net_constraints[net] = nc

    # ------------------------------------------------------------------
    # 10. Automatic Isolation & Decoupled Power / Guard-Ring Policy
    # ------------------------------------------------------------------
    isolation_requirements: List[Dict[str, Any]] = []
    high_swing_blks = [b for b in blocks if b.high_swing_output]
    sensitive_blks = [b for b in blocks if b.block_type in ("diff_pair", "active_load", "bjt_array")]
    cap_blks = [b for b in blocks if b.block_type == "cap_bank"]
    if high_swing_blks and sensitive_blks:
        isolation_requirements.append({
            "kind": "INTER_STAGE_SUBSTRATE_TAP",
            "between": ([b.block_id for b in high_swing_blks], [b.block_id for b in sensitive_blks]),
            "min_tap_width_um": 0.90,
            "reason": "Isolate high-swing output stage substrate kickback from sensitive input/load stage",
        })
    if cap_blks:
        isolation_requirements.append({
            "kind": "CAPACITOR_TO_ACTIVE_ISOLATION",
            "cap_blocks": [b.block_id for b in cap_blks],
            "min_clearance_um": 2.20,
            "quiet_p_tap_wall": True,
            "reason": "Maintain >=2.2um clearance and grounded substrate wall between MIM caps and active MOS",
        })
    if any(nc.role == "clock" for nc in net_constraints.values()):
        isolation_requirements.append({
            "kind": "DOUBLE_GUARD_RING_DNW",
            "reason": "Switching/clock nets detected alongside analog core — require double guard ring / DNW",
        })
    if any(b.local_guard_ring for b in blocks):
        isolation_requirements.append({
            "kind": "LOCAL_BJT_GUARD_RING",
            "blocks": [b.block_id for b in blocks if b.local_guard_ring],
            "reason": "Isolate BJT substrate/collector current from active MOS and startup circuits",
        })

    # ------------------------------------------------------------------
    # 10.5 Physics-Driven Block Affinities & Aggressor-Victim Pairs (Pure Graph!)
    # ------------------------------------------------------------------
    block_affinities: List[BlockAffinity] = []
    for i in range(len(blocks)):
        ba = blocks[i]
        if ba.is_auxiliary:
            continue
        nets_a = {n for n in ba.nets if n not in supply_set}
        for j in range(i + 1, len(blocks)):
            bb = blocks[j]
            if bb.is_auxiliary:
                continue
            nets_b = {n for n in bb.nets if n not in supply_set}
            shared = sorted(nets_a & nets_b)
            if not shared:
                continue
            types = {ba.block_type, bb.block_type}
            shared_roles = {net_constraints[n].role for n in shared if n in net_constraints}
            if types == {"cross_coupled"} and ("regen" in shared_roles or shared):
                block_affinities.append(BlockAffinity(ba.block_id, bb.block_id, "REGEN_FEEDBACK_LOOP", 24.0, 3.0, shared))
            elif types == {"diff_pair", "cross_coupled"}:
                block_affinities.append(BlockAffinity(ba.block_id, bb.block_id, "REGEN_FEEDBACK_LOOP", 15.0, 4.0, shared))
            elif "switch_bank" in types and (types & {"cross_coupled", "diff_pair"}):
                block_affinities.append(BlockAffinity(ba.block_id, bb.block_id, "SWITCH_TO_CORE", 9.0, 5.0, shared))
            elif "diff_pair" in types and (set(shared) & diff_tail_nets):
                block_affinities.append(BlockAffinity(ba.block_id, bb.block_id, "TAIL_TO_DIFF", 10.0, 4.0, shared))
            elif "bjt_array" in types and (types & {"resistor_bank", "diff_pair"}):
                block_affinities.append(BlockAffinity(ba.block_id, bb.block_id, "PRECISION_SENSE_LOOP", 11.0, 5.0, shared))
            elif "cap_bank" in types and (types & {"resistor_bank", "gain_stage", "active_load", "diff_pair"}) and (
                (ba.block_type == "cap_bank" and ba.matching_policy in ("CONCENTRATED_SINGLE_SIDE", "MIRRORED_TWIN_WINGS"))
                or (bb.block_type == "cap_bank" and bb.matching_policy in ("CONCENTRATED_SINGLE_SIDE", "MIRRORED_TWIN_WINGS"))
            ):
                block_affinities.append(BlockAffinity(ba.block_id, bb.block_id, "COMPENSATION_LOOP", 11.0, 5.5, shared))
            elif types == {"diff_pair", "active_load"} and any(
                m.g_net == m.d_net for m in logical_mos
                if m.insts and (m.insts[0] in ba.devices or m.insts[0] in bb.devices)
            ):
                block_affinities.append(BlockAffinity(ba.block_id, bb.block_id, "HIGH_Z_CASCADE", 13.0, 4.5, shared))
            elif shared_roles & {"high_z", "cascode_internal"}:
                block_affinities.append(BlockAffinity(ba.block_id, bb.block_id, "HIGH_Z_CASCADE", 8.5, 5.0, shared))

    aggressor_victim_pairs: List[AggressorVictimPair] = []
    seen_av: Set[Tuple[str, str]] = set()
    victim_nets = [
        n for n, nc in net_constraints.items()
        if nc.role in ("diff_in", "high_z", "regen") or n in bjt_sig_nets
    ]
    for agg_n, agg_nc in net_constraints.items():
        if agg_nc.role == "clock":
            for v_n in victim_nets:
                if v_n != agg_n and (agg_n, v_n) not in seen_av:
                    seen_av.add((agg_n, v_n))
                    aggressor_victim_pairs.append(AggressorVictimPair(agg_n, v_n, "CLOCK_TO_SENSITIVE", min_sep_um=3.4))
        elif agg_nc.role == "output":
            for v_n in victim_nets:
                if v_n != agg_n and net_constraints[v_n].role == "diff_in" and (agg_n, v_n) not in seen_av:
                    seen_av.add((agg_n, v_n))
                    aggressor_victim_pairs.append(AggressorVictimPair(agg_n, v_n, "OUTPUT_TO_SENSITIVE", min_sep_um=4.2))
    aux_internal_nets = {
        n for b in blocks if b.is_auxiliary for n in b.nets
        if n not in supply_set and n not in diode_nets and n not in bjt_sig_nets and n not in diff_partner_map
        and all(
            (blk_i.is_auxiliary or n not in blk_i.nets)
            for blk_i in blocks
            if blk_i.block_type in ("diff_pair", "bjt_array", "resistor_bank")
        )
    }
    for aux_n in sorted(aux_internal_nets):
        for v_n in victim_nets:
            if v_n != aux_n and (aux_n, v_n) not in seen_av:
                seen_av.add((aux_n, v_n))
                aggressor_victim_pairs.append(AggressorVictimPair(aux_n, v_n, "AUX_TO_SENSITIVE", min_sep_um=3.0))
    for agg_n, v_n in intent_av_extra:
        if agg_n and v_n and agg_n != v_n and (agg_n, v_n) not in seen_av:
            seen_av.add((agg_n, v_n))
            aggressor_victim_pairs.append(AggressorVictimPair(agg_n, v_n, "INTENT_AGGRESSOR_VICTIM", min_sep_um=4.2))

    # Physics WPE isolation for precision 2x4+ PMOS diff-pair quads inside multi-block PMOS stacks:
    # When >= 3 PMOS blocks coexist, merging all PMOS into one tall N-Well puts large d_top_y above the
    # 2x4 quad (causing outer vs inner X-edge WPE skew > 0.25um); giving the quad its own vertically
    # symmetric N-Well ensures d_y0 == d_y1 <= d_x_edge -> 0.000 um WPE delta!
    pmos_blk_count = sum(1 for b in blocks if b.flavor == "pmos")
    if pmos_blk_count >= 3:
        for blk in blocks:
            if (
                blk.flavor == "pmos"
                and blk.block_type == "diff_pair"
                and blk.matching_policy == "2D_COMMON_CENTROID"
                and int(blk.unit_params.get("physical_unit_count") or 0) >= 8
            ):
                blk.unit_params["needs_dedicated_wpe_nwell"] = True

    # Populate exact terminal-role net maps (`pin_nets`) and `common_supply_source` on every FunctionalBlock
    # so Engine 4 Pin-Aware Placement uses real G/D/S/PLUS/MINUS/E/B/C edge locations instead of block centers!
    for blk in blocks:
        p_by_role: Dict[str, List[str]] = defaultdict(list)
        s_nets_blk: Set[str] = set()
        for dn in blk.devices:
            d_o = dev_map.get(dn)
            if not d_o:
                continue
            for tname, tnet in d_o.terminals.items():
                if tname == "B" and blk.flavor in ("nmos", "pmos"):
                    continue
                if tnet and tnet not in p_by_role[tname]:
                    p_by_role[tname].append(tnet)
                if tname == "S" and tnet:
                    s_nets_blk.add(tnet)
        blk.unit_params["pin_nets"] = {k: sorted(v) for k, v in p_by_role.items()}
        if blk.flavor in ("nmos", "pmos"):
            tie_expected = primary_vdd if blk.flavor == "pmos" else primary_vss
            blk.unit_params["common_supply_source"] = (len(s_nets_blk) == 1 and next(iter(s_nets_blk)) == tie_expected)

    # Explicit topology-derived symmetry constraints for Engine 4 & joint compaction!
    symmetry_constraints: List[SymmetryConstraint] = []
    seen_sym_pairs: Set[Tuple[str, str]] = set()
    for blk in blocks:
        if blk.symmetry_self and not blk.is_auxiliary:
            wt = 3.0 if blk.block_type in ("diff_pair", "cross_coupled") else (2.0 if blk.block_type in ("active_load", "bjt_array") else 1.2)
            symmetry_constraints.append(
                SymmetryConstraint("SELF_AXIS", [blk.block_id], weight=wt, reason=f"{blk.block_type} self-symmetric on X=0")
            )
        if blk.symmetric_partner_block:
            sp = tuple(sorted([blk.block_id, blk.symmetric_partner_block]))
            if sp not in seen_sym_pairs:
                seen_sym_pairs.add(sp)
                symmetry_constraints.append(
                    SymmetryConstraint("MIRROR_PAIR", [sp[0], sp[1]], weight=2.5, reason="isomorphic matched twin blocks")
                )
    for aff in block_affinities:
        if aff.kind == "REGEN_FEEDBACK_LOOP":
            symmetry_constraints.append(
                SymmetryConstraint("COAXIAL_ADJACENT", [aff.block_a, aff.block_b], weight=3.5, reason="tight regeneration loop")
            )

    power_guard_policy = {
        "decouple_core_supply_from_guard_ring": True,
        "core_power_rail_layer": "M3",
        "core_power_min_width_um": 1.80,
        "symmetric_multipoint_m2_feeds": True,
        "guard_ring_width_um": 1.40,
        "guard_ring_parallel_layers": ["M1", "M2"],
        "guard_ring_continuous_contact_pitch_um": 1.10,
        "internal_well_sub_taps": True,
        "max_core_signal_layer": "M3",
        "reserve_upper_layers_for_top": ["M4", "M5", "M6"],
    }

    return TopologyAnalysis(
        top_cell=circuit.top_cell,
        cdl_sha256=circuit.cdl_sha256,
        ports=list(circuit.ports),
        power_nets=power_nets,
        ground_nets=ground_nets,
        active_device_count=len(active_devs),
        existing_dummy_count=len(dummy_devs),
        blocks=blocks,
        net_constraints=net_constraints,
        diff_net_pairs=diff_net_pairs,
        symmetry_device_pairs=symmetry_device_pairs,
        isomorphic_tile_groups=isomorphic_tile_groups,
        isolation_requirements=isolation_requirements,
        power_guard_policy=power_guard_policy,
        cascode_uncontacted_nodes=sorted(cascode_uncontacted_nodes),
        block_affinities=block_affinities,
        aggressor_victim_pairs=aggressor_victim_pairs,
        symmetry_constraints=symmetry_constraints,
    )
