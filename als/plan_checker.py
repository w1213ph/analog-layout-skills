"""Independent CDL/SPICE Netlist -> Pre-Layout Plan Gate (P0-P3).

Clean-room anti-cheating planning engine:
- Always re-parses the authoritative, read-only SPICE/CDL netlist (+ optional external
  project `intent.json`), so an Agent cannot edit limits or drop nets inside `plan.json`!
- Auto-detects analog layout candidates from raw topology:
    * diode-connected current mirrors (same model, common gate/source/bulk)
    * differential pairs (same model, common non-supply tail source, distinct gates)
    * supply-attached high-current power FETs
- Enforces 4 pre-layout gates before any geometry is drawn:
    P0 · Circuit Equivalence (CDL SHA-256, ports, flattened devices, net endpoints)
    P1 · Net Layer & Parasitic Budgets (M1/M2-first local discipline, finite R/C for sensitive nets, no weakening of external intent!)
    P2 · Floorplan Alternatives (>= 2 distinct non-overlapping plans; rejected alternatives MUST state `rejected_reason`)
    P3 · Matching 1st+2nd Order Moments & Collector Tap-Span Plan
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

_SI_MULT: Dict[str, float] = {
    "f": 1e-15,
    "p": 1e-12,
    "n": 1e-9,
    "u": 1e-6,
    "m": 1e-3,
    "k": 1e3,
    "meg": 1e6,
    "g": 1e9,
    "": 1.0,
}

_SUPPLY_PAT = re.compile(r"^(?:A|D|IO)?V(?:DD|SS|CC|EE)|^(?:A|D)?GND$|^0$|^SUB$", re.I)
_BIAS_PAT = re.compile(r"BIAS|IREF|VREF|VCM|VBG|IBIAS", re.I)
_CLOCK_PAT = re.compile(r"CLK|PHI|RST|LO[IQPN]?|CK", re.I)
_SENS_PAT = re.compile(r"IN[PN]|OUT[PN]|VIP|VIN|VOP|VON|FB|SENSE|SUM|NODE", re.I)


def parse_si_value(token: str) -> float:
    s = token.strip().lower()
    m = re.fullmatch(r"([+-]?\d*\.?\d+(?:[eE][+-]?\d+)?)(meg|[fpnumkg]?)", s)
    if not m:
        raise ValueError(f"Non-numeric SPICE parameter value: {token!r}")
    return float(m.group(1)) * _SI_MULT[m.group(2)]


@dataclass
class FlattenedDevice:
    inst_path: str
    prefix: str  # M | X | R | C | Q | D | L ...
    model: str
    terminals: Dict[str, str]
    params: Dict[str, float] = field(default_factory=dict)
    unparsed_params: Dict[str, str] = field(default_factory=dict)
    source_line: str = ""


@dataclass
class ParsedCircuit:
    top_cell: str
    cdl_sha256: str
    ports: List[str]
    devices: List[FlattenedDevice]
    net_endpoints: Dict[str, List[str]]  # net -> sorted list of "inst_path.term"


def parse_cdl_subckt(cdl_path: str | Path, top_cell: str, x_mos_models: Sequence[str] = ()) -> ParsedCircuit:
    """Parse a self-contained hierarchical SPICE/CDL netlist and flatten `top_cell`."""
    p = Path(cdl_path)
    raw = p.read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    text = raw.decode("utf-8-sig", errors="strict")

    joined = re.sub(r"\r?\n\s*\+", " ", text)
    subckts: Dict[str, Tuple[List[str], List[str]]] = {}
    globals_set: Set[str] = {"0"}
    cur_name: Optional[str] = None
    cur_ports: List[str] = []
    cur_body: List[str] = []

    for line in joined.splitlines():
        clean = line.split("$")[0].strip()
        if not clean or clean.startswith("*"):
            continue
        toks = clean.split()
        head = toks[0].upper()
        if head == ".GLOBAL":
            globals_set.update(toks[1:])
        elif head == ".SUBCKT":
            if cur_name is not None:
                raise ValueError(f"Nested .SUBCKT inside {cur_name}")
            cur_name = toks[1]
            cur_ports = [t for t in toks[2:] if "=" not in t]
            cur_body = []
        elif head == ".ENDS":
            if cur_name is None:
                raise ValueError("Unexpected .ENDS without .SUBCKT")
            subckts[cur_name] = (cur_ports, cur_body)
            cur_name = None
        elif cur_name is not None:
            cur_body.append(clean)

    if top_cell not in subckts:
        raise ValueError(f"Top cell '{top_cell}' not found in CDL (available: {sorted(subckts.keys())})")

    x_mos_set = set(x_mos_models)
    flat_devs: List[FlattenedDevice] = []

    def _flatten(cell_name: str, prefix_path: str, net_map: Dict[str, str], stack: Set[str]) -> None:
        if cell_name in stack:
            raise ValueError(f"Recursive subcircuit instantiation detected: {cell_name}")
        _, body = subckts[cell_name]

        def _resolve(n: str) -> str:
            if n in net_map:
                return net_map[n]
            if n in globals_set or n.endswith("!"):
                return n
            return f"{prefix_path}/{n}" if prefix_path else n

        for stmt in body:
            toks = stmt.split()
            inst = toks[0]
            pfx = inst[0].upper()
            full_name = f"{prefix_path}/{inst}" if prefix_path else inst
            pos_toks = [t for t in toks[1:] if "=" not in t]
            kv_toks = [t for t in toks[1:] if "=" in t]
            params: Dict[str, float] = {}
            unparsed_params: Dict[str, str] = {}
            for kv in kv_toks:
                k, _, v = kv.partition("=")
                try:
                    params[k.lower()] = parse_si_value(v)
                except ValueError:
                    unparsed_params[k.lower()] = v

            if pfx == "M" and len(pos_toks) >= 5:
                d, g, s, b, model = pos_toks[0], pos_toks[1], pos_toks[2], pos_toks[3], pos_toks[4]
                flat_devs.append(
                    FlattenedDevice(full_name, "M", model, {"D": _resolve(d), "G": _resolve(g), "S": _resolve(s), "B": _resolve(b)}, params, unparsed_params, stmt)
                )
            elif pfx in ("R", "C", "D") and len(pos_toks) >= 2:
                n1, n2 = pos_toks[0], pos_toks[1]
                model = pos_toks[2] if len(pos_toks) >= 3 else pfx
                terms = {"PLUS": _resolve(n1), "MINUS": _resolve(n2)}
                flat_devs.append(FlattenedDevice(full_name, pfx, model, terms, params, unparsed_params, stmt))
            elif pfx == "Q" and len(pos_toks) >= 4:
                c, b, e, model = pos_toks[0], pos_toks[1], pos_toks[2], pos_toks[3]
                flat_devs.append(FlattenedDevice(full_name, "Q", model, {"C": _resolve(c), "B": _resolve(b), "E": _resolve(e)}, params, unparsed_params, stmt))
            elif pfx == "X" and len(pos_toks) >= 2:
                model = pos_toks[-1]
                conns = pos_toks[:-1]
                if model in subckts and model not in x_mos_set and subckts[model][1]:
                    sub_ports = subckts[model][0]
                    if len(sub_ports) != len(conns):
                        raise ValueError(f"Port count mismatch on '{full_name}' ({model}): {len(conns)} vs {len(sub_ports)}")
                    child_map = {sp: _resolve(cn) for sp, cn in zip(sub_ports, conns)}
                    # Propagate valid positive integer subcircuit multiplier `m`/`mr` cleanly (exact SPICE semantics!),
                    # and NEVER silently drop invalid `m` or unconsumed subcircuit parameters!
                    parent_m_scale = 1
                    inherited_subckt_errs: Dict[str, str] = {}
                    for uk, uv in unparsed_params.items():
                        inherited_subckt_errs[f"subckt_unparsed({full_name}.{uk})"] = str(uv)
                    for pk, pv in params.items():
                        if pk in ("m", "mr"):
                            if math.isfinite(pv) and pv > 0.0 and abs(pv - round(pv)) <= 1e-6:
                                parent_m_scale *= int(round(pv))
                            else:
                                inherited_subckt_errs[f"subckt_invalid_m({full_name}.{pk})"] = str(pv)
                        else:
                            inherited_subckt_errs[f"subckt_unsupported({full_name}.{pk})"] = str(pv)
                    idx_before = len(flat_devs)
                    _flatten(model, full_name, child_map, stack | {cell_name})
                    for ch_dev in flat_devs[idx_before:]:
                        if inherited_subckt_errs:
                            ch_dev.unparsed_params.update(inherited_subckt_errs)
                        if parent_m_scale != 1:
                            m_key = "m" if "m" in ch_dev.params else ("mr" if "mr" in ch_dev.params else "m")
                            cur_m = ch_dev.params.get(m_key, 1.0)
                            # Preserve invalid child m untouched so downstream validation catches child errors too!
                            if math.isfinite(cur_m) and cur_m > 0.0 and abs(cur_m - round(cur_m)) <= 1e-6:
                                ch_dev.params[m_key] = float(int(round(cur_m)) * parent_m_scale)
                elif (model in x_mos_set or "mos" in model.lower() or "n18" in model.lower() or "p18" in model.lower() or "n33" in model.lower() or "p33" in model.lower()) and len(conns) == 4:
                    flat_devs.append(
                        FlattenedDevice(full_name, "M", model, {"D": _resolve(conns[0]), "G": _resolve(conns[1]), "S": _resolve(conns[2]), "B": _resolve(conns[3])}, params, unparsed_params, stmt)
                    )
                elif any(k in model.lower() for k in ("rpposab", "rhrpo", "rpoly", "res", "rpp", "rnp", "rnd", "rpd")) and len(conns) in (2, 3):
                    r_terms = {"PLUS": _resolve(conns[0]), "MINUS": _resolve(conns[1])}
                    if len(conns) == 3:
                        r_terms["B"] = _resolve(conns[2])
                    flat_devs.append(FlattenedDevice(full_name, "R", model, r_terms, params, unparsed_params, stmt))
                elif any(k in model.lower() for k in ("mim", "mom", "cmim", "cap")) and len(conns) in (2, 3):
                    c_terms = {"PLUS": _resolve(conns[0]), "MINUS": _resolve(conns[1])}
                    if len(conns) == 3:
                        c_terms["B"] = _resolve(conns[2])
                    flat_devs.append(FlattenedDevice(full_name, "C", model, c_terms, params, unparsed_params, stmt))
                elif any(k in model.lower() for k in ("pnp", "npn", "bjt")) and len(conns) == 3:
                    flat_devs.append(
                        FlattenedDevice(full_name, "Q", model, {"C": _resolve(conns[0]), "B": _resolve(conns[1]), "E": _resolve(conns[2])}, params, unparsed_params, stmt)
                    )
                else:
                    terms = {f"P{i}": _resolve(cn) for i, cn in enumerate(conns)}
                    flat_devs.append(FlattenedDevice(full_name, "X", model, terms, params, unparsed_params, stmt))
            elif not inst.startswith("."):
                # Strict accounting: NEVER silently drop unrecognized SPICE/CDL element statements (e.g. L inductor, I/V source, etc.)!
                model = pos_toks[-1] if len(pos_toks) >= 3 else pfx
                conns = pos_toks[:-1] if len(pos_toks) >= 3 else pos_toks
                terms = {f"P{i}": _resolve(cn) for i, cn in enumerate(conns)}
                flat_devs.append(FlattenedDevice(full_name, pfx, model, terms, params, unparsed_params, stmt))

    top_ports = list(subckts[top_cell][0])
    _flatten(top_cell, "", {pt: pt for pt in top_ports}, set())

    net_eps: Dict[str, List[str]] = {}
    for pt in top_ports:
        net_eps.setdefault(pt, []).append(f"PORT.{pt}")
    for d in flat_devs:
        for tname, net in d.terminals.items():
            net_eps.setdefault(net, []).append(f"{d.inst_path}.{tname}")
    for net in net_eps:
        net_eps[net].sort()

    return ParsedCircuit(top_cell=top_cell, cdl_sha256=sha, ports=top_ports, devices=flat_devs, net_endpoints=net_eps)


def detect_layout_candidates(circuit: ParsedCircuit) -> Dict[str, Any]:
    """Auto-classify nets and detect candidate current mirrors, diff pairs, and power FETs from topology."""
    net_classes: Dict[str, str] = {}
    for net in sorted(circuit.net_endpoints.keys()):
        if _SUPPLY_PAT.match(net):
            net_classes[net] = "ground" if any(k in net.upper() for k in ("VSS", "GND", "0", "SUB")) else "power"
        elif _CLOCK_PAT.search(net):
            net_classes[net] = "clock"
        elif _BIAS_PAT.search(net):
            net_classes[net] = "bias"
        elif _SENS_PAT.search(net):
            net_classes[net] = "sensitive"
        else:
            net_classes[net] = "signal"

    # Exclude shorted layout dummies (D==G==S==B) from active mirror/diff-pair/power-FET detection!
    mos_list = [d for d in circuit.devices if d.prefix == "M" and len(set(d.terminals.values())) > 1]
    mirrors: List[Dict[str, Any]] = []
    diff_pairs: List[Dict[str, Any]] = []
    power_fets: List[Dict[str, Any]] = []

    # Group MOS by (model, S, B)
    by_sb: Dict[Tuple[str, str, str], List[FlattenedDevice]] = {}
    for m in mos_list:
        by_sb.setdefault((m.model, m.terminals["S"], m.terminals["B"]), []).append(m)

    for (model, s_net, b_net), grp in by_sb.items():
        # Current mirror candidate: shared gate & at least one diode-connected (D == G)
        by_g: Dict[str, List[FlattenedDevice]] = {}
        for m in grp:
            by_g.setdefault(m.terminals["G"], []).append(m)
        for g_net, ggrp in by_g.items():
            if len(ggrp) >= 2 and any(m.terminals["D"] == g_net for m in ggrp):
                mirrors.append({"name": f"MIRROR_{g_net}", "model": model, "gate_net": g_net, "members": [m.inst_path for m in ggrp]})
                if net_classes.get(g_net) == "signal":
                    net_classes[g_net] = "bias"

        # Differential pair candidate: shared non-supply source, 2 devices with distinct gates
        if len(grp) == 2 and net_classes.get(s_net) not in ("power", "ground"):
            if grp[0].terminals["G"] != grp[1].terminals["G"]:
                diff_pairs.append({"name": f"DIFF_{s_net}", "model": model, "tail_net": s_net, "members": [grp[0].inst_path, grp[1].inst_path]})
                for gm in grp:
                    net_classes[gm.terminals["G"]] = "sensitive"
                    net_classes[gm.terminals["D"]] = "sensitive"

    # High-current power-FET candidate: multi-unit MOS directly bridging a supply rail to a top-level port
    port_set = set(circuit.ports)
    for m in mos_list:
        m_par = float(m.params.get("m", 1.0))
        nf_v = float(m.params.get("nf", 1.0))
        if "fw" in m.params or "wf" in m.params:
            fw_raw = m.params.get("fw", m.params.get("wf", 0.0))
            eff_w_um = (fw_raw * 1e6 if 0.0 < fw_raw < 1e-3 else fw_raw) * nf_v * m_par
        else:
            w_raw = m.params.get("w", 0.0)
            eff_w_um = (w_raw * 1e6 if 0.0 < w_raw < 1e-3 else w_raw) * m_par
        mult = m_par * nf_v
        on_supply = net_classes.get(m.terminals["S"]) in ("power", "ground")
        on_port = m.terminals["D"] in port_set
        if on_supply and on_port and (eff_w_um >= 40.0 or mult >= 4):
            power_fets.append({"inst": m.inst_path, "model": m.model, "total_w_um": round(eff_w_um, 3), "collect_ends": [f"{m.inst_path}.S", f"{m.inst_path}.D"]})

    return {
        "net_classes": net_classes,
        "mirror_candidates": mirrors,
        "diff_pair_candidates": diff_pairs,
        "power_fet_candidates": power_fets,
    }


def _default_match_matrix(member_units: List[Tuple[str, int]]) -> Tuple[Dict[str, str], List[str], int]:
    """Generate a ratio-conserving, centroid-balanced, 2nd-order-friendly matching grid & symbol_map."""
    syms = [chr(ord("A") + i) for i in range(len(member_units))]
    smap = {sym: name for sym, (name, _) in zip(syms, member_units)}
    counts = [max(1, u) for _, u in member_units]
    if len(member_units) == 2:
        ca, cb = counts
        if ca == cb:
            if ca == 2:
                return smap, ["AB", "BA"], 1
            if ca == 1:
                return smap, ["AB", "BA"], 2
            row0 = ("A" * (ca // 2) + "B" * (cb // 2)) if (ca % 2 == 0) else ("A" * ca + "B" * cb)
            row1 = row0[::-1]
            split = 1 if (ca % 2 == 0) else 2
            return smap, [row0, row1], split
        # Asymmetric 2-member ratio (e.g. 2:1 mirror): 2 rows with reversed mirror order preserves ratio + centroid + bounded RMS!
        r0 = "A" * ca + "B" * cb
        r1 = r0[::-1]
        return smap, [r0, r1], 2
    # General k-member fallback: 2 mirrored rows (split_factor=2)
    r0 = "".join(sym * cnt for sym, cnt in zip(syms, counts))
    return smap, [r0, r0[::-1]], 2


def init_plan_draft(
    cdl_path: str | Path,
    top_cell: str,
    intent: Optional[Dict[str, Any]] = None,
    x_mos_models: Sequence[str] = (),
) -> Dict[str, Any]:
    """Generate a P0-P3 `layout_plan.json` draft directly from an authoritative CDL netlist."""
    circuit = parse_cdl_subckt(cdl_path, top_cell, x_mos_models=x_mos_models)
    cand = detect_layout_candidates(circuit)
    intent = intent or {}

    dev_map = {d.inst_path: d for d in circuit.devices}
    classes = dict(cand["net_classes"])
    classes.update(intent.get("classes", {}))
    ext_budgets = intent.get("budgets", {})

    nets_plan: Dict[str, Any] = {}
    for net, eps in sorted(circuit.net_endpoints.items()):
        cls = classes.get(net, "signal")
        default_layers = ["M1", "M2"] if cls in ("signal", "sensitive", "bias") else ["M1", "M2", "M3"]
        entry: Dict[str, Any] = {
            "class": cls,
            "endpoints": eps,
            "allowed_layers": default_layers,
            "layer_exception": "",
        }
        eb = ext_budgets.get(net, {})
        if cls in ("sensitive", "bias") or eb:
            if cls in ("sensitive", "bias") or "max_r_ohm" in eb:
                entry["max_r_ohm"] = eb.get("max_r_ohm")
            if cls in ("sensitive", "bias") or "max_c_total_fF" in eb:
                entry["max_c_total_fF"] = eb.get("max_c_total_fF")
            for bk, bv in eb.items():
                if bk not in entry:
                    entry[bk] = bv
        nets_plan[net] = entry

    def _member_base_units(inst_name: str) -> int:
        d = dev_map.get(inst_name)
        if not d:
            return 1
        return max(1, int(round(d.params.get("m", 1.0) * d.params.get("nf", 1.0))))

    match_plan: List[Dict[str, Any]] = []
    for mc in cand["mirror_candidates"] + cand["diff_pair_candidates"]:
        mu = [(m, _member_base_units(m)) for m in mc["members"]]
        smap, rows, split_f = _default_match_matrix(mu)
        match_plan.append(
            {
                "name": mc["name"],
                "members": mc["members"],
                "symbol_map": smap,
                "split_factor": split_f,
                "rows": rows,
                "pitch_um": [3.0, 4.0],
                "max_rms_ratio": 1.5,
            }
        )
    for mname, mmembers in intent.get("match", {}).items():
        if not any(m["name"] == mname for m in match_plan):
            mu = [(m, _member_base_units(m)) for m in mmembers]
            smap, rows, split_f = _default_match_matrix(mu)
            match_plan.append(
                {
                    "name": mname,
                    "members": list(mmembers),
                    "symbol_map": smap,
                    "split_factor": split_f,
                    "rows": rows,
                    "pitch_um": [3.0, 4.0],
                    "max_rms_ratio": 1.5,
                }
            )

    collect_plan: List[Dict[str, Any]] = []
    ext_clims = intent.get("collect_limits_um", {})
    for pf in cand["power_fet_candidates"]:
        for end in pf["collect_ends"]:
            collect_plan.append({"end": end, "finger_um": 10.0, "taps_um": [2.5, 7.5], "max_tap_span_um": ext_clims.get(end, 3.0)})
    for end in intent.get("collect", []):
        if not any(c["end"] == end for c in collect_plan):
            collect_plan.append({"end": end, "finger_um": 10.0, "taps_um": [2.5, 7.5], "max_tap_span_um": ext_clims.get(end, 3.0)})

    return {
        "schema_version": 1,
        "source": {
            "top_cell": circuit.top_cell,
            "cdl_file": Path(cdl_path).name,
            "cdl_sha256": circuit.cdl_sha256,
            "ports": circuit.ports,
            "device_count": len(circuit.devices),
        },
        "limits": {
            "signal_max_layer": int(intent.get("limits", {}).get("signal_max_layer", 2)),
            "max_centroid_um": float(intent.get("limits", {}).get("max_centroid_um", 0.15)),
            "max_rms_ratio": float(intent.get("limits", {}).get("max_rms_ratio", 1.5)),
        },
        "nets": nets_plan,
        "floorplans": {
            "frame_um": [40.0, 30.0],
            "selected": {
                "name": "Option_A_SignalFlow",
                "blocks": {"CORE": [2.0, 2.0, 38.0, 28.0]},
            },
            "alternatives": [
                {
                    "name": "Option_B_CompactFolded",
                    "blocks": {"CORE": [4.0, 2.0, 36.0, 28.0]},
                    "rejected_reason": "TODO: quantify routing channel or coupling reason for rejecting Option B",
                }
            ],
        },
        "match_groups": match_plan,
        "collectors": collect_plan,
    }


def _layer_rank(layer: str) -> Optional[int]:
    m = re.fullmatch(r"M(\d+)", layer.upper())
    return int(m.group(1)) if m else None


def verify_plan_against_cdl(
    plan_path: str | Path,
    cdl_path: str | Path,
    top_cell: str,
    intent_path: Optional[str | Path] = None,
) -> Dict[str, Any]:
    """Verify `layout_plan.json` against the authoritative CDL + optional external `intent.json` (Gates P0-P3)."""
    plan = json.loads(Path(plan_path).read_text(encoding="utf-8-sig"))
    intent: Dict[str, Any] = json.loads(Path(intent_path).read_text(encoding="utf-8-sig")) if intent_path else {}
    x_mos = intent.get("x_mos", [])
    circuit = parse_cdl_subckt(cdl_path, top_cell, x_mos_models=x_mos)
    cand = detect_layout_candidates(circuit)

    gates: Dict[str, List[str]] = {"P0_circuit": [], "P1_budgets_layers": [], "P2_floorplan": [], "P3_matching_collectors": []}

    # --- P0: Circuit Equivalence & Freshness ---
    src = plan.get("source", {})
    if src.get("cdl_sha256") != circuit.cdl_sha256:
        gates["P0_circuit"].append(f"CDL SHA-256 mismatch: plan={src.get('cdl_sha256')} != authoritative={circuit.cdl_sha256}")
    if src.get("top_cell") != circuit.top_cell:
        gates["P0_circuit"].append(f"Top cell mismatch: plan={src.get('top_cell')} != {circuit.top_cell}")
    if sorted(src.get("ports", [])) != sorted(circuit.ports):
        gates["P0_circuit"].append(f"Port mismatch: plan={sorted(src.get('ports', []))} != cdl={sorted(circuit.ports)}")
    if int(src.get("device_count", -1)) != len(circuit.devices):
        gates["P0_circuit"].append(f"Device count mismatch: plan={src.get('device_count')} != cdl={len(circuit.devices)}")

    plan_nets = plan.get("nets", {})
    if set(plan_nets.keys()) != set(circuit.net_endpoints.keys()):
        missing = sorted(set(circuit.net_endpoints.keys()) - set(plan_nets.keys()))
        extra = sorted(set(plan_nets.keys()) - set(circuit.net_endpoints.keys()))
        gates["P0_circuit"].append(f"Net set mismatch (missing={missing}, extra={extra})")
    else:
        for net, eps in circuit.net_endpoints.items():
            if sorted(plan_nets[net].get("endpoints", [])) != sorted(eps):
                gates["P0_circuit"].append(f"Net '{net}' endpoints differ from authoritative CDL")

    # --- P1: Budgets & Strict M1/M2-First Layer Discipline ---
    ext_limits = intent.get("limits", {})
    sig_max_lyr = int(ext_limits.get("signal_max_layer", plan.get("limits", {}).get("signal_max_layer", 2)))
    if "signal_max_layer" in ext_limits and int(plan.get("limits", {}).get("signal_max_layer", sig_max_lyr)) > sig_max_lyr:
        gates["P1_budgets_layers"].append("Plan weakened external intent signal_max_layer!")

    ext_classes = intent.get("classes", {})
    ext_budgets = intent.get("budgets", {})
    auto_classes = cand["net_classes"]
    for net, ninfo in plan_nets.items():
        cls = ninfo.get("class", "")
        if net in ext_classes and cls != ext_classes[net]:
            gates["P1_budgets_layers"].append(f"Net '{net}' class '{cls}' contradicts external intent '{ext_classes[net]}'")
        # Prevent silently downgrading auto-detected sensitive/bias nets to 'signal' unless explicitly allowed in intent.classes
        if net not in ext_classes and auto_classes.get(net) in ("sensitive", "bias") and cls == "signal":
            gates["P1_budgets_layers"].append(
                f"Net '{net}' silently downgraded from auto-detected '{auto_classes[net]}' to 'signal' (not permitted without intent.classes override!)"
            )
        lyrs = ninfo.get("allowed_layers", [])
        if not lyrs:
            gates["P1_budgets_layers"].append(f"Net '{net}' missing allowed_layers")
        if cls in ("signal", "sensitive", "bias"):
            for lyr in lyrs:
                rk = _layer_rank(lyr)
                if rk is not None and rk > sig_max_lyr and not str(ninfo.get("layer_exception", "")).strip():
                    gates["P1_budgets_layers"].append(
                        f"Net '{net}' ({cls}) uses {lyr} > M{sig_max_lyr} without documented layer_exception!"
                    )
        if cls in ("sensitive", "bias"):
            for bkey in ("max_r_ohm", "max_c_total_fF"):
                val = ninfo.get(bkey)
                if val is None or isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val) or val <= 0:
                    gates["P1_budgets_layers"].append(f"Sensitive/bias net '{net}' missing positive finite {bkey}")

    # Enforce EVERY external intent budget UNCONDITIONALLY (independent of net 'class' written by Agent!)
    for net, bspec in ext_budgets.items():
        if net not in plan_nets:
            gates["P1_budgets_layers"].append(f"External budgeted net '{net}' missing from plan.nets")
            continue
        ninfo = plan_nets[net]
        for bkey, blim in bspec.items():
            val = ninfo.get(bkey)
            if val is None or isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val) or val <= 0:
                gates["P1_budgets_layers"].append(f"Net '{net}' missing positive finite external intent budget '{bkey}' (limit={blim})")
            elif float(val) > float(blim) + 1e-9:
                gates["P1_budgets_layers"].append(
                    f"Net '{net}' weakened external intent {bkey} ({val} > {blim})!"
                )

    # --- P2: Floorplan Alternatives & Block Legality ---
    fp = plan.get("floorplans", {})
    frame = fp.get("frame_um", [])
    if len(frame) != 2 or frame[0] <= 0 or frame[1] <= 0:
        gates["P2_floorplan"].append("Invalid floorplans.frame_um")
    sel = fp.get("selected", {})
    alts = fp.get("alternatives", [])
    sel_blocks = sel.get("blocks", {})
    if not sel_blocks:
        gates["P2_floorplan"].append("Selected floorplan has no blocks")
    if not alts:
        gates["P2_floorplan"].append("Floorplan gate requires >= 1 alternative proposal with rejected_reason")
    for alt in alts:
        reason = str(alt.get("rejected_reason", "")).strip()
        if not reason or reason.upper().startswith("TODO"):
            gates["P2_floorplan"].append(f"Alternative '{alt.get('name')}' lacks concrete rejected_reason")
        if alt.get("blocks") == sel_blocks:
            gates["P2_floorplan"].append(f"Alternative '{alt.get('name')}' duplicates selected block coordinates")

    def _check_blocks(blocks: Dict[str, List[float]], tag: str) -> None:
        items = list(blocks.items())
        for bname, bb in items:
            if len(bb) != 4 or bb[0] >= bb[2] or bb[1] >= bb[3]:
                gates["P2_floorplan"].append(f"{tag}.{bname}: invalid rectangle {bb}")
            elif len(frame) == 2 and (bb[0] < -1e-6 or bb[1] < -1e-6 or bb[2] > frame[0] + 1e-6 or bb[3] > frame[1] + 1e-6):
                gates["P2_floorplan"].append(f"{tag}.{bname}: exceeds frame_um {frame}")
        for i in range(len(items)):
            for j in range(i + 1, len(items)):
                (na, ba), (nb_, bb) = items[i], items[j]
                if len(ba) == 4 and len(bb) == 4:
                    if not (ba[2] <= bb[0] + 1e-6 or bb[2] <= ba[0] + 1e-6 or ba[3] <= bb[1] + 1e-6 or bb[3] <= ba[1] + 1e-6):
                        gates["P2_floorplan"].append(f"{tag}: blocks '{na}' and '{nb_}' overlap")

    _check_blocks(sel_blocks, "selected")

    # --- P3: Matching Symbol/Unit Conservation, 1st + 2nd-Order Moments & Collector Tap Span ---
    dev_map = {d.inst_path: d for d in circuit.devices}
    max_cerr = float(ext_limits.get("max_centroid_um", plan.get("limits", {}).get("max_centroid_um", 0.15)))
    max_rms = float(ext_limits.get("max_rms_ratio", plan.get("limits", {}).get("max_rms_ratio", 1.5)))
    req_match_members: Dict[str, List[str]] = {
        mc["name"]: list(mc["members"]) for mc in cand["mirror_candidates"] + cand["diff_pair_candidates"]
    }
    for mname, mmembers in intent.get("match", {}).items():
        req_match_members[mname] = list(mmembers)
    plan_mgs = {mg["name"]: mg for mg in plan.get("match_groups", []) if "name" in mg}
    for rname, rmembers in sorted(req_match_members.items()):
        if rname not in plan_mgs:
            gates["P3_matching_collectors"].append(f"Required matching group '{rname}' missing from plan.match_groups")
        else:
            pmems = set(plan_mgs[rname].get("members", []))
            if not set(rmembers).issubset(pmems):
                gates["P3_matching_collectors"].append(
                    f"Matching group '{rname}' dropped required CDL members {sorted(set(rmembers) - pmems)}"
                )

    for mg_name, mg in plan_mgs.items():
        members = list(mg.get("members", []))
        if len(members) < 2:
            gates["P3_matching_collectors"].append(f"Matching group '{mg_name}' must declare >= 2 CDL member devices")
            continue
        unknown_devs = [m for m in members if m not in dev_map]
        if unknown_devs:
            gates["P3_matching_collectors"].append(f"Matching group '{mg_name}' references unknown CDL devices {unknown_devs}")
            continue

        # Build strict symbol_map -> CDL device instance mapping (reject unmapped symbols like X/Y!)
        raw_smap = mg.get("symbol_map")
        if isinstance(raw_smap, dict) and raw_smap:
            smap = {str(k): str(v) for k, v in raw_smap.items()}
        else:
            smap = {chr(ord("A") + i): m for i, m in enumerate(members)}
        if set(smap.values()) != set(members):
            gates["P3_matching_collectors"].append(
                f"Matching group '{mg_name}' symbol_map devices {sorted(smap.values())} != declared members {sorted(members)}"
            )
            continue

        dummy_syms = set(mg.get("dummy_symbols", [".", "D"])) - set(smap.keys())
        rows = mg.get("rows", [])
        pitch = mg.get("pitch_um", [1.0, 1.0])
        if not rows or len({len(r) for r in rows}) != 1:
            gates["P3_matching_collectors"].append(f"Matching group '{mg_name}' has invalid rectangular rows")
            continue

        pts: Dict[str, List[Tuple[float, float]]] = {}
        bad_syms: Set[str] = set()
        for ry, rstr in enumerate(rows):
            for cx_i, ch in enumerate(rstr):
                if ch in dummy_syms:
                    continue
                if ch not in smap:
                    bad_syms.add(ch)
                    continue
                pts.setdefault(ch, []).append((cx_i * float(pitch[0]), ry * float(pitch[1])))
        if bad_syms:
            gates["P3_matching_collectors"].append(
                f"Matching group '{mg_name}' rows contain unmapped symbols {sorted(bad_syms)} (expected {sorted(smap.keys())})"
            )
            continue
        missing_syms = [s for s in smap if s not in pts]
        if missing_syms:
            gates["P3_matching_collectors"].append(
                f"Matching group '{mg_name}' rows omit declared member symbols {missing_syms}"
            )
            continue

        # Strict unit-count & effective-area/width ratio conservation against authoritative CDL devices!
        split_f = mg.get("split_factor", 1)
        if not isinstance(split_f, int) or isinstance(split_f, bool) or split_f < 1:
            gates["P3_matching_collectors"].append(f"Matching group '{mg_name}' invalid split_factor={split_f!r}")
            continue
        unit_w_override = mg.get("unit_w_um")
        eff_sizes: Dict[str, float] = {}
        for sym, dev_name in smap.items():
            d = dev_map[dev_name]
            m_par = float(d.params.get("m", 1.0))
            nf_v = float(d.params.get("nf", 1.0))
            base_u = max(1, int(round(m_par * nf_v)))
            if "fw" in d.params or "wf" in d.params:
                fw_raw = float(d.params.get("fw", d.params.get("wf", 0.0)))
                fw_um = fw_raw * 1e6 if 0.0 < fw_raw < 1e-3 else fw_raw
                w_um = fw_um * nf_v
                eff_w = (fw_um * nf_v * m_par) if fw_um > 0 else float(base_u)
            else:
                w_raw = float(d.params.get("w", 0.0))
                w_um = w_raw * 1e6 if 0.0 < w_raw < 1e-3 else w_raw
                # Canonical total-width convention (matching device_semantics.normalize_mos_params):
                # w is total width per instance (w = fw * nf), so effective total width is w * m!
                eff_w = (w_um * m_par) if w_um > 0 else float(base_u)
            eff_sizes[sym] = eff_w
            cnt = len(pts[sym])
            if unit_w_override is not None and w_um > 0:
                if abs(cnt * float(unit_w_override) - eff_w) > max(0.02, 1e-3 * eff_w):
                    gates["P3_matching_collectors"].append(
                        f"Matching group '{mg_name}' member '{dev_name}' ({sym}) area/width mismatch: {cnt}*{unit_w_override}um != CDL {eff_w:.3f}um"
                    )
            else:
                exp_cnt = base_u * split_f
                if cnt != exp_cnt:
                    gates["P3_matching_collectors"].append(
                        f"Matching group '{mg_name}' member '{dev_name}' ({sym}) unit count conservation violated: rows have {cnt}, CDL expects {exp_cnt} (m*nf={base_u}, split_factor={split_f})"
                    )
        sym_list = sorted(smap.keys())
        ref_s = sym_list[0]
        for other_s in sym_list[1:]:
            if eff_sizes[ref_s] > 0 and eff_sizes[other_s] > 0:
                cdl_ratio = eff_sizes[other_s] / eff_sizes[ref_s]
                row_ratio = len(pts[other_s]) / len(pts[ref_s])
                if abs(row_ratio - cdl_ratio) / max(cdl_ratio, 1e-9) > 1e-3:
                    gates["P3_matching_collectors"].append(
                        f"Matching group '{mg_name}' ratio mismatch between {smap[other_s]}/{smap[ref_s]}: rows={row_ratio:.4f} != CDL={cdl_ratio:.4f}"
                    )

        stats: Dict[str, Tuple[float, float, float, float]] = {}
        for k, plist in pts.items():
            mx = sum(x for x, _ in plist) / len(plist)
            my = sum(y for _, y in plist) / len(plist)
            rx = math.sqrt(sum((x - mx) ** 2 for x, _ in plist) / len(plist))
            ry_ = math.sqrt(sum((y - my) ** 2 for _, y in plist) / len(plist))
            stats[k] = (mx, my, rx, ry_)
        skeys = sorted(stats.keys())
        explicit_1d_waiver = (
            ext_limits.get("max_rms_ratio") is None
            and mg.get("max_rms_ratio") is None
            and mg.get("second_order_applicability") in ("NOT_APPLICABLE", "NOT_CHECKED")
            and bool(str(mg.get("second_order_waiver_reason", "")).strip())
            and len(rows) == 1
        )
        for i in range(len(skeys)):
            for j in range(i + 1, len(skeys)):
                a, b = stats[skeys[i]], stats[skeys[j]]
                if abs(a[0] - b[0]) > max_cerr + 1e-6 or abs(a[1] - b[1]) > max_cerr + 1e-6:
                    gates["P3_matching_collectors"].append(f"Match '{mg_name}' centroid mismatch between {skeys[i]}/{skeys[j]}")
                if explicit_1d_waiver:
                    continue
                for ra, rb in ((a[2], b[2]), (a[3], b[3])):
                    ratio = 1.0 if (ra <= 1e-6 and rb <= 1e-6) else (float("inf") if min(ra, rb) <= 1e-6 else max(ra, rb) / min(ra, rb))
                    mg_lim = min(max_rms, float(mg.get("max_rms_ratio", max_rms)))
                    if ratio > mg_lim + 1e-6:
                        gates["P3_matching_collectors"].append(
                            f"Match '{mg_name}' 2nd-order RMS ratio={ratio:.2f} > limit {mg_lim:.2f} (1D ABBA quadratic imbalance!)"
                        )

    ext_clims = intent.get("collect_limits_um", {})
    req_collects = {end for pf in cand["power_fet_candidates"] for end in pf["collect_ends"]} | set(intent.get("collect", []))
    plan_cols = {c["end"]: c for c in plan.get("collectors", []) if "end" in c}
    for req_e in sorted(req_collects):
        if req_e not in plan_cols:
            gates["P3_matching_collectors"].append(f"Required high-current collector end '{req_e}' missing from plan.collectors")
    for ename, col in plan_cols.items():
        flen = float(col.get("finger_um", 0.0))
        taps = sorted(float(t) for t in col.get("taps_um", []))
        lim = float(col.get("max_tap_span_um", 0.0))
        if ename in ext_clims and lim > float(ext_clims[ename]) + 1e-9:
            gates["P3_matching_collectors"].append(f"Collector '{ename}' weakened external max_tap_span_um ({lim} > {ext_clims[ename]})")
        if flen <= 0 or not taps or taps[0] < 0 or taps[-1] > flen:
            gates["P3_matching_collectors"].append(f"Collector '{ename}' has invalid finger_um/taps_um")
            continue
        worst_d = max([taps[0], flen - taps[-1]] + [0.5 * (b - a) for a, b in zip(taps, taps[1:])])
        if worst_d > lim + 1e-6:
            gates["P3_matching_collectors"].append(f"Collector '{ename}' worst tap span {worst_d:.2f}um > limit {lim:.2f}um")

    first_blocked = next((g for g in ("P0_circuit", "P1_budgets_layers", "P2_floorplan", "P3_matching_collectors") if gates[g]), None)
    return {
        "status": "PASS" if first_blocked is None else "BLOCKED",
        "first_blocked_gate": first_blocked,
        "cdl_sha256": circuit.cdl_sha256,
        "top_cell": circuit.top_cell,
        "gates": gates,
    }
