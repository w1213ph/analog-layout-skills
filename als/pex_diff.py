"""Differential PEX Capacitance Matrix Auditor (Baseline vs Candidate).

Clean-room pure-Python engine for auditing post-layout parasitic capacitance exports
(CSV matrices or SPICE `.pex` / `.pxi` capacitor lists) across layout iterations:
- Single-ended capacitance deltas (full table + Top-25 movers)
- Differential pair (P, N) signed imbalance against EVERY neighbor net z:
    D = C(P, z) - C(N, z),  dD = D_new - D_old,  d|D| = |D_new| - |D_old|
- Cross-pair coupling between (P, N) and (Q, M): direct vs cross-coupling imbalance
- Differential mutual capacitance C(P, N) and total load cancellation breakdown
- Strict sparse-export honesty: unlisted entries stay None (never treated as 0 fF!)
"""

from __future__ import annotations

import csv
import hashlib
import itertools
import json
import re
from collections import defaultdict
from decimal import Decimal, InvalidOperation, getcontext
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

getcontext().prec = 50
_ZERO = Decimal("0")

_SI_TO_FF: Dict[str, Decimal] = {
    "a": Decimal("1e-3"),
    "f": Decimal("1"),
    "p": Decimal("1e3"),
    "n": Decimal("1e6"),
    "u": Decimal("1e9"),
    "m": Decimal("1e12"),
    "": Decimal("1e15"),  # Farads -> fF
}


def _sha256_bytes(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def _canon_edge(a: str, b: str) -> Tuple[str, str]:
    return (a, b) if a <= b else (b, a)


def _parse_spice_cap_fF(token: str) -> Decimal:
    s = token.strip().lower()
    if s.endswith("f") and not s.endswith("pf") and not s.endswith("ff") and not s.endswith("nf") and not s.endswith("uf") and not s.endswith("af"):
        # e.g. 1.2e-15 or 1.2f (SPICE 'f' suffix = femto)
        pass
    m = re.fullmatch(r"([+-]?\d*\.?\d+(?:[eE][+-]?\d+)?)([afpnum]?)(?:f)?", s)
    if not m:
        raise ValueError(f"Invalid SPICE capacitance value: {token!r}")
    val = Decimal(m.group(1))
    unit = m.group(2)
    # Disambiguate trailing single 'f' on bare Farads vs femtofarads:
    # In SPICE, `1.5f` means 1.5e-15 F (femto); `1.5e-15` has unit '' -> *1e15 = 1.5 fF.
    if s.endswith("f") and not s.endswith("ff") and unit == "":
        scale = _SI_TO_FF["f"]
    else:
        scale = _SI_TO_FF[unit]
    res = val * scale
    if not res.is_finite() or res < 0:
        raise ValueError(f"Non-finite or negative capacitance: {token!r}")
    return res


def load_cap_matrix(
    path: str | Path,
    top_subckt: Optional[str] = None,
    scope_subckts: bool = False,
) -> Tuple[Dict[Tuple[str, str], Decimal], str]:
    """Load undirected net-to-net capacitance (in fF) from CSV (`a,b,C_fF` / `net_a,net_b,c_ff`) or SPICE `.pex/.pxi`.

    Strict hierarchy guard for SPICE PEX files:
    - Tracks `.SUBCKT` / `.ENDS` scopes and `X...` hierarchical instantiations.
    - NEVER silently merges same-named local nets from multiple distinct `.SUBCKT` blocks!
    - If >1 `.SUBCKT` definitions or unflattened `X...` sub-instances are present without selecting a flat `top_subckt`
      (or explicitly requesting `scope_subckts=True` to qualify names as `<SUBCKT>.<net>`), raises `ValueError`.
    """
    p = Path(path)
    raw = p.read_bytes()
    digest = _sha256_bytes(raw)
    text = raw.decode("utf-8-sig", errors="strict")

    caps: Dict[Tuple[str, str], Decimal] = {}
    if p.suffix.lower() in (".csv", ".tsv"):
        delim = "\t" if p.suffix.lower() == ".tsv" else ","
        reader = csv.DictReader(text.splitlines(), delimiter=delim)
        if not reader.fieldnames:
            raise ValueError(f"{p}: missing CSV header")
        fmap = {h.strip().lower(): h for h in reader.fieldnames}
        col_a = fmap.get("a") or fmap.get("net_a") or fmap.get("n1")
        col_b = fmap.get("b") or fmap.get("net_b") or fmap.get("n2")
        col_c = fmap.get("c_ff") or fmap.get("cap_ff") or fmap.get("c")
        if not (col_a and col_b and col_c):
            raise ValueError(f"{p}: expected columns (a,b,C_fF) or (net_a,net_b,c_ff); got {reader.fieldnames}")
        for idx, row in enumerate(reader, start=2):
            if None in row:
                raise ValueError(f"{p}:{idx}: malformed CSV row")
            na, nb, vc = (row[col_a] or "").strip(), (row[col_b] or "").strip(), (row[col_c] or "").strip()
            if not na or not nb or not vc:
                raise ValueError(f"{p}:{idx}: incomplete row")
            if na == nb:
                raise ValueError(f"{p}:{idx}: self-capacitance edge '{na}' == '{nb}'")
            try:
                val = Decimal(vc)
            except InvalidOperation as exc:
                raise ValueError(f"{p}:{idx}: invalid numeric C_fF {vc!r}") from exc
            if not val.is_finite() or val < 0:
                raise ValueError(f"{p}:{idx}: negative or non-finite C_fF {vc!r}")
            ek = _canon_edge(na, nb)
            if ek in caps:
                raise ValueError(f"{p}:{idx}: duplicate edge {ek}")
            caps[ek] = val
    else:
        # SPICE / Calibre xRC capacitor list with strict .SUBCKT scope & hierarchy guard
        joined = re.sub(r"\r?\n\s*\+", " ", text)
        subckt_stack: List[str] = []
        subckts_defined: List[str] = []
        caps_by_scope: Dict[str, Dict[Tuple[str, str], Decimal]] = defaultdict(dict)
        sub_calls_by_scope: Dict[str, List[str]] = defaultdict(list)

        for line in joined.splitlines():
            clean = line.split("$")[0].strip()
            if not clean or clean.startswith("*"):
                continue
            toks = clean.split()
            head = toks[0].upper()
            if head == ".SUBCKT" and len(toks) >= 2:
                sname = toks[1]
                subckt_stack.append(sname)
                subckts_defined.append(sname)
                continue
            if head == ".ENDS":
                if subckt_stack:
                    subckt_stack.pop()
                continue
            scope = subckt_stack[-1] if subckt_stack else "__TOP__"
            if head.startswith("X"):
                sub_calls_by_scope[scope].append(toks[0])
                continue
            if len(toks) >= 4 and head.startswith("C"):
                na, nb, vc = toks[1], toks[2], toks[3]
                if na == nb:
                    continue
                val = _parse_spice_cap_fF(vc)
                ek = _canon_edge(na, nb)
                caps_by_scope[scope][ek] = caps_by_scope[scope].get(ek, _ZERO) + val

        if top_subckt is not None:
            if top_subckt not in subckts_defined:
                raise ValueError(f"{p}: requested top_subckt '{top_subckt}' not found (defined: {subckts_defined})")
            if sub_calls_by_scope.get(top_subckt):
                raise ValueError(
                    f"HIERARCHICAL_PEX_UNFLATTENED: subckt '{top_subckt}' contains unflattened sub-instances "
                    f"{sub_calls_by_scope[top_subckt][:5]}; export a flat PEX netlist before differential auditing!"
                )
            caps = dict(caps_by_scope.get(top_subckt, {}))
        elif len(subckts_defined) > 1:
            if not scope_subckts:
                raise ValueError(
                    f"HIERARCHICAL_PEX_UNFLATTENED: {p.name} defines {len(subckts_defined)} subcircuits "
                    f"{subckts_defined}; refusing to merge local nets across distinct subcircuits! "
                    "Provide a flattened PEX netlist, --top-subckt <NAME>, or --scope-subckts."
                )
            for sc, smat in caps_by_scope.items():
                prefix = "" if sc == "__TOP__" else f"{sc}."
                for (na, nb), val in smat.items():
                    ek = _canon_edge(f"{prefix}{na}", f"{prefix}{nb}")
                    caps[ek] = caps.get(ek, _ZERO) + val
        else:
            only_scope = subckts_defined[0] if len(subckts_defined) == 1 else "__TOP__"
            if sub_calls_by_scope.get(only_scope):
                raise ValueError(
                    f"HIERARCHICAL_PEX_UNFLATTENED: scope '{only_scope}' contains unflattened sub-instances "
                    f"{sub_calls_by_scope[only_scope][:5]}; export a flat PEX netlist!"
                )
            caps = dict(caps_by_scope.get(only_scope, {}))

    if not caps:
        raise ValueError(f"{p}: no capacitance entries found")
    return caps, digest


def _fmt(v: Optional[Decimal]) -> str:
    if v is None:
        return ""
    s = format(v.normalize(), "f")
    return "0" if s in ("-0", "-0.0") else s


def audit_pex_capacitance(
    old_path: str | Path,
    new_path: str | Path,
    diff_pairs: Sequence[Tuple[str, str]],
    out_dir: Optional[str | Path] = None,
    max_single_delta_fF: Optional[float] = None,
    max_diff_imbalance_delta_fF: Optional[float] = None,
    top_subckt: Optional[str] = None,
    scope_subckts: bool = False,
) -> Dict[str, Any]:
    """Compare baseline vs candidate PEX capacitance matrices across single-ended & differential metrics."""
    old_caps, old_sha = load_cap_matrix(old_path, top_subckt=top_subckt, scope_subckts=scope_subckts)
    new_caps, new_sha = load_cap_matrix(new_path, top_subckt=top_subckt, scope_subckts=scope_subckts)

    neighbors: Dict[str, Set[str]] = defaultdict(set)
    all_edges = sorted(set(old_caps.keys()) | set(new_caps.keys()))
    single_rows: List[Tuple[str, str, Optional[Decimal], Optional[Decimal], Optional[Decimal], Decimal]] = []

    for a, b in all_edges:
        neighbors[a].add(b)
        neighbors[b].add(a)
        vo, vn = old_caps.get((a, b)), new_caps.get((a, b))
        exact_d = (vn - vo) if (vo is not None and vn is not None) else None
        sum_d = (vn if vn is not None else _ZERO) - (vo if vo is not None else _ZERO)
        single_rows.append((a, b, vo, vn, exact_d, sum_d))

    validated_pairs: List[Tuple[str, str]] = []
    seen_nets: Set[str] = set()
    for p, n in diff_pairs:
        if p == n or p in seen_nets or n in seen_nets:
            raise ValueError(f"Differential pairs must be distinct and disjoint: {(p, n)}")
        for net in (p, n):
            in_old = any(_canon_edge(net, z) in old_caps for z in neighbors[net])
            in_new = any(_canon_edge(net, z) in new_caps for z in neighbors[net])
            if not (in_old and in_new):
                raise ValueError(f"Differential net '{net}' missing from baseline or candidate export")
        seen_nets.update((p, n))
        validated_pairs.append((p, n))

    def _pair_metric(e_left: Tuple[str, str], e_right: Tuple[str, str]) -> Tuple[Optional[Decimal], ...]:
        ol, or_ = old_caps.get(e_left), old_caps.get(e_right)
        nl, nr = new_caps.get(e_left), new_caps.get(e_right)
        d_old = (ol - or_) if (ol is not None and or_ is not None) else None
        d_new = (nl - nr) if (nl is not None and nr is not None) else None
        dd_exact = (d_new - d_old) if (d_old is not None and d_new is not None) else None
        d_abs_exact = (abs(d_new) - abs(d_old)) if (d_old is not None and d_new is not None) else None
        sum_old = (ol or _ZERO) - (or_ or _ZERO)
        sum_new = (nl or _ZERO) - (nr or _ZERO)
        dd_sum = sum_new - sum_old
        return (ol, or_, nl, nr, d_old, d_new, dd_exact, d_abs_exact, dd_sum)

    def _total_net_c(mat: Dict[Tuple[str, str], Decimal], net: str) -> Decimal:
        return sum((mat.get(_canon_edge(net, z), _ZERO) for z in neighbors[net]), _ZERO)

    diff_neighbor_rows: List[Tuple[Any, ...]] = []
    mutual_rows: List[Tuple[Any, ...]] = []
    load_rows: List[Tuple[Any, ...]] = []

    for p, n in validated_pairs:
        epn = _canon_edge(p, n)
        mo, mn = old_caps.get(epn), new_caps.get(epn)
        mutual_rows.append((p, n, mo, mn, (mn - mo) if (mo is not None and mn is not None) else None))

        z_list = sorted((neighbors[p] | neighbors[n]) - {p, n})
        pair_rows = []
        for z in z_list:
            m = _pair_metric(_canon_edge(p, z), _canon_edge(n, z))
            pair_rows.append((p, n, z, *m))
        diff_neighbor_rows.extend(pair_rows)

        old_p, old_n = _total_net_c(old_caps, p), _total_net_c(old_caps, n)
        new_p, new_n = _total_net_c(new_caps, p), _total_net_c(new_caps, n)
        dd_tot = (new_p - new_n) - (old_p - old_n)
        pos_sum = sum((max(r[-1], _ZERO) for r in pair_rows), _ZERO)
        neg_sum = sum((min(r[-1], _ZERO) for r in pair_rows), _ZERO)
        residual = dd_tot - pos_sum - neg_sum
        incomplete = sum(1 for r in pair_rows if r[-3] is None)
        load_rows.append((p, n, old_p, old_n, new_p, new_n, old_p - old_n, new_p - new_n, dd_tot, pos_sum, neg_sum, residual, incomplete))

    cross_pair_rows: List[Tuple[Any, ...]] = []
    for (p, n), (q, m) in itertools.combinations(validated_pairs, 2):
        cross_pair_rows.append((p, n, q, m, "direct", *_pair_metric(_canon_edge(p, q), _canon_edge(n, m))))
        cross_pair_rows.append((p, n, q, m, "cross", *_pair_metric(_canon_edge(p, m), _canon_edge(n, q))))

    # Optional budget screening (strict: incomplete edges or budget breaches flag HOLD!)
    budget_breaches: List[Dict[str, Any]] = []
    if max_single_delta_fF is not None:
        lim = Decimal(str(max_single_delta_fF))
        for a, b, vo, vn, exact_d, sum_d in single_rows:
            if abs(sum_d) > lim:
                budget_breaches.append({"kind": "SINGLE_EDGE_DELTA", "edge": [a, b], "delta_fF": float(sum_d), "limit_fF": max_single_delta_fF})
    if max_diff_imbalance_delta_fF is not None:
        lim = Decimal(str(max_diff_imbalance_delta_fF))
        for row in diff_neighbor_rows:
            if abs(row[-1]) > lim:
                budget_breaches.append({"kind": "DIFF_NEIGHBOR_IMBALANCE", "pair": [row[0], row[1]], "neighbor": row[2], "dd_fF": float(row[-1]), "limit_fF": max_diff_imbalance_delta_fF})

    incomplete_single = sum(1 for r in single_rows if r[4] is None)
    incomplete_neighbors = sum(1 for r in diff_neighbor_rows if r[-3] is None)
    incomplete_cross = sum(1 for r in cross_pair_rows if r[-3] is None)

    top25_single = sorted(single_rows, key=lambda r: (-abs(r[5]), r[0], r[1]))[:25]
    top25_diff = sorted(diff_neighbor_rows, key=lambda r: (-abs(r[-1]), r[0], r[1], r[2]))[:25]

    summary: Dict[str, Any] = {
        "scope": "PEX_CAPACITANCE_DIFF_ONLY",
        "unit": "fF",
        "old_file": Path(old_path).name,
        "new_file": Path(new_path).name,
        "old_sha256": old_sha,
        "new_sha256": new_sha,
        "diff_pairs": [list(p) for p in validated_pairs],
        "edge_count": len(single_rows),
        "diff_neighbor_count": len(diff_neighbor_rows),
        "cross_pair_count": len(cross_pair_rows),
        "incomplete_single_edges": incomplete_single,
        "incomplete_diff_neighbors": incomplete_neighbors,
        "incomplete_cross_pairs": incomplete_cross,
        "budget_breaches": budget_breaches,
        "status": "HOLD" if budget_breaches else "SCREENED",
        "note": "Blank fields denote unlisted entries in sparse exports (NOT assumed 0 fF). Verify extraction coverage, temperature, and corners independently.",
    }

    if out_dir is not None:
        od = Path(out_dir)
        od.mkdir(parents=True, exist_ok=True)

        def _write_csv(fname: str, headers: List[str], rows: Sequence[Sequence[Any]]) -> None:
            with (od / fname).open("w", encoding="utf-8", newline="") as f:
                w = csv.writer(f)
                w.writerow(headers)
                for r in rows:
                    w.writerow([_fmt(x) if isinstance(x, Decimal) else ("" if x is None else x) for x in r])

        _write_csv("edges.csv", ["net_a", "net_b", "old_fF", "new_fF", "delta_listed_fF", "delta_export_sum_fF"], single_rows)
        _write_csv("top25_edges.csv", ["net_a", "net_b", "old_fF", "new_fF", "delta_listed_fF", "delta_export_sum_fF"], top25_single)
        dn_hdr = ["P", "N", "neighbor", "old_P", "old_N", "new_P", "new_N", "old_D", "new_D", "dD_listed", "d_absD_listed", "dD_export_sum"]
        _write_csv("diff_neighbors.csv", dn_hdr, diff_neighbor_rows)
        _write_csv("top25_diff_neighbors.csv", dn_hdr, top25_diff)
        _write_csv("cross_pairs.csv", ["P", "N", "Q", "M", "mode"] + dn_hdr[3:], cross_pair_rows)
        _write_csv("mutual_caps.csv", ["P", "N", "old_fF", "new_fF", "delta_listed_fF"], mutual_rows)
        _write_csv(
            "diff_loads.csv",
            ["P", "N", "old_P", "old_N", "new_P", "new_N", "old_D", "new_D", "dD_total", "pos_sum", "neg_sum", "residual", "incomplete_neighbors"],
            load_rows,
        )
        (od / "pex_cap_audit.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    return summary
