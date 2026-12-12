#!/usr/bin/env python3
"""Exports a JSBSim aircraft (sim/jsbsim/aircraft/NAME) to the coefficient
set used by the browser simulator (ground/web/static/sim/aircraft.js).

Both simulators then fly the same aerodynamics. Re-run after changing the
aircraft (e.g. when the XFLR5-based model replaces the stand-in):

    python3 sim/wasm/export_aircraft.py            # v1plane, the real aircraft
    python3 sim/wasm/export_aircraft.py trainer3d  # the old 1 m stand-in
"""
import json
import os
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
FT = 0.3048


def num(el, path, default=None):
    x = el.find(path)
    return float(x.text) if x is not None else default


def table(fn):
    rows = fn.find(".//tableData").text.split()
    vals = list(map(float, rows))
    return [vals[i:i + 2] for i in range(0, len(vals), 2)]


def const_of(fn):
    """Product of every <value> directly inside the function's product."""
    vals = [float(v.text) for v in fn.iter("value")]
    return vals[-1] if vals else 0.0


def loc(el):
    return [float(el.find(k).text) for k in ("x", "y", "z")]


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "v1plane"
    base = os.path.join(ROOT, "sim", "jsbsim")
    tree = ET.parse(os.path.join(base, "aircraft", name, name + ".xml")).getroot()
    m = tree.find("metrics")
    mb = tree.find("mass_balance")
    out = {
        "name": name,
        "description": (tree.find("fileheader/description").text or "").strip()
        if tree.find("fileheader/description") is not None else name,
        "S": num(m, "wingarea"), "b": num(m, "wingspan"), "c": num(m, "chord"),
        # empty weight plus any point masses (v1plane's ballast)
        "mass": num(mb, "emptywt") + sum(num(pm, "weight", 0.0) for pm in mb.findall("pointmass")),
        "aerorp": loc(m.find("location[@name='AERORP']")),
        "I": [num(mb, "ixx"), num(mb, "iyy"), num(mb, "izz")],
        "cg": loc(mb.find("location[@name='CG']")),
        "contacts": [],
        "aero": {},
    }
    # Steering: the FCS gain from rudder to steering. The browser FDM writes
    # steer = clamp(-2.29 * rudder) * steer_deg, so a gain of +2.29 (a tail
    # wheel) is exported as a negative steer angle.
    sg = [g for g in tree.iter("pure_gain") if g.get("name", "").endswith("steer-from-rudder")]
    steer_sign = -1.0 if sg and float(sg[0].find("gain").text) > 0 else 1.0
    for c in tree.find("ground_reactions"):
        out["contacts"].append({
            "retractable": int(num(c, "retractable", 0) or 0),
            "name": c.get("name"), "type": c.get("type"), "pos": loc(c.find("location")),
            "k": num(c, "spring_coeff"), "c": num(c, "damping_coeff"),
            "mu": num(c, "dynamic_friction", 0.5), "roll": num(c, "rolling_friction", 0.04),
            "steer": (num(c, "max_steer", 0.0) or 0.0) * steer_sign,
        })
    fns = {f.get("name").split("/")[-1]: f for f in tree.iter("function") if f.get("name")}
    a = out["aero"]
    a["CL_alpha_table"] = table(fns["Lift_alpha"])
    a["CD_alpha_table"] = table(fns["Drag_basic"])
    for key, fn in [("CL_de", "Lift_elevator"), ("CL_q", "Lift_pitch_rate"),
                    ("CD_k", "Drag_induced"), ("CD_beta", "Drag_beta"),
                    ("CD_surf", "Drag_surfaces"), ("CY_beta", "Side_beta"),
                    ("CY_dr", "Side_rudder"), ("Cl_beta", "Roll_beta"),
                    ("Cl_p", "Roll_damp"), ("Cl_r", "Roll_yaw_rate"),
                    ("Cl_da", "Roll_aileron"), ("Cl_dr", "Roll_rudder"),
                    ("Cm_q", "Pitch_damp"), ("Cm_adot", "Pitch_alphadot"),
                    ("Cm_de", "Pitch_elevator"), ("Cn_beta", "Yaw_beta"),
                    ("Cn_r", "Yaw_damp"), ("Cn_p", "Yaw_roll_rate"),
                    ("Cn_dr", "Yaw_rudder"), ("Cn_da", "Yaw_aileron")]:
        a[key] = const_of(fns[fn])
    a["CL_dsym"] = const_of(fns["Lift_aileron_sym"]) if "Lift_aileron_sym" in fns else 0.0
    a["CD_gear"] = const_of(fns["Drag_gear"]) if "Drag_gear" in fns else 0.0
    pv = [float(v.text) for v in fns["Pitch_basic"].iter("value")]
    a["Cm_0"], a["Cm_alpha"] = pv[0], pv[1]
    # Actuators (rad limits, lag 1/s, rate rad/s)
    acts = {}
    for act in tree.iter("actuator"):
        n = act.get("name").split("/")[-1]
        acts[n] = {"lag": num(act, "lag", 0), "rate": num(act, "rate_limit", 99),
                   "max": num(act, "clipto/max", 1)}
    out["actuators"] = acts
    # Propulsion
    eng = tree.find("propulsion/engine")
    motor = ET.parse(os.path.join(base, "engine", eng.get("file") + ".xml")).getroot()
    prop_el = eng.find("thruster")
    prop = ET.parse(os.path.join(base, "engine", prop_el.get("file") + ".xml")).getroot()
    out["motor"] = {"kv": num(motor, "velocityconstant"), "R": num(motor, "coilresistance"),
                    "i0": num(motor, "noloadcurrent")}
    ct = [t for t in prop.iter("table") if t.get("name") == "C_THRUST"][0]
    cp = [t for t in prop.iter("table") if t.get("name") == "C_POWER"][0]
    out["prop"] = {"D": num(prop, "diameter") * 0.0254, "I": num(prop, "ixx"),
                   "Ct": table(ct), "Cp": table(cp)}
    # What sim/sil.py knows about the airframe (rest height, rangefinder
    # position, the parameters a pilot would enter), so both simulators set
    # the flight computer up the same way.
    sys.path.insert(0, os.path.join(ROOT, "sim"))
    try:
        from sil import AIRCRAFT  # noqa: E402
        if name in AIRCRAFT:
            out["sim"] = AIRCRAFT[name]
    except ImportError:
        pass
    dest = os.path.join(ROOT, "ground", "web", "static", "sim", "aircraft.js")
    with open(dest, "w") as f:
        f.write(f"// Generated by sim/wasm/export_aircraft.py from sim/jsbsim/aircraft/{name} "
                "- do not edit.\n// Estimated aerodynamics until the real aircraft's "
                "XFLR5 analysis replaces them.\n")
        f.write("window.AIRCRAFT = " + json.dumps(out, indent=1) + ";\n")
    print(f"wrote {dest}")


if __name__ == "__main__":
    main()
