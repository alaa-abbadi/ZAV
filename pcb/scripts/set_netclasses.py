"""pcbnew rewrites zav.kicad_pro on save, so run this last to put the net classes back."""
import json, os
pro = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "zav.kicad_pro")
d = json.load(open(pro))
ns = d.setdefault("net_settings", {})
dflt = next((c for c in ns.get("classes", []) if c["name"] == "Default"), {"name": "Default"})
dflt.update({"track_width": 0.3, "clearance": 0.25, "via_diameter": 0.8, "via_drill": 0.4})
def mk(n, w, vd, vh):
    c = dict(dflt); c.update({"name": n, "track_width": w, "clearance": 0.3, "via_diameter": vd, "via_drill": vh}); return c
ns["classes"] = [dflt, mk("BigPower", 2.5, 1.2, 0.6), mk("Power", 1.0, 1.0, 0.5)]
ns["netclass_patterns"] = [{"netclass": c, "pattern": p} for c, p in [
    ("BigPower", "VBAT_RAW"), ("BigPower", "VBAT_F"), ("BigPower", "+7V4"), ("Power", "VBAT"),
    ("Power", "GND"), ("Power", "+5V"), ("Power", "M?_1?"), ("Power", "M?_2?")]]
json.dump(d, open(pro, "w"), indent=2)
print("net classes set")
