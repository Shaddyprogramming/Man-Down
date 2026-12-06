"""
Man-down guard receiver -> Ansys HFSS (AEDT) via PyAEDT
======================================================
Imports receiver.step, assigns materials/colours from receiver_materials.json
and prepares an RF set-up at 2.44 GHz
(air region + radiation boundary + lumped port on the module antenna + sweep).

Requirements: AEDT 2024 R2 or newer + PyAEDT  ->  pip install pyaedt
Run:          python receiver_hfss.py      (keep the 3 files in the same folder)

Notes
- All 80 bodies are non-overlapping (checked at build time), so HFSS validation passes.
- The ESP32-WROOM-32E antenna is ILLUSTRATIVE (simple IFA): Espressif does not publish
  the real trace. Use the model for detuning/body-effect trends (case, LCD bezel, cable),
  not for absolute gain.
"""
import json
import os

try:
    from ansys.aedt.core import Hfss
except ImportError:          # older PyAEDT
    from pyaedt import Hfss

# ------------------------------------------------------------------ user settings
AEDT_VERSION = "2025.2"      # your installed AEDT, e.g. "2024.2", "2025.1"
RF_SETUP = True              # region, radiation, port, setup, sweep
FREQ_GHZ = 2.44

HERE = os.path.dirname(os.path.abspath(__file__))
STEP = os.path.join(HERE, "receiver.step")
MAP = json.load(open(os.path.join(HERE, "receiver_materials.json")))

# material name in the JSON -> AEDT library name, or a custom definition
LIBRARY = {"FR4_epoxy": "FR4_epoxy", "copper": "copper", "aluminum": "aluminum",
           "steel": "steel_stainless"}
CUSTOM = {
    "PC_case":       {"permittivity": 2.9,  "dielectric_loss_tangent": 0.01},
    "PC_clear":      {"permittivity": 2.9,  "dielectric_loss_tangent": 0.008},
    "silicone":      {"permittivity": 3.0,  "dielectric_loss_tangent": 0.02},
    "TPU":           {"permittivity": 3.1,  "dielectric_loss_tangent": 0.03},
    "mold_compound": {"permittivity": 4.0,  "dielectric_loss_tangent": 0.01},
    "ceramic":       {"permittivity": 9.8,  "dielectric_loss_tangent": 0.001},
    "PA66":          {"permittivity": 3.5,  "dielectric_loss_tangent": 0.02},
    "LCD_glass":     {"permittivity": 6.0,  "dielectric_loss_tangent": 0.005},
}
METALS = {"copper", "aluminum", "steel"}

# geometry of the illustrative antenna feed (from build_receiver.py)
Z_FEED = 6.6 + 0.8 + 0.035 / 2        # module top + half trace thickness
FEED_Y, GAP_X0, GAP_X1, TW = 5.0, 40.1, 40.5, 0.4   # gap between shield (x=40.1) and feed (x=40.5)

# ------------------------------------------------------------------ open AEDT
hfss = Hfss(project=os.path.join(HERE, "ManDown_Receiver.aedt"), design="Receiver_3D",
            solution_type="Modal", version=AEDT_VERSION, new_desktop=True)
hfss.modeler.model_units = "mm"

for name, props in CUSTOM.items():
    if not hfss.materials.exists_material(name):
        m = hfss.materials.add_material(name)
        for k, v in props.items():
            setattr(m, k, v)

# ------------------------------------------------------------------ import STEP
hfss.modeler.import_3d_cad(STEP, healing=False)
hfss.modeler.refresh_all_ids()


def clean(s):
    return "".join(ch for ch in s.lower() if ch.isalnum())


keys = sorted(MAP, key=len, reverse=True)      # longest match first (C1_ vs C11_)
unmatched = []
for obj_name in list(hfss.modeler.object_names):
    key = next((k for k in keys if clean(obj_name) == clean(k)), None) or \
          next((k for k in keys if clean(k) in clean(obj_name)), None)
    if key is None:
        unmatched.append(obj_name)
        continue
    info, obj = MAP[key], hfss.modeler[obj_name]
    mat = info["material"]
    obj.material_name = LIBRARY.get(mat, mat)
    obj.color = tuple(info["color"])
    obj.transparency = float(info["transparency"])
    if mat in METALS:
        obj.solve_inside = False

if unmatched:
    print("WARNING - objects without a material match:", unmatched)

# ------------------------------------------------------------------ RF set-up
if RF_SETUP:
    # lumped port across the 0.4 mm gap between the feed leg and the shield
    hfss.modeler.create_rectangle("XY", [GAP_X0, FEED_Y - TW / 2, Z_FEED],
                                  [GAP_X1 - GAP_X0, TW], name="Port_ANT")
    hfss.lumped_port("Port_ANT", create_port_sheet=False, impedance=50, name="ANT",
                     integration_line=[[GAP_X1, FEED_Y, Z_FEED], [GAP_X0, FEED_Y, Z_FEED]])

    lam4 = round(300.0 / FREQ_GHZ / 4, 1)          # ~31 mm clearance
    region = hfss.modeler.create_region(pad_value=[lam4] * 6, pad_type="Absolute Offset",
                                        name="AirBox")
    hfss.assign_radiation_boundary_to_objects(region, name="Rad")

    setup = hfss.create_setup("Setup_2G4")
    setup.props["Frequency"] = f"{FREQ_GHZ}GHz"
    setup.props["MaximumPasses"] = 15
    setup.props["MaximumDeltaS"] = 0.02
    setup.update()
    hfss.create_linear_count_sweep("Setup_2G4", "GHz", 2.30, 2.60, 301,
                                   name="Sweep_ISM", sweep_type="Interpolating")
    hfss.insert_infinite_sphere(name="FarField", theta_step=5, phi_stop=360, phi_step=5)

hfss.modeler.fit_all()
hfss.save_project()
print("Done ->", hfss.project_file)
print("Validate (Simulation > Validation Check), then Analyze All when ready.")
hfss.release_desktop(close_projects=False, close_desktop=False)
