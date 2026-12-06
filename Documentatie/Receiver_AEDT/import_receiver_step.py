# AEDT native script: Automation (or Tools) -> Run Script... -> select this file
# Uses design "Receiver_3D" (creates it if missing) and imports receiver.step.
# STEP_PATH: leave "" to auto-search your Downloads/Desktop/Documents folders.
import os
import ScriptEnv
ScriptEnv.Initialize("Ansoft.ElectronicsDesktop")
oDesktop.RestoreWindow()

STEP_PATH = r""          # e.g. r"C:\Users\Albert\Downloads\ManDown_Receiver_AEDT\receiver.step"

if not STEP_PATH or not os.path.isfile(STEP_PATH):
    home = os.path.expanduser("~")
    STEP_PATH = ""
    for base in ("Downloads", "Desktop", "Documents"):
        for root, dirs, files in os.walk(os.path.join(home, base)):
            if "receiver.step" in files:
                STEP_PATH = os.path.join(root, "receiver.step")
                break
        if STEP_PATH:
            break
if not STEP_PATH:
    raise Exception("receiver.step not found - set STEP_PATH at the top of the script")
oDesktop.AddMessage("", "", 0, "Importing " + STEP_PATH)

oProject = oDesktop.GetActiveProject()
if oProject is None:
    oProject = oDesktop.NewProject()
oDesign = None
if "Receiver_3D" in list(oProject.GetTopDesignList()):
    oDesign = oProject.SetActiveDesign("Receiver_3D")
else:
    for sol in ("HFSS Modal Network", "DrivenModal"):      # AEDT 2021.2+ name, then legacy
        try:
            oProject.InsertDesign("HFSS", "Receiver_3D", sol, "")
            break
        except Exception:
            pass
    oDesign = oProject.SetActiveDesign("Receiver_3D")

oEditor = oDesign.SetActiveEditor("3D Modeler")
oEditor.SetModelUnits(["NAME:Units Parameter", "Units:=", "mm", "Rescale:=", False])
oEditor.Import(["NAME:NativeBodyParameters",
                "HealOption:=", 0,
                "Options:=", "-1",
                "FileType:=", "UnRecognized",
                "MaxStitchTol:=", -1,
                "ImportFreeSurfaces:=", False,
                "GroupByAssembly:=", False,
                "CreateGroup:=", True,
                "PointCoincidenceTol:=", 1e-06,
                "CreateLightweightPart:=", False,
                "ImportMaterialNames:=", False,
                "SeparateDisjointLumps:=", False,
                "SourceFile:=", STEP_PATH.replace("\\", "/"),
                "STLFileUnit:=", "Auto"])
oEditor.FitAll()
