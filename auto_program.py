# -*- coding: utf-8 -*-
r"""
auto_program.py — NX CAM 一键自动编程框架

流水线:
  ① 创建刀具（从刀具表）
  ② 创建几何体（MCS + 工件 + 毛胚）
  ③ 特征识别（FBM：孔/腔/面/槽...）
  ④ 特征→工序映射（规则驱动自动生成）
  ⑤ 生成刀轨 + 后处理

用法（NX 内 Journal 或批处理模式）:
    from auto_program import AutoProgram
    ap = AutoProgram()
    result = ap.run_one_click(
        part_file=r"D:\work\part.prt",
        blank={"type": "Block", "dimensions": {"Length": 100, "Width": 80, "Height": 30}},
        tools=[
            {"name": "T01", "type": "mill", "diameter": 10.0, "corner_radius": 2.0, "num_flutes": 4},
            {"name": "T02", "type": "drill", "diameter": 8.0, "point_angle": 118.0},
        ],
        output_nc=r"D:\work\part.nc",
    )
"""

import os
import sys
import json

# 延迟加载 NXOpen
_nx_loaded = False

def _ensure_nx():
    global _nx_loaded
    if _nx_loaded:
        return
    base = os.getenv("UGII_BASE_DIR", r"D:\software\UG2412")
    managed = os.path.join(base, "NXBIN", "managed")
    if os.path.isdir(managed):
        os.add_dll_directory(managed)
    import clr
    clr.AddReference(os.path.join(managed, "NXOpen.dll"))
    globals()["NXOpen"] = __import__("NXOpen")
    globals()["System"] = __import__("System")
    _nx_loaded = True


# =====================================================================
# 默认规则表：特征类型 → 工序链
# =====================================================================
DEFAULT_RULES = {
    # 特征类型: [(工序子类型, 刀具类型偏好, 参数)]
    "FACE": [
        {"op": "face_mill",  "tool": "mill",  "cut_depth": 1.0, "feed_rate": 300.0, "spindle_speed": 3000.0},
    ],
    "POCKET": [
        {"op": "cavity_mill", "tool": "mill", "cut_depth": 2.0, "feed_rate": 350.0, "spindle_speed": 2500.0},
        {"op": "zlevel_mill", "tool": "mill", "cut_depth": 0.5, "feed_rate": 500.0, "spindle_speed": 3500.0},
    ],
    "HOLE": [
        {"op": "spot_drill",  "tool": "drill", "spot_depth": 2.0, "feed_rate": 80.0,  "spindle_speed": 800.0},
        {"op": "drill",       "tool": "drill", "feed_rate": 120.0, "spindle_speed": 1200.0},
    ],
    "CHAMFER": [
        {"op": "chamfer_mill", "tool": "mill", "chamfer_offset": 0.5, "feed_rate": 200.0, "spindle_speed": 3000.0},
    ],
    "SLOT": [
        {"op": "planar_mill", "tool": "mill", "cut_depth": 1.0, "feed_rate": 250.0, "spindle_speed": 3000.0},
    ],
    "BORE": [
        {"op": "hole_making", "tool": "drill", "feed_rate": 100.0, "spindle_speed": 800.0},
    ],
    "STEP": [
        {"op": "planar_mill", "tool": "mill", "cut_depth": 1.0, "feed_rate": 300.0, "spindle_speed": 2500.0},
    ],
}


class AutoProgram:
    """一键自动编程框架.

    Pipeline: Setup → Tools → Geometry → FeatureRecognition → Operations → ToolPaths → Post
    """

    def __init__(self):
        _ensure_nx()
        NXOpen = globals()["NXOpen"]
        System = globals()["System"]
        self.session = NXOpen.Session.GetSession()
        self.part = None
        self.cam_setup = None
        self.tools = {}          # name → NCGroup
        self.mcs = None
        self.workpiece = None
        self.features = []       # CAMFeature[]
        self.operations = []     # Operation[]
        self.log = []

    def _log(self, msg):
        self.log.append(msg)
        print(f"[AutoProgram] {msg}")

    # ------------------------------------------------------------------
    # ① SETUP
    # ------------------------------------------------------------------
    def setup(self, part_file, template_set="cam_general.opt"):
        """Open part & create CAM setup."""
        NXOpen = globals()["NXOpen"]
        if os.path.exists(part_file):
            self.part = self.session.Parts.OpenDisplay(part_file, None)
        else:
            self.part = self.session.Parts.NewDisplay(part_file, NXOpen.Part.Units.Millimeter)
        self.session.Parts.SetDisplay(self.part, True, True, None)
        self.part = self.session.Parts.Work

        self.session.CreateCamSession()
        base = os.getenv("UGII_BASE_DIR", r"D:\software\UG2412")
        cfg = os.path.join(base, "MACH", "resource", "template_set", template_set)
        self.session.CAMSession.SpecifyConfiguration(cfg)
        self.cam_setup = self.part.CAMSetup
        self._log(f"Setup ready: {part_file} ({template_set})")

    # ------------------------------------------------------------------
    # ② CREATE TOOLS
    # ------------------------------------------------------------------
    def create_tools(self, tool_defs):
        """Create tools from a list of dicts.

        tool_defs: [{"name": "T01", "type": "mill", "diameter": 10.0, ...}, ...]
        """
        NXOpen = globals()["NXOpen"]
        nc = self.cam_setup.CAMGroupCollection
        root = self.cam_setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineTool)

        for td in tool_defs:
            name = td.get("name", "T_AUTO")
            ttype = td.get("type", "mill").lower()

            def _mk(subtype, builder_fn, props):
                kwargs = {"newToolName": name}
                grp = nc.CreateTool(root, "mill_planar", subtype,
                                    getattr(NXOpen.CAM.NCGroupCollection.UseDefaultName, 'False'), **kwargs)
                b = builder_fn(grp)
                for attr, val in props.items():
                    if hasattr(b, attr):
                        obj = getattr(b, attr)
                        if hasattr(obj, "Value"):
                            obj.Value = val
                        else:
                            setattr(b, attr, val)
                b.Commit()
                b.Destroy()
                return grp

            if ttype == "mill":
                props = {
                    "TlDiameterBuilder": td.get("diameter", 10.0),
                    "TlFluteLnBuilder": td.get("flute_length", 30.0),
                    "TlHeightBuilder": td.get("overall_length", 50.0),
                    "TlCor1RadBuilder": td.get("corner_radius", 0.0),
                    "TlNumFlutesBuilder": td.get("num_flutes", 4),
                }
                grp = _mk("MILL", nc.CreateMillToolBuilder, props)
            elif ttype == "ball":
                d = td.get("diameter", 6.0)
                props = {
                    "TlDiameterBuilder": d,
                    "TlFluteLnBuilder": td.get("flute_length", 20.0),
                    "TlHeightBuilder": td.get("overall_length", 40.0),
                    "TlCor1RadBuilder": d / 2.0,
                    "TlNumFlutesBuilder": td.get("num_flutes", 2),
                }
                grp = _mk("MILL", nc.CreateMillToolBuilder, props)
            elif ttype == "drill":
                props = {
                    "TlDiameterBuilder": td.get("diameter", 8.0),
                    "TlFluteLnBuilder": td.get("flute_length", 40.0),
                    "TlHeightBuilder": td.get("overall_length", 60.0),
                    "TlPointAngBuilder": td.get("point_angle", 118.0),
                }
                grp = _mk("DRILL", nc.CreateDrillStdToolBuilder, props)
            elif ttype == "tap":
                props = {
                    "TlDiameterBuilder": td.get("diameter", 6.0),
                    "TlPitchBuilder": td.get("pitch", 1.0),
                    "TlHeightBuilder": td.get("overall_length", 50.0),
                }
                grp = _mk("TAP", nc.CreateDrillTapToolBuilder, props)
            elif ttype == "spot":
                props = {
                    "TlDiameterBuilder": td.get("diameter", 10.0),
                    "TlIncludedAngBuilder": td.get("tip_angle", 90.0),
                    "TlHeightBuilder": td.get("overall_length", 30.0),
                }
                grp = _mk("SPOT_DRILLING_TOOL", nc.CreateDrillSpotdrillToolBuilder, props)
            elif ttype == "turn":
                grp = nc.CreateTool(root, "turning", "TURN",
                                    getattr(NXOpen.CAM.NCGroupCollection.UseDefaultName, 'False'),
                                    newToolName=name)
                b = nc.CreateTurnToolBuilder(grp)
                b.Commit()
                b.Destroy()
            else:
                continue

            self.tools[name] = grp
            self._log(f"Tool created: {name} ({ttype})")
        return self.tools

    # ------------------------------------------------------------------
    # ③ CREATE GEOMETRY (MCS + WORKPIECE + BLANK)
    # ------------------------------------------------------------------
    def create_geometry(self, mcs_name="MCS", clearance_z=25.0,
                        workpiece_name="WORKPIECE", part_bodies=None,
                        blank=None):
        """Create MCS + Workpiece geometry with blank.

        blank: {"type": "Block", "dimensions": {"Length":100, "Width":80, "Height":30}}
               or {"type": "Cylinder", "dimensions": {"Diameter":50, "Height":100}}
        """
        NXOpen = globals()["NXOpen"]
        nc = self.cam_setup.CAMGroupCollection
        root = self.cam_setup.GetRoot(NXOpen.CAM.CAMSetup.View.Geometry)

        # MCS
        kwargs = {"newGeometryName": mcs_name}
        self.mcs = nc.CreateGeometry(root, "mill_contour", "MILL_ORIENT_GEOM",
                                     getattr(NXOpen.CAM.NCGroupCollection.UseDefaultName, 'False'), **kwargs)
        b = nc.CreateMillOrientGeomBuilder(self.mcs)
        try:
            b.TransferClearanceBuilder.ClearanceType = \
                NXOpen.CAM.NcmClearanceBuilder.ClearanceTypes.Plane
            b.TransferClearanceBuilder.PlaneOffsetBuilder.Value = clearance_z
        except Exception:
            pass
        b.Commit()
        b.Destroy()
        self._log(f"MCS created: {mcs_name}")

        # Workpiece
        kwargs = {"newGeometryName": workpiece_name}
        self.workpiece = nc.CreateGeometry(self.mcs, "mill_contour", "MILL_GEOM",
                                           getattr(NXOpen.CAM.NCGroupCollection.UseDefaultName, 'False'), **kwargs)
        b = nc.CreateMillGeomBuilder(self.workpiece)

        if part_bodies:
            pg = b.PartGeometry
            gs = pg.CreateGeometrySet()
            pg.AppendGeometrySet(gs, list(part_bodies))

        if blank:
            bg = b.BlankGeometry
            dims = blank.get("dimensions", {})
            btype = blank.get("type", "Block").lower()
            if btype == "block":
                bg.BlankCreationType = NXOpen.CAM.GeometryGroup.BlankCreationTypes.Block
                bg.BlockLength = dims.get("Length", 0.0)
                bg.BlockWidth = dims.get("Width", 0.0)
                bg.BlockHeight = dims.get("Height", 0.0)
            elif btype == "cylinder":
                bg.BlankCreationType = NXOpen.CAM.GeometryGroup.BlankCreationTypes.Cylinder
                bg.CylinderDiameter = dims.get("Diameter", 0.0)
                bg.CylinderHeight = dims.get("Height", 0.0)

        b.Commit()
        b.Destroy()
        self._log(f"Workpiece created: {workpiece_name} (blank={blank})")

    # ------------------------------------------------------------------
    # ④ FEATURE RECOGNITION
    # ------------------------------------------------------------------
    def recognize_features(self, feature_types=None, bodies=None):
        """FBM feature recognition.

        feature_types: ["HOLE","POCKET","FACE",...] or None for all
        Returns: list of CAMFeature
        """
        NXOpen = globals()["NXOpen"]
        System = globals()["System"]
        frb = self.cam_setup.CreateFeatureRecognitionBuilder(None)
        frb.RecognitionType = NXOpen.CAM.FeatureRecognitionBuilder.RecognitionEnum.Identify
        frb.GeometrySearchType = NXOpen.CAM.FeatureRecognitionBuilder.GeometrySearch.Workpiece
        if feature_types:
            frb.SetFeatureTypes(list(feature_types))
        if bodies:
            frb.SetSearchGeometry(list(bodies))

        result = frb.FindFeatures()
        self.features = list(result) if result else []
        type_counts = {}
        for f in self.features:
            ft = f.Type
            type_counts[ft] = type_counts.get(ft, 0) + 1
        self._log(f"Features recognized: {len(self.features)} ({type_counts})")
        return self.features

    # ------------------------------------------------------------------
    # ⑤ FEATURE → OPERATIONS MAPPING
    # ------------------------------------------------------------------
    def generate_operations(self, rules=None, use_fbm_engine=True):
        """Map features to operations.

        rules: custom dict {feature_type: [op_defs]}; None = DEFAULT_RULES
        use_fbm_engine: if True, try NX's built-in FeatureProcessBuilder first
        """
        NXOpen = globals()["NXOpen"]
        System = globals()["System"]
        rules = rules or DEFAULT_RULES
        self.operations = []

        if use_fbm_engine:
            try:
                fpb = self.cam_setup.CreateFeatureProcessBuilder()
                fpb.Type = NXOpen.CAM.FeatureProcessBuilder.FeatureProcessType.RuleBased
                status = System.Activator.CreateInstance(
                    type("FeatureProcessBuilderStatus", (), {})().__class__
                ) if False else None
                # Use reflection to create the out parameter
                import System.Runtime.InteropServices as interop
                ops = fpb.CreateFeatureProcesses(self.features, status)
                if ops:
                    self.operations = list(ops)
                    self._log(f"FBM engine generated {len(self.operations)} operations")
                    return self.operations
            except Exception as e:
                self._log(f"FBM engine fallback to rules: {e}")

        # Custom rule-based mapping
        ops_coll = self.cam_setup.CAMOperationCollection
        prog_root = self.cam_setup.GetRoot(NXOpen.CAM.CAMSetup.View.ProgramOrder)
        meth_root = self.cam_setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineMethod)
        tool_root = self.cam_setup.GetRoot(NXOpen.CAM.CAMSetup.View.MachineTool)
        geom_root = self.mcs or self.cam_setup.GetRoot(NXOpen.CAM.CAMSetup.View.Geometry)

        # Select best tool per type
        def pick_tool(preference):
            for name, grp in self.tools.items():
                if preference in name.lower():
                    return grp
            # Fallback: first matching type
            for name, grp in self.tools.items():
                if preference == "mill" and "mill" in name.lower():
                    return grp
                if preference == "drill" and "drill" in name.lower():
                    return grp
            # Last resort: any tool
            for grp in self.tools.values():
                return grp
            return tool_root

        idx = 0
        for feat in self.features:
            ftype = feat.Type
            op_defs = rules.get(ftype, [])
            for od in op_defs:
                idx += 1
                op_name = f"{ftype}_{idx:03d}_{od['op']}"
                tool_grp = pick_tool(od.get("tool", "mill"))

                subtype_map = {
                    "face_mill":     ("mill_planar", "FACE_MILLING"),
                    "planar_mill":   ("mill_planar", "PLANAR_MILL"),
                    "cavity_mill":   ("mill_contour", "CAVITY_MILLING"),
                    "zlevel_mill":   ("mill_contour", "ZLEVEL_MILLING"),
                    "drill":         ("hole_making", "DRILLING"),
                    "hole_making":   ("hole_making", "HOLE_MAKING"),
                    "spot_drill":    ("hole_making", "HOLE_MAKING"),
                    "chamfer_mill":  ("mill_planar", "CHAMFER_MILLING"),
                    "surface_contour": ("mill_contour", "SURFACE_CONTOUR"),
                }
                tname, sname = subtype_map.get(od["op"], ("mill_planar", "PLANAR_MILL"))

                use_default = getattr(NXOpen.CAM.NCGroupCollection.UseDefaultName, 'False')
                op = ops_coll.Create(prog_root, meth_root, tool_grp, geom_root,
                                     tname, sname, use_default,
                                     newOperationName=op_name)

                # Set parameters
                try:
                    if "feed_rate" in od:
                        op.SetFeedRate("Cutting", od["feed_rate"],
                                       NXOpen.CAM.CAMObject.FeedRateUnit.PerMinute)
                    if "spindle_speed" in od:
                        op.SetRealValue("SpindleSpeed", od["spindle_speed"])
                except Exception:
                    pass

                self.operations.append(op)
                self._log(f"  Op created: {op_name} → {od['op']} (tool={od.get('tool')})")

        self._log(f"Total operations generated: {len(self.operations)}")
        return self.operations

    # ------------------------------------------------------------------
    # ⑥ GENERATE TOOL PATHS + POST
    # ------------------------------------------------------------------
    def generate_toolpaths(self):
        """Generate tool paths for all operations."""
        if self.operations:
            self.cam_setup.GenerateToolPath(self.operations)
            self._log(f"Tool paths generated for {len(self.operations)} operations")

    def post_process(self, output_nc, machine_type="mill_3_axis"):
        """Post-process all operations to NC output."""
        if self.operations:
            self.cam_setup.Postprocess(
                self.operations, machine_type, output_nc,
                NXOpen.CAM.CAMSetup.OutputUnits.Metric)
            self._log(f"NC output: {output_nc}")

    def save(self):
        """Save the part."""
        if self.part:
            self.part.Save(NXOpen.BasePart.SaveComponents.TrueValue,
                           NXOpen.BasePart.CloseAfterSave.FalseValue)
            self._log("Part saved")

    # ------------------------------------------------------------------
    # ONE-CLICK
    # ------------------------------------------------------------------
    def run_one_click(self, part_file, blank=None, tools=None,
                      feature_types=None, rules=None,
                      output_nc=None, post_machine="mill_3_axis",
                      use_fbm_engine=True, save_part=True):
        """Full pipeline: Setup → Tools → Geometry → Recognize → Generate → Post.

        Args:
            part_file     : path to .prt file
            blank         : {"type": "Block", "dimensions": {...}} or None
            tools         : list of tool definitions or None (skip custom tools)
            feature_types : list like ["HOLE","POCKET"] or None (all)
            rules         : custom feature→operation rules dict or None (default)
            output_nc     : NC output path or None (skip post)
            post_machine  : post name (default "mill_3_axis")
            use_fbm_engine: try NX FBM engine first (default True)
            save_part     : save after generation (default True)

        Returns:
            dict with keys: features, operations, log, success
        """
        try:
            self.setup(part_file)
            if tools:
                self.create_tools(tools)
            self.create_geometry(blank=blank)
            self.recognize_features(feature_types=feature_types)
            self.generate_operations(rules=rules, use_fbm_engine=use_fbm_engine)
            self.generate_toolpaths()
            if output_nc:
                self.post_process(output_nc, post_machine)
            if save_part:
                self.save()
            return {
                "success": True,
                "features": len(self.features),
                "operations": len(self.operations),
                "log": self.log,
            }
        except Exception as e:
            self._log(f"ERROR: {e}")
            import traceback
            traceback.print_exc()
            return {"success": False, "error": str(e), "log": self.log}
