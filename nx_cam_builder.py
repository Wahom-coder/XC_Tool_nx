# -*- coding: utf-8 -*-
r"""
NX CAM Builder — Python wrapper for Siemens NX 2412 (NXOpen.CAM)

Reverse-engineered from:
  D:\software\UG2412\NXBIN\managed\NXOpen.dll

Provides reusable Python functions for:
  1. Creating CAM tools (mill, drill, turn, etc.)
  2. Creating CAM geometry groups (MCS, Workpiece, Cut Area)
  3. Creating CAM operations (Planar Mill, Face Mill, Cavity Mill, Drill, etc.)
  4. Generating tool paths
  5. Post-processing to NC output

Usage:
  These functions must be called from within the NX process (journal/macro)
  or via NXOpen remoting.  Example (inside NX Python journal):
      from nx_cam_builder import NXCAMBuilder
      cam = NXCAMBuilder()
      part = cam.open_or_new_part(r"C:\work\my_part.prt")
      cam.create_cam_setup()
      tool = cam.create_mill_tool(name="T10", diameter=10.0, flute_length=30.0)
      geom = cam.create_mill_geometry(name="WORKPIECE")
      op   = cam.create_planar_milling(name="PM", tool=tool, geometry=geom)
      cam.generate_tool_paths([op])
"""

import os
import clr
import System

__all__ = [
    "NXCAMBuilder",
]


def _load_nxopen():
    """Load the NXOpen .NET assembly.  Call once at import time."""
    base_dir = os.getenv("UGII_BASE_DIR", r"D:\software\UG2412")
    managed_dir = os.path.join(base_dir, "NXBIN", "managed")
    if not os.path.isdir(managed_dir):
        managed_dir = os.path.join(base_dir, "nxbin", "managed")
    if os.path.isdir(managed_dir):
        os.add_dll_directory(managed_dir)
    nxopen_dll = os.path.join(managed_dir, "NXOpen.dll")
    clr.AddReference(nxopen_dll)


_load_nxopen()
import NXOpen


class NXCAMBuilder:
    """High-level wrapper around NXOpen.CAM for tool/geometry/operation creation."""

    # -- Setup view enums -------------------------------------------------
    VIEW_PROGRAM_ORDER = NXOpen.CAM.CAMSetup.View.ProgramOrder
    VIEW_MACHINE_METHOD = NXOpen.CAM.CAMSetup.View.MachineMethod
    VIEW_GEOMETRY = NXOpen.CAM.CAMSetup.View.Geometry
    VIEW_MACHINE_TOOL = NXOpen.CAM.CAMSetup.View.MachineTool

    # -- UseDefaultName ---------------------------------------------------
    USE_DEFAULT = getattr(NXOpen.CAM.NCGroupCollection.UseDefaultName, 'True')
    USE_CUSTOM = getattr(NXOpen.CAM.NCGroupCollection.UseDefaultName, 'False')

    def __init__(self):
        self.session = NXOpen.Session.GetSession()
        self.part = None
        self.cam_setup = None

    # ------------------------------------------------------------------
    # Session / part management
    # ------------------------------------------------------------------
    def create_cam_session(self):
        """Create the CAM session (must be called before CAM work)."""
        self.session.CreateCamSession()

    def open_or_new_part(self, filepath=None, units=NXOpen.Part.Units.Millimeter):
        """Open an existing part or create a new one; returns the Part."""
        if filepath and os.path.exists(filepath):
            load_status = None
            self.part = self.session.Parts.OpenDisplay(filepath, load_status)
        else:
            name = filepath or "NX_CAM_Auto"
            self.part = self.session.Parts.NewDisplay(name, units)
        self.session.Parts.SetDisplay(self.part, True, True, None)
        self.part = self.session.Parts.Work
        self.cam_setup = self.part.CAMSetup
        return self.part

    def save_part(self):
        if self.part:
            self.part.Save(NXOpen.BasePart.SaveComponents.TrueValue,
                           NXOpen.BasePart.CloseAfterSave.FalseValue)

    # ------------------------------------------------------------------
    # CAM setup bootstrap
    # ------------------------------------------------------------------
    def create_cam_setup(self, config_file="cam_general.opt"):
        """Initialise the CAM setup (equivalent to "Insert > Setup" in NX).

        config_file: template set name, e.g. "cam_general.opt",
                     "mill_planar.opt", "mill_contour.opt".
        """
        base = os.getenv("UGII_BASE_DIR", r"D:\software\UG2412")
        cfg = os.path.join(base, "MACH", "resource", "template_set", config_file)
        cam_session = self.session.CAMSession
        cam_session.SpecifyConfiguration(cfg)
        self.cam_setup = self.part.CAMSetup
        return self.cam_setup

    def get_cam_setup(self):
        return self.cam_setup

    # ------------------------------------------------------------------
    # Tool creation
    # ------------------------------------------------------------------
    def _get_nc_group_collection(self):
        return self.cam_setup.CAMGroupCollection

    def _get_root_group(self, view):
        return self.cam_setup.GetRoot(view)

    def create_tool(self, name=None, tool_type="mill_planar", tool_subtype="MILL",
                    parent_group=None):
        """Generic tool creation via NCGroupCollection.CreateTool."""
        nc = self._get_nc_group_collection()
        if parent_group is None:
            parent_group = self._get_root_group(self.VIEW_MACHINE_TOOL)
        kwargs = {}
        if name:
            kwargs["newToolName"] = name
            group = nc.CreateTool(parent_group, tool_type, tool_subtype,
                                  self.USE_CUSTOM, **kwargs)
        else:
            group = nc.CreateTool(parent_group, tool_type, tool_subtype,
                                  self.USE_DEFAULT)
        return group

    # --- Milling tools --------------------------------------------------
    def create_mill_tool(self, name=None, parent_group=None,
                         diameter=10.0, flute_length=30.0, overall_length=50.0,
                         corner_radius=0.0, num_flutes=4, shank_diameter=None,
                         taper_angle=0.0, z_offset=0.0,
                         description=""):
        """Create an end mill / ball mill / bull nose cutter.

        diameter      : cutter diameter (mm)
        flute_length  : flute length (mm)
        overall_length: overall tool height (mm)
        corner_radius : corner radius (mm); 0=flat end, =diameter/2 -> ball
        num_flutes    : number of flutes
        shank_diameter: shank diameter (mm), default = diameter
        taper_angle   : taper angle (deg)
        z_offset      : Z offset (mm)
        description   : tool description text
        """
        nc = self._get_nc_group_collection()
        if parent_group is None:
            parent_group = self._get_root_group(self.VIEW_MACHINE_TOOL)
        kwargs = {"newToolName": name} if name else {}
        use_default = self.USE_DEFAULT if not name else self.USE_CUSTOM
        group = nc.CreateTool(parent_group, "mill_planar", "MILL",
                              use_default, **kwargs)
        builder = nc.CreateMillToolBuilder(group)
        builder.TlDiameterBuilder.Value = diameter
        builder.TlFluteLnBuilder.Value = flute_length
        builder.TlHeightBuilder.Value = overall_length
        builder.TlCor1RadBuilder.Value = corner_radius
        builder.TlNumFlutesBuilder.Value = num_flutes
        builder.TlShankDiaBuilder.Value = shank_diameter or diameter
        builder.TlTaperAngBuilder.Value = taper_angle
        builder.TlZOffsetBuilder.Value = z_offset
        if description:
            builder.TlDescription = description
        builder.Commit()
        builder.Destroy()
        return group

    def create_ball_mill_tool(self, name=None, parent_group=None,
                              diameter=6.0, flute_length=20.0,
                              overall_length=40.0, num_flutes=2):
        """Ball-nose end mill (corner_radius = diameter/2)."""
        return self.create_mill_tool(name=name, parent_group=parent_group,
                                     diameter=diameter, flute_length=flute_length,
                                     overall_length=overall_length,
                                     corner_radius=diameter / 2.0,
                                     num_flutes=num_flutes)

    def create_bull_nose_tool(self, name=None, parent_group=None,
                              diameter=10.0, corner_radius=2.0,
                              flute_length=30.0, overall_length=50.0,
                              num_flutes=4):
        """Bull-nose (radius) end mill."""
        return self.create_mill_tool(name=name, parent_group=parent_group,
                                     diameter=diameter, flute_length=flute_length,
                                     overall_length=overall_length,
                                     corner_radius=corner_radius,
                                     num_flutes=num_flutes)

    # --- Drill tools ------------------------------------------------------
    def create_drill_tool(self, name=None, parent_group=None,
                          diameter=8.0, flute_length=40.0,
                          overall_length=60.0, point_angle=118.0,
                          num_flutes=2, description=""):
        """Create a standard twist drill.

        point_angle: drill point angle in degrees (default 118)
        """
        nc = self._get_nc_group_collection()
        if parent_group is None:
            parent_group = self._get_root_group(self.VIEW_MACHINE_TOOL)
        kwargs = {"newToolName": name} if name else {}
        use_default = self.USE_DEFAULT if not name else self.USE_CUSTOM
        group = nc.CreateTool(parent_group, "drill", "DRILL",
                              use_default, **kwargs)
        builder = nc.CreateDrillStdToolBuilder(group)
        builder.TlDiameterBuilder.Value = diameter
        builder.TlFluteLnBuilder.Value = flute_length
        builder.TlHeightBuilder.Value = overall_length
        builder.TlPointAngBuilder.Value = point_angle
        builder.TlNumFlutesBuilder.Value = num_flutes
        if description:
            builder.TlDescription = description
        builder.Commit()
        builder.Destroy()
        return group

    def create_spot_drill_tool(self, name=None, parent_group=None,
                               diameter=10.0, tip_angle=90.0,
                               overall_length=30.0):
        """Spot drill (NC spotting / center drilling)."""
        nc = self._get_nc_group_collection()
        if parent_group is None:
            parent_group = self._get_root_group(self.VIEW_MACHINE_TOOL)
        kwargs = {"newToolName": name} if name else {}
        use_default = self.USE_DEFAULT if not name else self.USE_CUSTOM
        group = nc.CreateTool(parent_group, "drill", "SPOT_DRILLING_TOOL",
                              use_default, **kwargs)
        builder = nc.CreateDrillSpotdrillToolBuilder(group)
        builder.TlDiameterBuilder.Value = diameter
        builder.TlIncludedAngBuilder.Value = tip_angle
        builder.TlHeightBuilder.Value = overall_length
        builder.Commit()
        builder.Destroy()
        return group

    def create_tap_tool(self, name=None, parent_group=None,
                        diameter=6.0, pitch=1.0, overall_length=50.0):
        """Tap (thread cutting tool)."""
        nc = self._get_nc_group_collection()
        if parent_group is None:
            parent_group = self._get_root_group(self.VIEW_MACHINE_TOOL)
        kwargs = {"newToolName": name} if name else {}
        use_default = self.USE_DEFAULT if not name else self.USE_CUSTOM
        group = nc.CreateTool(parent_group, "drill", "TAP",
                              use_default, **kwargs)
        builder = nc.CreateDrillTapToolBuilder(group)
        builder.TlDiameterBuilder.Value = diameter
        builder.TlPitchBuilder.Value = pitch
        builder.TlHeightBuilder.Value = overall_length
        builder.Commit()
        builder.Destroy()
        return group

    # --- Turning tools -----------------------------------------------------
    def create_turn_tool(self, name=None, parent_group=None,
                         insert_type="CNMG", insert_size="120408",
                         tool_direction="LEFT", description=""):
        """Create a turning tool (insert-based)."""
        nc = self._get_nc_group_collection()
        if parent_group is None:
            parent_group = self._get_root_group(self.VIEW_MACHINE_TOOL)
        kwargs = {"newToolName": name} if name else {}
        use_default = self.USE_DEFAULT if not name else self.USE_CUSTOM
        group = nc.CreateTool(parent_group, "turning", "TURN",
                              use_default, **kwargs)
        builder = nc.CreateTurnToolBuilder(group)
        if description:
            builder.TlDescription = description
        builder.Commit()
        builder.Destroy()
        return group

    def create_tool_from_library(self, lib_ref, parent_group=None):
        """Retrieve an existing tool from the tool library by libref."""
        success = True
        tool = self.cam_setup.RetrieveTool(lib_ref, success)
        return tool

    # ------------------------------------------------------------------
    # Geometry creation
    # ------------------------------------------------------------------
    def create_geometry_group(self, name=None, geom_type="mill_contour",
                              geom_subtype="MILL_GEOM", parent_group=None):
        """Generic geometry group creation via NCGroupCollection.CreateGeometry."""
        nc = self._get_nc_group_collection()
        if parent_group is None:
            parent_group = self._get_root_group(self.VIEW_GEOMETRY)
        kwargs = {"newGeometryName": name} if name else {}
        use_default = self.USE_DEFAULT if not name else self.USE_CUSTOM
        group = nc.CreateGeometry(parent_group, geom_type, geom_subtype,
                                  use_default, **kwargs)
        return group

    def create_mill_orient_geometry(self, name="MCS", parent_group=None,
                                    csys=None, clearance_plane_z=None):
        """Create Mill Orient geometry (MCS / machine coordinate system).

        csys                : NXOpen.CartesianCoordinateSystem for the MCS origin
        clearance_plane_z   : Z height of the safety/clearance plane (mm)
        """
        nc = self._get_nc_group_collection()
        if parent_group is None:
            parent_group = self._get_root_group(self.VIEW_GEOMETRY)
        kwargs = {"newGeometryName": name} if name else {}
        use_default = self.USE_DEFAULT if not name else self.USE_CUSTOM
        group = nc.CreateGeometry(parent_group, "mill_contour", "MILL_ORIENT_GEOM",
                                  use_default, **kwargs)
        builder = nc.CreateMillOrientGeomBuilder(group)
        if csys:
            # MCS origin/orientation via NCGroupBuilder description or Csys
            pass  # set via builder if the class supports it directly
        if clearance_plane_z is not None:
            clr_builder = builder.TransferClearanceBuilder
            # Set clearance type to PLANE and distance
            try:
                clr_builder.ClearanceType = NXOpen.CAM.NcmClearanceBuilder.ClearanceTypes.Plane
                clr_builder.PlaneOffsetBuilder.Value = clearance_plane_z
            except Exception:
                pass
        builder.Commit()
        builder.Destroy()
        return group

    def create_mill_workpiece_geometry(self, name="WORKPIECE", parent_group=None,
                                       part_bodies=None, blank_type=None,
                                       blank_dimensions=None):
        """Create Mill Workpiece geometry (part + blank).

        part_bodies      : list of NXOpen.Body or NXOpen.NXObject for the part
        blank_type       : "Block", "Cylinder", or None (inherit from part)
        blank_dimensions : dict with keys Length/Width/Height for Block
                           or Diameter/Height for Cylinder
        """
        nc = self._get_nc_group_collection()
        if parent_group is None:
            parent_group = self._get_root_group(self.VIEW_GEOMETRY)
        kwargs = {"newGeometryName": name} if name else {}
        use_default = self.USE_DEFAULT if not name else self.USE_CUSTOM
        group = nc.CreateGeometry(parent_group, "mill_contour", "MILL_GEOM",
                                  use_default, **kwargs)
        builder = nc.CreateMillGeomBuilder(group)

        # Assign part geometry
        if part_bodies:
            part_geom = builder.PartGeometry
            for body in part_bodies:
                geom_set = part_geom.CreateGeometrySet()
                if isinstance(body, (list, tuple)):
                    part_geom.AppendGeometrySet(geom_set, list(body))
                else:
                    part_geom.AppendGeometrySet(geom_set, [body])

        # Assign blank
        blank_group = builder.BlankGeometry
        if blank_type == "Block" and blank_dimensions:
            blank_group.BlankCreationType = NXOpen.CAM.GeometryGroup.BlankCreationTypes.Block
            blank_group.BlockLength = blank_dimensions.get("Length", 0.0)
            blank_group.BlockWidth = blank_dimensions.get("Width", 0.0)
            blank_group.BlockHeight = blank_dimensions.get("Height", 0.0)
        elif blank_type == "Cylinder" and blank_dimensions:
            blank_group.BlankCreationType = NXOpen.CAM.GeometryGroup.BlankCreationTypes.Cylinder
            blank_group.CylinderDiameter = blank_dimensions.get("Diameter", 0.0)
            blank_group.CylinderHeight = blank_dimensions.get("Height", 0.0)

        builder.Commit()
        builder.Destroy()
        return group

    def create_mill_cut_area_geometry(self, name="CUT_AREA", parent_group=None,
                                      faces=None, offset=0.0):
        """Create Mill Area geometry (cut area / trim boundary).

        faces: list of NXOpen.Face for the cut area
        offset: stock offset from the faces (mm)
        """
        nc = self._get_nc_group_collection()
        if parent_group is None:
            parent_group = self._get_root_group(self.VIEW_GEOMETRY)
        kwargs = {"newGeometryName": name} if name else {}
        use_default = self.USE_DEFAULT if not name else self.USE_CUSTOM
        group = nc.CreateGeometry(parent_group, "mill_contour", "MILL_AREA_GEOM",
                                  use_default, **kwargs)
        builder = nc.CreateMillAreaGeomBuilder(group)
        if faces:
            for face in faces:
                geom_set = builder.GeometryCiBuilder.CreateGeometrySet()
                # AppendFaceBoundary equivalent: use AppendGeometrySet
                pass
        builder.Commit()
        builder.Destroy()
        return group

    def create_drill_geometry(self, name="DRILL_GEOM", parent_group=None,
                              holes=None):
        """Create Drill geometry (hole-making geometry group)."""
        nc = self._get_nc_group_collection()
        if parent_group is None:
            parent_group = self._get_root_group(self.VIEW_GEOMETRY)
        kwargs = {"newGeometryName": name} if name else {}
        use_default = self.USE_DEFAULT if not name else self.USE_CUSTOM
        group = nc.CreateGeometry(parent_group, "hole_making", "DRILL_GEOM",
                                  use_default, **kwargs)
        builder = nc.CreateDrillGeomBuilder(group)
        builder.Commit()
        builder.Destroy()
        return group

    # ------------------------------------------------------------------
    # Operation creation
    # ------------------------------------------------------------------
    def _get_operation_collection(self):
        return self.cam_setup.CAMOperationCollection

    def _get_roots_for_operation(self):
        """Return (program_root, method_root, tool_root, geometry_root)."""
        return (
            self._get_root_group(self.VIEW_PROGRAM_ORDER),
            self._get_root_group(self.VIEW_MACHINE_METHOD),
            self._get_root_group(self.VIEW_MACHINE_TOOL),
            self._get_root_group(self.VIEW_GEOMETRY),
        )

    def create_operation(self, name=None, op_type="mill_planar",
                         op_subtype="PLANAR_MILL",
                         program_group=None, method_group=None,
                         tool_group=None, geometry_group=None):
        """Generic operation creation via OperationCollection.Create."""
        ops = self._get_operation_collection()
        prog, method, tool, geom = self._get_roots_for_operation()
        prog = program_group or prog
        method = method_group or method
        tool = tool_group or tool
        geom = geometry_group or geom
        kwargs = {"newOperationName": name} if name else {}
        use_default = self.USE_DEFAULT if not name else self.USE_CUSTOM
        op = ops.Create(prog, method, tool, geom, op_type, op_subtype,
                        use_default, **kwargs)
        return op

    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====
    # PLANAR MILLING OPERATIONS (平面铣削)
    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====

    def _create_op_common(self, op_type, op_subtype, name=None,
                          program_group=None, method_group=None,
                          tool_group=None, geometry_group=None):
        """Shared helper: create operation + return (operation, collection)."""
        op = self.create_operation(name, op_type, op_subtype,
                                   program_group, method_group,
                                   tool_group, geometry_group)
        return op, self._get_operation_collection()

    def _set_feeds_speeds(self, op, builder=None,
                          feed_rate=None, spindle_speed=None):
        """Set feeds & speeds on an operation (via CAMObject or FeedsBuilder)."""
        if feed_rate:
            try:
                op.SetFeedRate("Cutting", feed_rate,
                               NXOpen.CAM.CAMObject.FeedRateUnit.PerMinute)
            except Exception:
                pass
        if spindle_speed:
            try:
                op.SetRealValue("SpindleSpeed", spindle_speed)
            except Exception:
                pass
        if builder is not None:
            try:
                fb = builder.FeedsBuilder
                if feed_rate:
                    fb.FeedCutBuilder.Value = feed_rate
                if spindle_speed:
                    fb.SpindleRpmBuilder.Value = spindle_speed
            except Exception:
                pass

    def _commit_builder(self, builder):
        builder.Commit()
        builder.Destroy()

    # --- Planar milling ---------------------------------------------------
    def create_planar_milling(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None, part_boundary_faces=None,
                              floor_plane=None, cut_depth=1.0,
                              feed_rate=200.0, spindle_speed=2000.0):
        """Create a Planar Milling operation.

        part_boundary_faces: list of NXOpen.Face used to build part boundary
        floor_plane         : NXOpen.Plane or Z height (float) for the floor
        cut_depth           : depth of cut per pass (mm)
        feed_rate           : cutting feed rate (mm/min)
        spindle_speed       : spindle speed (RPM)
        """
        op, ops = self._create_op_common("mill_planar", "PLANAR_MILL",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreatePlanarMillingBuilder(op)

        # Set boundaries
        if part_boundary_faces:
            boundary = builder.PartBoundary
            for face in part_boundary_faces:
                boundary.AppendFaceBoundary(
                    face,
                    ignoreHole=True, ignoreIsland=True, ignoreChamfer=True,
                    toolSide=NXOpen.CAM.BoundaryPlanarMill.ToolSideTypes.Inside,
                    convexEdges=0, concaveEdges=0)
            boundary.InitialToolPosition = NXOpen.CAM.BoundaryPlanarMill.ToolPositionTypes.On

        # Cut level
        if cut_depth:
            builder.CutLevel.CommonDepth.Value = cut_depth

        # Feeds & speeds
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    # --- Face milling -----------------------------------------------------
    def create_face_milling(self, name=None, program_group=None,
                            method_group=None, tool_group=None,
                            geometry_group=None, boundary_faces=None,
                            cut_depth=1.0, feed_rate=200.0, spindle_speed=2000.0):
        """Create a Face Milling operation."""
        op, ops = self._create_op_common("mill_planar", "FACE_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateFaceMillingBuilder(op)

        if boundary_faces:
            for face in boundary_faces:
                # Face milling uses its own boundary object
                pass

        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_facing(self, name=None, program_group=None, method_group=None,
                      tool_group=None, geometry_group=None,
                      feed_rate=200.0, spindle_speed=2000.0):
        """Create a Facing operation (面加工)."""
        op, ops = self._create_op_common("mill_planar", "FACING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateFacingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_facing_spiral(self, name=None, program_group=None, method_group=None,
                             tool_group=None, geometry_group=None,
                             feed_rate=200.0, spindle_speed=2000.0):
        """Create a Facing Spiral operation (螺旋面铣)."""
        op, ops = self._create_op_common("mill_planar", "FACING_SPIRAL",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateFacingSpiralBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_facing_zigzag(self, name=None, program_group=None, method_group=None,
                             tool_group=None, geometry_group=None,
                             feed_rate=200.0, spindle_speed=2000.0):
        """Create a Facing ZigZag operation (之字形面铣)."""
        op, ops = self._create_op_common("mill_planar", "FACING_ZIGZAG",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateFacingZigZagBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_planar_roughing(self, name=None, program_group=None, method_group=None,
                               tool_group=None, geometry_group=None,
                               cut_depth=2.0, feed_rate=300.0, spindle_speed=2500.0):
        """Create a Planar Roughing operation (平面粗铣)."""
        op, ops = self._create_op_common("mill_planar", "PLANAR_ROUGHING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreatePlanarRoughingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    # --- Cavity milling ---------------------------------------------------
    def create_cavity_milling(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None, cut_depth=1.0,
                              feed_rate=200.0, spindle_speed=2000.0):
        """Create a Cavity Milling (roughing) operation."""
        op, ops = self._create_op_common("mill_contour", "CAVITY_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateCavityMillingBuilder(op)

        if cut_depth:
            builder.CutLevel.CommonDepth.Value = cut_depth
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    # --- Z-Level milling -------------------------------------------------
    def create_zlevel_milling(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None, cut_depth=1.0,
                              feed_rate=200.0, spindle_speed=2000.0):
        """Create a Z-Level Milling operation."""
        op, ops = self._create_op_common("mill_contour", "ZLEVEL_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateZlevelMillingBuilder(op)

        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_variable_zlevel_milling(self, name=None, program_group=None,
                                       method_group=None, tool_group=None,
                                       geometry_group=None, cut_depth=1.0,
                                       feed_rate=300.0, spindle_speed=3000.0):
        """Create a Variable Z-Level Milling operation (可变等高铣)."""
        op, ops = self._create_op_common("mill_contour", "VARIABLE_ZLEVEL_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateVazlMillingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_zlevel_undercut(self, name=None, program_group=None,
                               method_group=None, tool_group=None,
                               geometry_group=None, feed_rate=300.0,
                               spindle_speed=3000.0):
        """Create a Z-Level Undercut operation (等高倒扣铣)."""
        op, ops = self._create_op_common("mill_contour", "ZLEVEL_UNDERCUT",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateZlevelUndercutBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_plunge_milling(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None, cut_depth=1.0,
                              feed_rate=200.0, spindle_speed=2000.0):
        """Create a Plunge Milling operation (插铣)."""
        op, ops = self._create_op_common("mill_planar", "PLUNGE_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreatePlungeMillingBuilder(op)
        if cut_depth:
            builder.CutLevel.CommonDepth.Value = cut_depth
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_feature_milling(self, name=None, program_group=None,
                               method_group=None, tool_group=None,
                               geometry_group=None, feed_rate=300.0,
                               spindle_speed=3000.0):
        """Create a Feature Milling operation (特征铣削)."""
        op, ops = self._create_op_common("mill_planar", "FEATURE_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateFeatureMillingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_wall_milling(self, name=None, program_group=None,
                            method_group=None, tool_group=None,
                            geometry_group=None, feed_rate=300.0,
                            spindle_speed=3000.0):
        """Create a Wall Milling operation (侧壁铣)."""
        op, ops = self._create_op_common("mill_planar", "WALL_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateWallMillingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_wall_profiling(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None, feed_rate=300.0,
                              spindle_speed=3000.0):
        """Create a Wall Profiling operation (侧壁轮廓)."""
        op, ops = self._create_op_common("mill_planar", "WALL_PROFILING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateWallProfilingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_engraving(self, name=None, program_group=None,
                         method_group=None, tool_group=None,
                         geometry_group=None, feed_rate=100.0,
                         spindle_speed=3000.0):
        """Create an Engraving operation (文字雕刻)."""
        op, ops = self._create_op_common("mill_planar", "ENGRAVING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateEngravingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====
    # SURFACE / MULTI-AXIS OPERATIONS (曲面/多轴铣削)
    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====

    def create_surface_contour(self, name=None, program_group=None,
                               method_group=None, tool_group=None,
                               geometry_group=None, feed_rate=300.0,
                               spindle_speed=3000.0):
        """Create a Surface Contour Milling operation (曲面轮廓铣/固定轮廓铣)."""
        op, ops = self._create_op_common("mill_contour", "SURFACE_CONTOUR",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateSurfaceContourBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_multi_axis_roughing(self, name=None, program_group=None,
                                   method_group=None, tool_group=None,
                                   geometry_group=None, feed_rate=300.0,
                                   spindle_speed=3000.0):
        """Create a Multi-Axis Roughing operation (多轴粗铣)."""
        op, ops = self._create_op_common("mill_multi_axis", "MULTI_AXIS_ROUGHING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateMultiAxisRoughingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_multi_axis_deburring(self, name=None, program_group=None,
                                    method_group=None, tool_group=None,
                                    geometry_group=None, feed_rate=200.0,
                                    spindle_speed=2000.0):
        """Create a Multi-Axis Deburring operation (多轴去毛刺)."""
        op, ops = self._create_op_common("mill_multi_axis", "MULTI_AXIS_DEBURRING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateMultiAxisDeburringBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_multi_axis_wall_finishing(self, name=None, program_group=None,
                                         method_group=None, tool_group=None,
                                         geometry_group=None, feed_rate=300.0,
                                         spindle_speed=3000.0):
        """Create a Multi-Axis Wall Finishing operation (多轴侧壁精加工)."""
        op, ops = self._create_op_common("mill_multi_axis", "MULTI_AXIS_WALL_FINISHING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateMultiAxisWallFinishingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_multi_axis_turn_milling(self, name=None, program_group=None,
                                       method_group=None, tool_group=None,
                                       geometry_group=None, feed_rate=300.0,
                                       spindle_speed=3000.0):
        """Create a Multi-Axis Turn Milling operation (多轴车铣复合)."""
        op, ops = self._create_op_common("mill_multi_axis", "MULTI_AXIS_TURN_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateMultiAxisTurnMillingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_swarf_milling(self, name=None, program_group=None,
                             method_group=None, tool_group=None,
                             geometry_group=None, feed_rate=200.0,
                             spindle_speed=2000.0):
        """Create a Swarf Milling operation (侧刃铣)."""
        op, ops = self._create_op_common("mill_multi_axis", "SWARF",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateSwarfBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_dpm_itp(self, name=None, program_group=None,
                       method_group=None, tool_group=None,
                       geometry_group=None, feed_rate=300.0,
                       spindle_speed=3000.0):
        """Create a DPM ITP operation (DPM 迭代刀具路径)."""
        op, ops = self._create_op_common("mill_multi_axis", "DPM_ITP",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateDpmitpBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_chamfer_milling(self, name=None, program_group=None,
                               method_group=None, tool_group=None,
                               geometry_group=None, chamfer_offset=0.5,
                               feed_rate=200.0, spindle_speed=3000.0):
        """Create a Chamfer Milling operation (倒角铣)."""
        op, ops = self._create_op_common("mill_planar", "CHAMFER_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateChamferMillingBuilder(op)
        builder.ChamferOffset = chamfer_offset
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_groove_milling(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None, feed_rate=200.0,
                              spindle_speed=2000.0):
        """Create a Groove Milling operation (槽铣)."""
        op, ops = self._create_op_common("mill_planar", "GROOVE_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateGrooveMillingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_radial_groove_milling(self, name=None, program_group=None,
                                     method_group=None, tool_group=None,
                                     geometry_group=None, feed_rate=200.0,
                                     spindle_speed=2000.0):
        """Create a Radial Groove Milling operation (径向槽铣)."""
        op, ops = self._create_op_common("mill_planar", "RADIAL_GROOVE_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateRadialGrooveMillingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_thread_milling(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None, spring_passes=2,
                              feed_rate=100.0, spindle_speed=2000.0):
        """Create a Thread Milling operation (螺纹铣)."""
        op, ops = self._create_op_common("mill_planar", "THREAD_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateThreadMillingBuilder(op)
        builder.SpringPasses = spring_passes
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_cylinder_milling(self, name=None, program_group=None,
                                method_group=None, tool_group=None,
                                geometry_group=None, feed_rate=200.0,
                                spindle_speed=2000.0):
        """Create a Cylinder Milling operation (圆柱铣)."""
        op, ops = self._create_op_common("mill_planar", "CYLINDER_MILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateCylinderMillingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====
    # HOLE MAKING / DRILLING OPERATIONS (孔加工)
    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====

    def create_drilling(self, name=None, program_group=None,
                        method_group=None, tool_group=None,
                        geometry_group=None, feed_rate=100.0,
                        spindle_speed=1000.0):
        """Create a Hole Drilling operation (钻孔)."""
        op, ops = self._create_op_common("hole_making", "DRILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateHoleDrillingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_hole_making(self, name=None, program_group=None,
                           method_group=None, tool_group=None,
                           geometry_group=None, hole_depth=None,
                           thru_clear=None, blind_stock=None,
                           feed_rate=100.0, spindle_speed=1000.0):
        """Create a Hole Making operation (孔制作 - 通用孔加工).

        Supports spot drilling, drilling, tapping, boring, reaming, etc.
        hole_depth : depth of hole (mm), None=auto
        thru_clear : through-hole clearance (mm)
        blind_stock: blind hole stock (mm)
        """
        op, ops = self._create_op_common("hole_making", "HOLE_MAKING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateHoleMakingBuilder(op)
        if hole_depth is not None:
            builder.HoleDepth.Value = hole_depth
            builder.HoleDepthType = NXOpen.CAM.OperationBuilder.HoleDepthTypes.Specified
        if thru_clear is not None:
            builder.ThruClearBuilder.Value = thru_clear
        if blind_stock is not None:
            builder.BlindHoleStockBuilder.Value = blind_stock
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_spot_drilling(self, name=None, program_group=None,
                             method_group=None, tool_group=None,
                             geometry_group=None, spot_depth=2.0,
                             feed_rate=80.0, spindle_speed=800.0):
        """Create a Spot Drilling operation (打点/中心钻).

        Uses the spot drill tool with a shallow depth.
        spot_depth : spot depth (mm), typically 0.5*D
        """
        return self.create_hole_making(name=name, program_group=program_group,
                                       method_group=method_group,
                                       tool_group=tool_group,
                                       geometry_group=geometry_group,
                                       hole_depth=spot_depth,
                                       feed_rate=feed_rate,
                                       spindle_speed=spindle_speed)

    def create_point_to_point(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None, feed_rate=100.0,
                              spindle_speed=1000.0):
        """Create a Point-to-Point operation (点到点钻孔)."""
        op, ops = self._create_op_common("hole_making", "POINT_TO_POINT",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreatePointToPointBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====
    # TURNING OPERATIONS (车削)
    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====

    def create_rough_turning(self, name=None, program_group=None,
                             method_group=None, tool_group=None,
                             geometry_group=None, level_depth=2.0,
                             feed_rate=200.0, spindle_speed=1500.0):
        """Create a Rough Turning operation (粗车)."""
        op, ops = self._create_op_common("turning", "ROUGH_TURNING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateRoughTurningBuilder(op)
        builder.LevelDepth = level_depth
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_finish_turning(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None, feed_rate=150.0,
                              spindle_speed=2000.0):
        """Create a Finish Turning operation (精车)."""
        op, ops = self._create_op_common("turning", "FINISH_TURNING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateFinishTurningBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_thread_turning(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None, depth_option=0,
                              feed_rate=100.0, spindle_speed=800.0):
        """Create a Thread Turning operation (螺纹车)."""
        op, ops = self._create_op_common("turning", "THREAD_TURNING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateThreadTurningBuilder(op)
        if depth_option:
            builder.DepthOption = depth_option
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_teachmode_turning(self, name=None, program_group=None,
                                 method_group=None, tool_group=None,
                                 geometry_group=None, feed_rate=200.0,
                                 spindle_speed=1500.0):
        """Create a Teachmode Turning operation (示教车)."""
        op, ops = self._create_op_common("turning", "TEACHMODE_TURNING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateTeachmodeTurningBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_centerline_drill_turning(self, name=None, program_group=None,
                                        method_group=None, tool_group=None,
                                        geometry_group=None, feed_rate=100.0,
                                        spindle_speed=1000.0):
        """Create a Centerline Drill Turning operation (中心线钻车)."""
        op, ops = self._create_op_common("turning", "CENTERLINE_DRILL_TURNING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateCenterlineDrillTurningBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_generic_motion_turning(self, name=None, program_group=None,
                                      method_group=None, tool_group=None,
                                      geometry_group=None, feed_rate=200.0,
                                      spindle_speed=1500.0):
        """Create a Generic Motion Turning operation (通用运动车)."""
        op, ops = self._create_op_common("turning", "GENERIC_MOTION_TURNING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateGenericMotionTurningBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====
    # PROBING OPERATIONS (测头/在机检测)
    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====

    def create_mill_tool_probing(self, name=None, program_group=None,
                                 method_group=None, tool_group=None,
                                 geometry_group=None, feed_rate=50.0,
                                 spindle_speed=0):
        """Create a Mill Tool Probing operation (铣测头)."""
        op, ops = self._create_op_common("mill_planar", "MILL_TOOL_PROBING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateMillToolProbingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_turn_tool_probing(self, name=None, program_group=None,
                                 method_group=None, tool_group=None,
                                 geometry_group=None, feed_rate=50.0,
                                 spindle_speed=0):
        """Create a Turn Tool Probing operation (车测头)."""
        op, ops = self._create_op_common("turning", "TURN_TOOL_PROBING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateTurnToolProbingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_turn_part_probing(self, name=None, program_group=None,
                                 method_group=None, tool_group=None,
                                 geometry_group=None, feed_rate=50.0,
                                 spindle_speed=0):
        """Create a Turn Part Probing operation (车零件测头)."""
        op, ops = self._create_op_common("turning", "TURN_PART_PROBING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateTurnPartProbingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_on_machine_probing(self, name=None, program_group=None,
                                  method_group=None, tool_group=None,
                                  geometry_group=None, feed_rate=50.0,
                                  spindle_speed=0):
        """Create an On-Machine Probing operation (机上检测)."""
        op, ops = self._create_op_common("mill_planar", "ON_MACHINE_PROBING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateOnMachineProbingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====
    # MACHINE CONTROL / UTILITY OPERATIONS (机床控制/辅助工序)
    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====

    def create_mill_machine_control(self, name=None, program_group=None,
                                    method_group=None, tool_group=None,
                                    geometry_group=None):
        """Create a Mill Machine Control operation (铣机控制)."""
        op, ops = self._create_op_common("mill_planar", "MILL_MACHINE_CONTROL",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateMillMachineControlBuilder(op)
        self._commit_builder(builder)
        return op

    def create_lathe_machine_control(self, name=None, program_group=None,
                                     method_group=None, tool_group=None,
                                     geometry_group=None):
        """Create a Lathe Machine Control operation (车机控制)."""
        op, ops = self._create_op_common("turning", "LATHE_MACHINE_CONTROL",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateLatheMachineControlBuilder(op)
        self._commit_builder(builder)
        return op

    def create_manual_control(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None):
        """Create a Manual Control operation (手动控制)."""
        op, ops = self._create_op_common("mill_planar", "MANUAL_CONTROL",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateManualControlBuilder(op)
        self._commit_builder(builder)
        return op

    def create_documentation(self, name=None, program_group=None,
                             method_group=None, tool_group=None,
                             geometry_group=None, text=""):
        """Create a Documentation operation (文档/注释)."""
        op, ops = self._create_op_common("mill_planar", "DOCUMENTATION",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateDocumentationBuilder(op)
        if text:
            op.SetStringValue("DocumentationText", text)
        self._commit_builder(builder)
        return op

    def create_mill_user_defined(self, name=None, program_group=None,
                                 method_group=None, tool_group=None,
                                 geometry_group=None):
        """Create a Mill User Defined operation (铣自定义)."""
        op, ops = self._create_op_common("mill_planar", "MILL_USER_DEFINED",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateMillUserDefinedBuilder(op)
        self._commit_builder(builder)
        return op

    def create_lathe_user_defined(self, name=None, program_group=None,
                                  method_group=None, tool_group=None,
                                  geometry_group=None):
        """Create a Lathe User Defined operation (车自定义)."""
        op, ops = self._create_op_common("turning", "LATHE_USER_DEFINED",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateLatheUserDefinedBuilder(op)
        self._commit_builder(builder)
        return op

    def create_edge_chamfer(self, name=None, program_group=None,
                            method_group=None, tool_group=None,
                            geometry_group=None, feed_rate=200.0,
                            spindle_speed=3000.0):
        """Create an Edge Chamfer operation (边倒角)."""
        op, ops = self._create_op_common("mill_planar", "EDGE_CHAMFER",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateEdgeChamferBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_gmc_operation(self, name=None, program_group=None,
                             method_group=None, tool_group=None,
                             geometry_group=None):
        """Create a GMC operation (GMC操作)."""
        op, ops = self._create_op_common("mill_planar", "GMC",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateGmcopBuilder(op)
        self._commit_builder(builder)
        return op

    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====
    # WIRE EDM OPERATIONS (线切割)
    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====

    def create_wedm_operation(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None):
        """Create a Wire EDM operation (线切割)."""
        op, ops = self._create_op_common("wire_edm", "WEDM_OPERATION",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateWedmOperationBuilder(op)
        self._commit_builder(builder)
        return op

    def create_wedm_user_defined(self, name=None, program_group=None,
                                 method_group=None, tool_group=None,
                                 geometry_group=None):
        """Create a Wire EDM User Defined operation (线切割自定义)."""
        op, ops = self._create_op_common("wire_edm", "WEDM_USER_DEFINED",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateWedmUserDefinedBuilder(op)
        self._commit_builder(builder)
        return op

    def create_wedm_machine_control(self, name=None, program_group=None,
                                    method_group=None, tool_group=None,
                                    geometry_group=None):
        """Create a Wire EDM Machine Control operation (线切割机控制)."""
        op, ops = self._create_op_common("wire_edm", "WEDM_MACHINE_CONTROL",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateWedmMachineControlBuilder(op)
        self._commit_builder(builder)
        return op
        return op

    # ------------------------------------------------------------------
    # Tool path generation & post-processing
    # ------------------------------------------------------------------
    def generate_tool_paths(self, operations):
        """Generate tool paths for a list of CAMObjects (Operations)."""
        self.cam_setup.GenerateToolPath(list(operations))

    def post_process(self, operations, machine_type, output_file,
                     output_units=NXOpen.CAM.CAMSetup.OutputUnits.Metric):
        """Post-process operations to NC output.

        machine_type: post name, e.g. "mill_3_axis", "lathe_2_axis_tool_turret"
        output_file : full path for the NC file
        """
        self.cam_setup.Postprocess(
            list(operations), machine_type, output_file, output_units)

    def post_process_with_settings(self, operations, machine_type, output_file,
                                   output_units=NXOpen.CAM.CAMSetup.OutputUnits.Metric):
        """Post-process with default output settings."""
        self.cam_setup.PostprocessWithSetting(
            list(operations), machine_type, output_file, output_units,
            NXOpen.CAM.CAMSetup.PostprocessSettingsOutputWarning.No,
            NXOpen.CAM.CAMSetup.PostprocessSettingsReviewTool.Off)

    # ------------------------------------------------------------------
    # Utility / navigation
    # ------------------------------------------------------------------
    def find_object_by_name(self, name):
        """Find a CAMObject by its user name in the setup."""
        return self.cam_setup.FindObjectByName(name)

    def get_root_program(self):
        return self._get_root_group(self.VIEW_PROGRAM_ORDER)

    def get_root_method(self):
        return self._get_root_group(self.VIEW_MACHINE_METHOD)

    def get_root_tool(self):
        return self._get_root_group(self.VIEW_MACHINE_TOOL)

    def get_root_geometry(self):
        return self._get_root_group(self.VIEW_GEOMETRY)

    def get_all_operations(self):
        return list(self.cam_setup.CAMOperationCollection)

    def get_all_groups(self):
        return list(self.cam_setup.CAMGroupCollection)

    def set_part_material(self, lib_ref):
        """Set the workpiece material (e.g. 'MAT_AL_6061')."""
        self.cam_setup.SetPartMaterial(lib_ref)

    def retrieve_tool(self, lib_ref):
        """Retrieve tool from library; returns the Tool object."""
        success = True
        return self.cam_setup.RetrieveTool(lib_ref, success)

    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====
    # ADDITIONAL TYPES FROM NX UI SCREENSHOT (补充缺失类型)
    # mill_rotary | mill_multi_blade | generic_motion | centerline
    # multi_axis_deposition | fixed_axis_deposition | probing | inspection | robot
    # ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== ===== =====

    # --- mill_rotary (旋转铣削) ---
    def create_rotary_roughing(self, name=None, program_group=None,
                               method_group=None, tool_group=None,
                               geometry_group=None, feed_rate=300.0,
                               spindle_speed=3000.0):
        """Create a Rotary Roughing operation (旋转粗铣). Type: mill_rotary"""
        op, ops = self._create_op_common("mill_rotary", "ROTARY_ROUGHING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateRotaryRoughingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    # --- mill_multi_blade (多叶片加工) ---
    def create_multi_blade_rough(self, name=None, program_group=None,
                                 method_group=None, tool_group=None,
                                 geometry_group=None, feed_rate=300.0,
                                 spindle_speed=3000.0):
        """Create a Multi-Blade Roughing operation (多叶片粗铣). Type: mill_multi_blade"""
        op, ops = self._create_op_common("mill_multi_blade", "MULTI_BLADE_ROUGH",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder if False else None or ops.CreateBuilder(op))
        return op

    def create_multi_blade_finish(self, name=None, program_group=None,
                                  method_group=None, tool_group=None,
                                  geometry_group=None, feed_rate=300.0,
                                  spindle_speed=3000.0):
        """Create a Multi-Blade Finishing operation (多叶片精铣). Type: mill_multi_blade"""
        op, ops = self._create_op_common("mill_multi_blade", "MULTI_BLADE_FINISH",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(ops.CreateBuilder(op))
        return op

    # --- generic_motion (通用运动) ---
    def create_generic_motion(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None, feed_rate=300.0,
                              spindle_speed=3000.0):
        """Create a Generic Motion operation (通用运动). Type: generic_motion"""
        op, ops = self._create_op_common("generic_motion", "GENERIC_MOTION",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(ops.CreateBuilder(op))
        return op

    # --- centerline (中心线钻) ---
    def create_centerline_drilling(self, name=None, program_group=None,
                                   method_group=None, tool_group=None,
                                   geometry_group=None, feed_rate=100.0,
                                   spindle_speed=1000.0):
        """Create a Centerline Drilling operation (中心线钻孔). Type: centerline"""
        op, ops = self._create_op_common("centerline", "CENTERLINE_DRILLING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateCenterlineDrillTurningBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_centerline_drill_variable_increment(self, name=None, program_group=None,
                                                    method_group=None, tool_group=None,
                                                    geometry_group=None, feed_rate=100.0,
                                                    spindle_speed=1000.0):
        """Create a Centerline Drill Variable Increment (中心线变增量钻). Type: centerline"""
        op, ops = self._create_op_common("centerline", "CENTERLINE_DRILL_VARIABLE_INCREMENT",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(ops.CreateBuilder(op))
        return op

    # --- multi_axis_deposition (多轴增材) ---
    def create_multi_axis_deposition(self, name=None, program_group=None,
                                     method_group=None, tool_group=None,
                                     geometry_group=None, feed_rate=500.0,
                                     spindle_speed=1000.0):
        """Create a Multi-Axis Deposition operation (多轴增材). Type: multi_axis_deposition"""
        op, ops = self._create_op_common("multi_axis_deposition", "MULTI_AXIS_DEPOSITION",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateRotaryBuildupAdditiveBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    # --- fixed_axis_deposition (固定轴增材) ---
    def create_fixed_axis_deposition(self, name=None, program_group=None,
                                     method_group=None, tool_group=None,
                                     geometry_group=None, feed_rate=500.0,
                                     spindle_speed=1000.0):
        """Create a Fixed-Axis Deposition operation (固定轴增材). Type: fixed_axis_deposition"""
        op, ops = self._create_op_common("fixed_axis_deposition", "FIXED_AXIS_DEPOSITION",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreatePlanarAdditiveBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_scanner_operation(self, name=None, program_group=None,
                                 method_group=None, tool_group=None,
                                 geometry_group=None):
        """Create a Scanner operation (扫描). Type: multi_axis_deposition"""
        op, ops = self._create_op_common("multi_axis_deposition", "SCANNER",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreateScannerBuilder(op)
        self._commit_builder(builder)
        return op

    def create_planar_decking(self, name=None, program_group=None,
                              method_group=None, tool_group=None,
                              geometry_group=None, feed_rate=500.0,
                              spindle_speed=1000.0):
        """Create a Planar Decking operation (平面铺粉). Type: fixed_axis_deposition"""
        op, ops = self._create_op_common("fixed_axis_deposition", "PLANAR_DECKING",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreatePlanarDeckingBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_planar_additive_spiral(self, name=None, program_group=None,
                                      method_group=None, tool_group=None,
                                      geometry_group=None, feed_rate=500.0,
                                      spindle_speed=1000.0):
        """Create a Planar Additive Spiral operation (平面增材螺旋). Type: fixed_axis_deposition"""
        op, ops = self._create_op_common("fixed_axis_deposition", "PLANAR_ADDITIVE_SPIRAL",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreatePlanarAdditiveSpiralBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    def create_planar_additive_thinwall(self, name=None, program_group=None,
                                        method_group=None, tool_group=None,
                                        geometry_group=None, feed_rate=500.0,
                                        spindle_speed=1000.0):
        """Create a Planar Additive Thinwall operation (薄壁增材). Type: fixed_axis_deposition"""
        op, ops = self._create_op_common("fixed_axis_deposition", "PLANAR_ADDITIVE_THINWALL",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        builder = ops.CreatePlanarAdditiveThinwallBuilder(op)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(builder)
        return op

    # --- probing (测头) ---
    def create_probe_calibrate_length(self, name=None, program_group=None,
                                      method_group=None, tool_group=None,
                                      geometry_group=None, feed_rate=50.0,
                                      spindle_speed=0):
        """Create a Probe Calibrate Length operation (测头标定长度). Type: probing"""
        op, ops = self._create_op_common("probing", "PROBE_CALIBRATE_LENGTH",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(ops.CreateBuilder(op))
        return op

    def create_probe_inspect_point(self, name=None, program_group=None,
                                   method_group=None, tool_group=None,
                                   geometry_group=None, feed_rate=50.0,
                                   spindle_speed=0):
        """Create a Probe Inspect Point operation (测头检测点). Type: probing"""
        op, ops = self._create_op_common("probing", "PROBE_INSPECT_POINT",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(ops.CreateBuilder(op))
        return op

    def create_probe_inspect_bore(self, name=None, program_group=None,
                                  method_group=None, tool_group=None,
                                  geometry_group=None, feed_rate=50.0,
                                  spindle_speed=0):
        """Create a Probe Inspect Bore operation (测头检测孔). Type: probing"""
        op, ops = self._create_op_common("probing", "PROBE_INSPECT_BORE",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(ops.CreateBuilder(op))
        return op

    # --- inspection (检测) ---
    def create_inspection_operation(self, name=None, program_group=None,
                                    method_group=None, tool_group=None,
                                    geometry_group=None, feed_rate=50.0,
                                    spindle_speed=0):
        """Create an Inspection operation (CMM检测). Type: inspection"""
        op, ops = self._create_op_common("inspection", "INSPECTION",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(ops.CreateBuilder(op))
        return op

    # --- robot (机器人) ---
    def create_robot_operation(self, name=None, program_group=None,
                               method_group=None, tool_group=None,
                               geometry_group=None, feed_rate=200.0,
                               spindle_speed=0):
        """Create a Robot operation (机器人加工). Type: robot"""
        op, ops = self._create_op_common("robot", "ROBOT_OPERATION",
                                         name, program_group, method_group,
                                         tool_group, geometry_group)
        self._set_feeds_speeds(op, feed_rate=feed_rate, spindle_speed=spindle_speed)
        self._commit_builder(ops.CreateBuilder(op))
        return op

    # --- cam_legacy / cam_test_new (通用创建入口) ---
    def create_operation_generic(self, type_name, subtype_name, name=None,
                                  program_group=None, method_group=None,
                                  tool_group=None, geometry_group=None):
        """Universal operation creation — accepts any type/subtype string pair.

        This is the raw API access. Use for cam_test_new, cam_legacy or any
        type not covered by the convenience methods above.
        """
        return self.create_operation(name, type_name, subtype_name,
                                     program_group, method_group,
                                     tool_group, geometry_group)

    # ==================================================================
    # FBM FEATURE RECOGNITION & AUTO PROGRAMMING
    # ==================================================================

    def create_feature_recognition_builder(self, param=None):
        return self.cam_setup.CreateFeatureRecognitionBuilder(param)

    def recognize_features(self, bodies=None, feature_types=None,
                           recognition_type=None, search_type=None):
        frb = self.cam_setup.CreateFeatureRecognitionBuilder(None)
        if recognition_type:
            rec_map = {"identify": 0, "parametric": 1, "legacy": 2,
                       "generic": 3, "manual": 4}
            val = rec_map.get(recognition_type.lower(), 0)
            frb.RecognitionType = System.Enum.ToObject(
                NXOpen.CAM.FeatureRecognitionBuilder.RecognitionEnum, val)
        if search_type:
            search_map = {"workpiece": 0, "all_geometry": 1, "selected": 2}
            val = search_map.get(search_type.lower(), 0)
            frb.GeometrySearchType = System.Enum.ToObject(
                NXOpen.CAM.FeatureRecognitionBuilder.GeometrySearch, val)
        if feature_types:
            frb.SetFeatureTypes(list(feature_types))
        if bodies:
            frb.SetSearchGeometry(list(bodies))
        features = frb.FindFeatures()
        return list(features) if features else []

    def get_all_cam_features(self):
        return list(self.part.CAMFeatures)

    def create_feature_process_builder(self):
        return self.cam_setup.CreateFeatureProcessBuilder()

    def auto_generate_operations_from_features(self, features,
                                               process_type="rule_based",
                                               feature_grouping=None):
        fpb = self.cam_setup.CreateFeatureProcessBuilder()
        type_map = {"rule_based": 0, "template_based": 1, "operation_set_based": 2}
        val = type_map.get(process_type.lower(), 0)
        fpb.Type = System.Enum.ToObject(
            NXOpen.CAM.FeatureProcessBuilder.FeatureProcessType, val)
        if feature_grouping:
            grp_map = {"always_create_new": 0, "per_feature": 1, "use_existing": 2}
            val = grp_map.get(feature_grouping.lower(), 1)
            fpb.FeatureGrouping = System.Enum.ToObject(
                NXOpen.CAM.FeatureProcessBuilder.FeatureGroupingType, val)
        import System as _sys
        status = _sys.Enum.ToObject(NXOpen.CAM.FeatureProcessBuilderStatus, 0)
        operations = fpb.CreateFeatureProcesses(list(features), status)
        return list(operations) if operations else []

    def find_features_for_machining_suggestion(self, faces):
        result = self.cam_setup.FindFeaturesForMachiningSuggestion(list(faces))
        return list(result) if result else []

    def create_operations_on_machining_suggestion(self, features, set_name=None):
        kwargs = {}
        if set_name:
            kwargs["setName"] = set_name
        result = self.cam_setup.CreateOperationsOnMachiningSuggestion(
            list(features), **kwargs)
        return list(result) if result else []

    def get_feature_operations(self, feature):
        return list(feature.GetOperations())

    def get_feature_faces(self, feature):
        return list(feature.GetFaces())

    def delete_feature(self, feature):
        frb = self.cam_setup.CreateFeatureRecognitionBuilder(None)
        frb.DeleteFeature(feature)

    def make_feature_manual(self, feature_name, faces, wall_faces=None):
        frb = self.cam_setup.CreateFeatureRecognitionBuilder(None)
        return frb.MakeFeature(feature_name, list(faces),
                               list(wall_faces or []), False)

    def get_registered_feature_types(self):
        frb = self.cam_setup.CreateFeatureRecognitionBuilder(None)
        import System as _sys
        types = _sys.Array.CreateInstance(_sys.String, 0)
        frb.GetRegisteredFeatureTypes(types)
        return list(types) if types else []

    def get_modeling_feature_types(self):
        frb = self.cam_setup.CreateFeatureRecognitionBuilder(None)
        import System as _sys
        types = _sys.Array.CreateInstance(_sys.String, 0)
        frb.GetModelingFeatureTypes(types)
        return list(types) if types else []
