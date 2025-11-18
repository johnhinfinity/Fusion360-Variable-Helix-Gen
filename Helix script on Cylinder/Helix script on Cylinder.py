# ============================================
# Fusion 360 – Variable-Pitch Helix on Selected Cylinder (Inner-Edge Sweep)
# 2025-compatible. Robust axis origin solve using surface normal.
# ============================================

import adsk.core, adsk.fusion, traceback, math

# ------------------------------
# USER SETTINGS
# ------------------------------
SAMPLES_PER_TURN    = 10      # curve smoothness
PROFILE_THICK_Z_IN  = 0.656   # axial thickness of flight (in)
RADIAL_WIDTH_IN     = 1.096  # radial width of flight (in) from cylinder outward
MAKE_SWEEP          = False    # set False to only create the helix curves

# Custom axial Z values (inches) at whole-turn indices (0..N)
# 0 is the start at the selected face; each next is end of 1st, 2nd, ... turn.
Z_VALUES_IN = [-6.4307, 1.6243, 9.6195, 17.5756, 25.5106]
# ------------------------------

_app = None
_ui  = None

def run(context):
    global _app, _ui
    _app = adsk.core.Application.get()
    _ui  = _app.userInterface
    try:
        product = _app.activeProduct
        design = adsk.fusion.Design.cast(product)
        if not design:
            _ui.messageBox('Please activate the DESIGN workspace.')
            return

        unitsMgr = design.unitsManager
        def in_to_cm(v): return unitsMgr.convert(v, 'in', 'cm')

        tZ   = in_to_cm(PROFILE_THICK_Z_IN)
        wRad = in_to_cm(RADIAL_WIDTH_IN)

        # ---------- USER: SELECT CYLINDRICAL FACE ----------
        sel = _ui.selectEntity('Select cylindrical face to wrap around', 'CylindricalFaces')
        cylFace = adsk.fusion.BRepFace.cast(sel.entity)
        surf = cylFace.geometry  # cylindrical surface geometry

        # Axis direction + radius (reliable on Cylinder)
        axis_prop = getattr(surf, 'axis', None)
        radius    = getattr(surf, 'radius', None)
        if radius is None:
            _ui.messageBox('Selected face is not cylindrical (no radius).')
            return

        # Normalize axis direction to Vector3D
        if isinstance(axis_prop, adsk.core.InfiniteLine3D):
            axis_vec = axis_prop.direction
        elif isinstance(axis_prop, adsk.core.Vector3D):
            axis_vec = axis_prop
        else:
            axis_vec = adsk.core.Vector3D.create(0,0,1)
        if axis_vec.length == 0:
            axis_vec = adsk.core.Vector3D.create(0,0,1)
        axis_vec.normalize()

        # Find a POINT on the axis via normal retract:
        p_on = cylFace.pointOnFace                       # any point on face
        ev = cylFace.evaluator
        ok, uv = ev.getParameterAtPoint(p_on)            # uv is adsk.core.Point2D
        if not ok:
            _ui.messageBox('Failed to evaluate cylinder parameters.')
            return
        ok, normal = ev.getNormalAtParameter(uv)         # <-- FIX: pass Point2D
        if not ok or not normal or normal.length == 0:
            _ui.messageBox('Failed to get cylinder normal.')
            return
        normal.normalize()

        # Step inward along normal by radius to land on the axis line
        axis_origin = adsk.core.Point3D.create(
            p_on.x - normal.x * radius,
            p_on.y - normal.y * radius,
            p_on.z - normal.z * radius
        )

        # Local triad at the start point
        radial_vec = adsk.core.Vector3D.create(
            p_on.x - axis_origin.x,
            p_on.y - axis_origin.y,
            p_on.z - axis_origin.z
        )
        if radial_vec.length == 0:
            radial_vec = normal.copy()
        radial_vec.normalize()

        tangential_vec = axis_vec.crossProduct(radial_vec)
        if tangential_vec.length == 0:
            tmp = adsk.core.Vector3D.create(0,0,1) if abs(axis_vec.z) < 0.99 else adsk.core.Vector3D.create(1,0,0)
            tangential_vec = axis_vec.crossProduct(tmp)
        tangential_vec.normalize()

        # Radii for inner/mid/outer edges
        r_in  = radius
        r_out = radius + wRad
        r_mid = 0.5 * (r_in + r_out)

        root = design.rootComponent
        occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        comp = occ.component
        comp.name = 'CustomScrew_FromCylinder'
        sketches = comp.sketches
        xy = comp.xYConstructionPlane

        # ---------- helpers ----------
        def helix_point(rad, axial_cm, turn_frac):
            theta = 2.0 * math.pi * turn_frac
            cos_t, sin_t = math.cos(theta), math.sin(theta)
            # radial/tangential components in 3D
            rx = radial_vec.x * rad * cos_t + tangential_vec.x * rad * sin_t
            ry = radial_vec.y * rad * cos_t + tangential_vec.y * rad * sin_t
            rz = radial_vec.z * rad * cos_t + tangential_vec.z * rad * sin_t
            # axis component
            ax = axis_vec.x * axial_cm
            ay = axis_vec.y * axial_cm
            az = axis_vec.z * axial_cm
            return adsk.core.Point3D.create(axis_origin.x + rx + ax,
                                            axis_origin.y + ry + ay,
                                            axis_origin.z + rz + az)

        def interp_z(nTurns, z_list_cm, u):
            if u <= 0.0: return z_list_cm[0]
            if u >= nTurns: return z_list_cm[-1]
            i = int(math.floor(u))
            f = u - i
            return z_list_cm[i]*(1.0 - f) + z_list_cm[i+1]*f

        def helix_points(rad):
            nTurns = len(Z_VALUES_IN) - 1
            nSamples = max(2, nTurns * SAMPLES_PER_TURN)
            pts = adsk.core.ObjectCollection.create()
            z_cm = [in_to_cm(z) for z in Z_VALUES_IN]
            for k in range(nSamples + 1):
                u = nTurns * (k / float(nSamples))
                z_here = interp_z(nTurns, z_cm, u)
                pts.add(helix_point(rad, z_here, u))
            return pts

        def add_fit_spline(pts, name):
            sk = sketches.add(xy)
            sk.is3D = True
            sk.name = name
            spline = sk.sketchCurves.sketchFittedSplines.add(pts)
            spline.isFixed = True
            return sk, spline

        def make_profile_rect(originPt, radial_dir, axial_dir, width_r_cm, thick_z_cm):
            sk = sketches.add(xy)
            sk.is3D = True
            lines = sk.sketchCurves.sketchLines
            vx = radial_dir.copy(); vx.normalize()
            vy = axial_dir.copy();  vy.normalize()
            hx = width_r_cm * 0.5
            hy = thick_z_cm * 0.5
            def off(pt, a, d):
                v = a.copy(); v.scaleBy(d)
                return adsk.core.Point3D.create(pt.x+v.x, pt.y+v.y, pt.z+v.z)
            p0 = off(off(originPt, vx, -hx), vy, -hy)
            p1 = off(off(originPt, vx,  hx), vy, -hy)
            p2 = off(off(originPt, vx,  hx), vy,  hy)
            p3 = off(off(originPt, vx, -hx), vy,  hy)
            lines.addByTwoPoints(p0, p1)
            lines.addByTwoPoints(p1, p2)
            lines.addByTwoPoints(p2, p3)
            lines.addByTwoPoints(p3, p0)
            return sk, sk.profiles.item(0)

        # ---------- build helices ----------
        pts_in  = helix_points(r_in)
        pts_mid = helix_points(r_mid)
        pts_out = helix_points(r_out)

        _, sp_in  = add_fit_spline(pts_in,  'InnerHelix')
        _, sp_mid = add_fit_spline(pts_mid, 'MidHelix')
        _, sp_out = add_fit_spline(pts_out, 'OuterHelix')

        if not MAKE_SWEEP:
            _ui.messageBox('Helices created — sweep disabled.')
            return

        try:
            sweeps = comp.features.sweepFeatures
            path = comp.features.createPath(sp_mid)

            rails = adsk.core.ObjectCollection.create()
            rails.add(sp_in)  # follow INNER edge (selected cylinder)

            # profile at start of mid helix
            pA = pts_mid.item(0)
            prof_sk, prof = make_profile_rect(
                pA,
                radial_vec,                # radial (X)
                axis_vec,                  # axial  (Y)
                (r_out - r_in),            # radial width
                tZ                         # axial thickness
            )

            swIn = sweeps.createInput(prof, path,
                    adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
            swIn.setPathAndGuideRail(prof, path, rails)
            opts = adsk.fusion.PathAndGuideRailSweepOptions.cast(swIn.sweepOptions)
            opts.guideRails  = rails
            opts.orientation = adsk.fusion.SweepOrientationTypes.PerpendicularOrientationType

            sweep = sweeps.add(swIn)
            sweep.name = 'Flight'

            _ui.messageBox('✅ Custom helix sweep complete.')
        except:
            _ui.messageBox('Sweep failed:\n{}'.format(traceback.format_exc()))

    except:
        if _ui:
            _ui.messageBox('❌ Failed:\n{}'.format(traceback.format_exc()))
        else:
            print(traceback.format_exc())
