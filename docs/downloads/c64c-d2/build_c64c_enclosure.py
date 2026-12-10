"""Parametric SLA-Resin CAD & STL Builder for SP8096 Variation D2 (Sleek 1986 C64C Wedge).

Target hardware:
  Mersive Solstice Pod Gen3 (SP8096 / Inforce MER-6641 / ASSY_003304_REVP2)
  Verified PCB: 158.75 x 79.38 x 1.60 mm (orthographic + U39 eMMC + ruler calibrated)
  Stock cast-aluminum heatsink (reused untouched): X = 2.2..152.5 mm, Y = 9.3..56.9 mm,
    left tab X = -15.5..0.0 mm (Y = 33.3..49.1 mm), underside Z = 8.0 mm, top Z = 13.5..15.0 mm.

Target printer & resin:
  Anycubic Photon Mono M7 (218.88 x 122.88 x 200.0 mm), Standard / Clear 405 nm SLA resin
  Clearances tuned for standard resin: 0.35 mm sliding / mating clearance, 2.6 mm shell walls.

Outputs (all in millimetres, 100% manifold watertight STLs):
  00_fit_check_tray_and_3key_jig.stl
  01_c64c_d2_bottom_tray.stl
  02_c64c_d2_top_wedge_shell.stl
  03_c64c_d2_3key_stems_and_caps.stl
  04_c64c_d2_led_lightpipe_and_badge.stl
"""
from __future__ import annotations

from pathlib import Path
import math
import numpy as np
import manifold3d as mf
import trimesh

OUT_DIR = Path(__file__).resolve().parent
PREV_DIR = OUT_DIR / "previews"
PREV_DIR.mkdir(parents=True, exist_ok=True)

# ---------------------------------------------------------------------------
# 1. VERIFIED PCB & HARDWARE DATUM CONSTANTS (mm)
#    X: 0 = Antenna short edge -> 158.75 = PoE+ short edge
#    Y: 0 = Front long edge (HDMI-IN, USB-C, switches) -> 79.38 = Rear long edge
#    Z: 0 = PCB top surface (PCB bottom = -1.60 mm)
# ---------------------------------------------------------------------------
PCB_L = 158.75
PCB_W = 79.38
PCB_T = 1.60

# Photon Mono M7 build envelope
M7_ENVELOPE = (218.88, 122.88, 200.0)

# Mounting holes (X, Y, diameter)
PCB_HOLES = [
    ("H_FL", 3.46, 3.71, 3.2),
    ("H_RL", 2.92, 75.77, 3.2),
    ("H_FR", 154.91, 3.54, 3.2),
    ("H_RR", 156.72, 77.17, 2.6),
    ("H_MID_FRONT", 83.20, 6.64, 3.2),
    ("H_MID_REAR", 82.33, 53.60, 3.2),
]

# Tactile switches (S5 VOL+, S3 VOL-, S4 PWR): aligned along X, Y=15.0 mm, white nub Z=2.4 mm
SWITCHES = [
    ("VOL+", 87.30, 15.00),
    ("VOL-", 93.80, 15.00),
    ("PWR", 100.30, 15.00),
]
SWITCH_TOP_Z = 2.40
HEATSINK_UNDERSIDE_Z = 8.00
HEATSINK_FRONT_Y = 9.30

# Ports: (name, x_center, shell_w, shell_h, overhang)
FRONT_PORTS = [
    ("HDMI_IN", 28.50, 16.0, 6.5, 1.5),
    ("USB_C", 61.00, 9.0, 3.5, 1.5),
]
REAR_PORTS = [
    ("HDMI1", 13.75, 15.6, 6.5, 4.0),
    ("HDMI2", 38.50, 15.6, 6.5, 4.0),
    ("USB3_1", 61.25, 14.6, 7.5, 5.0),
    ("USB3_2", 80.25, 14.6, 7.5, 5.0),
    ("AUDIO", 97.50, 7.2, 6.0, 3.0),
    ("DC_12V", 111.75, 9.5, 11.0, 3.5),
    ("RJ45_POE", 132.00, 17.0, 13.6, 3.5),
]

# ---------------------------------------------------------------------------
# 2. DESIGNED ENCLOSURE CONSTANTS (Variation D2 - 1986 C64C Wedge, Standard Resin)
# ---------------------------------------------------------------------------
WALL = 2.60
FLOOR_T = 2.60
ROOF_T = 2.60
CLR_MATE = 0.35      # Standard 405nm resin mating/sliding radial clearance
CLR_PCB_XY = 0.60
CLR_PORT = 1.30      # Total extra width (+0.65 mm per side)

# Outer shell bounds: X = [-19.5 .. 175.0] -> 194.5 mm; Y = [-5.5 .. 85.0] -> 90.5 mm
X_MIN = -19.50
X_MAX = 175.00
Y_MIN = -5.50
Y_MAX = 85.00

CASE_L = X_MAX - X_MIN   # 194.5 mm (comfortably < 218.88 mm M7 X)
CASE_W = Y_MAX - Y_MIN   # 90.5 mm  (comfortably < 122.88 mm M7 Y)

CAVITY_Z_BOT = -7.00     # 5.4 mm clear below PCB bottom (-1.6 mm) for 2R2/1R3 inductors
OUTER_Z_BOT = CAVITY_Z_BOT - FLOOR_T  # -9.60 mm
SPLIT_Z = 10.50          # Parting line height

# C64C stepped wedge heights (Z above PCB top = 0)
FRONT_WALL_TOP_Z = 17.00
FRONT_DECK_Y = 0.50
FRONT_DECK_Z = 20.60     # Front top edge of sloped key/badge deck
STEP_Y = 30.00
STEP_FRONT_Z = 22.00     # Top of gentle 3-deg sloped front deck
STEP_REAR_Z = 23.60      # Raised C64C heatsink vent deck
TOP_DECK_REAR_Z = 23.60  # Rear deck height (internal ceiling ~21.0 mm -> clears PoE & HS)

# 4 corner perimeter M2.5 screw pillars (zero interference with PCB traces / PoE)
SCREW_PILLARS = [
    (-10.50, 4.50),
    (-10.50, 75.00),
    (170.00, 4.50),
    (170.00, 75.00),
]
PILLAR_R = 4.20
M25_SHANK_R = 1.45       # 2.9 mm clearance hole
M25_HEAD_R = 2.65        # 5.3 mm recessed socket-head pocket
M25_NUT_AF = 5.45        # 5.0 mm M2.5 hex nut + 0.45 mm resin clearance
M25_NUT_D = 2.40

# 3-Key cluster chimney location (clear PCB strip in front of Y_hs=9.3 and P10 flush vias)
STEM_Y = 5.30
CHIMNEY_BORE = 4.30      # 3.60 mm square stem + 0.35 mm/side clearance = 4.30 mm
STEM_W = 3.60
KEY_CAP_W = 5.70         # 6.5 mm pitch -> 0.8 mm clean gap between adjacent caps
KEY_CAP_D = 7.40
KEY_STROKE = 0.70        # Capped travel so hard presses cannot crush S5/S3/S4
LFOOT_BOT_Z = 3.20       # Underside of horizontal L-arm
LFOOT_TOP_Z = 6.20       # Top of L-arm -> 1.8 mm clear beneath Z=8.0 mm heatsink!
CONTACT_PAD_Z = 2.65     # Sits 0.25 mm above Z=2.40 mm switch nub

# Front badge groove & LED window
BADGE_X0, BADGE_X1 = 10.0, 80.0
BADGE_Y0, BADGE_Y1 = 1.8, 8.6
BADGE_DEPTH = 0.85

LED_X = 110.5
LED_Y = 5.3
LED_W = 6.2
LED_D = 3.0


# ---------------------------------------------------------------------------
# 3. MANIFOLD3D HELPERS (Guaranteed watertight)
# ---------------------------------------------------------------------------
def box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> mf.Manifold:
    m = mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0], False)
    return m.translate([x0, y0, z0])


def cyl_z(x: float, y: float, z0: float, z1: float, r: float, segs: int = 32) -> mf.Manifold:
    return mf.Manifold.cylinder(z1 - z0, r, r, segs, False).translate([x, y, z0])


def hex_prism_z(x: float, y: float, z0: float, z1: float, across_flats: float) -> mf.Manifold:
    r = across_flats / math.sqrt(3.0)
    return mf.Manifold.cylinder(z1 - z0, r, r, 6, False).translate([x, y, z0])


def union_all(parts: list[mf.Manifold]) -> mf.Manifold:
    return mf.Manifold.batch_boolean(parts, mf.OpType.Add)


def diff_all(base: mf.Manifold, cutters: list[mf.Manifold]) -> mf.Manifold:
    if not cutters:
        return base
    return base - union_all(cutters)


def extrude_yz_profile_x(yz_pts: list[tuple[float, float]], x0: float, x1: float) -> mf.Manifold:
    """Extrude a 2D (Y, Z) cross-section along X in [x0, x1]."""
    cs = mf.CrossSection([yz_pts])
    ext = mf.Manifold.extrude(cs, x1 - x0)
    # extrude is along +Z in local (X=y, Y=z, Z=x); rotate so local X->Y, Y->Z, Z->X
    # Rotate +90 around Y puts local +Z -> +X, local +X -> -Z... wait: verify cleanly with matrix!
    # We want (u, v, w) -> (X=w + x0, Y=u, Z=v): affine transform!
    mat = np.array([
        [0.0, 0.0, 1.0, x0],
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
    ], dtype=float)
    return ext.transform(mat)


def rounded_rect_cs(x0: float, x1: float, y0: float, y1: float, r: float, segs: int = 8) -> list[tuple[float, float]]:
    pts = []
    corners = [
        (x1 - r, y0 + r, -math.pi / 2, 0.0),
        (x1 - r, y1 - r, 0.0, math.pi / 2),
        (x0 + r, y1 - r, math.pi / 2, math.pi),
        (x0 + r, y0 + r, math.pi, 3 * math.pi / 2),
    ]
    for cx, cy, a0, a1 in corners:
        for i in range(segs + 1):
            a = a0 + (a1 - a0) * i / segs
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def manifold_to_trimesh(m: mf.Manifold) -> trimesh.Trimesh:
    mesh = m.to_mesh()
    tm = trimesh.Trimesh(vertices=mesh.vert_properties[:, :3], faces=mesh.tri_verts, process=True)
    return tm


def export_stl(m: mf.Manifold, filename: str, expect_bodies: int = 1) -> trimesh.Trimesh:
    tm = manifold_to_trimesh(m)
    bodies = len(tm.split(only_watertight=False))
    ext = tm.extents
    assert tm.is_watertight, f"{filename} not watertight!"
    assert tm.is_winding_consistent, f"{filename} inconsistent winding!"
    assert tm.volume > 0, f"{filename} zero volume!"
    if expect_bodies is not None:
        assert bodies == expect_bodies, f"{filename} expected {expect_bodies} body, got {bodies}"
    assert ext[0] <= M7_ENVELOPE[0] and ext[1] <= M7_ENVELOPE[1] and ext[2] <= M7_ENVELOPE[2], (
        f"{filename} exceeds Photon Mono M7 {M7_ENVELOPE}: {ext}"
    )
    out_p = OUT_DIR / filename
    tm.export(out_p)
    print(f"[STL OK] {filename:40s} dims={ext.round(2)} mm | vol={tm.volume:8.1f} mm3 | tris={len(tm.faces):6d} | bodies={bodies} | watertight={tm.is_watertight}")
    return tm


# ---------------------------------------------------------------------------
# 4. BUILD LOWER TRAY (Espresso-brown base)
# ---------------------------------------------------------------------------
def build_bottom_tray() -> mf.Manifold:
    # Outer solid shell up to SPLIT_Z, with recessed mating step inside rim
    outer_pts = rounded_rect_cs(X_MIN, X_MAX, Y_MIN, Y_MAX, 3.0)
    outer = mf.Manifold.extrude(mf.CrossSection([outer_pts]), SPLIT_Z - OUTER_Z_BOT).translate([0, 0, OUTER_Z_BOT])

    # Stepped mating lip: outer rim goes up to SPLIT_Z, inner shoulder drops 1.5 mm down on outer side?
    # Better: Lower tray rim stops at SPLIT_Z - 1.5 along the outer 1.3 mm wall, keeping inner 1.3 mm lip up to SPLIT_Z
    # Wait: even cleaner & stronger against warping: flat parting seam at SPLIT_Z with a thin inner alignment lip rising +1.6 mm on the X/Y clear sections!
    # Interior PCB cavity
    inner_pts = rounded_rect_cs(X_MIN + WALL, X_MAX - WALL, Y_MIN + WALL, Y_MAX - WALL, 1.5)
    inner_cut = mf.Manifold.extrude(mf.CrossSection([inner_pts]), SPLIT_Z - CAVITY_Z_BOT + 1.0).translate([0, 0, CAVITY_Z_BOT])

    tray = outer - inner_cut

    # Add 4 corner M2.5 screw bosses + bottom PCB support standoffs
    adds = []
    cuts = []

    for px, py in SCREW_PILLARS:
        adds.append(cyl_z(px, py, CAVITY_Z_BOT, SPLIT_Z, PILLAR_R, 24))
        # Bottom-entry M2.5 x 16 mm socket-head screw counterbore (head seats at Z = +1.50 mm)
        cuts.append(cyl_z(px, py, OUTER_Z_BOT - 0.5, 1.50, M25_HEAD_R, 24))
        cuts.append(cyl_z(px, py, 1.40, SPLIT_Z + 0.5, M25_SHANK_R, 20))

    # 6 internal PCB support standoffs (rise from CAVITY_Z_BOT up to PCB bottom -1.60 mm) + alignment nubs (-1.6 -> -0.2)
    for name, hx, hy, hd in PCB_HOLES:
        adds.append(cyl_z(hx, hy, CAVITY_Z_BOT, -PCB_T, 3.0, 20))
        pin_r = (hd / 2.0) - 0.25  # 0.25 mm radial slip for standard resin
        adds.append(cyl_z(hx, hy, -PCB_T, -0.25, pin_r, 16))

    # Left heatsink tab cradle support rest (stock tab X=-15.5..0, Y=33.3..49.1; sits around Z=8.0)
    adds.append(box(-16.2, -2.0, 32.5, 50.0, CAVITY_Z_BOT, HEATSINK_UNDERSIDE_Z - 0.3))

    # Front port U-slots (open up to SPLIT_Z+0.5 so board drops straight in)
    for name, xc, w, h, _ in FRONT_PORTS:
        hw = (w + CLR_PORT) / 2.0
        cuts.append(box(xc - hw, xc + hw, Y_MIN - 0.5, Y_MIN + WALL + 0.5, -0.4, SPLIT_Z + 0.5))

    # Rear port U-slots
    for name, xc, w, h, _ in REAR_PORTS:
        hw = (w + CLR_PORT) / 2.0
        cuts.append(box(xc - hw, xc + hw, Y_MAX - WALL - 0.5, Y_MAX + 0.5, -0.4, SPLIT_Z + 0.5))

    # Subtle intake vent slots in bottom floor underneath board (away from rubber feet & standoffs)
    for x in range(18, 138, 8):
        cuts.append(box(x, x + 3.0, 18.0, 62.0, OUTER_Z_BOT - 0.5, CAVITY_Z_BOT + 0.5))

    # 4 recessed 0.8 mm pads on bottom corners for adhesive rubber feet (Ø10 mm)
    for fx, fy in [(X_MIN + 10.0, Y_MIN + 10.0), (X_MAX - 10.0, Y_MIN + 10.0), (X_MIN + 10.0, Y_MAX - 10.0), (X_MAX - 10.0, Y_MAX - 10.0)]:
        cuts.append(cyl_z(fx, fy, OUTER_Z_BOT - 0.1, OUTER_Z_BOT + 0.7, 5.2, 24))

    tray = union_all([tray, *adds])
    tray = diff_all(tray, cuts)
    return tray


# ---------------------------------------------------------------------------
# 5. BUILD TOP WEDGE SHELL (Cream 1986 C64C Stepped Wedge)
# ---------------------------------------------------------------------------
def build_top_wedge() -> mf.Manifold:
    # Stepped 1986 C64C Y-Z outer silhouette extruded along X=[X_MIN, X_MAX]
    outer_profile = [
        (Y_MIN, SPLIT_Z),
        (Y_MAX, SPLIT_Z),
        (Y_MAX, TOP_DECK_REAR_Z),
        (STEP_Y, STEP_REAR_Z),
        (STEP_Y - 1.5, STEP_FRONT_Z),
        (FRONT_DECK_Y, FRONT_DECK_Z),
        (Y_MIN, FRONT_WALL_TOP_Z),
    ]
    outer_raw = extrude_yz_profile_x(outer_profile, X_MIN, X_MAX)

    # Intersect with rounded XY plan footprint so corners match lower tray exactly!
    outer_plan = rounded_rect_cs(X_MIN, X_MAX, Y_MIN, Y_MAX, 3.0)
    plan_mask = mf.Manifold.extrude(mf.CrossSection([outer_plan]), TOP_DECK_REAR_Z - SPLIT_Z + 2.0).translate([0, 0, SPLIT_Z - 1.0])
    top_solid = outer_raw ^ plan_mask

    # Hollow interior cavity keeping minimum ROOF_T / WALL thickness
    inner_profile = [
        (Y_MIN + WALL, SPLIT_Z - 1.0),
        (Y_MAX - WALL, SPLIT_Z - 1.0),
        (Y_MAX - WALL, TOP_DECK_REAR_Z - ROOF_T),
        (STEP_Y, STEP_REAR_Z - ROOF_T),
        (FRONT_DECK_Y + 0.6, FRONT_DECK_Z - ROOF_T),
        (Y_MIN + WALL, FRONT_WALL_TOP_Z - ROOF_T),
    ]
    inner_raw = extrude_yz_profile_x(inner_profile, X_MIN + WALL, X_MAX - WALL)
    inner_plan = rounded_rect_cs(X_MIN + WALL, X_MAX - WALL, Y_MIN + WALL, Y_MAX - WALL, 1.5)
    inner_mask = mf.Manifold.extrude(mf.CrossSection([inner_plan]), TOP_DECK_REAR_Z - SPLIT_Z + 2.0).translate([0, 0, SPLIT_Z - 1.5])
    cavity = inner_raw ^ inner_mask

    shell = top_solid - cavity

    adds = []
    cuts = []

    # 4 corner M2.5 screw pillars extending down to SPLIT_Z (screwless top exterior!)
    # with inward-facing side-entry captive M2.5 hex-nut slots (Z = 13.30..15.80 mm)
    for px, py in SCREW_PILLARS:
        z_anchor = 19.60 if py < 10.0 else 22.20
        adds.append(cyl_z(px, py, SPLIT_Z, z_anchor, PILLAR_R, 24))
        cuts.append(cyl_z(px, py, SPLIT_Z - 0.5, 17.50, M25_SHANK_R, 20))
        # Side-entry hex-nut slot opening inward toward center cavity (left +X, right -X)
        sx0, sx1 = (px - M25_NUT_AF / 2.0, px + 6.0) if px < 50.0 else (px - 6.0, px + M25_NUT_AF / 2.0)
        cuts.append(box(sx0, sx1, py - M25_NUT_AF / 2.0, py + M25_NUT_AF / 2.0, 13.30, 15.80))

    # Top alignment bosses clamping down on 3 full-corner copper pads (FL, RL, FR) -> keep PCB seated firmly!
    for hname, hx, hy, _ in PCB_HOLES[:3]:
        z_anchor = 22.2 if hy > 30.0 else 19.4  # anchored deep inside solid roof without poking outer top
        adds.append(cyl_z(hx, hy, 0.0, z_anchor, 2.7, 20))

    # Rear port upper arch cutouts for tall ports (DC 12V = 11.0 mm, RJ45 = 13.6 mm)
    for name, xc, w, h, _ in REAR_PORTS:
        top_need = h + 1.1
        if top_need > SPLIT_Z:
            hw = (w + CLR_PORT) / 2.0
            cuts.append(box(xc - hw, xc + hw, Y_MAX - WALL - 0.5, Y_MAX + 0.5, SPLIT_Z - 0.5, top_need))

    # Classic C64C stepped horizontal cooling louvers on rear heatsink deck (Y = 34..78, X = 12..148)
    for y_slot in [35.5, 40.0, 44.5, 49.0, 53.5, 58.0, 62.5, 67.0, 71.5]:
        cuts.append(box(12.0, 146.0, y_slot, y_slot + 2.1, STEP_REAR_Z - ROOF_T - 1.0, TOP_DECK_REAR_Z + 1.0))

    # Recessed C64C front badge groove (left-center of sloped key deck, X=10..80, Y=1.8..8.6)
    cuts.append(box(BADGE_X0, BADGE_X1, BADGE_Y0, BADGE_Y1, 19.85, 22.5))

    # LED indicator window (rectangular 6.2 x 3.0 mm, X=110.5, Y=5.3)
    cuts.append(box(LED_X - LED_W/2, LED_X + LED_W/2, LED_Y - LED_D/2, LED_Y + LED_D/2, 16.0, 22.5))

    # 3-Button Keywell Pocket + Solid Under-Shelf + Vertical Guide Chimneys over S5 (VOL+), S3 (VOL-), S4 (PWR)
    key_x0 = SWITCHES[0][1] - 4.4
    key_x1 = SWITCHES[-1][1] + 4.4
    KEYWELL_FLOOR_Z = 18.50
    # Solid reinforced shelf bridging cleanly into front wall & main roof (Z = 16.0 .. 18.50)
    adds.append(box(key_x0 - 2.0, key_x1 + 2.0, Y_MIN + WALL - 0.5, STEM_Y + 6.0, 16.0, KEYWELL_FLOOR_Z))
    cuts.append(box(key_x0, key_x1, STEM_Y - 4.3, STEM_Y + 4.3, KEYWELL_FLOOR_Z, 22.5))

    # Build individual chimney sleeves from Z=9.0 up to KEYWELL_FLOOR_Z with 4.30 x 4.30 mm square bores!
    for _, sx, _ in SWITCHES:
        adds.append(box(sx - 3.15, sx + 3.15, STEM_Y - 3.3, STEM_Y + 3.3, 9.0, KEYWELL_FLOOR_Z + 0.2))
        cuts.append(box(sx - CHIMNEY_BORE/2, sx + CHIMNEY_BORE/2, STEM_Y - CHIMNEY_BORE/2, STEM_Y + CHIMNEY_BORE/2, 8.5, KEYWELL_FLOOR_Z + 1.0))

    shell = union_all([shell, *adds])
    shell = diff_all(shell, cuts)
    return shell


# ---------------------------------------------------------------------------
# 6. BUILD 3-BUTTON CAPTIVE L-FOOT STEMS & C64 KEYCAPS (Espresso-brown parts)
# ---------------------------------------------------------------------------
def build_3key_cluster() -> mf.Manifold:
    """Build 3 L-foot stems + 3 sculpted C64 keycaps arranged cleanly on clip-off sprues.

    Stems insert upward into the top wedge chimneys (Z=9.0..18.0), then the sculpted C64
    keycaps press-fit onto the top 3.0 x 3.0 mm posts from above (locking the keys captive
    while limiting downward stroke to KEY_STROKE = 0.70 mm).
    """
    parts = []
    KEYWELL_FLOOR_Z = 18.50
    CAP_BOT_IDLE_Z = KEYWELL_FLOOR_Z + KEY_STROKE  # 19.20 mm -> stops cleanly on KEYWELL_FLOOR_Z!
    CAP_TOP_Z = 22.20
    POST_W = 2.70  # 3.05 mm socket in cap -> clean 0.175 mm/side fit for standard resin
    SOCKET_W = 3.05

    # Sprue bar tying the 3 stems cleanly for resin washing/curing (placed at Y=-18..-16 out of the way?
    # Better: output stems in a clean side-by-side layout on Z=0 bed for effortless printing + 3 caps beside them!)
    # Print bed layout (flat on Z=0 for zero supports inside bores):
    # - Stems printed lying on their SIDE or upright? Upright with L-foot at Z=0..3.0 is super clean and self-supporting if chamfered!
    # Wait: let's check both! Keep them oriented cleanly upright at local print coordinates!
    stem_x_start = 0.0
    for i, (label, _, _) in enumerate(SWITCHES):
        cx = i * 16.0  # 16 mm apart on print sprue for easy nipping
        # Lower L-foot shoe (Z = 0.0..3.0 maps to PCB Z = LFOOT_BOT_Z..LFOOT_TOP_Z = 3.2..6.2 mm!)
        # Contact pad at Y_rel = +9.7 (S5/S3/S4 offset Y=15.0 - STEM_Y=5.3 = +9.7 mm): extends down to Z = -0.55 relative -> shift whole stem +0.55 so bed Z >= 0!
        z_shift = LFOOT_BOT_Z - CONTACT_PAD_Z  # 0.55 mm
        pad = cyl_z(cx, 9.70, 0.0, z_shift + 0.2, 1.70, 20)
        l_arm = box(cx - 1.90, cx + 1.90, -2.50, 11.40, z_shift, z_shift + (LFOOT_TOP_Z - LFOOT_BOT_Z))
        # Retaining flange under chimney (width 5.4 x 5.4 mm, height 1.8 mm -> can't pull out top)
        flange_z0 = (8.80 - CONTACT_PAD_Z) - 1.80  # corresponds to PCB Z=7.0..8.8 (stops against Z=9.0 chimney bottom!)
        flange = box(cx - 2.70, cx + 2.70, -2.70, 2.70, z_shift + (LFOOT_TOP_Z - LFOOT_BOT_Z), (9.0 - CONTACT_PAD_Z) - 0.15)
        # Main vertical guide stem: PCB Z = 6.2..18.7 -> stem local Z = 3.55..16.05
        shaft_top = (CAP_BOT_IDLE_Z + 0.5) - CONTACT_PAD_Z  # reaches up to Z=19.2 inside cap!
        shaft = box(cx - STEM_W/2, cx + STEM_W/2, -STEM_W/2, STEM_W/2, z_shift, shaft_top)
        # Top press-fit square post (Z=19.2..21.0 PCB -> local 16.55..18.35)
        post = box(cx - POST_W/2, cx + POST_W/2, -POST_W/2, POST_W/2, shaft_top - 0.2, shaft_top + 1.8)
        parts.append(union_all([pad, l_arm, flange, shaft, post]))

        # Connect stem to thin removable print sprue rail along Y = -5.5 mm
        parts.append(box(cx - 0.8, cx + 0.8, -5.5, -1.8, 0.0, 1.4))

    # Sprue spine connecting the 3 stems
    parts.append(box(-1.0, 33.0, -6.5, -5.0, 0.0, 1.4))

    # Now place the 3 sculpted C64 keycaps flat on Z=0 behind/beside the stems (Y = -22 mm)
    cap_y = -22.0
    cap_h = CAP_TOP_Z - CAP_BOT_IDLE_Z  # 3.10 mm
    for i, (label, _, _) in enumerate(SWITCHES):
        cx = i * 16.0
        # Sculpted tapered C64 keycap via hull of wider base and slightly narrower chamfered top
        base = box(cx - KEY_CAP_W/2, cx + KEY_CAP_W/2, cap_y - KEY_CAP_D/2, cap_y + KEY_CAP_D/2, 0.0, 0.8)
        top_taper = box(cx - (KEY_CAP_W - 0.9)/2, cx + (KEY_CAP_W - 0.9)/2, cap_y - (KEY_CAP_D - 1.2)/2, cap_y + (KEY_CAP_D - 1.2)/2, cap_h - 0.5, cap_h)
        cap = mf.Manifold.hull(base + top_taper)
        # Subtle raised tactile dot/bar on middle VOL- keycap so user can locate fastboot by feel!
        if label == "VOL-":
            cap = cap + box(cx - 1.4, cx + 1.4, cap_y - 0.4, cap_y + 0.4, cap_h - 0.1, cap_h + 0.45)
        # Subtract square post socket from bottom of cap
        cap = cap - box(cx - SOCKET_W/2, cx + SOCKET_W/2, cap_y - SOCKET_W/2, cap_y + SOCKET_W/2, -0.1, 2.15)
        parts.append(cap)
        parts.append(box(cx - 0.8, cx + 0.8, cap_y - KEY_CAP_D/2 - 3.0, cap_y - KEY_CAP_D/2 + 0.2, 0.0, 1.2))

    # Sprue spine tying the 3 keycaps
    parts.append(box(-1.0, 33.0, cap_y - KEY_CAP_D/2 - 3.8, cap_y - KEY_CAP_D/2 - 2.3, 0.0, 1.2))
    # Crossbar connecting stem sprue and cap sprue so it exports as 1 crisp watertight part!
    parts.append(box(15.2, 16.8, cap_y - KEY_CAP_D/2 - 3.0, -5.5, 0.0, 1.2))

    return union_all(parts)


# ---------------------------------------------------------------------------
# 7. BUILD LED LIGHT-PIPE & C64C BADGE INSERT
# ---------------------------------------------------------------------------
def build_led_and_badge() -> mf.Manifold:
    """Drop-in C64C badge plate + rectangular LED light-pipe on a small sprue."""
    bw = (BADGE_X1 - BADGE_X0) - 0.50
    bd = (BADGE_Y1 - BADGE_Y0) - 0.50
    badge = box(0.0, bw, 0.0, bd, 0.0, 0.80)
    # 5 subtle recessed score grooves on the left 22 mm to guide painting/vinyl of C64 rainbow bars
    for k in range(5):
        badge = badge - box(3.0 + k * 2.8, 4.4 + k * 2.8, -0.1, bd + 0.1, 0.55, 0.90)

    # LED light-pipe (printed in Clear or tinted translucent red resin; sits at Y = -10 mm on sprue)
    lw = LED_W - 0.50
    ld = LED_D - 0.50
    led = box(0.0, lw, -12.0, -12.0 + ld, 0.0, 6.0)
    # Small retention flange at bottom of LED peg
    led = led + box(-0.6, lw + 0.6, -12.6, -12.0 + ld + 0.6, 0.0, 1.2)
    # Thin sprue link
    link = box(1.5, 3.0, -12.0 + ld - 0.2, 0.2, 0.0, 0.8)
    return union_all([badge, led, link])


# ---------------------------------------------------------------------------
# 8. BUILD FAST PHOTON MONO M7 FIT-CHECK TRAY + 3-BUTTON JIG
# ---------------------------------------------------------------------------
def build_fit_check_jig() -> mf.Manifold:
    """Fast ~15-min low-resin fit check plate testing PCB pins, all 9 ports, HS tab, & 3-key L-foot."""
    # Thin 2.2 mm open skeleton tray at Z = [-3.8 .. -1.6] supporting PCB underside!
    frame = box(X_MIN, X_MAX, Y_MIN, Y_MAX, -3.80, -1.60)
    # Open huge center window leaving 6 mm outer border + crossbars under mid holes & switches
    cuts = [
        box(4.0, 76.0, 6.0, 73.0, -4.5, -1.0),
        box(92.0, 148.0, 14.0, 72.0, -4.5, -1.0),
    ]
    adds = []

    # Low 4 mm perimeter rail with EXACT port U-gate walls (Z=-1.6 .. +3.5 mm) for checking X/Y alignment!
    rail = box(X_MIN, X_MAX, Y_MIN, Y_MAX, -1.60, 3.50) - box(X_MIN + WALL, X_MAX - WALL, Y_MIN + WALL, Y_MAX - WALL, -2.0, 4.0)
    adds.append(rail)

    # 6 PCB alignment pins rising from Z=-1.6 to Z=+0.4
    for _, hx, hy, hd in PCB_HOLES:
        adds.append(cyl_z(hx, hy, -3.8, -1.6, 3.0, 16))
        adds.append(cyl_z(hx, hy, -1.6, 0.4, hd/2.0 - 0.25, 16))

    # Port U-gates in the 3.5 mm tall perimeter rail
    for _, xc, w, _, _ in FRONT_PORTS:
        hw = (w + CLR_PORT) / 2.0
        cuts.append(box(xc - hw, xc + hw, Y_MIN - 0.5, Y_MIN + WALL + 0.5, -0.5, 4.0))
    for _, xc, w, _, _ in REAR_PORTS:
        hw = (w + CLR_PORT) / 2.0
        cuts.append(box(xc - hw, xc + hw, Y_MAX - WALL - 0.5, Y_MAX + 0.5, -0.5, 4.0))

    # Left HS tab alignment notch rest (-16.2..-2.0, Y=33.3..49.1)
    adds.append(box(-16.5, -2.0, 32.8, 33.3, -1.6, 3.5))
    adds.append(box(-16.5, -2.0, 49.1, 49.6, -1.6, 3.5))

    # Snap-off 3-hole chimney test bridge attached cleanly outside front-left so it tests stem fit too!
    for _, sx, _ in SWITCHES:
        adds.append(box(sx - 3.15, sx + 3.15, -12.0, -5.0, -3.8, 3.5))
        cuts.append(box(sx - CHIMNEY_BORE/2, sx + CHIMNEY_BORE/2, STEM_Y - 12.5 - CHIMNEY_BORE/2, STEM_Y - 12.5 + CHIMNEY_BORE/2, -4.5, 4.0))
    # Actually place the 3-hole chimney bridge at Y = -14 .. -5.5 (attached to front wall)
    jig = diff_all(union_all([frame, *adds]), cuts)
    # Wait: simplify the attached chimney test coupon at X=84..104, Y=-14..-5.5!
    coupon_x0, coupon_x1 = SWITCHES[0][1] - 3.3, SWITCHES[-1][1] + 3.3
    coupon = box(coupon_x0, coupon_x1, -13.5, Y_MIN + 0.5, -3.8, 3.5)
    coupon_holes = [box(sx - CHIMNEY_BORE/2, sx + CHIMNEY_BORE/2, -11.5, -7.2, -4.5, 4.5) for _, sx, _ in SWITCHES]
    jig = union_all([jig, coupon])
    jig = diff_all(jig, coupon_holes)
    return jig


# ---------------------------------------------------------------------------
# 9. RENDER PREVIEW VISUALS & RUN AUTOMATED MESH / CLEARANCE CHECKS
# ---------------------------------------------------------------------------
def build_mock_pcb_and_heatsink() -> tuple[mf.Manifold, mf.Manifold, mf.Manifold]:
    pcb = box(0.0, PCB_L, 0.0, PCB_W, -PCB_T, 0.0)
    # Add front/rear port silhouettes + 3 white switches + PoE daughterboard
    port_parts = []
    for _, xc, w, h, oh in FRONT_PORTS:
        port_parts.append(box(xc - w/2, xc + w/2, -oh, 8.0, 0.0, h))
    for _, xc, w, h, oh in REAR_PORTS:
        port_parts.append(box(xc - w/2, xc + w/2, PCB_W - 10.0, PCB_W + oh, 0.0, h))
    for _, sx, sy in SWITCHES:
        port_parts.append(box(sx - 1.5, sx + 1.5, sy - 1.5, sy + 1.5, 0.0, SWITCH_TOP_Z))
    # PoE daughterboard
    port_parts.append(box(152.0, 165.5, 8.5, 71.5, 0.0, 17.5))
    # Stock heatsink slab + left tab
    hs = union_all([
        box(2.2, 152.5, 9.3, 43.0, HEATSINK_UNDERSIDE_Z, 14.5),
        box(2.2, 122.0, 42.5, 56.9, HEATSINK_UNDERSIDE_Z, 14.5),
        box(-15.5, 2.5, 33.3, 49.1, HEATSINK_UNDERSIDE_Z, 14.5),
    ])
    return pcb, union_all(port_parts), hs


def save_shaded_preview(meshes_with_colors: list[tuple[trimesh.Trimesh, tuple[float, float, float]]], elev: float, azim: float, out_path: Path, title: str):
    """Exact per-pixel Z-buffered 3D triangle rasterizer with directional shading (zero painter's X-ray)."""
    from PIL import Image, ImageDraw, ImageFont

    W, H = 1280, 760
    elev_r = math.radians(elev)
    azim_r = math.radians(azim)

    # Camera basis: cam_pos direction from origin
    fwd = np.array([
        -math.cos(elev_r) * math.cos(azim_r),
        -math.cos(elev_r) * math.sin(azim_r),
        -math.sin(elev_r),
    ])
    fwd /= np.linalg.norm(fwd)
    world_up = np.array([0.0, 0.0, 1.0])
    right = np.cross(fwd, world_up)
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)

    b_all = np.vstack([tm.bounds for tm, _ in meshes_with_colors])
    mins = b_all[0::2].min(axis=0)
    maxs = b_all[1::2].max(axis=0)
    ctr = (mins + maxs) / 2.0

    # Project all bounds vertices to compute tight orthographic zoom
    corners = np.array([[x, y, z] for x in (mins[0], maxs[0]) for y in (mins[1], maxs[1]) for z in (mins[2], maxs[2])]) - ctr
    px_rng = (corners @ right)
    py_rng = (corners @ up)
    scale = min((W * 0.84) / (px_rng.max() - px_rng.min()), (H * 0.78) / (py_rng.max() - py_rng.min()))

    img = np.full((H, W, 3), [244, 241, 234], dtype=np.uint8)
    zbuf = np.full((H, W), -1e18, dtype=np.float32)

    light = right * 0.45 + up * 0.65 - fwd * 0.70
    light /= np.linalg.norm(light)

    for tm, base_rgb in meshes_with_colors:
        V = tm.vertices - ctr
        sx = (V @ right) * scale + W * 0.5
        sy = -(V @ up) * scale + H * 0.53
        sz = -(V @ fwd)  # larger = closer to camera

        F = tm.faces
        N = tm.face_normals
        # Backface cull optional: keep double-sided-safe check via signed screen area
        x0, x1, x2 = sx[F[:, 0]], sx[F[:, 1]], sx[F[:, 2]]
        y0, y1, y2 = sy[F[:, 0]], sy[F[:, 1]], sy[F[:, 2]]
        z0, z1, z2 = sz[F[:, 0]], sz[F[:, 1]], sz[F[:, 2]]

        dot = N @ light
        shade = 0.42 + 0.58 * np.clip(dot * 0.5 + 0.5, 0.0, 1.0)
        fcols = np.clip(np.outer(shade, base_rgb) * 255.0, 0, 255).astype(np.uint8)

        for i in range(len(F)):
            area = (x1[i] - x0[i]) * (y2[i] - y0[i]) - (x2[i] - x0[i]) * (y1[i] - y0[i])
            if abs(area) < 1e-4 or float(N[i] @ fwd) > 0.05:
                continue
            bx0 = max(0, int(math.floor(min(x0[i], x1[i], x2[i]))))
            bx1 = min(W - 1, int(math.ceil(max(x0[i], x1[i], x2[i]))))
            by0 = max(0, int(math.floor(min(y0[i], y1[i], y2[i]))))
            by1 = min(H - 1, int(math.ceil(max(y0[i], y1[i], y2[i]))))
            if bx1 < bx0 or by1 < by0:
                continue
            gx, gy = np.meshgrid(np.arange(bx0, bx1 + 1) + 0.5, np.arange(by0, by1 + 1) + 0.5)
            w0 = ((x1[i] - gx) * (y2[i] - gy) - (x2[i] - gx) * (y1[i] - gy)) / area
            w1 = ((x2[i] - gx) * (y0[i] - gy) - (x0[i] - gx) * (y2[i] - gy)) / area
            w2 = 1.0 - w0 - w1
            inside = (w0 >= -1e-4) & (w1 >= -1e-4) & (w2 >= -1e-4)
            if not inside.any():
                continue
            zz = w0 * z0[i] + w1 * z1[i] + w2 * z2[i]
            sub_z = zbuf[by0:by1 + 1, bx0:bx1 + 1]
            upd = inside & (zz > sub_z)
            if upd.any():
                sub_z[upd] = zz[upd]
                img[by0:by1 + 1, bx0:bx1 + 1][upd] = fcols[i]

    pil = Image.fromarray(img)
    draw = ImageDraw.Draw(pil)
    try:
        font = ImageFont.truetype("arialbd.ttf", 22)
    except Exception:
        font = ImageFont.load_default()
    draw.text((28, 18), title, fill=(30, 30, 30), font=font)
    pil.save(out_path)


def render_lfoot_cross_section_diagram(out_path: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import matplotlib.patches as patches

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.2), dpi=150)
    fig.patch.set_facecolor("#f8f6f1")

    # Left subplot: Y-Z cross-section at X = 93.8 mm (S3 VOL- button plane)
    ax1.set_title("Cross-Section at X = 93.8 mm (S3 VOL- L-Foot Plunger)", fontweight="bold")
    # PCB
    ax1.add_patch(patches.Rectangle((0, -1.6), 79.38, 1.6, facecolor="#1f7a3e", edgecolor="black", label="PCB (1.6 mm)"))
    # S3 switch
    ax1.add_patch(patches.Rectangle((13.5, 0.0), 3.0, 2.4, facecolor="#f1f5f9", edgecolor="black", label="S3 VOL- Switch (Z=2.4)"))
    # Cast heatsink
    ax1.add_patch(patches.Rectangle((9.3, 8.0), 47.6, 6.5, facecolor="#94a3b8", edgecolor="black", label="Cast Heatsink (Z=8.0..14.5)"))
    # Top C64C shell profile (Y=-5.5..35)
    ax1.add_patch(patches.Rectangle((-5.5, 10.5), 2.6, 6.5, facecolor="#dcd6c4", edgecolor="black"))
    ax1.add_patch(patches.Rectangle((-2.9, 17.8), 11.2, 2.8, facecolor="#dcd6c4", edgecolor="black", label="C64C Top Shell"))
    # Keywell & chimney at Y=5.3
    ax1.add_patch(patches.Rectangle((5.3 - 3.15, 9.0), 1.0, 9.0, facecolor="#dcd6c4", edgecolor="black"))
    ax1.add_patch(patches.Rectangle((5.3 + 2.15, 9.0), 1.0, 9.0, facecolor="#dcd6c4", edgecolor="black"))
    # L-foot Plunger & Cap
    ax1.add_patch(patches.Rectangle((5.3 - 1.8, 3.2), 3.6, 15.5, facecolor="#5c4033", edgecolor="black", label="Captive Stem + Keycap"))
    ax1.add_patch(patches.Rectangle((5.3 - 1.8, 3.2), 11.4, 3.0, facecolor="#5c4033", edgecolor="black"))
    ax1.add_patch(patches.Circle((15.0, 2.95), 0.35, facecolor="#ea580c", edgecolor="black"))
    ax1.add_patch(patches.Rectangle((13.3, 2.65), 3.4, 0.55, facecolor="#5c4033", edgecolor="black"))
    ax1.add_patch(patches.Rectangle((5.3 - 3.6, 18.7), 7.2, 3.1, facecolor="#4a3326", edgecolor="black"))
    # Clear annotations
    ax1.annotate("1.8 mm air gap\nunder heatsink", xy=(12.5, 7.1), xytext=(22, 5.2),
                 arrowprops=dict(arrowstyle="->"), fontsize=8.5, fontweight="bold")
    ax1.annotate("0.25 mm idle gap\n(0.70 mm hard stop)", xy=(15.0, 2.55), xytext=(22, 1.2),
                 arrowprops=dict(arrowstyle="->"), fontsize=8.5, fontweight="bold")
    ax1.set_xlim(-8, 36)
    ax1.set_ylim(-5, 25)
    ax1.set_xlabel("Y from Front PCB Edge (mm)")
    ax1.set_ylabel("Z Height Above PCB Top (mm)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper right", fontsize=7.5)

    # Right subplot: Top XY clearance map showing PCB + HS + 3 L-foot keys + Screw Pillars
    ax2.set_title("Top-Down Layout & Mechanical Clearances (mm)", fontweight="bold")
    ax2.add_patch(patches.Rectangle((X_MIN, Y_MIN), CASE_L, CASE_W, facecolor="#e8e2d0", edgecolor="#333", lw=2, label="Outer C64C Shell (194.5x90.5)"))
    ax2.add_patch(patches.Rectangle((0, 0), PCB_L, PCB_W, facecolor="#1f7a3e", alpha=0.85, edgecolor="black", label="SP8096 PCB (158.75x79.38)"))
    ax2.add_patch(patches.Rectangle((2.2, 9.3), 150.3, 33.7, facecolor="#cbd5e1", alpha=0.75, edgecolor="#475569", label="Cast Heatsink + Tab"))
    ax2.add_patch(patches.Rectangle((2.2, 42.5), 119.8, 14.4, facecolor="#cbd5e1", alpha=0.75, edgecolor="#475569"))
    ax2.add_patch(patches.Rectangle((-15.5, 33.3), 17.7, 15.8, facecolor="#cbd5e1", alpha=0.75, edgecolor="#475569"))
    ax2.add_patch(patches.Rectangle((152.0, 8.5), 13.5, 63.0, facecolor="#1e293b", alpha=0.8, edgecolor="black", label="PoE+ Vertical Board"))
    for px, py in SCREW_PILLARS:
        ax2.add_patch(patches.Circle((px, py), PILLAR_R, facecolor="#991b1b", alpha=0.75, edgecolor="black"))
    for lbl, sx, sy in SWITCHES:
        ax2.add_patch(patches.Rectangle((sx - 2.85, STEM_Y - 3.7), 5.7, 7.4, facecolor="#4a3326", edgecolor="black"))
        ax2.add_patch(patches.Rectangle((sx - 1.5, STEM_Y), 3.0, 10.5, facecolor="#78350f", alpha=0.65, edgecolor="black"))
        ax2.add_patch(patches.Circle((sx, sy), 1.6, facecolor="#f8fafc", edgecolor="black"))
    ax2.set_xlim(X_MIN - 4, X_MAX + 4)
    ax2.set_ylim(Y_MIN - 4, Y_MAX + 4)
    ax2.set_aspect("equal")
    ax2.set_xlabel("X (mm)")
    ax2.set_ylabel("Y (mm)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="lower right", fontsize=7.5)

    plt.tight_layout()
    plt.savefig(out_path, dpi=150)
    plt.close(fig)


def main():
    print("Building Variation D2 (1986 C64C Wedge) STLs for Anycubic Photon Mono M7...")
    fit_jig = build_fit_check_jig()
    bottom = build_bottom_tray()
    top = build_top_wedge()
    keys = build_3key_cluster()
    led_badge = build_led_and_badge()

    tm_jig = export_stl(fit_jig, "00_fit_check_tray_and_3key_jig.stl", expect_bodies=1)
    tm_bot = export_stl(bottom, "01_c64c_d2_bottom_tray.stl", expect_bodies=1)
    tm_top = export_stl(top, "02_c64c_d2_top_wedge_shell.stl", expect_bodies=1)
    tm_keys = export_stl(keys, "03_c64c_d2_3key_stems_and_caps.stl", expect_bodies=1)
    tm_led = export_stl(led_badge, "04_c64c_d2_led_lightpipe_and_badge.stl", expect_bodies=1)

    # Numeric clearance assertions
    assert LFOOT_TOP_Z < HEATSINK_UNDERSIDE_Z - 1.5, "L-foot must clear heatsink underside by >=1.5mm!"
    assert CONTACT_PAD_Z > SWITCH_TOP_Z + 0.1, "Idle contact pad must not depress switch!"
    print(f"[CLEARANCE OK] Heatsink underside={HEATSINK_UNDERSIDE_Z}mm | L-foot top={LFOOT_TOP_Z}mm (gap={HEATSINK_UNDERSIDE_Z-LFOOT_TOP_Z:.2f}mm)")
    print(f"[CLEARANCE OK] Switch nub={SWITCH_TOP_Z}mm | Idle pad={CONTACT_PAD_Z}mm (pretravel={CONTACT_PAD_Z-SWITCH_TOP_Z:.2f}mm, max stroke={KEY_STROKE}mm)")

    # Assemble digital visual twin (put PCB, heatsink, top shell, bottom shell, caps, badge in place!)
    pcb_m, ports_m, hs_m = build_mock_pcb_and_heatsink()
    tm_pcb = manifold_to_trimesh(pcb_m)
    tm_ports = manifold_to_trimesh(ports_m)
    tm_hs = manifold_to_trimesh(hs_m)

    # Assembled keycaps + LED sitting on top shell for hero render
    assembled_caps = union_all([
        box(sx - KEY_CAP_W/2, sx + KEY_CAP_W/2, STEM_Y - KEY_CAP_D/2, STEM_Y + KEY_CAP_D/2, 19.2, 22.2)
        for _, sx, _ in SWITCHES
    ])
    assembled_badge = box(BADGE_X0 + 0.25, BADGE_X1 - 0.25, BADGE_Y0 + 0.25, BADGE_Y1 - 0.25, 20.0, 20.85)
    assembled_led = box(LED_X - LED_W/2 + 0.25, LED_X + LED_W/2 - 0.25, LED_Y - LED_D/2 + 0.25, LED_Y + LED_D/2 - 0.25, 17.5, 20.8)

    hero_scene = [
        (tm_bot, (0.29, 0.22, 0.18)),          # Dark espresso lower tray
        (tm_top, (0.87, 0.84, 0.76)),          # Warm C64C cream upper wedge
        (tm_ports, (0.72, 0.75, 0.78)),        # Metallic port shields
        (manifold_to_trimesh(assembled_caps), (0.30, 0.20, 0.15)),  # C64 keycaps
        (manifold_to_trimesh(assembled_badge), (0.20, 0.20, 0.22)), # Dark badge plate
        (manifold_to_trimesh(assembled_led), (0.90, 0.15, 0.15)),   # Red LED jewel
    ]

    save_shaded_preview(hero_scene, elev=26, azim=-115, out_path=PREV_DIR / "preview_d2_assembled_hero.png",
                        title="Variation D2 (1986 C64C Wedge) - Front 3/4 Hero View")
    save_shaded_preview(hero_scene, elev=26, azim=65, out_path=PREV_DIR / "preview_d2_rear_io.png",
                        title="Variation D2 (1986 C64C Wedge) - Rear 7-Port I/O Alignment")
    save_shaded_preview([(tm_jig, (0.24, 0.56, 0.70)), (tm_pcb, (0.12, 0.48, 0.24)), (tm_ports, (0.72, 0.75, 0.78))],
                        elev=38, azim=-115, out_path=PREV_DIR / "preview_00_fit_check_plate.png",
                        title="00 Fast Photon Mono M7 Fit-Check Jig + PCB Test Fit")
    render_lfoot_cross_section_diagram(PREV_DIR / "preview_d2_lfoot_cross_section.png")
    print("Generated all 4 visual previews in", PREV_DIR)


if __name__ == "__main__":
    main()
