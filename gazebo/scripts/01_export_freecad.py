# -*- coding: utf-8 -*-
"""01_export_freecad.py - Sfika 7'' -> donnees pour Gazebo (a lancer avec FreeCADCmd, voir regenerer.ps1).

Lit le script parametrique du drone (source de verite), decoupe chaque configuration en liens Gazebo
(corps, 4 rotors, tete camera), calcule masse / centre de gravite / tenseur d'inertie de chaque lien,
exporte les maillages visuels et ecrit donnees/liens_<cfg>.json.

Rien n'est ecrit dans le dossier du modele 3D.

Methode des masses : identique a mass_report() du script source (masse de MASS, sinon volume x densite ;
centre de gravite de chaque forme), plus l'inertie propre de chaque solide (densite uniforme) et Huygens.

Reperes : FreeCAD X droite, Y avant, Z haut (mm). Gazebo x avant, y gauche, z haut (m) :
x_gz = y_fc ; y_gz = -x_fc ; z_gz = z_fc. Meme origine pour base_link.
"""
import os, sys, json, math, re, ast, hashlib, time
import FreeCAD as App, Part, Mesh, MeshPart

# ------------------------------------------------------------------ chemins
GZ = os.environ.get("SFIKA7_GAZEBO_DIR") or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.environ.get("SFIKA7_SRC") or os.path.join(os.path.dirname(GZ), "v0.9", "sfika7_v09.py")
CTRL = os.environ.get("SFIKA7_CONTROLES") or os.path.join(os.path.dirname(SRC), "controles_v0.9.json")
DATA = os.path.join(GZ, "donnees")
CFGS = ("reco", "olpha")

# ------------------------------------------------------------------ hypotheses (ecrites dans le README)
PART_TOURNANTE_MOTEUR = 0.45   # part de la masse du moteur qui tourne (cloche, aimants, arbre). NON PUBLIE : hypothese.
DEFL = dict(defaut=(0.15, 0.5), fin=(0.30, 0.8))   # tessellation (fleche mm, angle rad) ; "fin" = visserie et cables
SANS_VISUEL = ("Volume_", "Fiche_USB_controleur")  # volumes a garder libres : ni masse ni dessin
ROTOR_PARTS = ("Helices_x4", "Ecrous_helices_M5", "Moteurs_x4")

# ------------------------------------------------------------------ petite algebre 3x3
def v3(p):
    return [float(p.x), float(p.y), float(p.z)]


def huygens(m, d):
    """Terme de transport : m * (|d|^2 I - d d^T)."""
    d2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2]
    return [[m * ((d2 if i == j else 0.0) - d[i] * d[j]) for j in range(3)] for i in range(3)]


def madd(a, b):
    return [[a[i][j] + b[i][j] for j in range(3)] for i in range(3)]


def mscale(a, k):
    return [[a[i][j] * k for j in range(3)] for i in range(3)]


ZERO = [[0.0] * 3 for _ in range(3)]
R_GZ = [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]      # gz = R_GZ . fc


def to_gz(p):
    return [p[1], -p[0], p[2]]


def rot_inertia(I):
    """I_gz = R I R^T."""
    RI = [[sum(R_GZ[i][k] * I[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return [[sum(RI[i][k] * R_GZ[j][k] for k in range(3)) for j in range(3)] for i in range(3)]


def solid_props(shape):
    """Volume (mm3), centre de gravite (mm), inertie au centre de gravite pour une densite de 1 (mm5)."""
    sols = shape.Solids
    if not sols:
        return None
    items = []
    for so in sols:
        v = abs(so.Volume)
        if v <= 1e-9:
            continue
        m = so.MatrixOfInertia
        I = [[m.A11, m.A12, m.A13], [m.A21, m.A22, m.A23], [m.A31, m.A32, m.A33]]
        if so.Volume < 0:
            I = mscale(I, -1.0)
        items.append((v, v3(so.CenterOfMass), I))
    if not items:
        return None
    return combine(items)


def combine(items):
    """items = [(masse, cg, inertie au cg)] -> (masse, cg, inertie au cg) de l'ensemble."""
    M = sum(m for m, c, I in items)
    if M <= 0:
        return 0.0, [0.0, 0.0, 0.0], ZERO
    C = [sum(m * c[k] for m, c, I in items) / M for k in range(3)]
    T = ZERO
    for m, c, I in items:
        T = madd(T, madd(I, huygens(m, [c[k] - C[k] for k in range(3)])))
    return M, C, T


def self_test():
    """Verifie que MatrixOfInertia est bien exprimee au centre de gravite, densite 1."""
    a, b, c = 10.0, 20.0, 30.0
    s = Part.makeBox(a, b, c, App.Vector(100, -50, 7))
    V, C, I = solid_props(s)
    ref = [V * (b * b + c * c) / 12.0, V * (a * a + c * c) / 12.0, V * (a * a + b * b) / 12.0]
    err = max(abs(I[k][k] - ref[k]) / ref[k] for k in range(3))
    assert err < 1e-6 and abs(C[0] - 105.0) < 1e-6, "MatrixOfInertia : convention inattendue (%g)" % err


# ------------------------------------------------------------------ source du modele
def load_source():
    txt = open(SRC, encoding="utf-8").read()
    G = {"__name__": "sfika7_source"}
    exec(compile(txt, SRC, "exec"), G)
    m = re.search(r"^\s*mob\s*=\s*(\(.*?\))\s*$", txt, re.M)          # liste des pieces qui tournent avec le servo (sweep_camera)
    if not m:
        raise RuntimeError("liste 'mob' introuvable dans sweep_camera() : le script source a change")
    G["_MOB"] = tuple(ast.literal_eval(m.group(1)))
    G["_SHA"] = hashlib.sha256(txt.encode("utf-8")).hexdigest()[:12]
    return G


def part_mass(G, n, s):
    """Meme regle que mass_report()."""
    m = G["MASS"].get(n)
    if m is None:
        if n in G["REG"]:
            m = s.Volume / 1000.0 * G["DENS"][G["REG"][n].get("mat", "acier")]
        elif n in G["PRINTED"]:
            m = s.Volume / 1000.0 * G["K_PRINT"]
        else:
            m = 0.0
    return m


def children(s):
    try:
        ch = list(s.SubShapes)
    except Exception:
        ch = list(s.childShapes())
    return ch


def rotor_index(x, y):
    """Ordre ArduPilot quad X : 0 = avant droit (M1), 1 = arriere gauche (M2), 2 = avant gauche (M3), 3 = arriere droit (M4)."""
    return {(True, True): 0, (False, False): 1, (False, True): 2, (True, False): 3}[(x > 0, y > 0)]


SPIN = {0: 1, 1: 1, 2: -1, 3: -1}        # +1 = antihoraire vu de dessus (M1, M2), -1 = horaire (M3, M4)


def mesh_of(shapes, origin_fc, fine):
    """Maillage des formes, exprime dans le repere du lien (axes Gazebo, metres)."""
    d, a = DEFL["fin" if fine else "defaut"]
    me = Mesh.Mesh()
    for s in shapes:
        try:
            me.addMesh(MeshPart.meshFromShape(Shape=s, LinearDeflection=d, AngularDeflection=a, Relative=False))
        except Exception as e:
            print("  ! maillage impossible :", e)
    ox, oy, oz = origin_fc; k = 0.001
    me.transform(App.Matrix(0, k, 0, -oy * k, -k, 0, 0, ox * k, 0, 0, k, -oz * k, 0, 0, 0, 1))
    return me


def bbox_box(shapes, origin_fc, name):
    """Boite englobante alignee sur les axes -> collision 'box' dans le repere du lien."""
    b = App.BoundBox()
    for s in shapes:
        b.add(s.BoundBox)
    c = [(b.XMin + b.XMax) / 2.0 - origin_fc[0], (b.YMin + b.YMax) / 2.0 - origin_fc[1], (b.ZMin + b.ZMax) / 2.0 - origin_fc[2]]
    cg = to_gz(c)
    return dict(name=name, size=[round(b.YLength * 1e-3, 5), round(b.XLength * 1e-3, 5), round(b.ZLength * 1e-3, 5)],
                pose=[round(cg[0] * 1e-3, 5), round(cg[1] * 1e-3, 5), round(cg[2] * 1e-3, 5), 0.0, 0.0, 0.0])


def oriented_box(cx, cy, z0, z1, L, w, ang_deg, name):
    """Boite orientee (L le long de la direction ang_deg dans le plan XY FreeCAD) -> repere Gazebo de base_link."""
    c = to_gz([cx, cy, (z0 + z1) / 2.0])
    return dict(name=name, size=[round(L * 1e-3, 5), round(w * 1e-3, 5), round((z1 - z0) * 1e-3, 5)],
                pose=[round(c[0] * 1e-3, 5), round(c[1] * 1e-3, 5), round(c[2] * 1e-3, 5), 0.0, 0.0, round(math.radians(ang_deg - 90.0), 6)])


def polygon_area(pts):
    return abs(sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1] for i in range(len(pts)))) / 2.0


# ------------------------------------------------------------------ une configuration
def export_cfg(G, cfg, ctrl):
    P = G["P"]; MOB = G["_MOB"]
    tilt_dessin = float(P["cam_tilt"])

    # --- controle 1 : mass_report a l'inclinaison du dessin = controles_v0.9.json
    S30 = G["build"](cfg)
    rows, M30, cg30, miss = G["mass_report"](S30)
    ref = ctrl.get(cfg, {})
    ecarts = []
    refm = dict((n, m) for n, m in ref.get("masses", []))
    for n, m in rows:
        if n in refm and abs(refm[n] - m) > 0.05:
            ecarts.append((n, m, refm[n]))
    for n in refm:
        if n not in dict(rows):
            ecarts.append((n, None, refm[n]))

    # --- geometrie d'export : tete a 0 degre (camera horizontale) = zero de l'articulation
    P["cam_tilt"] = 0.0
    try:
        S = G["build"](cfg)
        piv = [0.0, float(P["cam_y"]), float(P["cam_z"])]
        zprop = float(P["prop_z0"]) + 3.4                                # plan moyen des pales (27,6 a 29,2 avec prop_z0 = 25)
        origin = {"base_link": [0.0, 0.0, 0.0], "cam_head": piv}
        for (mx, my) in G["MOT"]:
            origin["rotor_%d" % rotor_index(mx, my)] = [mx, my, zprop]

        acc = dict((l, []) for l in origin)          # lien -> [(m, cg, I)]
        vis = {}                                     # (lien, couleur) -> [(forme, fin)]
        parts = []                                   # tracabilite piece par piece
        head_shapes = []

        def add_vis(link, n, shape):
            if n.startswith(SANS_VISUEL):
                return
            key = G["ckey"](n); fine = (n in G["REG"]) or key == "cable"
            vis.setdefault((link, key), []).append((shape, fine))

        for n, s in S.items():
            if n in G["SKIP_MASS"]:
                continue
            m = part_mass(G, n, s)
            if n in ROTOR_PARTS:
                ch = children(s)
                assert len(ch) == 4, "%s : 4 sous-formes attendues, %d trouvees" % (n, len(ch))
                for c in ch:
                    pr = solid_props(c); V, C, I = pr
                    i = rotor_index(C[0], C[1]); link = "rotor_%d" % i; mi = m / 4.0
                    I = mscale(I, mi / V)
                    if n == "Moteurs_x4":
                        a = PART_TOURNANTE_MOTEUR      # meme repartition spatiale pour les deux parts : le centre de gravite du moteur est conserve
                        acc[link].append((a * mi, C, mscale(I, a)))
                        acc["base_link"].append(((1 - a) * mi, C, mscale(I, 1 - a)))
                        parts.append((n + "[%d] part tournante" % i, link, round(a * mi, 3)))
                        parts.append((n + "[%d] part fixe" % i, "base_link", round((1 - a) * mi, 3)))
                        zsplit = float(P["t_arm"]) + 6.2          # dessin : embase jusqu'a t_arm + 6, cloche a partir de t_arm + 6,5
                        for so in c.Solids:
                            add_vis(link if so.BoundBox.ZMin > zsplit else "base_link", n, so)
                    else:
                        acc[link].append((mi, C, I))
                        parts.append((n + "[%d]" % i, link, round(mi, 3)))
                        add_vis(link, n, c)
                continue
            link = "cam_head" if n.startswith(MOB) else "base_link"
            if link == "cam_head":
                head_shapes.append(s)
            pr = solid_props(s)
            cgs = None
            try:
                cgs = v3(s.CenterOfGravity)
            except Exception:
                pass
            if pr is None:                                               # pas de solide : masse ponctuelle
                c0 = cgs or v3(s.BoundBox.Center)
                if m > 0:
                    acc[link].append((m, c0, ZERO))
            else:
                V, C, I = pr
                if cgs is not None and max(abs(cgs[k] - C[k]) for k in range(3)) > 0.05:
                    print("  ! %s : centre de gravite FreeCAD %s different de la somme des solides %s (on garde FreeCAD)" % (n, cgs, C))
                    I = madd(I, huygens(V, [cgs[k] - C[k] for k in range(3)])); C = cgs
                if m > 0:
                    acc[link].append((m, C, mscale(I, m / V)))
            parts.append((n, link, round(m, 3)))
            add_vis(link, n, s)
        for n, m, c in G["EXTRA"]:                                       # postes sans forme (faisceau) : masse ponctuelle
            acc["base_link"].append((float(m), [float(x) for x in c], ZERO)); parts.append((n, "base_link", float(m)))

        # --- liens : masse (kg), centre de gravite (m, repere du lien), inertie (kg.m2, axes Gazebo, au centre de gravite)
        links = {}; allitems = []
        for link, items in acc.items():
            M, C, I = combine(items)
            allitems.append((M, C, I))
            o = origin[link]; cg = to_gz([C[k] - o[k] for k in range(3)]); Ig = rot_inertia(I)
            links[link] = dict(origin=[round(x * 1e-3, 6) for x in to_gz(o)], mass=round(M * 1e-3, 7),
                               cg=[round(x * 1e-3, 7) for x in cg],
                               inertia=dict(ixx=Ig[0][0] * 1e-9, iyy=Ig[1][1] * 1e-9, izz=Ig[2][2] * 1e-9, ixy=Ig[0][1] * 1e-9, ixz=Ig[0][2] * 1e-9, iyz=Ig[1][2] * 1e-9),
                               visuals=[])
            if link.startswith("rotor_"):
                links[link]["spin"] = SPIN[int(link[-1])]
        Mtot, Ctot, Itot = combine(allitems)
        rows0, M0, cg0, _ = G["mass_report"](S)

        # centre de gravite de l'ensemble avec la tete remise a l'inclinaison du dessin (controle contre le JSON)
        Mh, Ch, _ = combine(acc["cam_head"])
        a = math.radians(-tilt_dessin); dy, dz = Ch[1] - piv[1], Ch[2] - piv[2]
        Ch30 = [Ch[0], piv[1] + dy * math.cos(a) - dz * math.sin(a), piv[2] + dy * math.sin(a) + dz * math.cos(a)]
        Mo = Mtot - Mh
        Co = [(Mtot * Ctot[k] - Mh * Ch[k]) / Mo for k in range(3)]
        Cre = [(Mo * Co[k] + Mh * Ch30[k]) / Mtot for k in range(3)]

        # --- maillages
        mdir = os.path.join(GZ, "models", "sfika7_" + cfg, "meshes"); os.makedirs(mdir, exist_ok=True)
        for f in os.listdir(mdir):
            if f.endswith(".stl"):
                os.remove(os.path.join(mdir, f))
        ntri = 0
        for (link, key), lst in sorted(vis.items()):
            me = Mesh.Mesh()
            for fine in (False, True):
                sh = [s for s, f in lst if f == fine]
                if sh:
                    me.addMesh(mesh_of(sh, origin[link], fine))
            if me.CountFacets == 0:
                continue
            fn = "%s_%s.stl" % (link, key); me.write(os.path.join(mdir, fn))
            links[link]["visuals"].append(dict(file=fn, couleur=[round(x, 3) for x in G["COL"][key]], triangles=me.CountFacets))
            ntri += me.CountFacets

        # --- collisions en formes simples
        col = {"base_link": [], "cam_head": []}
        def grp(pre):
            return [s for n, s in S.items() if n.startswith(pre)]
        col["base_link"].append(bbox_box(grp(("Chassis_plaque", "Chassis_entretoises")), origin["base_link"], "chassis"))
        col["base_link"].append(bbox_box(grp(("Batterie",)), origin["base_link"], "batterie"))
        col["base_link"].append(bbox_box(grp(("Raspberry", "AI_HAT", "Active_Cooler", "Carter_ventral")), origin["base_link"], "ventre"))
        col["base_link"].append(bbox_box(grp(("GPS_",)), origin["base_link"], "gps"))
        ta = float(P["t_arm"]); L = float(P["leg_len"]); sw = float(P["leg_sw"]); bt = float(P["leg_t"])
        for (mx, my) in G["MOT"]:
            i = rotor_index(mx, my); sx = 1 if mx > 0 else -1; sy = 1 if my > 0 else -1
            ang = G["arm_angle"](sx, sy); ar = math.radians(ang)
            ix, iy = sx * 12.0, sy * 12.0; La = math.hypot(mx - ix, my - iy)
            col["base_link"].append(oriented_box((ix + mx) / 2.0, (iy + my) / 2.0, 0.0, ta, La + float(P["pad_r"]), float(P["arm_w"]), ang, "bras_%d" % i))
            lx, ly = mx - float(P["leg_d"]) * math.cos(ar), my - float(P["leg_d"]) * math.sin(ar)
            yc = -sw / 2.0 + bt / 2.0                                   # la lame du pied est decalee dans le repere du pied (voir leg_local)
            cx, cy = lx - yc * math.sin(ar), ly + yc * math.cos(ar)
            col["base_link"].append(oriented_box(cx, cy, -L, 0.0, 20.0, bt, ang, "pied_%d" % i))
        col["cam_head"].append(bbox_box(head_shapes, piv, "tete"))
        zsol = min(s.BoundBox.ZMin for n, s in S.items() if n.startswith("Pieds_"))

        # --- reperes des capteurs (repere du lien, axes Gazebo, metres)
        ys, zs, r = float(P["cam_y"]), float(P["cam_z"]), float(P["cam_r"])
        mtf = (cfg == "reco" and P["reco_module"] == "mtf")
        xk = float(G["cam_xc"](mtf))
        frames = dict(pivot=[round(x * 1e-3, 6) for x in to_gz(piv)],
                      camera=[round(x * 1e-3, 6) for x in to_gz([xk, r + 5.4 + 5.5, 0.0])],       # bout de l'objectif, dans l'axe de visee
                      sol_z=round(zsol * 1e-3, 6), tilt_dessin_deg=tilt_dessin)
        if mtf:
            frames["tof"] = [round(x * 1e-3, 6) for x in to_gz([float(G["mtf_xc"]()), r + 2.4 + 0.3 + float(P["mtf_d"]), 0.0])]   # centre de la face avant
        fc = S.get("Controleur_H743")
        if fc is not None:
            frames["imu"] = [round(x * 1e-3, 6) for x in to_gz(v3(fc.BoundBox.Center))]
        blade_pts = [(6, -6), (28, -10), (62, -9), (86, -4), (88.9, 0), (84, 4), (58, 7), (26, 7), (6, 5)]     # contour dessine d'une pale (blade())

        out = dict(
            cfg=cfg, genere_le=time.strftime("%Y-%m-%d %H:%M"), source=dict(script=SRC, sha256=G["_SHA"], controles=CTRL),
            hypotheses=dict(part_tournante_moteur=PART_TOURNANTE_MOTEUR),
            controle=dict(
                masse_g=round(Mtot, 2), masse_json_g=ref.get("masse_en_vol_g"), masse_mass_report_g=M30,
                cg_tete_dessin_mm=[round(x, 2) for x in Cre], cg_json_mm=ref.get("cg_mm"), cg_mass_report_mm=list(cg30),
                cg_tete_0deg_mm=[round(x, 2) for x in Ctot], cg_mass_report_0deg_mm=list(cg0),
                pieces_en_ecart=ecarts, pieces_sans_masse=miss, masse_tete_g=round(Mh, 2),
                inertie_totale_cg_kgm2=dict(zip(("ixx", "iyy", "izz"), [rot_inertia(Itot)[k][k] * 1e-9 for k in range(3)]))),
            links=links, collisions=col, frames=frames,
            helice=dict(rayon=float(P["prop_r"]) * 1e-3, pales=3, aire_pale_m2=round(polygon_area(blade_pts) * 1e-6, 7), z_plan=round(zprop * 1e-3, 5)),
            pieces=parts, triangles=ntri)
        with open(os.path.join(DATA, "liens_%s.json" % cfg), "w", encoding="utf-8") as f:
            json.dump(out, f, indent=1, ensure_ascii=False)
        return out
    finally:
        P["cam_tilt"] = tilt_dessin


JOURNAL = []


def log(*a):
    """FreeCADCmd n'affiche pas toujours les print() sous Windows : tout est aussi ecrit dans donnees/export.log."""
    s = " ".join(str(x) for x in a); JOURNAL.append(s); print(s)


def main():
    os.makedirs(DATA, exist_ok=True)
    self_test()
    G = load_source()
    ctrl = json.load(open(CTRL, encoding="utf-8")) if os.path.isfile(CTRL) else {}
    log("source :", SRC, "(sha256 %s)" % G["_SHA"])
    ok = True
    for cfg in CFGS:
        o = export_cfg(G, cfg, ctrl); c = o["controle"]
        log("[%s] masse %.1f g (controles %s) | CG tete au dessin %s (controles %s) | tete %.1f g | %d triangles | pieces en ecart : %d"
            % (cfg, c["masse_g"], c["masse_json_g"], c["cg_tete_dessin_mm"], c["cg_json_mm"], c["masse_tete_g"], o["triangles"], len(c["pieces_en_ecart"])))
        for l, d in sorted(o["links"].items()):
            log("   %-10s %8.2f g  cg %s mm  %d maillages" % (l, d["mass"] * 1e3, [round(x * 1e3, 1) for x in d["cg"]], len(d["visuals"])))
        if c["masse_json_g"] is not None:                    # le modele 3D a change sans que controles_*.json soit refait ?
            dm = abs(c["masse_g"] - c["masse_json_g"]); dc = max(abs(a - b) for a, b in zip(c["cg_tete_dessin_mm"], c["cg_json_mm"]))
            if dm > 0.1 or dc > 0.1 or c["pieces_en_ecart"]:
                ok = False; log("   ! ECART avec le fichier de controles : masse %.2f g, centre de gravite %.2f mm" % (dm, dc))
    log("EXPORT_OK" if ok else "EXPORT_OK_AVEC_ECARTS")


try:
    main()
except Exception:
    import traceback
    JOURNAL.append(traceback.format_exc()); JOURNAL.append("EXPORT_ECHEC")
    traceback.print_exc()
finally:
    os.makedirs(DATA, exist_ok=True)
    with open(os.path.join(DATA, "export.log"), "w", encoding="utf-8") as _f:
        _f.write("\n".join(JOURNAL) + "\n")
