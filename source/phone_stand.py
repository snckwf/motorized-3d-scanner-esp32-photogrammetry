# -*- coding: utf-8 -*-
"""Phone stand for the motorized 3D scanner - parametric CadQuery model (Massimiliano Sandrin, eMGi.it, MIT licence).
Arch with three stops (15, 35, 60 degrees) on a slide that runs on two rails.

Usage:  python phone_stand.py       (needs motorized_3d_scanner.py and stand_pose.py in the same folder)
Output: build/stl/stand_*.stl (already oriented for printing), build/step/stand_*.step, build/step/phone_stand_assembly.step

Reference (mm): table coordinates, z = 0 is the table, x across, y = minus the distance from the turntable axis.
Carriage and head are in the plane of the arch. x > 0 is the right side. The comments in the code are in Italian.
"""
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cadquery as cq

from stand_pose import ANGOLI, HC, PIV, RL, corsa, inclina, matrice
from motorized_3d_scanner import cil, cono, scat, vite_svasata

# ============================================================ PARAMETRI (mm)
QUI = Path(__file__).resolve().parent / "build"
DIR_STL, DIR_STEP = QUI / "stl", QUI / "step"
DIR_BREP = QUI / "brep"                 # file di passaggio tra i processi
toll_mesh, toll_ang = 0.03, 0.12
# --- viti
m3_foro, m3_pilota, m3_svas, m3_testa = 3.4, 2.5, 6.6, 6.0
m3_dado_ch, m3_dado_h = 5.7, 2.4                # sede del dado M3 (chiave 5,5 + gioco)
m4_foro, m4_dado_ch, m4_dado_h = 4.4, 7.25, 3.4  # foro e sede del dado M4 (chiave 7, alto 3,2)
m4_l, m4_testa_h = 25.0, 2.8                    # tutte le viti dei pomelli: M4x25 testa esagonale
aff = 0.35                                      # la testa svasata resta sotto la superficie
# --- arco (due fianchi uguali e contrari, sezione arc_t x (ro - ri))
ri, ro, rm = 645.0, 689.0, 667.0
arc_z0, arc_t, arc_sm = 90.0, 12.0, 4.0         # faccia interna, spessore, smusso a 45 gradi che guida il pattino
gradi_giunti = [3.2, 23.09, 43.09, 61.6]        # estremi dei tre tratti (mai sopra una tacca)
key_l, key_r, key_g = 6.0, 9.0, 0.2             # incastro tra i tratti: sporgenza, mezza larghezza, gioco
inc_testa = 3.0                                 # le teste M3x16 dell'arco sono incassate
tr_r, tr_tv = (657.0, 677.0), 22.0              # viti delle traverse: raggi e distanza dal giunto
# --- scatti
dente_t = -95.0                                 # posizione del dente rispetto all'obiettivo (lungo la tangente)
dente_w, dente_p, tacca_p = 12.0, 3.2, 3.6      # larghezza, sporgenza nell'arco, profondita' della tacca
passo_cric = 2.5                                # passo del cricchetto (gradi)
# --- pattino
pat_g, pat_gz, pat_t, pat_lato, pat_z = 0.4, 0.4, 8.0, 5.0, 87.0    # gioco radiale, gioco faccia, parete esterna, sponde, fine labbri
pat_t0, pat_t1 = -125.0, -5.0                   # estensione lungo l'arco
lin_t, lin_w, lin_r, lin_f, lin_g = 3.0, 13.0, -45.0, -118.0, 1.0   # linguetta: spessore, larghezza, radice, punta, fessura
bot_t, pom_t = -108.0, -25.0                    # bottone della linguetta, pomello di blocco
bra_t, bra_w = 10.0, 16.0                       # braccio che porta la testa: spessore, mezza larghezza
# --- testa e pinza
pia_r0, pia_t, pia_x = 579.0, 8.0, 100.0        # piastra: faccia verso l'oggetto, spessore, mezza larghezza
pia_y0, pia_y1 = -120.0, -26.0
ore_t = 8.0                                     # orecchie del perno
slot_y, slot_x, slot_y0 = -38.0, 80.0, -112.0   # asola orizzontale (telefono in orizzontale) e verticale
gu_t, gu_w, gu_ch, gu_h = 4.0, 23.0, 15.0, 6.5  # guida della pinza: fondo, mezza larghezza, mezzo canale, altezza sponde
mo_t, mo_w = 7.0, 14.7                          # ganascia mobile: spessore, mezza larghezza
gan_l, gan_s0, gan_s1 = 90.0, 10.0, 84.0        # lunghezza e asola delle ganasce
gan_t, gan_h, gan_lab = 8.0, 28.0, 4.0          # parete della ganascia, altezza sopra il fondo della guida, labbro
pad_w, pad_l, pad_t, pad_pe = 8.0, 14.0, 2.0, 3.1
# --- pomello, bottone
pom_d, pom_h, pom_sotto = 26.0, 11.0, 6.0       # plastica sotto la testa della vite
# --- slitta
sl_x, sl_u0, sl_u1, sl_t = 124.0, 500.0, 740.0, 5.0
sl_rib0, sl_rib1, sl_rib_h = 82.0, 90.0, 40.0
# --- binari
bi_u = [180.0, 403.0, 627.0, 850.0]
bi_c, bi_int, bi_est, bi_h = 117.0, 100.0, 134.0, 13.5    # asse della coda di rondine, bordo interno, esterno, altezza
bi_fl0, bi_fl_h = 88.0, 5.0                     # flangia per le traverse
cr_z, cr_b, cr_m, cr_d = 6.5, 11.0, 7.0, 1.0    # fondo della gola, mezza larghezza in basso e alla bocca, tratto dritto
cr_g = 0.3
s_min, s_max = -152.0, 104.0                    # corsa della slitta (0 = obiettivo a 600)
pt_l, pt_u = 50.0, (505.0, 685.0)               # pattini della slitta
sl_z = 14.3                                     # sotto della slitta
tb_x, tb_w, tb_t, tb_v = 99.5, 60.0, 8.0, (10.0, 22.0)    # traversa dei binari
ag_u1, ag_br, ag_g = 205.0, 13.4, 0.6           # aggancio: fine, larghezza dei bracci, gioco sulla console
con_w2, con_u, con_r = 56.0, 156.0, 8.0         # console dello scanner

DENS = {"PLA": 1.24, "PETG": 1.27, "TPU": 1.21}
# telefoni di prova: lunghezza, larghezza, spessore con custodia, grammi, obiettivo dal bordo alto e dal lato, sporgenza del gruppo lenti
TEL = {"medio": (158.4, 75.8, 7.3, 190.0, 38.0, 16.0, 2.5), "grande": (166.0, 90.0, 14.0, 240.0, 40.0, 22.0, 3.0)}
PIANO_ARCO = cq.Plane(origin=(0, 0, HC), xDir=(0, -1, 0), normal=(-1, 0, 0))


# ============================================================ UTILITA'
def g(t):
    """millimetri lungo l'arco -> gradi"""
    return math.degrees(t / rm)


def sett(sez, a0, a1):
    """Settore di rotazione attorno a z: sez = [(raggio, z)], angoli in gradi."""
    w = cq.Workplane("XZ").polyline(sez).close().revolve(a1 - a0, (0, 0, 0), (0, 1, 0))
    c = w.val().Center()
    a = math.degrees(math.atan2(c.y, c.x))
    return w.rotate((0, 0, 0), (0, 0, 1), (a0 + a1) / 2 - a)


def sr(r0, r1, z0, z1, a0, a1):
    return sett([(r0, z0), (r1, z0), (r1, z1), (r0, z1)], a0, a1)


def gz(w, a):
    return w.rotate((0, 0, 0), (0, 0, 1), a)


def prisma_r(pts, r0, r1, a=0.0):
    """Profilo (tangente, z) estruso lungo il raggio, all'angolo a."""
    return gz(cq.Workplane("YZ").polyline(pts).close().extrude(r1 - r0).translate((r0, 0, 0)), a)


def esa(ch, h, x=0.0, y=0.0, z=0.0, a=0.0):
    return cq.Workplane("XY").polygon(6, ch / math.cos(math.pi / 6)).extrude(h).rotate((0, 0, 0), (0, 0, 1), a).translate((x, y, z))


def sca_u(x0, x1, u0, u1, z0, z1, r=0.0):
    return scat(x0, x1, -u1, -u0, z0, z1, r)


def specchio(w, s):
    return w if s > 0 else w.mirror("XY")


def al_tavolo(w):
    return cq.Workplane("XY").add(w.combine().val().moved(PIANO_ARCO.location))


def uno(w):
    return w.combine().clean()


# ============================================================ ARCO (piano dell'arco)
SEZ_ARCO = [(ri + arc_sm, arc_z0), (ro - arc_sm, arc_z0), (ro, arc_z0 + arc_sm), (ro, arc_z0 + arc_t - 1), (ro - 1, arc_z0 + arc_t),
            (ri + 1, arc_z0 + arc_t), (ri, arc_z0 + arc_t - 1), (ri, arc_z0 + arc_sm)]
ZE = arc_z0 + arc_t                             # faccia esterna


def chiave(a, gioco=0.0):
    """Incastro maschio che sporge oltre il giunto all'angolo a, verso l'alto."""
    k = scat(rm - key_r - gioco, rm + key_r + gioco, -4 if not gioco else -1, key_l + gioco * 2, arc_z0 - gioco * 5, ZE + gioco * 5)
    k = k.edges("|Z and >Y").chamfer(1.5)
    return gz(k, a)


def foro_arco(a, r):
    """Foro per M3x16 svasata incassata nella faccia esterna dell'arco."""
    d = m3_svas / 2
    zt = ZE - inc_testa - 0.1
    c = (m3_svas - 3.4) / 2
    w = cil(m3_foro / 2, arc_z0 - 1, ZE + 1).union(cil(d, zt, ZE + 1)).union(cono(m3_foro / 2, d, zt - c, zt))
    return gz(w.translate((r, 0, 0)), a)


def viti_traversa(a):
    return [(a + sg * g(tr_tv), r) for sg in (-1, 1) for r in tr_r]


ANG_TRAV = [gradi_giunti[0], gradi_giunti[1], gradi_giunti[2], 57.6]
ANG_FERMO = 60.4 + g(6.0)


def tacca(s, a):
    """Tacca nella faccia esterna (lato z > 0) all'angolo dell'obiettivo a."""
    b = a + g(dente_t)
    k = math.tan(math.radians(10))
    r0, r1 = rm - dente_w / 2 - 0.4, rm + dente_w / 2 + 0.4
    if s < 0:                                   # scatto principale: trapezio con fianchi a 10 gradi
        h = 2.5 + dente_p * k + 0.15
        return prisma_r([(-h + tacca_p * k, ZE - tacca_p), (h - tacca_p * k, ZE - tacca_p), (h + k, ZE + 1), (-h - k, ZE + 1)], r0, r1, b)
    return prisma_r([(-3.7, ZE - tacca_p), (-0.1, ZE - tacca_p), (4.5, ZE + 1), (-3.7, ZE + 1)], r0, r1, b)   # cricchetto: ferma solo in discesa


def scritta(txt, h, r, t_ang, s, prof=0.6):
    """Testo inciso nella faccia esterna, leggibile da fuori (destra e sinistra)."""
    # nel piano della faccia vista da fuori: per z > 0 (sinistra) l'asse orizzontale e' +raggio a destra... si specchia per il lato destro
    w = cq.Workplane("XY").text(txt, h, prof + 1, font="Arial", kind="bold", combine=False)
    if s < 0:
        w = w.mirror("YZ")                      # il pezzo destro e' poi specchiato: cosi' il testo torna dritto
    return gz(w.translate((r, 0, ZE - prof)), t_ang)


def fa_arco(i, s):
    a0, a1 = gradi_giunti[i], gradi_giunti[i + 1]
    w = sett(SEZ_ARCO, a0, a1)
    w = w.cut(chiave(a0, key_g))
    if i < 2:
        w = w.union(chiave(a1))
    for at in ANG_TRAV:
        for a, r in viti_traversa(at):
            if a0 < a < a1:
                w = w.cut(foro_arco(a, r))
    if s < 0:
        for a in ANGOLI:
            if a0 < a + g(dente_t) < a1:
                w = w.cut(tacca(s, a))
    else:
        a = ANGOLI[0]
        while a <= ANGOLI[-1] + 0.01:
            if a0 < a + g(dente_t) < a1:
                w = w.cut(tacca(s, a))
            a += passo_cric
    for k, a in enumerate(ANGOLI):              # numero e gradi appena sopra il pattino, con la riga di riferimento
        at = a + g(pat_t1)
        if a0 < at + g(12) < a1:
            w = w.cut(sr(ri + 3, ro - 3, ZE - 0.6, ZE + 1, at + g(1.0), at + g(2.0)))
            w = w.cut(scritta(str(k + 1), 13, rm - 11 * s, at + g(12), s)).cut(scritta(f"{a:.0f}°", 9, rm + 8 * s, at + g(12), s))
    if i == 2:
        for r in tr_r:
            w = w.cut(gz(cil(m3_pilota / 2, ZE - 7.6, ZE + 1, r), ANG_FERMO))
    return specchio(uno(w), s)


def fa_spalla(s):
    """Fianco che collega l'arco alla slitta: continua l'arco verso il basso e si allarga."""
    a1 = gradi_giunti[0]
    yb = sl_z + sl_t - HC
    P = lambda r, a: (r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))
    pts = [(512, yb), (728, yb), (728, yb + 28), P(ro + 8, 2.0), P(ri - 8, 2.0), (512, yb + 28)]
    w = cq.Workplane("XY").polyline(pts).close().extrude(arc_t).edges("|Z").fillet(3.0).faces("|Z").edges().chamfer(0.8).translate((0, 0, arc_z0))
    fin = cq.Workplane("XY").polyline([(558, -118), (699, -118), (684, -42), (618.5, -42)]).close().extrude(arc_t + 2).edges("|Z").fillet(8)
    w = w.cut(fin.translate((0, 0, arc_z0 - 1)))
    w = w.union(sett(SEZ_ARCO, 0.5, a1)).union(chiave(a1))
    for a, r in viti_traversa(a1):
        if a < a1:
            w = w.cut(foro_arco(a, r))
    for u in VITI_SPALLA:
        w = w.cut(foro_arco(0, 0).translate((u, yb + 14, 0)))
    return specchio(uno(w), s)


VITI_SPALLA = (530.0, 590.0, 650.0, 710.0)


def fa_traversa():
    """Traversa a H tra i due fianchi: anche piastra di giunzione. All'angolo zero, estrusa lungo il raggio."""
    pf, L = 8.0, 32.0
    zi = arc_z0 - pf
    H = [(-L, -arc_z0), (L, -arc_z0), (L, -zi), (5, -zi), (5, zi), (L, zi), (L, arc_z0), (-L, arc_z0), (-L, zi), (-5, zi), (-5, -zi), (-L, -zi)]
    w = cq.Workplane("YZ").polyline(H).close().extrude(30.0)
    w = w.edges(cq.selectors.BoxSelector((-1, -6, -zi - 1), (31, 6, zi + 1))).edges("|X").fillet(7.0)
    w = w.faces("<X or >X").edges().chamfer(0.8).translate((rm - 15, 0, 0))
    for sg in (-1, 1):
        for r in tr_r:
            for sz in (-1, 1):
                f = gz(cil(m3_foro / 2, zi - 1, arc_z0 + 1, r).union(esa(m3_dado_ch, 4.8, r, 0, zi - 1, 30 - sg * g(tr_tv))), sg * g(tr_tv))   # stessi angoli dell'arco
                w = w.cut(f if sz > 0 else f.mirror("XY"))
    return uno(w)


def fa_fermo():
    w = scat(-13.5, 13.5, -6, 6, 0, 6).edges("|Z").fillet(2).faces(">Z").edges().chamfer(0.8)
    for x in (-10, 10):
        w = w.cut(cil(m3_foro / 2, -1, 7, x)).cut(cono(m3_foro / 2, 3.3, 6 - aff - 1.6, 6 - aff, x)).cut(cil(3.3, 6 - aff, 8, x))
    return uno(w)


# ============================================================ CARRELLO
def fa_pattino(s):
    e = 0.3 * math.sqrt(2)
    r0, r1 = ri - pat_g - pat_lato, ro + pat_g + pat_lato
    zf = ZE + pat_gz
    zt = zf + pat_t
    a0, a1 = g(pat_t0), g(pat_t1)
    c = 1.2
    w = sett([(r0 + c, pat_z), (r1 - c, pat_z), (r1, pat_z + c), (r1, zt - c), (r1 - c, zt), (r0 + c, zt), (r0, zt - c), (r0, pat_z + c)], a0, a1)
    # canale: copia dell'arco con gioco, aperto verso l'interno
    k = ro - arc_z0 - arc_sm + e                # retta a 45 gradi: r - z = k (lato esterno)
    ks = ri + arc_z0 + arc_sm - e               # lato interno: r + z = ks
    rl0, rl1 = ri + 3.2, ro - 3.2
    w = w.cut(sett([(ri - pat_g, zf), (ro + pat_g, zf), (ro + pat_g, ro + pat_g - k), (rl1, rl1 - k), (rl1, pat_z - 1), (rl0, pat_z - 1),
                    (rl0, ks - rl0), (ri - pat_g, ks - ri + pat_g)], a0 - 1, a1 + 1))
    # braccio verso la testa
    zb0 = zt - bra_t
    b = scat(PIV[0], ri - 1.5, PIV[1] - bra_w, PIV[1] + bra_w, zb0, zt).union(cil(bra_w, zb0, zt, *PIV))
    b = b.edges("|Z").edges("<Y or >Y").fillet(0.01) if False else b
    w = w.union(b.cut(sett([(ri - pat_g, zb0 - 1), (ro, zb0 - 1), (ro, zt + 1), (ri - pat_g, zt + 1)], a0 - 5, a1)))
    w = w.cut(cil(m4_foro / 2, zb0 - 1, zt + 1, *PIV))
    w = w.cut(gz(scat(PIV[0] - bra_w - 1, PIV[0] - bra_w + 0.8, -0.5, 0.5, zb0 - 1, zt + 1).translate((-PIV[0], 0, 0)), 0).translate((PIV[0], PIV[1], 0)))  # indice
    # linguetta
    hw = lin_w / 2
    w = w.cut(sr(rm - hw - lin_g, rm + hw + lin_g, zf - 1, zt + 1, g(lin_f - lin_g), g(lin_r)))
    zl = zt - lin_t
    w = w.union(sr(rm - hw, rm + hw, zl, zt, g(lin_f), g(lin_r + 2)))
    w = w.union(prisma_r([(-5, zl), (1, zl), (1, zf), (0, zf)], rm - hw - lin_g, rm + hw + lin_g, g(lin_r)))     # radice rinforzata a 45 gradi
    for sg in (-1, 1):                                                                                            # radice allargata ai lati
        w = w.union(prisma_r([(-4, zl), (1, zl), (1, zt), (-4, zt)], rm - hw - lin_g if sg < 0 else rm + hw - 0.1, rm - hw + 0.1 if sg < 0 else rm + hw + lin_g, g(lin_r)))
    k10 = math.tan(math.radians(10))
    zp = ZE - dente_p
    d = g(dente_t)
    if s < 0:
        h = 2.5 + dente_p * k10
        hb = h + (zl - ZE) * k10
        pts = [(-1.9, zp), (1.9, zp), (2.5 + 0.6 * k10, zp + 0.6), (hb, zl + 0.5), (-hb, zl + 0.5), (-2.5 - 0.6 * k10, zp + 0.6)]
    else:
        pts = [(-3.0, zp), (-1.0, zp), (2.2 + zl - ZE, zl), (2.2 + zl - ZE, zl + 0.5), (-3.0, zl + 0.5)]
    w = w.union(prisma_r(pts, rm - dente_w / 2, rm + dente_w / 2, d))
    vb = cil(m3_foro / 2, zl - 1, zt + 1).union(cono(3.3, m3_foro / 2, zl + aff, zl + aff + 1.6)).union(cil(3.3, zl - 1, zl + aff))
    w = w.cut(gz(vb.translate((rm, 0, 0)), g(bot_t)))
    # pomello di blocco: dado M4 nella faccia interna, la vite preme sull'arco
    w = w.cut(gz(cil(m4_foro / 2, zf - 1, zt + 1, rm).union(esa(m4_dado_ch, m4_dado_h + 1, rm, 0, zf - 1)), g(pom_t)))
    return specchio(uno(w), s)


def fa_bottone():
    """Bottone da tirare: gambo contro la linguetta (z = 0), testa larga in alto."""
    w = cil(5, 0, 11).union(cono(5, 8, 4, 7)).union(cil(8, 7, 11))
    return uno(w.faces(">Z").edges().chamfer(1.0).cut(cil(m3_pilota / 2, -1, 9.8)))


# ============================================================ TESTA E PINZA
def fa_piastra():
    w = cq.Workplane("YZ").polyline([(pia_y0, -pia_x), (pia_y1 - 0, -86), (pia_y1, 86), (pia_y0, pia_x)]).close().extrude(pia_t)
    w = cq.Workplane("YZ").polyline([(pia_y0, -pia_x), (PIV[1] + bra_w, -pia_x), (PIV[1] + bra_w + 4, -90), (pia_y1, -90), (pia_y1, 90), (PIV[1] + bra_w + 4, 90),
                                     (PIV[1] + bra_w, pia_x), (pia_y0, pia_x)]).close().extrude(pia_t)
    w = w.edges("|X").edges(cq.selectors.BoxSelector((-1, pia_y1 - 1, -95), (pia_t + 1, pia_y1 + 1, 95))).fillet(8)
    w = w.faces("<X").edges().chamfer(0.8).translate((pia_r0, 0, 0))
    for sz in (-1, 1):
        o = cil(bra_w, pia_x - ore_t, pia_x, *PIV).union(scat(pia_r0, PIV[0], PIV[1] - bra_w, PIV[1] + bra_w, pia_x - ore_t, pia_x))
        o = o.union(cq.Workplane("XZ").polyline([(pia_r0 + pia_t - 0.1, pia_x - ore_t + 0.1), (pia_r0 + pia_t - 0.1, pia_x - ore_t - 7), (pia_r0 + pia_t + 7, pia_x - ore_t + 0.1)])
                    .close().extrude(2 * bra_w).translate((0, PIV[1] + bra_w, 0)))                       # raccordo a 45 gradi
        o = o.cut(cil(m4_foro / 2, 0, 200, *PIV)).cut(esa(m4_dado_ch, 30, PIV[0], PIV[1], pia_x - ore_t + m4_dado_h - 30, 30))
        for k in range(-3, 4):                  # scala: una riga ogni 5 gradi, lunga lo zero
            p = 2.6 if k == 0 else 1.2
            t = scat(-bra_w - 1, -bra_w + 0.8, -0.4, 0.4, pia_x - p, pia_x + 1)
            o = o.cut(gz(t, 180 + 180 + 5 * k).translate((*PIV, 0)))
        w = w.union(o if sz > 0 else o.mirror("XY"))
    h = m4_foro / 2
    w = w.cut(cq.Workplane("YZ").slot2D(2 * slot_x + 2 * h, 2 * h, 90).extrude(40).translate((pia_r0 - 5, slot_y, 0)))
    w = w.cut(cq.Workplane("YZ").slot2D(slot_y - slot_y0 + 2 * h, 2 * h, 0).extrude(40).translate((pia_r0 - 5, (slot_y + slot_y0) / 2, 0)))
    for x in (-56, -46, 46, 56):                # asole per la fascetta del cavo
        w = w.cut(scat(pia_r0 - 1, pia_r0 + pia_t + 1, -112, -107, x - 1.2, x + 1.2))
    return uno(w)


def pinza_guida():
    """Guida: x = apertura (faccia della ganascia a x = 0, telefono verso +x), z = verso il telefono, z 0 = piastra."""
    w = scat(-gan_t, gan_l, -gu_w, gu_w, 0, gu_t).edges("|Z").fillet(3)
    for sy in (-1, 1):
        y0, y1 = (gu_ch, gu_w) if sy > 0 else (-gu_w, -gu_ch)
        w = w.union(scat(0, gan_l - 3, y0, y1, gu_t - 1, gu_t + gu_h))
        w = w.union(ganascia(y0, y1, 1.0))
        w = w.cut(foro_pad((y0 + y1) / 2))
    w = w.cut(cq.Workplane("XY").slot2D(gan_s1 - gan_s0 + m4_foro, m4_foro).extrude(20).translate(((gan_s0 + gan_s1) / 2, 0, -5)))
    return uno(w)


def ganascia(y0, y1, z0):
    zl = gan_h
    p = [(-gan_t, z0), (0, z0), (0, zl), (gan_lab, zl + gan_lab), (gan_lab, zl + gan_lab + 1.2), (gan_lab - 1, zl + gan_lab + 2.2),
         (-gan_t + 2, zl + gan_lab + 2.2), (-gan_t, zl + gan_lab + 0.2)]
    return cq.Workplane("XZ").polyline(p).close().extrude(-(y1 - y0)).translate((0, y0, 0))


ZTEL = gu_t + mo_t + pad_t                      # quota del retro del telefono sopra la piastra


def foro_pad(y):
    return cq.Workplane("YZ").circle(1.5).extrude(-5.0).translate((0, y, ZTEL + pad_l / 2))


def pinza_mobile():
    """Ganascia mobile, stesso riferimento della guida (faccia a x = 0, telefono verso +x): si monta girata di 180 gradi."""
    w = scat(-gan_t, gan_l, -mo_w, mo_w, gu_t, gu_t + mo_t).edges("|Z and >X").fillet(3)
    w = w.union(ganascia(-mo_w, mo_w, gu_t + 1))
    m = (gan_s0 + gan_s1) / 2
    w = w.cut(cq.Workplane("XY").slot2D(gan_s1 - gan_s0 + m4_foro, m4_foro).extrude(20).translate((m, 0, 0)))
    w = w.cut(scat(gan_s0 - 4.2, gan_s1 + 4.2, -m4_dado_ch / 2, m4_dado_ch / 2, gu_t + mo_t - m4_dado_h, 20))
    for y in (-10, 10):
        w = w.cut(foro_pad(y)).cut(cil(1.5, gu_t + mo_t - 4.8, 20, 12, y))
    return uno(w)


def fa_gommino():
    """Cuscinetto in TPU: piastrina a z 0..2, perno verso il basso."""
    w = scat(-pad_l / 2, pad_l / 2, -pad_w / 2, pad_w / 2, 0, pad_t).edges("|Z").fillet(1.5)
    return uno(w.union(cil(pad_pe / 2, -4, 0.5)))


def fa_pomello():
    """z = 0 faccia verso il pezzo; testa della M4 nella sede in alto."""
    w = cil(pom_d / 2, 2, pom_h).union(cono(5.5, pom_d / 2, 0, 2.0).intersect(cil(pom_d / 2, 0, 2.0)))
    w = cil(5.5, 0, 3).union(cono(5.5, pom_d / 2 - 0.5, 0, (pom_d / 2 - 6) * 0.95).intersect(cil(40, 0, pom_h))).union(cil(pom_d / 2, 6.5, pom_h))
    for k in range(8):
        w = w.cut(cil(3.2, -1, pom_h + 1, *(lambda a: ((pom_d / 2 + 1.4) * math.cos(a), (pom_d / 2 + 1.4) * math.sin(a)))(k * math.pi / 4 + 0.2)))
    w = w.cut(cil(m4_foro / 2, -1, pom_h + 1)).cut(esa(7.15, 20, z=pom_sotto))
    return uno(w)


# ============================================================ SLITTA (coordinate tavolo)
def fa_slitta():
    z0, z1 = sl_z, sl_z + sl_t
    w = sca_u(-sl_x, sl_x, sl_u0, sl_u1, z0, z1, 8.0).faces("|Z").edges().chamfer(0.6)
    for s in (-1, 1):
        a, b = sorted((s * sl_rib0, s * sl_rib1))
        w = w.union(sca_u(a, b, sl_u0 + 6, sl_u1 - 6, z1 - 1, z1 + sl_rib_h, 1.5))
        for u in VITI_SPALLA:
            f = cil(m3_foro / 2, sl_rib0 - 1, sl_rib1 + 1).union(esa(m3_dado_ch, 4.8, z=sl_rib0 - 1, a=30))
            f = f.rotate((0, 0, 0), (0, 1, 0), 90 * s).translate((0, -u, z1 + 14))
            w = w.cut(f)
        for u0 in pt_u:
            for u in (u0 + 10, u0 + pt_l - 10):
                x = s * bi_c
                w = w.cut(cil(m3_foro / 2, z0 - 1, z1 + 1, x, -u)).cut(cono(m3_foro / 2, 3.3, z1 - aff - 1.6, z1 - aff, x, -u)).cut(cil(3.3, z1 - aff, z1 + 1, x, -u))
        x = s * bi_c
        w = w.union(sca_u(*sorted((s * 109, s * sl_x)), 612, 628, z1 - 1, z0 + 6.0))                        # rinforzo del pomello
        w = w.cut(cil(m4_foro / 2, z0 - 1, z1 + 5, x, -620)).cut(esa(m4_dado_ch, m4_dado_h + 1, x, -620, z0 - 1, 30))
        w = w.cut(sca_u(*sorted((s * 112, s * (sl_x + 1))), sl_u0 - 1, sl_u0 + 0.8, z1 - 0.8, z1 + 1))      # spigolo indice
    for u in (sl_u0 + 6, sl_u1 - 9):                                                                          # sponde della vasca zavorra
        w = w.union(sca_u(-sl_rib0 - 1, sl_rib0 + 1, u, u + 3, z1 - 1, z1 + sl_rib_h))
    for x in (-20, 20):                         # asole per fermare il cavo dietro
        w = w.cut(sca_u(x - 3, x + 3, sl_u1 - 9.5, sl_u1 - 5.5, z1 + sl_rib_h - 12, z1 + sl_rib_h - 9))
    return uno(w)


def fa_pattino_binario():
    """Coda di rondine, larga in basso; origine al centro, z = 0 sul fondo della gola."""
    b, m = cr_b - cr_g, cr_m - cr_g
    h = sl_z - cr_z
    p = [(-b + 0.5, 0), (b - 0.5, 0), (b, 0.5), (b, cr_d - 0.0), (m, cr_d + b - m), (m, h), (-m, h), (-m, cr_d + b - m), (-b, cr_d), (-b, 0.5)]
    w = cq.Workplane("XZ").polyline(p).close().extrude(pt_l).translate((0, pt_l / 2, 0))
    for y in (-pt_l / 2 + 10, pt_l / 2 - 10):
        w = w.cut(cil(m3_pilota / 2, 0.6, h + 1, 0, y))
    return uno(w)


# ============================================================ BINARI (coordinate tavolo, lato x > 0)
def gola(u0, u1):
    p = [(bi_c - cr_b, cr_z), (bi_c + cr_b, cr_z), (bi_c + cr_b, cr_z + cr_d), (bi_c + cr_m, cr_z + cr_d + cr_b - cr_m), (bi_c + cr_m, bi_h + 1),
         (bi_c - cr_m, bi_h + 1), (bi_c - cr_m, cr_z + cr_d + cr_b - cr_m), (bi_c - cr_b, cr_z + cr_d)]
    return cq.Workplane("XZ").polyline(p).close().extrude(u1 - u0).translate((0, -u0, 0))


FORI_BIN = {0: (186.0, 200.0, 381.0, 393.0), 1: (413.0, 425.0, 605.0, 617.0), 2: (637.0, 649.0, 798.0, 810.0, 830.0, 842.0)}
S_TICK = {D: corsa(float(D)) for D in range(450, 701, 10)}


def fa_binario(i, s):
    u0, u1 = bi_u[i], bi_u[i + 1]
    p = [(bi_fl0, 0), (bi_est, 0), (bi_est, bi_h - 1), (bi_est - 1, bi_h), (bi_int + 1, bi_h), (bi_int, bi_h - 1), (bi_int, bi_fl_h), (bi_fl0, bi_fl_h)]
    w = cq.Workplane("XZ").polyline(p).close().extrude(u1 - u0).translate((0, -u0, 0))
    if i == 0:
        w = w.cut(gola(pt_u[0] + s_min - 0.5, u1 + 1))
    elif i == 1:
        w = w.cut(gola(u0 - 1, u1 + 1))
    else:
        w = w.cut(gola(u0 - 1, pt_u[1] + pt_l + s_max + 0.5))
    if i:
        w = w.cut(sca_u(bi_c - 7.2, bi_c + 7.2, u0 - 1, u0 + 6.4, -1, 4.2))
    if i < 2:
        w = w.union(sca_u(bi_c - 7, bi_c + 7, u1 - 5, u1 + 6, 0, 4))
    for u in FORI_BIN[i]:
        x = (bi_fl0 + bi_int) / 2
        w = w.cut(cil(m3_foro / 2, -1, bi_fl_h + 1, x, -u)).cut(cono(3.3, m3_foro / 2, aff, aff + 1.6, x, -u)).cut(cil(3.3, -1, aff, x, -u))
    for D, q in S_TICK.items():
        u = sl_u0 + q
        if u0 + 0.6 < u < u1 - 0.6:
            w = w.cut(sca_u(bi_est - (9.0 if D % 50 == 0 else 5.0), bi_est + 1, u - 0.4, u + 0.4, bi_h - 0.6, bi_h + 1))
        if D % 50 == 0 and u0 + 2 < u - 10 < u1 - 10:
            t = cq.Workplane("XY").text(str(D), 6.0, 2, font="Arial", kind="bold", combine=False).rotate((0, 0, 0), (0, 0, 1), 90 * s)
            if s < 0:
                t = t.mirror("YZ")
            w = w.cut(t.translate((bi_est - 4.4, -(u - 8.5), bi_h - 0.6)))
    w = uno(w)
    return w if s > 0 else w.mirror("YZ")


def fa_traversa_binari():
    """Origine al centro della traversa, z tavolo."""
    w = scat(-tb_x, tb_x, -tb_w / 2, tb_w / 2, bi_fl_h, bi_fl_h + tb_t, 3.0)
    w = w.cut(scat(-68, 68, -tb_w / 2 + 14, tb_w / 2 - 14, 0, 20, 8.0)).faces(">Z").edges().chamfer(0.6)
    for x in (-94, 94):
        for y in (-22, -10, 10, 22):
            w = w.cut(cil(m3_pilota / 2, 0, bi_fl_h + 7.3, x, y))
    return uno(w)


def fa_aggancio():
    """Abbraccia la console dello scanner senza viti e chiude i binari davanti."""
    z1 = bi_fl_h + tb_t
    e = con_w2 + ag_g
    w = sca_u(-tb_x, tb_x, 164, ag_u1, 0, z1, 5.0).union(sca_u(-e - ag_br, e + ag_br, 124, 180, 0, z1, 5.0))
    w = w.faces(">Z").edges().chamfer(0.8)
    w = w.cut(sca_u(-e, e, 60, con_u + ag_g, -1, z1 + 1, con_r + 0.2))
    w = w.cut(sca_u(-e - 0.0, e, 100, 130, -1, z1 + 1))
    for s in (-1, 1):
        w = w.cut(sca_u(*sorted((s * (bi_fl0 - 0.5), s * 110)), 150, 210, -1, bi_fl_h))
        for u in FORI_BIN[0][:2]:
            w = w.cut(cil(m3_pilota / 2, 0, bi_fl_h + 7.3, s * 94, -u))
    w = w.cut(sca_u(-60, 60, 172, 192, -1, z1 + 1, 6.0))
    return uno(w)


def fa_passacavo():
    """Molla a C che si infila sulla traversa (spessa 10) da dietro; il cavo entra a scatto nel canale, che corre lungo l'arco."""
    s2, t = 5.0, 2.4
    w = scat(-s2 - t, s2 + t, 0, 37, 0, 12).cut(scat(-s2 - 0.1, s2 + 0.1, 3, 38, -1, 13))
    for sx in (-1, 1):                          # dentini che tengono la traversa
        w = w.union(cq.Workplane("XY").polyline([(sx * (s2 + 0.2), 33.3), (sx * (s2 - 1.2), 34.3), (sx * (s2 - 1.2), 34.9), (sx * (s2 + 0.3), 37), (sx * (s2 + t), 37), (sx * (s2 + t), 33.3)]).close().extrude(12))
    c = scat(-s2 - t, s2 + t, -9.4, 0.5, 0, 12).edges("|Z and <Y").fillet(2.0)
    c = c.cut(cq.Workplane("YZ").center(-4.7, 7).circle(2.2).extrude(30, both=True))
    c = c.cut(cq.Workplane("YZ").polyline([(-6.3, 7), (-3.1, 7), (-3.1, 10), (-2.1, 12.1), (-7.3, 12.1), (-6.3, 10)]).close().extrude(30, both=True))
    return uno(w.union(c))


# ============================================================ ASSIEME
def vite_esa():
    return esa(7.0, m4_testa_h).union(cil(2.0, -m4_l, 0.1))


def dado(ch, h, d):
    return esa(ch, h).cut(cil(d / 2, -1, h + 1))


def pinza_su(w, o, r_bolt, dist, gir):
    """Porta un pezzo della pinza nel piano della testa. o: 'v' telefono verticale, 'o' orizzontale. r_bolt = (tangente, z) del perno."""
    y, z = r_bolt
    nx = {"v": (0, 0, 1), "o": (0, 1, 0)}[o]
    if gir:
        nx = tuple(-a for a in nx)
    pl = cq.Plane(origin=(pia_r0 + pia_t, y, z), xDir=nx, normal=(1, 0, 0))
    return cq.Workplane("XY").add(w.translate((-dist, 0, 0)).combine().val().moved(pl.location))


def telefono(nome, o):
    """Telefono col centro dell'obiettivo in (RL, 0, 0). Ritorna solido, perno, distanze delle due facce dal perno."""
    L, W, T, _, dl, dw, bump = TEL[nome]
    x0 = pia_r0 + pia_t + ZTEL
    if o == "v":                                # lente vicina al lato z < 0
        c = scat(x0, x0 + T, -(L - dl), dl, -dw, W - dw)
        perno, vicino = (-72.0, 0.0), dw
    else:                                       # telefono sdraiato, parte alta verso z < 0, lente in alto
        c = scat(x0, x0 + T, dw - W, dw, -dl, L - dl)
        perno, vicino = (slot_y, 70.0), None
    c = c.edges("|X").fillet(9).faces("|X").edges().chamfer(1.0)
    l1 = dl - 8
    lente = (scat(x0 - bump, x0 + 1, -30, l1, -8, 8) if o == "v" else scat(x0 - bump, x0 + 1, -8, 8, -l1, 30)).edges("|X").fillet(7)
    tel = uno(c.union(lente))
    if o == "v":
        return tel, perno, (vicino + pad_t, W - vicino + pad_t)     # guida sul lato z < 0
    return tel, perno, (dw - slot_y + pad_t, W - dw + slot_y + pad_t)


def costruisci():
    """nome istanza -> (solido, gruppo, colore, nome del pezzo stampato o None, configurazione telefono o None)"""
    D, V = {}, []
    met = lambda n, w, gr, col="nero", pz=None, conf=None: D.__setitem__(n, (w, gr, col, pz, conf))

    def vite(n, w, gr, pos, asse, tipo, dove, conf=None):
        """w: vite con testa in alto lungo z; asse = verso in cui esce la testa."""
        d = cq.Vector(*asse)
        pl = cq.Plane(origin=pos, xDir=(1, 0, 0) if abs(d.x) < 0.9 else (0, 1, 0), normal=asse)
        met(n, cq.Workplane("XY").add(w.combine().val().moved(pl.location)), gr, "ottone", None, conf)
        V.append({"nome": n, "gruppo": gr, "tipo": tipo, "pos": list(pos), "asse": list(asse), "dove": dove})

    v12, v16, v4 = vite_svasata(12.0), vite_svasata(16.0), vite_esa()
    d3, d4, d4b = dado(5.5, 2.4, 3.05), dado(7.0, 3.2, 4.05), dado(7.0, 3.2, 4.05)
    lato = {-1: "dx", 1: "sx"}
    # --- S: spalle, archi, traverse, fermi, slitta
    A = lambda p: tuple(PIANO_ARCO.toWorldCoords(p).toTuple())
    trv = fa_traversa()
    for k, at in enumerate(ANG_TRAV):
        met(f"traversa_{k + 1}", al_tavolo(gz(trv, at)), "S", "grigio", "tel_traversa_arco")
    fer = fa_fermo()
    for s in (-1, 1):
        q = lato[s]
        met(f"spalla_{q}", al_tavolo(fa_spalla(s)), "S", "nero", f"tel_spalla_{q}")
        for i in range(3):
            met(f"arco_{i + 1}_{q}", al_tavolo(fa_arco(i, s)), "S", "nero", f"tel_arco_{i + 1}_{q}")
        met(f"fermo_{q}", al_tavolo(specchio(gz(fer.translate((rm, 0, ZE)), ANG_FERMO), s)), "S", "arancio", "tel_fermo_corsa")
        zt = s * (ZE - inc_testa - aff)
        n = 0
        for k, at in enumerate(ANG_TRAV):
            for a, r in viti_traversa(at):
                n += 1
                c = (r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))
                vite(f"v_arco_{q}_{n}", v16, "S", A((*c, zt)), (-s, 0, 0), "M3x16 svasata", "arco e spalla su traversa, con dado")
                w = gz(d3.rotate((0, 0, 0), (0, 0, 1), 30 - (a - at)).translate((r, 0, arc_z0 - 8 + 3.8 - 2.4)), a)
                met(f"dado_arco_{q}_{n}", al_tavolo(specchio(w, s)), "S", "ottone")
        for n, r in enumerate(tr_r):
            c = (r * math.cos(math.radians(ANG_FERMO)), r * math.sin(math.radians(ANG_FERMO)))
            vite(f"v_fermo_{q}_{n + 1}", v12, "S", A((*c, s * (ZE + 6 - aff))), (-s, 0, 0), "M3x12 svasata", "fermo di fine corsa sull'arco")
        zz = sl_z + sl_t + 14
        for n, u in enumerate(VITI_SPALLA):
            vite(f"v_spalla_{q}_{n + 1}", v16, "S", (-s * abs(zt), -u, zz), (-s, 0, 0), "M3x16 svasata", "spalla sulla slitta, con dado")
            w = d3.rotate((0, 0, 0), (0, 0, 1), 30).translate((0, 0, sl_rib0 + 3.8 - 2.4)).rotate((0, 0, 0), (0, 1, 0), -90 * s).translate((0, -u, zz))
            met(f"dado_spalla_{q}_{n + 1}", w, "S", "ottone")
        for k, u0 in enumerate(pt_u):
            met(f"pattino_bin_{q}_{k + 1}", fa_pattino_binario().translate((-s * bi_c, -(u0 + pt_l / 2), cr_z)), "S", "grigio", "tel_pattino_binario")
            for j, u in enumerate((u0 + 10, u0 + pt_l - 10)):
                vite(f"v_patt_{q}_{2 * k + j + 1}", v12, "S", (-s * bi_c, -u, sl_z + sl_t - aff), (0, 0, 1), "M3x12 svasata", "slitta su pattino")
        zp = cr_z + m4_l                        # sotto-testa della vite con la punta sul fondo della gola
        vite(f"v4_slitta_{q}", v4, "S", (-s * bi_c, -620, zp), (0, 0, 1), "M4x25 esagonale", "blocco della slitta")
        met(f"pomello_slitta_{q}", fa_pomello().translate((-s * bi_c, -620, zp - pom_sotto)), "S", "arancio", "tel_pomello")
        met(f"dado4_slitta_{q}", d4.rotate((0, 0, 0), (0, 0, 1), 30).translate((-s * bi_c, -620, sl_z + m4_dado_h - 3.2)), "S", "ottone")
        met(f"dado4c_slitta_{q}", d4b.translate((-s * bi_c, -620, zp - pom_sotto - 3.2)), "S", "ottone")
        # --- F: binari
        for i in range(3):
            met(f"binario_{i + 1}_{q}", fa_binario(i, -s), "F", "nero", f"tel_binario_{i + 1}_{q}")
        n = 0
        for i in range(3):
            for u in FORI_BIN[i]:
                n += 1
                vite(f"v_bin_{q}_{n}", v12, "F", (-s * 94, -u, aff), (0, 0, -1), "M3x12 svasata", "binario su traversa o aggancio")
        # --- C: carrello
        met(f"carrello_{q}", fa_pattino(s), "C", "arancio", f"tel_carrello_{q}")
        P = lambda t, z: ((rm * math.cos(math.radians(g(t)))), rm * math.sin(math.radians(g(t))), s * z)
        zf = ZE + pat_gz
        zt2 = zf + pat_t
        met(f"bottone_{q}", specchio(gz(fa_bottone().translate((rm, 0, zt2)), g(bot_t)), s), "C", "ottone", "tel_bottone")
        vite(f"v_bott_{q}", v12, "C", P(bot_t, zt2 - lin_t + aff), (0, 0, -s), "M3x12 svasata", "bottone sulla linguetta")
        vite(f"v4_carr_{q}", v4, "C", P(pom_t, ZE + m4_l), (0, 0, s), "M4x25 esagonale", "blocco del carrello")
        met(f"pomello_carr_{q}", specchio(gz(fa_pomello().translate((rm, 0, ZE + m4_l - pom_sotto)), g(pom_t)), s), "C", "grigio", "tel_pomello")
        met(f"dado4_carr_{q}", specchio(gz(d4.translate((rm, 0, zf + m4_dado_h - 3.2)), g(pom_t)), s), "C", "ottone")
        met(f"dado4c_carr_{q}", specchio(gz(d4b.translate((rm, 0, ZE + m4_l - pom_sotto - 3.2)), g(pom_t)), s), "C", "ottone")
        # --- perno dell'inclinazione
        met(f"pomello_incl_{q}", specchio(fa_pomello().translate((*PIV, zt2 + 0.0)), s), "C", "grigio", "tel_pomello")
        vite(f"v4_incl_{q}", v4, "C", (*PIV, s * (zt2 + pom_sotto)), (0, 0, s), "M4x25 esagonale", "inclinazione della testa")
        met(f"dado4_incl_{q}", specchio(d4.rotate((0, 0, 0), (0, 0, 1), 30).translate((*PIV, pia_x - ore_t + m4_dado_h - 3.2)), s), "T", "ottone")
    met("slitta", fa_slitta(), "S", "nero", "tel_slitta")
    for k, u in enumerate((403.0, 627.0, 820.0)):
        met(f"traversa_binari_{k + 1}", fa_traversa_binari().translate((0, -u, 0)), "F", "grigio", "tel_traversa_binari")
    met("aggancio", fa_aggancio(), "F", "arancio", "tel_aggancio")
    pc = fa_passacavo()
    for k, at in enumerate(ANG_TRAV[:3]):       # sulla traversa, da dietro (raggio esterno)
        w = pc.translate((0, 0, -6)).rotate((0, 0, 0), (0, 0, 1), 90).translate((rm + 15 + 3, 0, 14))
        met(f"passacavo_{k + 1}", al_tavolo(gz(w, at)), "S", "arancio", "tel_passacavo")
    # --- T: testa
    met("piastra", fa_piastra(), "T", "grigio", "tel_piastra_testa")
    pg, pm, gom, pom = pinza_guida(), pinza_mobile(), fa_gommino(), fa_pomello()
    for nome in TEL:
        for o in ("v", "o"):
            c = f"{nome}_{o}"
            tel, perno, (da, db) = telefono(nome, o)
            met(f"telefono_{c}", tel, "T", "blu", None, c)
            su = lambda w, gir: pinza_su(w, o, perno, db if gir else da, gir)
            # guida: la faccia sta dalla parte -x locale, telefono verso +x. In verticale il lato vicino e' z < 0; in orizzontale la guida sta sopra (gira)
            verso = False if o == "v" else True
            G = lambda w: pinza_su(w, o, perno, da, verso)
            Mb = lambda w: pinza_su(w, o, perno, db, not verso)
            met(f"pinza_guida_{c}", G(pg), "T", "arancio", "tel_pinza_guida", c)
            met(f"pinza_mobile_{c}", Mb(pm), "T", "grigio", "tel_pinza_mobile", c)
            lat = lambda y: gom.rotate((0, 0, 0), (0, 1, 0), 90).translate((0, y, ZTEL + pad_l / 2))
            for k, y in enumerate((-19, 19)):
                met(f"gommino_g{k + 1}_{c}", G(lat(y)), "T", "nero", "tel_gommino_tpu", c)
            for k, y in enumerate((-10, 10)):
                met(f"gommino_m{k + 1}_{c}", Mb(lat(y)), "T", "nero", "tel_gommino_tpu", c)
                met(f"gommino_f{k + 1}_{c}", Mb(gom.translate((12, y, gu_t + mo_t))), "T", "nero", "tel_gommino_tpu", c)
            y, z = perno
            met(f"pomello_pinza_{c}", pinza_su(pom.rotate((0, 0, 0), (1, 0, 0), 180).translate((0, 0, -pia_t)).rotate((0, 0, 0), (0, 0, 1), 90 if o == "v" else 0), o, perno, 0, False), "T", "grigio", "tel_pomello", c)
            vite(f"v4_pinza_{c}", v4, "T", (pia_r0 - pom_sotto, y, z), (-1, 0, 0), "M4x25 esagonale", "blocco della pinza", c)
            met(f"dado4_pinza_{c}", pinza_su(d4.translate((0, 0, gu_t + mo_t - m4_dado_h)), o, perno, 0, False), "T", "ottone", None, c)
    return D, V


# nome STL: (solido orientato, quantita', materiale, orientamento)
def stampa():
    r = lambda w, ax, a: w.rotate((0, 0, 0), ax, a)
    X = (1, 0, 0)
    st = {}
    for s, q in ((-1, "dx"), (1, "sx")):
        giu = lambda w, sg=s: w if sg > 0 else r(w, X, 180)          # faccia interna sul piatto
        for i in range(3):
            m = (gradi_giunti[i] + gradi_giunti[i + 1]) / 2
            st[f"tel_arco_{i + 1}_{q}"] = (giu(gz(fa_arco(i, s), 90 - m)), 1, "PLA", "faccia interna sotto, scritte in alto")
        st[f"tel_spalla_{q}"] = (giu(fa_spalla(s)), 1, "PLA", "faccia interna sotto")
        st[f"tel_carrello_{q}"] = (giu(fa_pattino(s), -s), 1, "PETG", "parete esterna con la linguetta sotto, canale in alto")
        for i in range(3):
            st[f"tel_binario_{i + 1}_{q}"] = (fa_binario(i, -s), 1, "PLA", "base sotto, gola in alto")
    st["tel_traversa_arco"] = (r(fa_traversa(), (0, 1, 0), -90), 4, "PLA", "di piatto, come una H")
    st["tel_fermo_corsa"] = (fa_fermo(), 2, "PETG", "svasature in alto")
    st["tel_bottone"] = (r(fa_bottone(), X, 180), 2, "PETG", "testa larga sotto")
    st["tel_pomello"] = (r(fa_pomello(), X, 180), 7, "PETG", "sede esagonale sotto")
    st["tel_piastra_testa"] = (r(fa_piastra(), (0, 1, 0), -90), 1, "PETG", "faccia piana sotto, orecchie in alto")
    st["tel_pinza_guida"] = (pinza_guida(), 1, "PETG", "fondo sotto, ganasce in alto")
    st["tel_pinza_mobile"] = (pinza_mobile(), 1, "PETG", "fondo sotto, ganascia in alto")
    st["tel_gommino_tpu"] = (r(fa_gommino(), X, 180), 8, "TPU", "piastrina sotto, perno in alto")
    st["tel_slitta"] = (fa_slitta(), 1, "PLA", "fondo sotto")
    st["tel_pattino_binario"] = (fa_pattino_binario(), 4, "PETG", "parte larga sotto")
    st["tel_traversa_binari"] = (r(fa_traversa_binari(), X, 180), 3, "PLA", "faccia superiore sotto, fori in alto")
    st["tel_aggancio"] = (r(fa_aggancio(), X, 180), 1, "PLA", "faccia superiore sotto, fori in alto")
    st["tel_passacavo"] = (fa_passacavo(), 4, "PETG", "di piatto")
    return st


COL = {"nero": (0.09, 0.09, 0.10), "grigio": (0.35, 0.36, 0.38), "arancio": (0.90, 0.42, 0.10), "blu": (0.10, 0.25, 0.65), "ottone": (0.85, 0.65, 0.25)}


def esporta(c):
    brep, dst = c
    w = cq.Workplane("XY").add(cq.Shape.importBrep(brep))
    if dst.endswith(".stl"):
        cq.exporters.export(w, dst, tolerance=toll_mesh, angularTolerance=toll_ang)
    else:
        cq.exporters.export(w, dst)


def loc(M):
    from OCP.gp import gp_Trsf
    from OCP.TopLoc import TopLoc_Location
    t = gp_Trsf()
    t.SetValues(*[float(M[i][j]) for i in range(3) for j in range(4)])
    return cq.Location(TopLoc_Location(t))


# nome inglese dei file; _xN = quantita' da stampare
NOMI = {"tel_arco_1_dx": "stand_arch_1_right",
        "tel_arco_2_dx": "stand_arch_2_right",
        "tel_arco_3_dx": "stand_arch_3_right",
        "tel_spalla_dx": "stand_arch_shoulder_right",
        "tel_carrello_dx": "stand_carriage_right",
        "tel_binario_1_dx": "stand_rail_1_right",
        "tel_binario_2_dx": "stand_rail_2_right",
        "tel_binario_3_dx": "stand_rail_3_right",
        "tel_arco_1_sx": "stand_arch_1_left",
        "tel_arco_2_sx": "stand_arch_2_left",
        "tel_arco_3_sx": "stand_arch_3_left",
        "tel_spalla_sx": "stand_arch_shoulder_left",
        "tel_carrello_sx": "stand_carriage_left",
        "tel_binario_1_sx": "stand_rail_1_left",
        "tel_binario_2_sx": "stand_rail_2_left",
        "tel_binario_3_sx": "stand_rail_3_left",
        "tel_traversa_arco": "stand_arch_crossbar_x4",
        "tel_fermo_corsa": "stand_end_stop_x2",
        "tel_bottone": "stand_release_button_x2",
        "tel_pomello": "stand_knob_x7",
        "tel_piastra_testa": "stand_head_plate",
        "tel_pinza_guida": "stand_clamp_guide",
        "tel_pinza_mobile": "stand_clamp_jaw",
        "tel_gommino_tpu": "stand_tpu_pad_x8",
        "tel_slitta": "stand_slide",
        "tel_pattino_binario": "stand_rail_shoe_x4",
        "tel_traversa_binari": "stand_rail_crossbar_x3",
        "tel_aggancio": "stand_console_dock",
        "tel_passacavo": "stand_cable_clip_x4"}


def main():
    for d in (DIR_STL, DIR_STEP, DIR_BREP):
        d.mkdir(parents=True, exist_ok=True)
    D, _ = costruisci()
    ass, compiti = cq.Assembly(name="phone_stand"), []
    for n, (w, gr, col, _pz, conf) in D.items():
        if conf in (None, "medio_o"):
            ass.add(w.combine().val(), name=n, loc=loc(matrice(gr, 35.0, 0.0, 0.0)), color=cq.Color(*COL[col]))
    for n, (w, q, mat, ori) in stampa().items():
        v = w.combine().val()
        if not v.isValid() or len(v.Solids()) != 1:
            print("solido non valido:", n)
        bb = v.BoundingBox()
        b = str(DIR_BREP / f"t_{n}.brep")
        v.translate(cq.Vector(-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin)).exportBrep(b)
        compiti += [(b, str(DIR_STL / f"{NOMI[n]}.stl")), (b, str(DIR_STEP / f"{NOMI[n]}.step"))]
        print(f"{NOMI[n]:32s} x{q:<3d} {mat:5s} - {ori}")
    with ProcessPoolExecutor(6) as ex:
        fut = [ex.submit(esporta, c) for c in compiti]
        ass.export(str(DIR_STEP / "phone_stand_assembly.step"))
        for f in fut:
            f.result()


if __name__ == "__main__":
    main()
