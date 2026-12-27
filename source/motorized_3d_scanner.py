# -*- coding: utf-8 -*-
"""Motorized 3D scanner turntable - parametric CadQuery model (Massimiliano Sandrin, eMGi.it, MIT licence).

Usage:  python motorized_3d_scanner.py
Output: build/stl (parts already oriented for printing), build/step (same parts + assembly.step).

Reference (mm): z = 0 is the top face of the motor plate, z axis = rotation axis,
+X = motor, -Y = front (console), +Y = rear (USB-C socket). The comments in the code are in Italian.
"""
import math
import random
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cadquery as cq

# ============================================================ PARAMETRI (mm)
# --- percorsi
QUI = Path(__file__).resolve().parent / "build"
DIR_STL, DIR_STEP = QUI / "stl", QUI / "step"
DIR_BREP = QUI / "brep"                 # file di passaggio tra i processi
toll_mesh, toll_ang = 0.02, 0.12        # precisione degli STL (mm, rad)

# --- viti
m3_d, m3_foro, m3_pilota = 3.0, 3.4, 2.5        # vite M3, foro passante, foro pilota nella plastica
m3_testa_d, m3_svas_d, m3_svas_cil = 6.0, 6.4, 0.2   # testa svasata, svasatura, tratto cilindrico sopra la svasatura
m3_cil_d, m3_cil_h = 5.5, 3.0           # testa cilindrica (viti motore), caso piu' alto
m3_dado_ch, m3_dado_h = 5.5, 2.4        # dado M3
m25_d, m25_pilota, m25_testa_d, m25_testa_h = 2.5, 2.1, 5.0, 2.0   # viti M2,5 autofilettanti (schede)
gioco_fondo_vite = 0.8                  # il foro pilota e' piu' lungo della vite

# --- cuscinetto 16014 aperto
cus_di, cus_de, cus_h = 70.0, 110.0, 13.0
cus_d1, cus_D1 = 83.7, 96.24            # spallamento anello interno / esterno
cus_smusso = 0.6
cus_gioco = 0.5                         # gioco sul diametro di codolo e sede (tollera lotti e stampe diverse)
cost_n = 12                             # costoline a schiacciamento
cost_interf = 0.1                       # interferenza delle costoline sul diametro
cost_r = 1.0                            # raggio della costolina (larga circa 1,4 alla base)
cost_invito = 2.5                       # lunghezza dello smusso d'invito
fermo_aria = 0.35                       # codolo e sede piu' corti del cuscinetto: i fermi stringono da 12,85 a 13,15

# --- piano motore e perno
piano_r, piano_t = 118.0, 5.0
perno_spalla_d, perno_z = 78.0, 4.8     # spallamento e quota di appoggio dell'anello interno
perno_foro_r = 24.0                     # perno cavo
lab_t, lab_h = 2.5, 8.0                 # anello rialzato antipolvere
pb_r, pb_d, pb_h = 110.0, 9.0, 6.0      # bugne sul piano per le viti che vengono dalla base
pb_ang = [28, 65, 115, 180, 232, 308]   # lontane da pignone (0), presa USB (90) e console (270)
smusso_piede = 0.5                      # smusso contro il piede d'elefante
smusso_vista = 1.0                      # smusso degli spigoli a vista

# --- motore 28BYJ-48
mot_d, mot_h, mot_off = 28.0, 19.0, 8.0
mot_or_int, mot_or_t, mot_or_l = 35.0, 0.8, 7.0
mot_or_foro = 4.2                       # foro nelle orecchie
mot_boss_d, mot_boss_h = 9.0, 1.5       # collarino
mot_alb_d, mot_alb_pi, mot_alb_l, mot_alb_pil = 5.0, 3.0, 10.0, 6.0   # albero, piani, sporgenza, tratto coi piani
mot_cf_w, mot_cf_r = 15.0, 17.5         # copri-fili: larghezza e distanza massima dal centro corpo
mot_gioco_r = 0.3                       # gioco radiale del foro corpo
mot_reg = 0.5                           # regolazione radiale +/- (gioco pignone-corona)
mot_cf_foro_w, mot_cf_foro_r = 17.5, 19.5   # tacca abbondante per il copri-fili

# --- ingranaggi
modulo, z_cor, z_pig = 1.5, 90, 30
alfa = 20.0                             # angolo di pressione
gioco_denti = 0.15                      # riduzione dello spessore di ogni dente
ingr_h = 7.0
sm_ing_h, sm_ing = 0.4, 0.3             # primo tratto del pignone ridotto (piede d'elefante)

# --- corona
cor_labbro_di = 102.0
cor_top = 22.3                          # faccia su cui appoggia il piatto
cor_coll = 0.3                          # il collare sporge di tanto oltre la punta dei denti
cor_vite_r = 60.0
cor_n_viti = 6

# --- pignone
pig_collo_d = 20.0
pig_z0 = 2.6                            # sotto del collo (sopra il collarino del motore)
pig_denti_z0 = 4.6                      # sotto dei denti: 3,8 mm liberi sopra le orecchie
pig_tondo_fine = 5.2                    # fino a qui il foro e' tondo, poi coi piani
pig_g_tondo, pig_g_piani = 0.3, 0.2     # giochi del foro albero 

# --- fermi del cuscinetto
fe_t, fe_re = 2.5, 64.5                 # fermo esterno
fi_d, fi_t, fi_vite_r, fi_n = 78.0, 3.0, 29.5, 4   # fermo interno

# --- portapiatto (resta avvitato alla corona)
pia_r, pia_t = 121.5, 6.0
gonna_gioco, gonna_t, gonna_z = 1.5, 2.0, 2.0
centr_gioco, centr_t, centr_h = 0.3, 2.5, 4.0   # anello di centraggio sulla corona
nerv_n, nerv_t, nerv_h = 12, 2.4, 5.0   # nervature sotto il portapiatto

# --- piatto girevole a cambio rapido (un STL: uno bianco e uno nero) e anello marker
dis_r, dis_t = 125.0, 3.0
dis_z0 = 1.5                            # bordo inferiore: copre del tutto il portapiatto
dis_gioco, dis_guida = 0.3, 6.0         # gioco radiale e altezza della fascia che centra
dis_gioco_b, dis_cono = 0.8, 2.0        # gioco radiale sotto la fascia, altezza del cono d'invito
chi_ang, chi_r0, chi_r1 = [0, 120, 240], 99.0, 112.0    # 3 chiavi di trascinamento radiali
chi_w, chi_h, chi_incl = 10.0, 3.6, 25.0        # larghezza alla radice, altezza, inclinazione dei fianchi (gradi)
chi_gioco = 0.1                         # gioco per lato alle chiavi, a piatto appoggiato
chi_aria = 0.6                          # aria in fondo e in testa alla cava
pre_ang, pre_l, pre_h, pre_p, pre_z = [60, 180, 300], 60.0, 10.0, 1.3, 13.0   # prese per le dita (gola nel bordo)
mk_ri, mk_re = 104.0, 124.0
mk_t_fondo, mk_t_dis = 2.4, 0.6         # bianco 12 strati da 0,2 poi nero 3 strati
mk_perno_r, mk_perno_ang = 114.0, [20, 140, 260]
mk_perno_d, mk_foro_dis, mk_foro_an = 4.0, 4.4, 4.1
mk_perno_presa, mk_perno_interf = 1.8, 0.2   # tratto nell'anello, forzato di 0,1 sul diametro
mk_perno_l = 4.6
tap_interf = 0.1                        # interferenza del tappo sul diametro
mk_bordo = 1.5                          # bordo bianco interno ed esterno
mk_file = 3                             # file di tasselli
mk_seme = 2712                          # seme del disegno irregolare
mk_ang_min, mk_ang_max = 3.0, 11.0      # larghezza dei tasselli (gradi)
mk_sovr = 0.3                           # sovrapposizione dei tasselli (niente contatti di solo spigolo)

# --- base
base_t, base_fondo, base_hi = 3.0, 3.0, 38.0
col_d, col_canale, col_tetto = 10.0, 6.6, 3.2   # colonne con canale per la vite da sotto
sm_base = 1.2
vano_ri, vano_ang, vano_t, vano_h = 58.0, 44.0, 2.0, 20.0     # vani zavorra (due settori)
fer_ang = [48, 51, 54, 57, 60, 70, 73, 76, 79]  # feritoie dietro (specchiate)
fer_w = 2.5
fer_z = [(-40.0, -30.0), (-17.0, -10.0)]        # file bassa e alta
pd_pos = [(67.0, 67.0), (-67.0, 67.0), (42.0, -122.0), (-42.0, -122.0)]  # piedini
pd_perno_d, pd_perno_h, pd_interf, pd_d, pd_h = 12.0, 2.5, 0.2, 22.0, 5.0
pd_pad_d = 18.0                         # rinforzo del fondo sopra il piedino

# --- ESP32 DevKit 30 pin (montata con i pin in su, cavetti sopra)
esp_l, esp_w, esp_t = 51.0, 28.0, 1.6
esp_fx, esp_fy = 47.4, 23.8
esp_c, esp_alt, esp_col_d = (0.0, 24.0), 8.0, 5.0
esp_comp_h, esp_pin_h, esp_cav_h = 4.0, 9.0, 14.0
# --- ULN2003
uln_x, uln_y, uln_t, uln_comp_h = 35.0, 32.0, 1.6, 12.0
uln_c, uln_gioco, uln_bordo_t = (0.0, -22.0), 1.0, 2.0
uln_alt, uln_bordo_h, uln_app = 3.0, 6.0, 4.0
fas_l, fas_w, fas_dy, fas_gola = 4.6, 2.2, 8.0, 1.4   # fascette: asola, mezza distanza, gola sotto il fondo
fas_dx = 1.6                            # distanza asola-bordo sede
# --- presa USB-C da pannello
usb_foro_w, usb_foro_h, usb_foro_r = 12.5, 6.0, 1.0
usb_fr_w, usb_fr_h, usb_fr_t = 15.6, 9.3, 1.5
usb_co_w, usb_co_h, usb_dietro = 12.0, 5.5, 9.0
usb_z, usb_parete, usb_y = -33.0, 2.0, 117.4   # centro, parete locale, faccia esterna spianata
usb_culla_g, usb_culla_t, usb_culla_l = 2.3, 2.0, 9.0   # culla dietro: spazio per la colla

# --- console e pannello (faccia a 45 gradi)
con_w2, con_r = 56.0, 8.0               # mezza larghezza, raggio angoli in pianta
con_y0, con_y1 = -121.0, -156.0         # inizio e fine della faccia inclinata (scende di altrettanto)
con_ledge = 3.0                         # spessore del telaio sotto il pannello
con_cresta = 1.0                        # spianatura della cresta in basso, dove appoggia il pannello
con_ap_x, con_ap_s = 49.0, 18.0         # mezza apertura
con_muro_y = -118.5                     # parete dietro il pannello: dal fondo regge l'architrave a 45 gradi
con_gal_x, con_gal_w = [-21.0, 23.0], 18.0      # gallerie cavi nella parete: centri, mezza larghezza
con_gal_z, con_gal_tetto = -19.0, 4.0   # colmo delle gallerie e mezza larghezza del tratto piano (lati a 45 gradi)
con_col_x = 44.0                        # da qui in fuori le colonne delle viti del pannello
pan_x, pan_s, pan_t, pan_r, pan_gioco = 52.0, 21.0, 3.0, 4.0, 0.3
pan_sm = 0.8                            # smusso del bordo a vista
pan_vx, pan_vs = 46.8, 16.2             # viti del pannello
# OLED 0,96"
ol_x, ol_lato, ol_pcb, ol_vetro_t = -21.0, 27.3, 1.2, 1.5
ol_vetro_w, ol_vetro_h = 26.7, 19.3
ol_att_w, ol_att_h = 21.74, 10.86       # area attiva
ol_gioco, ol_aria = 0.6, 1.0            # gioco per lato, aria davanti al vetro
ol_fin_w, ol_fin_h, ol_fin_sm = 24.2, 13.2, 1.5   # finestra e svasatura
ol_app_x, ol_app_s = 8.0, 11.2          # gli appoggi toccano la basetta solo oltre queste quote (fuori dal vetro)
ol_bordo_t, ol_bordo_h = 2.0, 1.0
ol_pcb_max = 1.8                        # spazio per la basetta sotto i fermi
ol_post_x, ol_post_s, ol_post_d = 18.5, 9.0, 6.0
ol_fermo_t, ol_fermo_l, ol_fermo_sovr = 2.4, 25.0, 2.5
# pulsante
pu_x, pu_foro, pu_tot, pu_sporg = 13.0, 12.4, 10.5, 1.5
pu_lato, pu_int, pu_bx, pu_bs, pu_bt, pu_post_d = 12.0, 24.0, 20.0, 32.0, 1.6, 6.0
pu_corpo_h = 4.0
# cicalino
bz_x, bz_d, bz_h, bz_gioco, bz_t, bz_cup = 33.0, 12.0, 8.5, 0.4, 1.6, 6.0
bz_foro, bz_giro, bz_n = 1.8, 3.5, 6
pelle = 1.0                             # plastica che resta davanti ai fori ciechi

# --- sfondo a 3 lati per fogli A4 verticali (coordinate del modulo: x larghezza, y verso il retro, z su; foglio a y = 0)
n_moduli_retro, n_moduli_fianco = 2, 2
fg_w, fg_h, fg_toll, fg_t = 210.0, 297.0, 2.0, 0.15     # foglio A4, tolleranza, spessore per il disegno
sf_passo = 205.0                        # passo dei moduli: i fogli vicini si sovrappongono di 5 +/-2
sf_t, sf_h = 5.0, 296.0                 # telaio: spessore e altezza (sempre sotto il bordo del foglio)
sf_aria_g = 1.2                         # meta' dello spazio tra due telai (anima del giunto 2 + 0,2 per parte)
sf_bordo, sf_bordo_l = 14.0, 22.0       # larghezza cornice sopra/sotto e di lato
sf_trav, sf_rr = 8.0, 6.0               # larghezza delle traverse, raggio dei trafori
sf_lin_w, sf_rib = 12.0, 2.0            # linguetta laterale: larghezza e ribasso davanti (il giunto resta dietro il foglio)
sf_testa = 2.5                          # abbassamento della linguetta in alto (cappello del giunto)
sf_v_z, sf_v_g, sf_v_t, sf_v_l = 2.5, 0.8, 2.0, 4.7     # labbro a V: fondo, larghezza fondo, spessore, sporgenza
sf_v_sm = 0.6                           # spianatura delle punte del labbro
sf_g = 0.2                              # gioco dei giunti
gi_t_fr, gi_t_re, gi_anima = 1.65, 3.0, 2.0     # giunto: gamba davanti (nascosta), gamba dietro, anima
gi_h_piede, gi_h_alto, gi_re_l = 80.0, 40.0, 16.0       # altezza giunto basso / alto, lunghezza gamba dietro
gi_pia_t, gi_pia_l, gi_pia_w, gi_naz = 4.0, 75.0, 70.0, 4.0    # piede: spessore, sporgenza, larghezza, nervatura
an_fess = 0.65                          # fessura dell'angolo in cui passa il bordo del foglio del retro
an_fess_l = 4.5
cl_w, cl_t, cl_t_d, cl_apre = 10.0, 1.8, 2.4, 0.4       # molletta: larghezza, gamba davanti, gamba dietro, forzamento
cl_l, cl_l_d, cl_rr = 12.0, 20.0, 1.2   # molletta: lunghezza utile davanti e dietro, raccordo alla radice
n_mollette = 14                         # 2 per foglio + 2 di scorta

# --- materiali: densita' g/cm3
DENS = {"PLA": 1.24, "PETG": 1.27, "TPU": 1.21}

# ============================================================ QUOTE DERIVATE
rp_cor, rp_pig = modulo * z_cor / 2, modulo * z_pig / 2
interasse = rp_cor + rp_pig             # 90: rapporto 3:1
mot_x = interasse - mot_off             # centro corpo, verso l'interno
ra_cor = rp_cor + modulo
rc_cor = ra_cor + cor_coll              # raggio del collare sopra i denti
cus_z1 = perno_z + cus_h                # sopra del cuscinetto
cor_z0 = cus_z1 - (cus_h - fermo_aria)  # sotto della corona
codolo_top = perno_z + cus_h - fermo_aria
codolo_r = (cus_di - cus_gioco) / 2
sede_r = (cus_de + cus_gioco) / 2
fi_top = cus_z1 + fi_t
pia_top = cor_top + pia_t
gonna_ri = piano_r + gonna_gioco
dis_top = pia_top + dis_t
z_rim = -piano_t                        # bordo superiore della base
z_fin = z_rim - base_hi                 # fondo interno
z_f = z_fin - base_fondo                # sotto della base
base_ri = piano_r - base_t
con_dz = con_y0 - con_y1                # la faccia scende quanto avanza: 45 gradi
con_c = (0.0, (con_y0 + con_y1) / 2, z_rim - con_dz / 2)
PL_CON = cq.Plane(origin=con_c, xDir=(1, 0, 0), normal=(0, -1, 1))   # z locale = verso l'esterno
R2 = math.sqrt(2)
ol_post_h = ol_vetro_t + ol_aria + ol_pcb_max
pu_post_h = pu_tot - pu_sporg - pan_t


# ============================================================ UTILITA'
def cil(r, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").add(cq.Solid.makeCylinder(r, z1 - z0, cq.Vector(x, y, z0)))


def cono(r0, r1, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").add(cq.Solid.makeCone(r0, r1, z1 - z0, cq.Vector(x, y, z0)))


def scat(x0, x1, y0, y1, z0, z1, r=0.0):
    b = cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
    return b.edges("|Z").fillet(r) if r else b


def giro(pts):
    """Solido di rivoluzione da un profilo (r, z)."""
    return cq.Workplane("XZ").polyline(pts).close().revolve(360, (0, 0, 0), (0, 1, 0))


def polare(r, a):
    return r * math.cos(math.radians(a)), r * math.sin(math.radians(a))


def ruota(w, a):
    return w.rotate((0, 0, 0), (0, 0, 1), a)


def svasa_su(x, y, z, t):
    """Foro M3 svasato con la testa in alto (faccia a quota z, spessore t)."""
    c = (m3_svas_d - m3_foro) / 2
    return (cil(m3_foro / 2, z - t - 1, z + 1, x, y)
            .union(cil(m3_svas_d / 2, z - m3_svas_cil, z + 1, x, y))
            .union(cono(m3_foro / 2, m3_svas_d / 2, z - m3_svas_cil - c, z - m3_svas_cil, x, y)))


def capovolto(w, z):
    """Specchio per rotazione: porta a testa in giu' attorno alla quota z (asse X)."""
    return w.rotate((0, 0, z), (1, 0, z), 180)


def inv(a):
    return math.tan(a) - a


def ingranaggio(z, h, z0, gioco=gioco_denti, d_ra=0.0):
    """Ruota a evolvente, denti a 20 gradi, un dente centrato sull'asse X."""
    pa = math.radians(alfa)
    rp = modulo * z / 2
    rb, ra, rf = rp * math.cos(pa), rp + modulo - d_ra, rp - 1.25 * modulo
    base = math.pi / (2 * z) - (gioco / 2) / rp + inv(pa)
    r0, n = max(rb, rf), 6
    fianco = []
    for i in range(n + 1):
        r = r0 + (ra - r0) * i / n
        fianco.append((r, base - inv(math.acos(min(1.0, rb / r)))))
    V = lambda r, a: cq.Vector(r * math.cos(a), r * math.sin(a), z0)
    ed, passo = [], 2 * math.pi / z
    for k in range(z):
        c = k * passo
        giu = [V(r, c - a) for r, a in fianco]
        su = [V(r, c + a) for r, a in reversed(fianco)]
        if r0 > rf + 1e-6:
            ed.append(cq.Edge.makeLine(V(rf, c - fianco[0][1]), giu[0]))
        ed.append(cq.Edge.makeSpline(giu))
        ed.append(cq.Edge.makeThreePointArc(giu[-1], V(ra, c), su[0]))
        ed.append(cq.Edge.makeSpline(su))
        if r0 > rf + 1e-6:
            ed.append(cq.Edge.makeLine(su[-1], V(rf, c + fianco[0][1])))
        a1, a2 = c + fianco[0][1], c + passo - fianco[0][1]
        ed.append(cq.Edge.makeThreePointArc(V(rf, a1), V(rf, (a1 + a2) / 2), V(rf, a2)))
    f = cq.Face.makeFromWires(cq.Wire.assembleEdges(ed))
    return cq.Workplane("XY").add(cq.Solid.extrudeLinear(f, cq.Vector(0, 0, h)))


# ============================================================ PEZZI (in posizione di assieme)
def fa_piano_motore():
    s = giro([(perno_foro_r + smusso_piede, -piano_t), (piano_r - smusso_piede, -piano_t),
              (piano_r, -piano_t + smusso_piede), (piano_r, lab_h - smusso_vista),
              (piano_r - smusso_vista, lab_h), (piano_r - lab_t, lab_h), (piano_r - lab_t, 0),
              (perno_spalla_d / 2, 0), (perno_spalla_d / 2, perno_z), (codolo_r, perno_z),
              (codolo_r, codolo_top - smusso_vista), (codolo_r - smusso_vista, codolo_top),
              (perno_foro_r, codolo_top), (perno_foro_r, -piano_t + smusso_piede)])
    rt = (cus_di + cost_interf) / 2                      # punta delle costoline
    inviluppo = giro([(0, perno_z), (rt, perno_z), (rt, codolo_top - cost_invito),
                      (codolo_r - cus_gioco / 2, codolo_top), (0, codolo_top)])
    cost = cq.Workplane("XY")
    for k in range(cost_n):
        cost = cost.add(cil(cost_r, perno_z - 0.5, codolo_top, *polare(rt - cost_r, (k + 0.5) * 360 / cost_n)))
    s = s.union(cost.combine().intersect(inviluppo.union(cil(perno_spalla_d / 2, 0, perno_z))))
    for a in pb_ang:
        x, y = polare(pb_r, a)
        s = s.union(cil(pb_d / 2, -1, pb_h, x, y).faces(">Z").edges().chamfer(smusso_piede))
    for a in pb_ang:
        x, y = polare(pb_r, a)
        s = s.cut(cil(m3_pilota / 2, -piano_t - 1, pb_h - pelle, x, y))
        s = s.cut(cono(m3_pilota / 2 + smusso_piede, m3_pilota / 2, -piano_t, -piano_t + smusso_piede, x, y))
    # motore: foro corpo allungato in senso radiale + tacca copri-fili + asole viti
    rb = mot_d / 2 + mot_gioco_r
    foro = (cq.Workplane("XY").workplane(offset=-piano_t - 1).center(mot_x, 0)
            .slot2D(2 * rb + 2 * mot_reg, 2 * rb).extrude(piano_t + 2))
    foro = foro.union(scat(mot_x - mot_cf_foro_r, mot_x, -mot_cf_foro_w / 2, mot_cf_foro_w / 2,
                           -piano_t - 1, 1, 1.5))
    for sy in (-1, 1):
        foro = foro.union(cq.Workplane("XY").workplane(offset=-piano_t - 1).center(mot_x, sy * mot_or_int / 2)
                          .slot2D(m3_foro + 2 * mot_reg, m3_foro).extrude(piano_t + 2))
    s = s.cut(foro)
    for k in range(fi_n):
        x, y = polare(fi_vite_r, 45 + k * 360 / fi_n)
        s = s.cut(cil(m3_pilota / 2, codolo_top - 11.0, codolo_top + 1, x, y))
    return s


def fa_corona():
    s = ingranaggio(z_cor, ingr_h, cor_z0)
    s = s.union(giro([(0, cor_z0 + ingr_h), (rc_cor, cor_z0 + ingr_h), (rc_cor, cor_top - smusso_piede),
                      (rc_cor - smusso_piede, cor_top), (0, cor_top)]))
    rl = cor_labbro_di / 2
    s = s.cut(giro([(0, cor_z0 - 1), (sede_r + 0.6, cor_z0 - 1), (sede_r + 0.6, cor_z0), (sede_r, cor_z0 + 0.6),
                    (sede_r, cus_z1), (rl, cus_z1), (rl, cor_top - smusso_piede), (rl + smusso_piede, cor_top),
                    (rl + smusso_piede, cor_top + 1), (0, cor_top + 1)]))
    rt = (cus_de - cost_interf) / 2
    vuoto = giro([(0, cor_z0 - 1), (sede_r + 0.6, cor_z0 - 1), (sede_r + 0.6, cor_z0), (sede_r + 0.1, cor_z0 + 0.5),
                  (rt, cor_z0 + cost_invito), (rt, cus_z1), (0, cus_z1)])
    cost = cq.Workplane("XY")
    for k in range(cost_n):
        cost = cost.add(cil(cost_r, cor_z0, cus_z1 + 0.5, *polare(rt + cost_r, (k + 0.5) * 360 / cost_n)))
    s = s.union(cost.combine().cut(vuoto))
    for k in range(cor_n_viti):
        a = k * 360 / cor_n_viti
        x, y = polare(cor_vite_r, a)                      # viti del fermo esterno, da sotto
        s = s.cut(cil(m3_pilota / 2, cor_z0 - 1, cor_z0 + 11.0, x, y))
        x, y = polare(cor_vite_r, a + 180 / cor_n_viti)   # viti del piatto, da sopra
        s = s.cut(cil(m3_pilota / 2, cor_top - 11.5, cor_top + 1, x, y))
    return s


def fa_pignone():
    z1 = pig_denti_z0 + ingr_h
    s = ingranaggio(z_pig, ingr_h - sm_ing_h, pig_denti_z0)
    s = s.union(ingranaggio(z_pig, sm_ing_h, z1 - sm_ing_h, gioco_denti + 2 * sm_ing, sm_ing))
    s = ruota(s, 180.0 / z_pig)                           # il vano sta di fronte al dente della corona
    s = s.union(cil(pig_collo_d / 2, pig_z0, pig_denti_z0 + 0.5).faces("<Z").edges().chamfer(smusso_piede))
    rt = (mot_alb_d + pig_g_tondo) / 2
    s = s.cut(cil(rt, pig_z0 - 1, pig_tondo_fine)).cut(cono(rt + smusso_piede, rt, pig_z0, pig_z0 + smusso_piede))
    p = (mot_alb_pi + pig_g_piani) / 2
    s = s.cut(cil((mot_alb_d + pig_g_piani) / 2, pig_tondo_fine - 0.1, z1 + 1)
              .intersect(scat(-p, p, -mot_alb_d, mot_alb_d, pig_tondo_fine - 0.2, z1 + 2)))
    return s.translate((interasse, 0, 0))


def fa_fermo_esterno():
    ri, z1 = cor_labbro_di / 2, perno_z
    z0, c = z1 - fe_t, smusso_piede
    s = giro([(ri + c, z0), (fe_re - c, z0), (fe_re, z0 + c), (fe_re, z1 - c), (fe_re - c, z1), (ri + c, z1),
              (ri, z1 - c), (ri, z0 + c)])
    for k in range(cor_n_viti):
        x, y = polare(cor_vite_r, k * 360 / cor_n_viti)
        s = s.cut(svasa_giu(x, y, z0, fe_t))
    return s


def svasa_giu(x, y, z, t):
    """Foro M3 svasato con la testa in basso (faccia a quota z)."""
    c = (m3_svas_d - m3_foro) / 2
    return (cil(m3_foro / 2, z - 1, z + t + 1, x, y)
            .union(cil(m3_svas_d / 2, z - 1, z + m3_svas_cil, x, y))
            .union(cono(m3_svas_d / 2, m3_foro / 2, z + m3_svas_cil, z + m3_svas_cil + c, x, y)))


def fa_fermo_interno():
    r, c = fi_d / 2, smusso_piede
    s = giro([(0, cus_z1), (r - c, cus_z1), (r, cus_z1 + c), (r, fi_top - c), (r - c, fi_top), (0, fi_top)])
    for k in range(fi_n):
        s = s.cut(svasa_su(*polare(fi_vite_r, 45 + k * 360 / fi_n), fi_top, fi_t))
    return s


def chiave(gioco=0.0, aria=0.0, su=0.0):
    """Chiave radiale a trapezio sotto il piatto girevole (con gioco e aria diventa la cava)."""
    k = math.tan(math.radians(chi_incl))
    h = chi_h + aria
    f = lambda z: chi_w / 2 + gioco + k * (z - pia_top)      # mezza larghezza alla quota z
    return (cq.Workplane("YZ").polyline([(-f(pia_top + su), pia_top + su), (f(pia_top + su), pia_top + su),
                                         (f(pia_top - h), pia_top - h), (-f(pia_top - h), pia_top - h)]).close()
            .extrude(chi_r1 - chi_r0 + 2 * aria).translate((chi_r0 - aria, 0, 0)))


def fa_portapiatto():
    c = smusso_piede
    s = giro([(0, cor_top), (gonna_ri, cor_top), (gonna_ri, gonna_z), (gonna_ri + gonna_t - c, gonna_z),
              (gonna_ri + gonna_t, gonna_z + c), (pia_r, pia_top - smusso_vista), (pia_r - smusso_vista, pia_top),
              (0, pia_top)])
    r0 = rc_cor + centr_gioco
    s = s.union(giro([(r0, cor_top + 0.1), (r0, cor_top - centr_h + c), (r0 + c, cor_top - centr_h),
                      (r0 + centr_t, cor_top - centr_h), (r0 + centr_t, cor_top + 0.1)]))
    for k in range(nerv_n):
        n = scat(r0 + centr_t / 2, gonna_ri + gonna_t / 2, -nerv_t / 2, nerv_t / 2, cor_top - nerv_h, cor_top + 0.1)
        n = n.cut(cil(r0 + centr_t / 2, cor_top - nerv_h - 1, cor_top))
        s = s.union(ruota(n, (k + 0.5) * 360 / nerv_n))
    for a in chi_ang:
        s = s.cut(ruota(chiave(chi_gioco, chi_aria, 0.5), a))
    for k in range(cor_n_viti):
        s = s.cut(svasa_su(*polare(cor_vite_r, (k + 0.5) * 360 / cor_n_viti), pia_top, pia_t))
    return s


def fa_piatto_girevole():
    c, r1, r2 = smusso_vista, pia_r + dis_gioco, pia_r + dis_gioco_b
    zg = pia_top - dis_guida
    s = giro([(0, pia_top), (r1, pia_top), (r1, zg), (r2, zg - dis_cono), (r2, dis_z0 + c), (r2 + c, dis_z0),
              (dis_r - c, dis_z0), (dis_r, dis_z0 + c), (dis_r, dis_top - c), (dis_r - c, dis_top), (0, dis_top)])
    for a in chi_ang:
        k = chiave(0, 0, 0.0)
        s = s.union(ruota(k.union(scat(chi_r0, chi_r1, -chi_w / 2, chi_w / 2, pia_top - 0.001, pia_top + 0.5)), a))
    # prese per le dita: gola nel bordo coi fianchi a 45 gradi, invisibile da sopra
    z, h = pre_z, pre_h / 2
    gola = giro([(dis_r - pre_p, z - h + pre_p), (dis_r + 1, z - h - 1), (dis_r + 1, z + h + 1), (dis_r - pre_p, z + h - pre_p)])
    for a in pre_ang:
        w = (cq.Workplane("XY").box(20, pre_l, pre_h + 4, centered=(True, True, True)).edges("|X").fillet(pre_h / 2)
             .translate((dis_r, 0, z)))
        s = s.cut(gola.intersect(ruota(w, a)))
    for a in mk_perno_ang:
        x, y = polare(mk_perno_r, a)
        s = s.cut(cil(mk_foro_dis / 2, pia_top - 1, dis_top + 1, x, y))
        s = s.cut(cono(mk_foro_dis / 2, mk_foro_dis / 2 + smusso_piede, dis_top - smusso_piede, dis_top, x, y))
    return s


def fa_tappo():
    """Chiude a filo i 3 fori dell'anello marker quando l'anello non si usa."""
    r, g = mk_foro_dis / 2, smusso_piede
    ri = r + tap_interf / 2
    return giro([(0, pia_top + 0.2), (r - 0.4, pia_top + 0.2), (ri, pia_top + 0.8), (ri, dis_top - g - 0.1),
                 (r + g - 0.15, dis_top - 0.1), (0, dis_top - 0.1)])


def tasselli_marker():
    """Disegno irregolare: per ogni fila tasselli di larghezza casuale (seme fisso), neri alternati."""
    rnd = random.Random(mk_seme)
    r0, r1 = mk_ri + mk_bordo, mk_re - mk_bordo
    dr = (r1 - r0) / mk_file
    out = []
    for i in range(mk_file):
        a, fine = rnd.uniform(0, 360), None
        a0, nero = a, True
        while a < a0 + 360 - 2 * mk_ang_min:
            w = min(rnd.uniform(mk_ang_min, mk_ang_max), a0 + 360 - mk_ang_min - a)
            if nero:
                out.append((r0 + i * dr, r0 + (i + 1) * dr, a, a + w))
            a, nero = a + w, not nero
    return out


def settore(r0, r1, a0, a1, z0, z1):
    p = lambda r, a: polare(r, a)
    am = (a0 + a1) / 2
    return (cq.Workplane("XY").workplane(offset=z0).moveTo(*p(r0, a0)).lineTo(*p(r1, a0))
            .threePointArc(p(r1, am), p(r1, a1)).lineTo(*p(r0, a1)).threePointArc(p(r0, am), p(r0, a0))
            .close().extrude(z1 - z0))


def fa_marker():
    z0 = dis_top
    zc, c = z0 + mk_t_fondo, smusso_piede
    f = giro([(mk_ri + c, z0), (mk_re - c, z0), (mk_re, z0 + c), (mk_re, zc - c), (mk_re - c, zc), (mk_ri + c, zc),
              (mk_ri, zc - c), (mk_ri, z0 + c)])
    for a in mk_perno_ang:
        f = f.cut(cil(mk_foro_an / 2, z0 - 1, z0 + mk_perno_presa + 0.05, *polare(mk_perno_r, a)))
    nero = None
    for r0, r1, a0, a1 in tasselli_marker():
        da = math.degrees(mk_sovr / mk_perno_r)
        s = settore(r0 - mk_sovr, r1 + mk_sovr, a0 - da, a1 + da, zc, zc + mk_t_dis)
        nero = s if nero is None else nero.union(s)
    return f, nero


def fa_spinotto():
    z1 = dis_top + mk_perno_presa
    z0, r, c = z1 - mk_perno_l, mk_perno_d / 2, 0.4
    rp = r + mk_perno_interf / 2
    return giro([(0, z0), (r - c, z0), (r, z0 + c), (r, dis_top - 0.1), (rp, dis_top + 0.2), (rp, z1 - c), (rp - c, z1), (0, z1)])


def fa_piedino():
    r, c = pd_d / 2, smusso_vista
    rp = (pd_perno_d + pd_interf) / 2
    return giro([(0, z_f - pd_h), (r - c, z_f - pd_h), (r, z_f - pd_h + c), (r, z_f - c), (r - c, z_f), (rp, z_f),
                 (rp, z_f + pd_perno_h - 0.8), (rp - 0.6, z_f + pd_perno_h - 0.2), (0, z_f + pd_perno_h - 0.2)])


def sotto_faccia(off_n, dz=0.0):
    """Prisma largo: tutto cio' che sta sotto la faccia inclinata, arretrata di off_n lungo la normale."""
    d = off_n * R2
    y1, y0 = -90.0, con_y1 - 20
    f = lambda y: z_rim + (y - con_y0) - d
    return (cq.Workplane("YZ").polyline([(y0, f(y0)), (y1, f(y1)), (y1, z_f - 80), (y0, z_f - 80)]).close()
            .extrude(2 * con_w2 + 20).translate((-con_w2 - 10, 0, 0)))


def colonne_pannello():
    """Una colonna piena per lato, dal fondo: porta i fori delle viti del pannello senza sbalzi ne' creste sottili."""
    rag = 3.6                                              # plastica attorno all'asse della vite, in pianta
    y0 = max(con_c[1] - pan_vs / R2 - rag, con_y1 + 1)
    p = None
    for sx in (-1, 1):
        x0, x1 = sorted((sx * con_col_x, sx * (con_w2 - 1)))
        b = scat(x0, x1, y0, -100.0, z_fin - 1, z_rim + 20)
        p = b if p is None else p.union(b)
    return p


def fa_base():
    # --- esterno: cilindro + cuneo della console
    est = cil(piano_r, z_f, z_rim)
    con = scat(-con_w2, con_w2, con_y1, -60, z_f, z_rim).edges("|Z and <Y").fillet(con_r)
    est = est.union(con.intersect(sotto_faccia(0.0)))
    est = est.faces("<Z").edges().chamfer(sm_base)
    # spigoli della console a vista: bordo della faccia inclinata
    est = est.faces(cq.selectors.DirectionMinMaxSelector(cq.Vector(0, -1, 1))).edges().chamfer(smusso_vista)
    # --- interno
    col = colonne_pannello()
    s = est.cut(cil(base_ri, z_fin, z_rim + 1).cut(scat(-200, 200, -200, -60, z_f, z_rim + 1).intersect(col)))
    lungo = con_dz * 2
    sotto_arch = (cq.Workplane(PL_CON).center(0, con_ap_s - lungo).rect(4 * con_ap_x, 2 * lungo)
                  .extrude(-2 * lungo))                      # sotto il filo alto dell'apertura: superficie a 45 gradi
    vano = scat(-con_ap_x, con_ap_x, con_y1 + base_t, con_muro_y, z_fin, z_rim)
    s = s.cut(vano.intersect(sotto_faccia(pan_t + con_ledge)).intersect(sotto_arch).cut(col))
    for xg in con_gal_x:
        q, d = con_gal_tetto, con_gal_w - con_gal_tetto
        s = s.cut(cq.Workplane("XZ").polyline([(xg - q, con_gal_z), (xg + q, con_gal_z), (xg + q + d, con_gal_z - d),
                                               (xg + q + d, z_fin), (xg - q - d, z_fin), (xg - q - d, con_gal_z - d)]).close()
                  .extrude(-(con_muro_y - 0.5) - 90).translate((0, -90, 0)))
    # sede del pannello e apertura
    g = pan_gioco
    s = s.cut(cq.Workplane(PL_CON).rect(2 * (pan_x + g), 2 * (pan_s + g)).extrude(-pan_t)
              .edges(cq.selectors.ParallelDirSelector(PL_CON.zDir)).fillet(pan_r + g))
    s = s.cut(cq.Workplane(PL_CON).rect(2 * con_ap_x, 2 * con_ap_s).extrude(-(pan_t + con_ledge + 1)).cut(col))
    yk, zk = con_c[1] + (pan_t - con_ap_s) / R2, con_c[2] - (pan_t + con_ap_s) / R2      # cresta tra battuta e apertura
    s = s.cut(scat(-con_col_x, con_col_x, yk - con_cresta - 0.5, yk + con_cresta + 0.5, zk - con_cresta, zk + 3))
    for sx in (-1, 1):
        for sv in (-1, 1):
            s = s.cut(cq.Workplane(PL_CON).center(sx * pan_vx, sv * pan_vs).circle(m3_pilota / 2).extrude(-(pan_t + 10.0)))
    # --- colonne con canale lungo per le viti del piano (da sotto)
    for a in pb_ang:
        x, y = polare(pb_r, a)
        w = ruota(scat(pb_r, base_ri + 1, -col_d / 2 + 1, col_d / 2 - 1, z_fin - 1, z_rim), a)
        s = s.union(cil(col_d / 2, z_fin - 1, z_rim, x, y).union(w))
    for a in pb_ang:
        x, y = polare(pb_r, a)
        zc = z_rim - col_tetto
        s = s.cut(cil(col_canale / 2, z_f - 1, zc, x, y)
                  .union(cono(col_canale / 2, m3_foro / 2, zc, zc + (col_canale - m3_foro) / 2, x, y))
                  .union(cil(m3_foro / 2, zc, z_rim + 1, x, y))
                  .union(cono(col_canale / 2 + smusso_piede, col_canale / 2, z_f, z_f + smusso_piede, x, y)))
    # --- vani zavorra
    for a in (0, 180):
        e = settore(vano_ri, base_ri + 1, a - vano_ang, a + vano_ang, z_fin - 1, z_fin + vano_h)
        da = math.degrees(vano_t / vano_ri)
        i = settore(vano_ri + vano_t, base_ri + 5, a - vano_ang + da, a + vano_ang - da, z_fin - 2, z_fin + vano_h + 1)
        s = s.union(e.cut(i))
    # --- feritoie
    for a0 in fer_ang:
        for a in (a0, 180 - a0):
            for z0, z1 in fer_z:
                f = scat(base_ri - 4, piano_r + 4, -fer_w / 2, fer_w / 2, z0, z1)
                f = f.edges("|X").fillet(fer_w / 2 - 0.05)
                s = s.cut(ruota(f, a))
    # --- piedini
    for x, y in pd_pos:
        s = s.union(cil(pd_pad_d / 2, z_fin - 1, z_fin + pd_perno_h, x, y))
    for x, y in pd_pos:
        rr = pd_perno_d / 2
        s = s.cut(cil(rr, z_f - 1, z_f + pd_perno_h, x, y))
        s = s.cut(cono(rr + smusso_piede, rr, z_f, z_f + smusso_piede, x, y))
    # --- ESP32
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = esp_c[0] + sx * esp_fx / 2, esp_c[1] + sy * esp_fy / 2
            s = s.union(cil(esp_col_d / 2, z_fin - 1, z_fin + esp_alt, x, y))
            s = s.cut(cil(m25_pilota / 2, z_fin, z_fin + esp_alt + 1, x, y))
    # --- ULN2003: bordo, appoggi agli angoli, asole e gole per due fascette
    ux, uy = uln_c
    ix, iy = uln_x / 2 + uln_gioco, uln_y / 2 + uln_gioco
    bt = uln_bordo_t
    s = s.union(scat(ux - ix - bt, ux + ix + bt, uy - iy - bt, uy + iy + bt, z_fin - 1, z_fin + uln_bordo_h, 2.0)
                .cut(scat(ux - ix, ux + ix, uy - iy, uy + iy, z_fin - 2, z_fin + uln_bordo_h + 1)))
    for sx in (-1, 1):
        for sy in (-1, 1):
            x0, x1 = sorted((ux + sx * (ix + 0.5), ux + sx * (ix - uln_gioco - uln_app)))
            y0, y1 = sorted((uy + sy * (iy + 0.5), uy + sy * (iy - uln_gioco - uln_app)))
            s = s.union(scat(x0, x1, y0, y1, z_fin - 1, z_fin + uln_alt))
    xa = ix + bt + fas_dx
    for sy in (-1, 1):
        y = uy + sy * fas_dy
        for sx in (-1, 1):
            x0, x1 = sorted((ux + sx * xa, ux + sx * (xa + fas_w)))
            s = s.cut(scat(x0, x1, y - fas_l / 2, y + fas_l / 2, z_f - 1, z_fin + 1))
        s = s.cut(scat(ux - xa - fas_w, ux + xa + fas_w, y - fas_l / 2, y + fas_l / 2, z_f - 1, z_f + fas_gola))
    # --- presa USB-C: faccia spianata fuori, parete locale, culla per la colla dentro
    fw, fh = usb_fr_w / 2 + 1.0, usb_fr_h / 2 + 1.0
    cw = usb_co_w / 2 + usb_culla_g
    zb = usb_z - usb_co_h / 2 - usb_culla_g
    s = s.union(scat(-cw - usb_culla_t, cw + usb_culla_t, base_ri - usb_culla_l, base_ri + 0.5, z_fin - 1, usb_z + usb_co_h / 2)
                .cut(scat(-cw, cw, base_ri - usb_culla_l - 1, base_ri + 2, zb, z_rim)))
    s = s.cut(scat(-fw, fw, usb_y, piano_r + 1, usb_z - fh, usb_z + fh).edges("|Y").fillet(1.5))
    s = s.cut(scat(-cw, cw, base_ri - 2, usb_y - usb_parete, zb, usb_z + usb_co_h / 2 + usb_culla_g))
    s = s.cut(scat(-usb_foro_w / 2, usb_foro_w / 2, base_ri - 2, piano_r + 1, usb_z - usb_foro_h / 2, usb_z + usb_foro_h / 2)
              .edges("|Y").fillet(usb_foro_r))
    return s


# ---- pannello: coordinate locali (x, s, w); faccia a vista w = 0, dietro w negativo
def lcil(r, w0, w1, x, s):
    return cil(r, -w1, -w0, x, s)


def lscat(x0, x1, s0, s1, w0, w1, r=0.0):
    return scat(x0, x1, s0, s1, -w1, -w0, r)


def fa_pannello():
    t = pan_t
    s = lscat(-pan_x, pan_x, -pan_s, pan_s, 0, t, pan_r).faces(">Z").edges().chamfer(pan_sm)
    # OLED: appoggi agli angoli (solo basetta), bordo di contenimento, colonnine dei fermi
    lat = ol_lato / 2 + ol_gioco
    est, ap = lat + ol_bordo_t, ol_vetro_t + ol_aria
    for sx in (-1, 1):
        for ss in (-1, 1):
            x0, x1 = sorted((ol_x + sx * ol_app_x, ol_x + sx * est))
            s0, s1 = sorted((ss * ol_app_s, ss * est))
            s = s.union(lscat(x0, x1, s0, s1, t - 0.5, t + ap + ol_bordo_h, 0.8)
                        .cut(lscat(ol_x - lat, ol_x + lat, -lat, lat, t + ap, t + 20)))
            s = s.union(lcil(ol_post_d / 2, t - 0.5, t + ol_post_h, ol_x + sx * ol_post_x, ss * ol_post_s))
    # pulsante, cicalino
    for ss in (-1, 1):
        s = s.union(lcil(pu_post_d / 2, t - 0.5, t + pu_post_h, pu_x, ss * pu_int / 2))
    rb = (bz_d + bz_gioco) / 2
    s = s.union(lcil(rb + bz_t, t - 0.5, t + bz_cup, bz_x, 0)).cut(lcil(rb, t, t + bz_cup + 1, bz_x, 0))
    # fori
    for sx in (-1, 1):
        for ss in (-1, 1):
            s = s.cut(lcil(m25_pilota / 2, pelle, t + ol_post_h + 1, ol_x + sx * ol_post_x, ss * ol_post_s))
            s = s.cut(svasa_su(sx * pan_vx, ss * pan_vs, 0, t))
    for ss in (-1, 1):
        s = s.cut(lcil(m25_pilota / 2, pelle, t + pu_post_h + 1, pu_x, ss * pu_int / 2))
    fin = lscat(ol_x - ol_fin_w / 2, ol_x + ol_fin_w / 2, -ol_fin_h / 2, ol_fin_h / 2, -1, t + 1, 1.0)
    sv = (cq.Workplane("XY").workplane(offset=-ol_fin_sm).center(ol_x, 0).rect(ol_fin_w, ol_fin_h)
          .workplane(offset=ol_fin_sm).rect(ol_fin_w + 2 * ol_fin_sm, ol_fin_h + 2 * ol_fin_sm).loft(combine=True))
    p = pu_foro / 2
    s = s.cut(fin).cut(sv).cut(lscat(pu_x - p, pu_x + p, -p, p, -1, t + 1, 1.0))
    s = s.cut(lcil(bz_foro / 2, -1, t + 1, bz_x, 0))
    for k in range(bz_n):
        dx, dy = polare(bz_giro, k * 360 / bz_n)
        s = s.cut(lcil(bz_foro / 2, -1, t + 1, bz_x + dx, dy))
    return s


def fa_fermo_oled(sx=1):
    w0 = pan_t + ol_post_h
    x0, x1 = ol_lato / 2 - ol_fermo_sovr, ol_post_x + ol_post_d / 2 + 0.2
    a, b = sorted((ol_x + sx * x0, ol_x + sx * x1))
    s = lscat(a, b, -ol_fermo_l / 2, ol_fermo_l / 2, w0, w0 + ol_fermo_t, 1.5).faces("<Z").edges().chamfer(smusso_piede)
    for ss in (-1, 1):
        s = s.cut(lcil(m25_d / 2 + 0.2, w0 - 1, w0 + ol_fermo_t + 1, ol_x + sx * ol_post_x, ss * ol_post_s))
    return s


# ============================================================ SFONDO (coordinate del modulo)
def fa_telaio():
    x0, x1 = sf_aria_g, sf_passo - sf_aria_g
    s = scat(x0, x1, 0, sf_t, 0, sf_h)
    # trafori: due campi per due, ognuno diviso da una diagonale
    a0, a1, b0, b1 = x0 + sf_bordo_l, x1 - sf_bordo_l, sf_bordo, sf_h - sf_bordo
    am, bm, m = (a0 + a1) / 2, (b0 + b1) / 2, sf_trav / 2
    for (xa, xb) in ((a0, am - m), (a1, am + m)):           # xa = lato esterno, xb = lato della traversa centrale
        for (za, zb) in ((b0, bm - m), (b1, bm + m)):
            dx, dz = xb - xa, zb - za
            L = math.hypot(dx, dz)
            kx, kz = m * L / abs(dz) * math.copysign(1, dx), m * L / abs(dx) * math.copysign(1, dz)
            for tri in ([(xa + kx, za), (xb, za), (xb, zb - kz)], [(xa, za + kz), (xb - kx, zb), (xa, zb)]):
                s = s.cut(cq.Workplane("XZ").polyline(tri).close().extrude(-sf_t - 2).translate((0, -1, 0))
                          .edges("|Y").fillet(sf_rr))
    # labbro a V che riceve il foglio
    z, g, l, t = sf_v_z, sf_v_g, sf_v_l, sf_v_t * R2
    q = sf_v_sm
    lab = [(0, 0), (-(g + t - z), 0), (-(g + l + t / 2 - q), z + l - t / 2 - q), (-(g + l + t / 2 - q), z + l - t / 2 + q),
           (-(g + l + q), z + l - q), (-(g + l - q), z + l - q), (-g, z), (0, z)]
    lx0, lx1 = x0 + sf_lin_w + sf_g, x1 - sf_lin_w - sf_g
    s = s.union(cq.Workplane("YZ").polyline(lab).close().extrude(lx1 - lx0).translate((lx0, 0, 0)))
    # linguette laterali
    for a, b in ((x0 - 1, x0 + sf_lin_w), (x1 - sf_lin_w, x1 + 1)):
        s = s.cut(scat(a, b, -20, sf_rib, -1, sf_h + 1)).cut(scat(a, b, -1, sf_t + 1, sf_h - sf_testa, sf_h + 1))
    return s.edges(cq.selectors.BoxSelector((x0 - 1, -1, sf_h - 1), (x1 + 1, sf_t + 1, sf_h + 1))).edges("|X").chamfer(smusso_piede)


def pianta_giunto(sx=(-1, 1)):
    """Sezione del giunto dritto a H: rettangoli (x0, x1, y0, y1)."""
    l, w = sf_aria_g + sf_lin_w - sf_g, gi_anima / 2
    yb = sf_t + sf_g
    r_ = [(-w, w, fg_t, yb + gi_t_re)]
    for s in sx:
        r_.append((*sorted((0, s * l)), fg_t, fg_t + gi_t_fr))
        r_.append((*sorted((0, s * gi_re_l)), yb, yb + gi_t_re))
    return r_


def pianta_angolo():
    """Angolo destro. Origine: incontro dei piani dei fogli; retro verso -x (dietro = +y), fianco verso -y (dietro = +x)."""
    l, w = sf_aria_g + sf_lin_w - sf_g, gi_anima
    yb, ye = sf_t + sf_g, sf_t + sf_g + gi_t_re
    xw = -gi_anima / 2                                     # il telaio del retro finisce a -(sf_aria_g)
    f0 = -an_fess                                          # davanti a questa quota sta la fiancata
    return [(xw - l + gi_anima / 2, 0.5, fg_t, fg_t + gi_t_fr), (xw, xw + w, fg_t, ye), (-gi_re_l, ye, yb, ye),   # retro
            (an_fess_l, ye, f0 - w, ye), (xw, ye, fg_t, ye),                       # blocco d'angolo (la fessura resta fuori)
            (fg_t, ye, f0 - w, f0), (fg_t, fg_t + gi_t_fr, f0 - w - l + sf_aria_g - sf_g, f0),    # fianco: anima e gamba davanti
            (yb, ye, f0 - w - gi_re_l, f0)]


def estrudi(ret, z0, z1):
    s = None
    for a, b, c, d in ret:
        k = scat(a, b, c, d, z0, z1)
        s = k if s is None else s.union(k)
    return s.clean()


def nervatura(x, y0, l, h):
    """Fazzoletto verticale nel piano YZ, dal giunto verso il retro."""
    return (cq.Workplane("YZ").polyline([(y0 - 1, 0), (y0 + l, 0), (y0 + l, gi_pia_t + 2), (y0, h), (y0 - 1, h)]).close()
            .extrude(gi_naz).translate((x - gi_naz / 2, 0, 0)))


def fa_piede_dritto():
    y0 = sf_t + sf_g
    s = estrudi(pianta_giunto(), 0, gi_h_piede)
    p = scat(-gi_pia_w / 2, gi_pia_w / 2, y0, y0 + gi_pia_l, 0, gi_pia_t).edges("|Z and >Y").fillet(12)
    return s.union(p.faces(">Z").edges(">Y").chamfer(smusso_vista)).union(nervatura(0, y0 + 1, gi_pia_l - 12, gi_h_piede))


def fa_giunto_alto():
    z0 = sf_h - gi_h_alto
    l = sf_aria_g + sf_lin_w - sf_g
    s = estrudi(pianta_giunto(), z0, sf_h)
    return s.union(scat(-l, l, fg_t, sf_t + sf_g + 1, sf_h - sf_testa + sf_g, sf_h))


def fa_angolo_basso():
    y0 = sf_t + sf_g
    s = estrudi(pianta_angolo(), 0, gi_h_piede)
    L = y0 + gi_pia_l
    p = scat(-gi_re_l, L, y0, L, 0, gi_pia_t).union(scat(y0, L, -gi_re_l, L, 0, gi_pia_t)).clean()
    p = p.edges("|Z").edges(cq.selectors.BoxSelector((L - 1, L - 1, -1), (L + 1, L + 1, 10))).fillet(12)
    n = nervatura(0, y0 + 1, gi_pia_l - 14, gi_h_piede)
    s = s.union(p).union(n.translate((y0 + gi_t_re - gi_naz / 2 - 0.5, 0, 0)))
    return s.union(ruota(n, -90).translate((0, y0 + gi_t_re - gi_naz / 2 - 0.5, 0)))


def fa_angolo_alto():
    z0 = sf_h - gi_h_alto
    s = estrudi(pianta_angolo(), z0, sf_h)
    l = sf_aria_g + sf_lin_w - sf_g
    zc = sf_h - sf_testa + sf_g
    yb, f0 = sf_t + sf_g + 1, -an_fess
    return (s.union(scat(-l, 0.5, fg_t, yb, zc, sf_h))
            .union(scat(fg_t, yb, f0 - gi_anima - l + sf_aria_g - sf_g, f0, zc, sf_h)))


def fa_molletta():
    """Profilo a U nel piano YZ, stampata di fianco. y come il modulo: davanti negativo."""
    g = sf_t + fg_t
    y0, y1 = -fg_t, g - fg_t + 0.1
    zt = sf_v_z + fg_h                                     # sta appoggiata sul bordo del foglio nominale
    f, d, k = cl_t, cl_t_d, cl_apre
    zf, zd = zt - cl_l, zt - cl_l_d
    pts = [(y0 - f - 0.6, zt + 2.2), (y1 + d, zt + 2.2), (y1 + d, zd), (y1 + 0.2, zd), (y1, zd + 0.6), (y1, zt), (y0, zt),
           (y0, zt - 3), (y0 + k, zf + 2.2), (y0 + k, zf + 1.4), (y0 - 1.0, zf), (y0 - f - 0.8, zf), (y0 - f + k - 0.2, zf + 2.6),
           (y0 - f, zt - 3)]
    s = cq.Workplane("YZ").polyline(pts).close().extrude(cl_w).translate((-cl_w / 2, 0, 0))
    B = cq.selectors.BoxSelector
    s = s.edges("|X").edges(B((-20, y0 - 0.05, zt - 0.05), (20, y1 + 0.05, zt + 0.05))).fillet(cl_rr)
    return s.edges("|X").edges(B((-20, -20, zt + 2), (20, 20, zt + 3))).fillet(cl_rr)


def fa_foglio(w=fg_w, dietro=0.0):
    return scat(-w / 2, w / 2, -fg_t + dietro, dietro, sf_v_z, sf_v_z + fg_h)


def sfondo_pezzi():
    """Tutti i pezzi dello sfondo in posizione attorno allo scanner. Ritorna {nome: (solido, colore)}."""
    zt = z_f - pd_h                                        # piano del tavolo
    X = n_moduli_retro * sf_passo / 2                      # piano dei fogli dei fianchi
    Y = n_moduli_fianco * sf_passo / 2                     # piano dei fogli del retro
    e = an_fess + gi_anima / 2                             # arretramento della prima anima del fianco
    D = {}
    tel, piede, alto, mol = fa_telaio(), fa_piede_dritto(), fa_giunto_alto(), fa_molletta()
    ab, aa = fa_angolo_basso(), fa_angolo_alto()

    def lato(nome, n, porta, sposta):
        for i in range(n):
            D[f"telaio_{nome}_{i + 1}"] = (porta(tel.translate((sposta + i * sf_passo, 0, 0))), "nero")
            cx = sposta + (i + 0.5) * sf_passo
            if nome == "destro" and i == 0 or nome == "sinistro" and i == n - 1:      # accostato al foglio del retro
                cx += (1 if nome == "destro" else -1) * (fg_w / 2 - (e + sf_passo / 2) + 2 * fg_t + 0.05)
            D[f"foglio_{nome}_{i + 1}"] = (porta(fa_foglio(dietro=0.0 if i % 2 == 0 else -fg_t).translate((cx, 0, 0))), "bianco")
            for k, dx in enumerate((-50, 50)):
                D[f"molletta_{nome}_{2 * i + k + 1}"] = (porta(mol.translate((sposta + (i + 0.5) * sf_passo + dx, 0, 0))), "nero")

    retro = lambda w: w.translate((-X, Y, zt))
    destro = lambda w: ruota(w, -90).translate((X, Y, zt))
    sinistro = lambda w: ruota(w, 90).translate((-X, Y - n_moduli_fianco * sf_passo, zt))
    lato("retro", n_moduli_retro, retro, 0.0)
    lato("destro", n_moduli_fianco, destro, e)
    lato("sinistro", n_moduli_fianco, sinistro, -e)
    for i in range(1, n_moduli_retro):
        D[f"piede_retro_{i}"] = (retro(piede.translate((i * sf_passo, 0, 0))), "nero")
        D[f"giunto_retro_{i}"] = (retro(alto.translate((i * sf_passo, 0, 0))), "nero")
    for nome, porta, f in (("destro", destro, lambda i: e + i * sf_passo),
                           ("sinistro", sinistro, lambda i: -e + (n_moduli_fianco - i) * sf_passo)):
        for i in range(1, n_moduli_fianco + 1):
            D[f"piede_{nome}_{i}"] = (porta(piede.translate((f(i), 0, 0))), "nero")
            if i < n_moduli_fianco:
                D[f"giunto_{nome}_{i}"] = (porta(alto.translate((f(i), 0, 0))), "nero")
    for n, w in (("basso", ab), ("alto", aa)):
        D[f"angolo_{n}_dx"] = (w.translate((X, Y, zt)), "nero")
        D[f"angolo_{n}_sx"] = (w.mirror("YZ").translate((-X, Y, zt)), "nero")
    return D


# ============================================================ COMPONENTI (segnaposto)
def fa_cuscinetto():
    c = cus_smusso
    def an(r0, r1):
        return giro([(r0 + c, perno_z), (r1 - c, perno_z), (r1, perno_z + c), (r1, cus_z1 - c), (r1 - c, cus_z1),
                     (r0 + c, cus_z1), (r0, cus_z1 - c), (r0, perno_z + c)])
    zc = perno_z + cus_h / 2
    g = giro([(cus_d1 / 2 + 0.3, zc - 4), (cus_D1 / 2 - 0.3, zc - 4), (cus_D1 / 2 - 0.3, zc + 4), (cus_d1 / 2 + 0.3, zc + 4)])
    return an(cus_di / 2, cus_d1 / 2), an(cus_D1 / 2, cus_de / 2), g


def fa_motore():
    z1 = mot_or_t                                          # le orecchie appoggiano sul piano
    s = cil(mot_d / 2, z1 - mot_h, z1, mot_x)
    o = (cq.Workplane("XY").center(mot_x, 0).slot2D(mot_or_int + mot_or_l, mot_or_l, 90).extrude(mot_or_t))
    s = s.union(o).union(scat(mot_x - mot_cf_r, mot_x, -mot_cf_w / 2, mot_cf_w / 2, z1 - mot_h, z1 - 1))
    s = s.union(cil(mot_boss_d / 2, z1 - 0.1, z1 + mot_boss_h, interasse)).cut(cil(mot_alb_d / 2, z1, z1 + mot_boss_h + 1, interasse))
    for sy in (-1, 1):
        s = s.cut(cil(mot_or_foro / 2, -0.01, z1 + 1, mot_x, sy * mot_or_int / 2))
    zt = z1 + mot_alb_l
    a = cil(mot_alb_d / 2, z1 + 0.1, zt, interasse)
    p = mot_alb_pi / 2
    taglio = scat(interasse - 5, interasse + 5, -5, 5, zt - mot_alb_pil, zt + 1).cut(
        scat(interasse - p, interasse + p, -6, 6, zt - mot_alb_pil - 1, zt + 2))
    return s, a.cut(taglio)


def vite_svasata(L):
    """Testa in alto, faccia della testa a z = 0, gambo verso il basso."""
    c = (m3_testa_d - m3_d) / 2
    e = 0.02
    return cono(m3_d / 2, m3_testa_d / 2 - e, -c, 0).union(cil(m3_d / 2, -L, -c + 0.1))


def vite_cil(d, L, td, th):
    return cil(td / 2, 0, th).union(cil(d / 2, -L, 0.1))


def fa_esp():
    x, y = esp_c
    z = z_fin + esp_alt
    s = scat(x - esp_l / 2, x + esp_l / 2, y - esp_w / 2, y + esp_w / 2, z, z + esp_t)
    s = s.union(scat(x - 20, x + esp_l / 2, y - 9, y + 9, z - esp_comp_h, z + 0.1))
    for sy in (-1, 1):
        y0 = y + sy * 12.7
        s = s.union(scat(x - 19, x + 19, y0 - 1.25, y0 + 1.25, z + esp_t - 0.1, z + esp_t + esp_pin_h + esp_cav_h - 6))
    for sx in (-1, 1):
        for sy in (-1, 1):
            s = s.cut(cil(1.5, z - 1, z + esp_t + 1, x + sx * esp_fx / 2, y + sy * esp_fy / 2))
    return s


def fa_uln():
    x, y = uln_c
    z = z_fin + uln_alt
    return scat(x - uln_x / 2, x + uln_x / 2, y - uln_y / 2, y + uln_y / 2, z, z + uln_t).union(
        scat(x - 14, x + 14, y - 12, y + 12, z + uln_t - 0.1, z + uln_t + uln_comp_h))


def fa_usb():
    s = scat(-usb_fr_w / 2, usb_fr_w / 2, usb_y, usb_y + usb_fr_t, usb_z - usb_fr_h / 2, usb_z + usb_fr_h / 2)
    return s.union(scat(-usb_co_w / 2, usb_co_w / 2, usb_y - usb_parete - usb_dietro, usb_y + 0.1,
                        usb_z - usb_co_h / 2, usb_z + usb_co_h / 2))


def fa_oled():
    w = pan_t + ol_vetro_t + ol_aria
    m = ol_lato / 2
    s = lscat(ol_x - m, ol_x + m, -m, m, w, w + ol_pcb)
    s = s.union(lscat(ol_x - ol_vetro_w / 2, ol_x + ol_vetro_w / 2, -ol_vetro_h / 2, ol_vetro_h / 2, w - ol_vetro_t, w + 0.1))
    return s.union(lscat(ol_x - 5.1, ol_x + 5.1, m - 2.8, m - 0.3, w + ol_pcb - 0.1, w + ol_pcb + 14.0))   # connettore + cavetti


def fa_pulsante():
    w = pan_t + pu_post_h
    s = lscat(pu_x - pu_bx / 2, pu_x + pu_bx / 2, -pu_bs / 2, pu_bs / 2, w, w + pu_bt)
    for ss in (-1, 1):
        s = s.cut(lcil(m25_d / 2 + 0.2, w - 1, w + pu_bt + 1, pu_x, ss * pu_int / 2))
    c = pu_lato / 2
    s = s.union(lscat(pu_x - c, pu_x + c, -c, c, w - pu_corpo_h, w + 0.1))
    return s.union(lscat(pu_x - c + 0.1, pu_x + c - 0.1, -c + 0.1, c - 0.1, -pu_sporg, w - pu_corpo_h + 0.1))


def in_console(w):
    return cq.Workplane("XY").add(w.combine().val().moved(cq.Location(PL_CON)))


# ============================================================ ASSIEME, ESPORTAZIONE
COL = {"nero": (0.09, 0.09, 0.10), "grigio": (0.35, 0.36, 0.38), "bianco": (0.93, 0.93, 0.92), "arancio": (0.90, 0.42, 0.10),
       "acciaio": (0.70, 0.72, 0.75), "blu": (0.10, 0.25, 0.65), "verde": (0.05, 0.40, 0.18), "ottone": (0.85, 0.65, 0.25)}


PESANTI = ["fa_base", "fa_piano_motore", "fa_corona", "fa_pignone", "fa_portapiatto", "fa_piatto_girevole", "fa_marker",
           "fa_pannello", "fa_telaio", "fa_piede_dritto", "fa_giunto_alto", "fa_angolo_basso", "fa_angolo_alto", "fa_molletta"]


def _fabbrica(nome):
    """Costruisce un pezzo in un processo separato e lo restituisce come testo BREP."""
    w = globals()[nome]()
    out = []
    for i, k in enumerate(w if isinstance(w, tuple) else (w,)):
        f = DIR_BREP / f"f_{nome}_{i}.brep"
        k.combine().val().exportBrep(str(f))
        out.append(str(f))
    return nome, out


def prepara(ex):
    """Sostituisce le funzioni dei pezzi pesanti con il risultato gia' calcolato in parallelo."""
    for nome, files in ex.map(_fabbrica, PESANTI):
        ws = tuple(cq.Workplane("XY").add(cq.Shape.importBrep(f)) for f in files)
        globals()[nome] = (lambda v: lambda: v)(ws if len(ws) > 1 else ws[0])


def costruisci():
    P, C, V = {}, {}, []       # pezzi stampati, componenti, viti
    P["base_guscio"] = (fa_base(), "nero")
    P["piano_motore"] = (fa_piano_motore(), "grigio")
    P["corona"] = (fa_corona(), "arancio")
    P["pignone"] = (fa_pignone(), "arancio")
    P["fermo_esterno"] = (fa_fermo_esterno(), "grigio")
    P["fermo_interno"] = (fa_fermo_interno(), "grigio")
    P["portapiatto"] = (fa_portapiatto(), "grigio")
    P["piatto_girevole"] = (fa_piatto_girevole(), "nero")
    mb, mn = fa_marker()
    P["marker_bianco"], P["marker_nero"] = (mb, "bianco"), (mn, "nero")
    for k, a in enumerate(mk_perno_ang):
        P[f"spinotto_{k + 1}"] = (fa_spinotto().translate((*polare(mk_perno_r, a), 0)), "nero")
    P["pannello_comandi"] = (in_console(fa_pannello()), "grigio")
    P["fermo_oled_1"] = (in_console(fa_fermo_oled(-1)), "nero")
    P["fermo_oled_2"] = (in_console(fa_fermo_oled(1)), "nero")
    for k, (x, y) in enumerate(pd_pos):
        P[f"piedino_{k + 1}"] = (fa_piedino().translate((x, y, 0)), "nero")

    C["cus_interno"], C["cus_esterno"], C["cus_gabbia"] = [(w, "acciaio") for w in fa_cuscinetto()]
    m, a = fa_motore()
    C["motore"], C["albero"] = (m, "acciaio"), (a, "ottone")
    C["esp32"], C["uln2003"], C["presa_usbc"] = (fa_esp(), "blu"), (fa_uln(), "verde"), (fa_usb(), "acciaio")
    C["oled"], C["pulsante"] = (in_console(fa_oled()), "blu"), (in_console(fa_pulsante()), "arancio")
    C["cicalino"] = (in_console(lcil(bz_d / 2, pan_t, pan_t + bz_h, bz_x, 0)), "acciaio")

    def vite(nome, w, pos, verso, tipo, filetto, presa, testa_d, console=False):
        """verso: +1 testa in alto, -1 testa in basso. presa = mm di filetto utile previsto."""
        if verso < 0:
            w = w.rotate((0, 0, 0), (1, 0, 0), 180)
        w = w.translate(pos)
        asse, p = (0.0, 0.0, float(verso)), pos
        if console:
            w = in_console(w)
            asse = tuple(verso * v for v in PL_CON.zDir.toTuple())
            p = PL_CON.toWorldCoords(pos).toTuple()
        C[nome] = (w, "ottone")
        V.append({"nome": nome, "tipo": tipo, "pos": p, "asse": asse, "filetto": filetto, "presa": presa, "testa_d": testa_d})

    aff = m3_svas_cil + (m3_svas_d - m3_testa_d) / 2       # affondamento della testa svasata
    v12, v16 = vite_svasata(12.0), vite_svasata(16.0)
    zc = z_rim - col_tetto + (col_canale - m3_testa_d) / 2
    for k, a in enumerate(pb_ang):
        vite(f"v_base_{k + 1}", v12, (*polare(pb_r, a), zc), -1, "M3x12 svasata", "piano_motore", zc + 12 - z_rim, m3_testa_d)
    for k in range(fi_n):
        vite(f"v_fint_{k + 1}", v12, (*polare(fi_vite_r, 45 + k * 360 / fi_n), fi_top - aff), 1, "M3x12 svasata",
             "piano_motore", codolo_top - (fi_top - aff - 12), m3_testa_d)
    for k in range(cor_n_viti):
        vite(f"v_fest_{k + 1}", v12, (*polare(cor_vite_r, k * 360 / cor_n_viti), perno_z - fe_t + aff), -1, "M3x12 svasata",
             "corona", perno_z - fe_t + aff + 12 - cor_z0, m3_testa_d)
        vite(f"v_piatto_{k + 1}", v16, (*polare(cor_vite_r, (k + 0.5) * 360 / cor_n_viti), pia_top - aff), 1, "M3x16 svasata",
             "corona", cor_top - (pia_top - aff - 16), m3_testa_d)
    for k, sy in enumerate((-1, 1)):
        pos = (mot_x, sy * mot_or_int / 2, mot_or_t)
        vite(f"v_motore_{k + 1}", vite_cil(m3_d, 10.0, m3_cil_d, m3_cil_h), pos, 1, "M3x10 testa cilindrica", "", 0, m3_cil_d)
        dado = (cq.Workplane("XY").polygon(6, m3_dado_ch / math.cos(math.pi / 6)).extrude(m3_dado_h)
                .cut(cil(m3_d / 2, -1, m3_dado_h + 1)))
        dado = dado.rotate((0, 0, 0), (0, 0, 1), 0).translate((pos[0], pos[1], -piano_t - m3_dado_h))
        C[f"dado_motore_{k + 1}"] = (dado, "ottone")
    n = 0
    for sx in (-1, 1):
        for ss in (-1, 1):
            n += 1
            vite(f"v_pann_{n}", v12, (sx * pan_vx, ss * pan_vs, -aff), 1, "M3x12 svasata", "base_guscio", aff + 12 - pan_t, m3_testa_d, True)
            v = vite_cil(m25_d, 8.0, m25_testa_d, m25_testa_h)
            w = pan_t + ol_post_h + ol_fermo_t
            vite(f"v_oled_{n}", v, (ol_x + sx * ol_post_x, ss * ol_post_s, -w), -1, "M2,5x8 autofilettante",
                 "pannello_comandi", 8 - ol_fermo_t, m25_testa_d, True)
            z = z_fin + esp_alt + esp_t
            vite(f"v_esp_{n}", v, (esp_c[0] + sx * esp_fx / 2, esp_c[1] + ss * esp_fy / 2, z), 1, "M2,5x8 autofilettante",
                 "base_guscio", 8 - esp_t, m25_testa_d)
    for k, ss in enumerate((-1, 1)):
        vite(f"v_puls_{k + 1}", vite_cil(m25_d, 8.0, m25_testa_d, m25_testa_h), (pu_x, ss * pu_int / 2, -(pan_t + pu_post_h + pu_bt)),
             -1, "M2,5x8 autofilettante", "pannello_comandi", 8 - pu_bt, m25_testa_d, True)
    return P, C, V


def a_terra(w):
    b = w.combine().val().BoundingBox()
    return w.translate((-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))


# nome STL: (pezzo, capovolto, quantita', materiale, colore, orientamento)
def stampa(P):
    p = lambda n: P[n][0]
    marker = p("marker_bianco").union(p("marker_nero"))
    X = lambda w: capovolto(w, 0)
    return {
        "base_guscio": (p("base_guscio"), 1, "PLA", "nero opaco", "fondo sul piatto"),
        "piano_motore": (p("piano_motore"), 1, "PETG", "nero opaco", "faccia piana sotto, perno in alto"),
        "corona": (X(p("corona")), 1, "PETG", "nero", "faccia del piatto sotto, denti in alto"),
        "pignone": (X(p("pignone")), 1, "PETG", "nero", "denti sotto, collo in alto"),
        "fermo_esterno": (p("fermo_esterno"), 1, "PETG", "nero", "svasature sotto"),
        "fermo_interno": (X(p("fermo_interno")), 1, "PETG", "nero", "svasature sotto"),
        "portapiatto": (X(p("portapiatto")), 1, "PLA", "nero opaco", "faccia superiore sotto, gonna in alto"),
        "piatto_girevole": (X(p("piatto_girevole")), 2, "PLA", "1 bianco opaco + 1 nero opaco", "faccia a vista sotto"),
        "tappo_marker": (X(fa_tappo()), 6, "PLA", "3 bianco opaco + 3 nero opaco", "testa sotto"),
        "anello_marker": (marker, 1, "PLA", "bianco opaco + nero opaco", "disegno in alto"),
        "spinotto_marker": (X(p("spinotto_1")), 3, "PLA", "nero opaco", "in piedi, parte grossa sotto"),
        "pannello_comandi": (cq.Workplane("XY").add(fa_pannello().combine().val()).rotate((0, 0, 0), (1, 0, 0), 180), 1, "PLA",
                             "nero opaco", "faccia a vista sotto"),
        "fermo_oled": (fa_fermo_oled(1).rotate((0, 0, 0), (1, 0, 0), 180), 2, "PLA", "nero opaco", "di piatto"),
        "piedino_tpu": (p("piedino_1"), 4, "TPU", "nero", "disco sotto, perno in alto"),
        **{n: (w, q, "PLA", "nero opaco", o) for n, w, q, o in (
            ("sfondo_telaio", fa_telaio().rotate((0, 0, 0), (1, 0, 0), -90), n_moduli_retro + 2 * n_moduli_fianco,
             "in piano, retro sotto, labbro in alto"),
            ("sfondo_piede_dritto", fa_piede_dritto(), n_moduli_retro - 1 + 2 * n_moduli_fianco, "in piedi sul piede"),
            ("sfondo_giunto_alto", X(fa_giunto_alto()), n_moduli_retro - 1 + 2 * (n_moduli_fianco - 1), "cappello sotto"),
            ("sfondo_angolo_90_basso_dx", fa_angolo_basso(), 1, "in piedi sul piede"),
            ("sfondo_angolo_90_basso_sx", fa_angolo_basso().mirror("YZ"), 1, "in piedi sul piede"),
            ("sfondo_angolo_90_alto_dx", X(fa_angolo_alto()), 1, "cappello sotto"),
            ("sfondo_angolo_90_alto_sx", X(fa_angolo_alto().mirror("YZ")), 1, "cappello sotto"),
            ("sfondo_molletta", fa_molletta().rotate((0, 0, 0), (0, 1, 0), 90), n_mollette, "di fianco"))},
    }


def esporta(compito):
    """Un file per processo: (brep, percorso, tipo)."""
    brep, dst = compito
    w = cq.Workplane("XY").add(cq.Shape.importBrep(brep))
    if dst.endswith(".stl"):
        cq.exporters.export(w, dst, tolerance=toll_mesh, angularTolerance=toll_ang)
    else:
        cq.exporters.export(w, dst)
    return dst


# nome inglese dei file; _xN = quantita' da stampare
NOMI = {"base_guscio": "base_shell",
        "piano_motore": "motor_plate",
        "corona": "ring_gear",
        "pignone": "pinion",
        "fermo_esterno": "outer_bearing_retainer",
        "fermo_interno": "inner_bearing_retainer",
        "portapiatto": "platter_carrier",
        "piatto_girevole": "turntable_x2",
        "tappo_marker": "marker_hole_plug_x6",
        "anello_marker": "marker_ring",
        "spinotto_marker": "marker_pin_x3",
        "pannello_comandi": "control_panel",
        "fermo_oled": "oled_clip_x2",
        "piedino_tpu": "tpu_foot_x4",
        "sfondo_telaio": "backdrop_frame_x6",
        "sfondo_piede_dritto": "backdrop_straight_foot_x5",
        "sfondo_giunto_alto": "backdrop_top_joint_x3",
        "sfondo_angolo_90_basso_dx": "backdrop_corner_bottom_right",
        "sfondo_angolo_90_basso_sx": "backdrop_corner_bottom_left",
        "sfondo_angolo_90_alto_dx": "backdrop_corner_top_right",
        "sfondo_angolo_90_alto_sx": "backdrop_corner_top_left",
        "sfondo_molletta": "backdrop_clip_x14"}


def main():
    for d in (DIR_STL, DIR_STEP, DIR_BREP):
        d.mkdir(parents=True, exist_ok=True)
    ex = ProcessPoolExecutor(6)
    prepara(ex)
    P, C, _ = costruisci()
    ass, compiti = cq.Assembly(name="motorized_3d_scanner"), []
    for D in (P, C, sfondo_pezzi()):
        for n, (w, col) in D.items():
            v = w.combine().val()
            if not v.isValid():
                print("solido non valido:", n)
            ass.add(v, name=n, color=cq.Color(*COL[col]))
    for n, (w, q, mat, col, ori) in stampa(P).items():
        b = str(DIR_BREP / f"s_{n}.brep")
        a_terra(w).combine().val().exportBrep(b)
        compiti += [(b, str(DIR_STL / f"{NOMI[n]}.stl")), (b, str(DIR_STEP / f"{NOMI[n]}.step"))]
        print(f"{NOMI[n]:32s} x{q:<3d} {mat:5s} {col} - {ori}")
    fut = [ex.submit(esporta, c) for c in compiti]
    ass.export(str(DIR_STEP / "assembly.step"))
    for f in fut:
        f.result()
    ex.shutdown()


if __name__ == "__main__":
    main()
