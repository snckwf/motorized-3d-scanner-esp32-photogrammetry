# -*- coding: utf-8 -*-
"""Phone stand geometry (Massimiliano Sandrin, eMGi.it, MIT licence). Run it to print the tilt table.
Pose del supporto telefono: matrici 4x4 e inclinazione necessaria. Solo libreria standard (usato da modello, verifica e render).
Gruppi: F fermo (binari, aggancio), S slitta (spalle, archi), C carrello (pattini), T testa (piastra, pinza, telefono).
F e S sono in coordinate tavolo (z = 0 tavolo, y = -distanza dall'asse del piatto); C e T nel piano dell'arco:
x locale = raggio, y locale = tangente verso l'alto, z locale = trasversale."""
import math

HC = 182.3                      # altezza dal tavolo del centro dell'arco = centro di un oggetto alto 200 sul piatto
RL = 600.0                      # raggio di lavoro: obiettivo-centro
PIV = (596.0, -104.0)           # perno dell'inclinazione (raggio, tangente)
ANGOLI = (15.0, 35.0, 60.0)


def mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def tras(x, y, z):
    return [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]


def rotz(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]


ARCO = [[0, 0, -1, 0], [-1, 0, 0, 0], [0, 1, 0, HC], [0, 0, 0, 1]]     # piano dell'arco -> tavolo


def matrice(gruppo, alfa=15.0, s=0.0, teta=0.0):
    """gruppo -> coordinate tavolo. s = spostamento della slitta (positivo = si allontana), teta = inclinazione (positivo = guarda piu' in basso)."""
    if gruppo == "F":
        return tras(0, 0, 0)
    S = tras(0, -s, 0)
    if gruppo == "S":
        return S
    M = mul(S, mul(ARCO, rotz(alfa)))
    if gruppo == "C":
        return M
    return mul(M, mul(tras(*PIV, 0), mul(rotz(teta), tras(-PIV[0], -PIV[1], 0))))


def ap(M, p, w=1):
    return tuple(sum(M[i][k] * (*p, w)[k] for k in range(4)) for i in range(3))


def camera(alfa, s, teta):
    """Obiettivo, direzione dello sguardo e alto della foto, in coordinate tavolo."""
    M = matrice("T", alfa, s, teta)
    return ap(M, (RL, 0, 0)), ap(M, (-1, 0, 0), 0), ap(M, (0, 1, 0), 0)


def inclina(alfa, s, dz=0.0):
    """Inclinazione che punta l'asse ottico sul centro (dz: centro dell'oggetto piu' in basso di dz). Ritorna (teta, distanza)."""
    def err(t):
        o, d, _ = camera(alfa, s, t)
        v = (-o[1], HC - dz - o[2])
        return d[1] * v[1] - d[2] * v[0]
    a, b = -40.0, 40.0
    fa = err(a)
    for _ in range(60):
        m = (a + b) / 2
        if (err(m) > 0) == (fa > 0):
            a = m
        else:
            b = m
    o, _, _ = camera(alfa, s, a)
    return a, math.hypot(o[1], HC - dz - o[2])


def corsa(D):
    """Spostamento della slitta per avere l'obiettivo a D dal centro nella posizione da 15 gradi."""
    a, b = -260.0, 260.0
    for _ in range(60):
        m = (a + b) / 2
        a, b = (m, b) if inclina(15.0, m)[1] < D else (a, m)
    return a


if __name__ == "__main__":
    for D in (450, 500, 550, 600, 650, 700):
        s = corsa(D)
        print(D, round(s, 1), [tuple(round(x, 1) for x in inclina(a, s)) for a in ANGOLI], "oggetto alto 50:", [round(inclina(a, s, 75)[0], 1) for a in ANGOLI])
