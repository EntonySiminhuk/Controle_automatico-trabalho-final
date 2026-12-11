"""Varre ganhos do PID no buck real, um conjunto por vez, e para na primeira falha.

Uso:  python varredura.py "Kp,Ki,Kd" "Kp,Ki,Kd" ...
Para cada conjunto: liga o PID, espera, confere a flag de falha, captura 5
periodos e mede erro RMS, minimo/maximo e oscilacao. Ao final deixa ligado o
ultimo conjunto que passou (ou a malha aberta, se houve falha).
"""
import os
import statistics as st
import subprocess
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
PY = sys.executable


def roda(*a):
    r = subprocess.run([PY, "-I", *a], cwd=AQUI, capture_output=True, text=True)
    return r.stdout + r.stderr


def falha():
    for _ in range(3):
        s = roda("malha.py", "status")
        if s.startswith("FALHA="):
            return int(s.split("=")[1].split()[0]), s.strip()
    return -1, "sem leitura"


def metricas():
    linhas = open(os.path.join(AQUI, "captura_vo.csv"), encoding="utf-8").readlines()[1:]
    vo = [float(l.split(";")[2]) for l in linhas]
    ref = [float(l.split(";")[3]) for l in linhas]
    fase = [st.mean(vo[k::150]) for k in range(150)]
    rms = st.mean([(v - r) ** 2 for v, r in zip(vo, ref)]) ** 0.5
    ruido = st.pstdev([vo[i] - fase[i % 150] for i in range(len(vo))])
    return rms, min(fase), max(fase), ruido, st.mean(vo)


bom = None
for g in sys.argv[1:]:
    kp, ki, kd = g.split(",")
    roda("malha.py", "liga", kp, ki, kd)
    f, s = falha()
    if f != 0:
        print(f"[{g}] FALHA logo ao ligar: {s}")
        break
    out = roda("captura.py", f"PID Kp {kp} Ki {ki} Kd {kd}")
    f, s = falha()
    if f != 0:
        print(f"[{g}] FALHA durante a captura: {s}")
        break
    rms, lo, hi, ruido, med = metricas()
    print(f"[{g}] erro_rms={rms:.2f} V  faixa(media de fase)={lo:.1f}..{hi:.1f} V  "
          f"ruido={ruido:.2f} V  media={med:.2f} V")
    os.replace(os.path.join(AQUI, "captura_vo.svg"),
               os.path.join(AQUI, f"captura_pid_{kp}_{ki}_{kd}.svg"))
    os.replace(os.path.join(AQUI, "captura_vo.csv"),
               os.path.join(AQUI, f"captura_pid_{kp}_{ki}_{kd}.csv"))
    bom = (kp, ki, kd)

if bom and falha()[0] == 0:
    roda("malha.py", "liga", *bom)
print(roda("malha.py", "status"))
