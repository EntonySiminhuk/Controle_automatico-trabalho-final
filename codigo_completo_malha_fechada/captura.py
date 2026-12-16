"""Captura 5 periodos do Vo medido pelo ADC (buffer cap_buf do firmware) e plota.

Uso:  python captura.py
Gera captura_vo.csv e captura_vo.svg nesta pasta.
"""
import glob
import os
import struct
import subprocess
import sys
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
CLI = glob.glob(r"B:/PROGRAMAS/ST/STM32CubeIDE_2.2.0/STM32CubeIDE/plugins/**/STM32_Programmer_CLI.exe",
                recursive=True)[0]

NM = glob.glob(r"B:/PROGRAMAS/ST/STM32CubeIDE_2.2.0/STM32CubeIDE/plugins/**/arm-none-eabi-nm.exe",
               recursive=True)[0]
_simbolos = {}
for _l in subprocess.run([NM, os.path.join(AQUI, "buck_validacao.elf")],
                         capture_output=True, text=True).stdout.splitlines():
    _p = _l.split()
    if len(_p) == 3:
        _simbolos[_p[2]] = int(_p[0], 16)
ADDR_CAP_BUF = _simbolos["cap_buf"]          # enderecos lidos do .elf gravado
ADDR_CAPTURA = _simbolos["captura"]
TITULO = sys.argv[1] if len(sys.argv) > 1 else "malha aberta"
N_AMOSTRAS, N_SUBIDA = 150, 143
N_CAP = 5 * N_AMOSTRAS
FS = 7500.0
EAD, ADC_MAX, K, OFFSET = 3.3, 4095.0, 1.0 / 12.0, 0.5


def cli(*args):
    r = subprocess.run([CLI, "-c", "port=SWD", "mode=HOTPLUG", *args],
                       capture_output=True, text=True)
    return r.stdout


def ler32(addr, nbytes):
    palavras = []
    for linha in cli("-r32", hex(addr), str(nbytes)).splitlines():
        if linha.startswith("0x") and ":" in linha:
            palavras += [int(x, 16) for x in linha.split(":", 1)[1].split()]
    return palavras


def sinal6(k):
    if k <= N_SUBIDA:
        return 6 + 12 * k / N_SUBIDA
    return 18 - 12 * (k - N_SUBIDA) / (N_AMOSTRAS - N_SUBIDA)


cli("-w32", hex(ADDR_CAPTURA), "1")
for _ in range(20):
    time.sleep(0.2)
    if ler32(ADDR_CAPTURA, 4)[0] == 3:
        break
else:
    sys.exit("captura nao terminou")

palavras = ler32(ADDR_CAP_BUF, N_CAP * 2)
brutos = b"".join(struct.pack("<I", w) for w in palavras)
adc = list(struct.unpack_from("<%dH" % N_CAP, brutos))
vo = [((a / ADC_MAX) * EAD - OFFSET) / K for a in adc]
ref = [sinal6(i % N_AMOSTRAS) for i in range(N_CAP)]
t_ms = [i / FS * 1000 for i in range(N_CAP)]

with open(os.path.join(AQUI, "captura_vo.csv"), "w", encoding="utf-8") as f:
    f.write("t_ms;adc;vo_medido_V;vref_V\n")
    for t, a, v, r in zip(t_ms, adc, vo, ref):
        f.write(f"{t:.4f};{a};{v:.4f};{r:.4f}\n")

# ---------- SVG ----------
W, H, ML, MR, MT, MB = 1000, 480, 60, 20, 40, 50
pw, ph = W - ML - MR, H - MT - MB
ymin, ymax = 0.0, 24.0
tmax = t_ms[-1]
X = lambda t: ML + t / tmax * pw
Y = lambda v: MT + (1 - (min(max(v, ymin), ymax) - ymin) / (ymax - ymin)) * ph


def linha(xs, ys, cor, larg):
    pts = " ".join(f"{X(a):.1f},{Y(b):.1f}" for a, b in zip(xs, ys))
    return f'<polyline fill="none" stroke="{cor}" stroke-width="{larg}" points="{pts}"/>'


media = sum(vo) / len(vo)
svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" font-family="sans-serif" font-size="13">',
       f'<rect width="{W}" height="{H}" fill="white"/>',
       f'<text x="{ML}" y="22" font-size="15">Vo medido pelo ADC ({TITULO}, 24 V) x referência Sinal 6 '
       f'— média {media:.2f} V, mín {min(vo):.2f} V, máx {max(vo):.2f} V</text>']
for v in range(0, 25, 3):
    svg.append(f'<line x1="{ML}" x2="{W-MR}" y1="{Y(v):.1f}" y2="{Y(v):.1f}" stroke="#ddd"/>')
    svg.append(f'<text x="{ML-8}" y="{Y(v)+4:.1f}" text-anchor="end">{v}</text>')
for t in range(0, int(tmax) + 1, 20):
    svg.append(f'<line x1="{X(t):.1f}" x2="{X(t):.1f}" y1="{MT}" y2="{H-MB}" stroke="#eee"/>')
    svg.append(f'<text x="{X(t):.1f}" y="{H-MB+18}" text-anchor="middle">{t}</text>')
svg.append(f'<text x="{ML+pw/2}" y="{H-10}" text-anchor="middle">tempo [ms]</text>')
svg.append(f'<text x="16" y="{MT+ph/2}" transform="rotate(-90 16 {MT+ph/2})" text-anchor="middle">tensão [V]</text>')
svg.append(linha(t_ms, vo, "#1f77b4", 1.2))
svg.append(linha(t_ms, ref, "#d62728", 1.6))
svg.append(f'<rect x="{W-MR-200}" y="{MT+8}" width="190" height="44" fill="white" stroke="#ccc"/>')
svg.append(f'<line x1="{W-MR-190}" x2="{W-MR-160}" y1="{MT+22}" y2="{MT+22}" stroke="#1f77b4" stroke-width="2"/>')
svg.append(f'<text x="{W-MR-152}" y="{MT+26}">Vo medido (ADC)</text>')
svg.append(f'<line x1="{W-MR-190}" x2="{W-MR-160}" y1="{MT+40}" y2="{MT+40}" stroke="#d62728" stroke-width="2"/>')
svg.append(f'<text x="{W-MR-152}" y="{MT+44}">Vref (Sinal 6)</text>')
svg.append("</svg>")
with open(os.path.join(AQUI, "captura_vo.svg"), "w", encoding="utf-8") as f:
    f.write("\n".join(svg))

print(f"ok: {N_CAP} amostras  media={media:.2f} V  min={min(vo):.2f}  max={max(vo):.2f}")
