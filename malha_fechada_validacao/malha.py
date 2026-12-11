"""Liga/desliga o PID e ajusta os ganhos pelo ST-Link, sem regravar.

Uso:
  python malha.py status
  python malha.py liga  [Kp Ki Kd]     (ex.: python malha.py liga 0.05 0.02 0)
  python malha.py desliga
  python malha.py rearma               (limpa a flag de falha; a malha continua aberta)
"""
import glob
import os
import struct
import subprocess
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
BASE = r"B:/PROGRAMAS/ST/STM32CubeIDE_2.2.0/STM32CubeIDE/plugins"
CLI = glob.glob(BASE + "/**/STM32_Programmer_CLI.exe", recursive=True)[0]
NM = glob.glob(BASE + "/**/arm-none-eabi-nm.exe", recursive=True)[0]

SIM = {}
for l in subprocess.run([NM, os.path.join(AQUI, "buck_validacao.elf")],
                        capture_output=True, text=True).stdout.splitlines():
    p = l.split()
    if len(p) == 3:
        SIM[p[2]] = int(p[0], 16)


def cli(*a):
    return subprocess.run([CLI, "-c", "port=SWD", "mode=HOTPLUG", *a],
                          capture_output=True, text=True).stdout


def ler(nome):
    for _ in range(5):                          # o SWD as vezes falha: repete
        for l in cli("-r32", hex(SIM[nome]), "4").splitlines():
            if l.startswith("0x") and ":" in l:
                return int(l.split(":", 1)[1].split()[0], 16)
    raise RuntimeError("leitura falhou: " + nome)


def escreve(nome, valor):
    for _ in range(5):                          # escreve e confere
        cli("-w32", hex(SIM[nome]), hex(valor))
        try:
            if ler(nome) == valor:
                return
        except RuntimeError:
            pass
    raise RuntimeError("escrita falhou: " + nome)


f2u = lambda x: struct.unpack("<I", struct.pack("<f", x))[0]
u2f = lambda x: struct.unpack("<f", struct.pack("<I", x))[0]


CAUSAS = {0: "ok", 1: "SOBRETENSAO", 2: "SUBTENSAO/oscilacao", 3: "ERRO GRANDE", 4: "BOTAO KEY"}


def status():
    f = ler("falha")
    print("FALHA=%d (%s)  Vo na falha=%.2f V  partida=%d%%" % (f, CAUSAS.get(f, "?"), u2f(ler("vo_na_falha")),
                                                               ler("partida") * 100 // 3750))
    print("malha_ativa=%d  desarmes=%d  Kp=%.3f Ki=%.3f Kd=%.3f  vo_medio=%.2f V  uPIDk=%.2f V" % (
        ler("malha_ativa"), ler("desarmes"), u2f(ler("Kp")), u2f(ler("Ki")), u2f(ler("Kd")),
        u2f(ler("vo_medio")), u2f(ler("uPIDk"))))


cmd = sys.argv[1] if len(sys.argv) > 1 else "status"
if cmd == "liga":
    if ler("falha"):
        status()
        sys.exit("falha ativa: rode 'python malha.py rearma' antes")
    if ler("partida") < 3750:
        status()
        sys.exit("partida suave ainda em andamento: espere 0,5 s e tente de novo")
    if len(sys.argv) >= 5:
        escreve("malha_ativa", 0)
        for nome, v in zip(("Kp", "Ki", "Kd"), sys.argv[2:5]):
            escreve(nome, f2u(float(v)))
    escreve("malha_ativa", 1)
elif cmd == "desliga":
    escreve("malha_ativa", 0)
elif cmd == "rearma":
    escreve("malha_ativa", 0)
    escreve("falha", 0)
status()
