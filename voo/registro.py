"""Grava o voo em CSV (out/voo_real/) e resume o erro."""
import csv
import time

import numpy as np

from . import config

COLUNAS = ["t", "x", "y", "z", "vx", "vy", "vz", "phi", "theta", "psi",
           "phi_cmd", "theta_cmd", "u1_cmd", "pwm", "x_ref", "y_ref", "z_ref", "estacoes", "vbat"]


class Registro:
    def __init__(self):
        self.linhas, self.inicio = [], time.time()

    def anotar(self, estado, phi_cmd, theta_cmd, u1, pwm, alvo, estacoes, bateria):
        self.linhas.append([time.time() - self.inicio, *estado.posicao, *estado.velocidade,
                            estado.phi, estado.theta, estado.psi, phi_cmd, theta_cmd, u1, pwm,
                            *alvo, estacoes, bateria])

    def salvar(self, nome, log=print):
        if not self.linhas:
            return None
        config.PASTA_REGISTROS.mkdir(parents=True, exist_ok=True)
        arquivo = config.PASTA_REGISTROS / f"{nome}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        with open(arquivo, "w", newline="") as f:
            csv.writer(f).writerows([COLUNAS, *self.linhas])
        r = np.array(self.linhas)
        erro = np.linalg.norm(r[:, 1:4] - r[:, 14:17], axis=1)
        log(f"Registro: {arquivo}")
        log(f"   erro RMS {np.sqrt(np.mean(erro**2)) * 100:.1f} cm | máximo {erro.max() * 100:.1f} cm | "
            f"inclinação máxima {np.degrees(np.abs(r[:, 7:9]).max()):.1f}°")
        return arquivo
