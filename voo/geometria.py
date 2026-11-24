"""Geometria das estações com uma amostra só: o drone parado na origem, nariz para +x.

É o método do antigo "Estimate Geometry Simple" da Bitcraze (LighthouseBsGeoEstimator, removido da cflib em
2025-09 por depender do OpenCV, não por imprecisão). Cada estação é resolvida sozinha pelos 4 sensores do deck;
o referencial do drone na origem vira o da sala. O PnP é o IPPE da própria cflib, que devolve duas soluções
espelhadas em (x, y) -> (-x, -y), as duas na mesma altura. Fica a que deixa a estação em pé (o eixo z dela
apontando para cima), como ela está montada. O chute do estimador antigo (ordem dos sensores na varredura) não
serve aqui: com as estações quase em cima do drone ele escolheu a espelhada nas sessões de 2026-11-23.
"""
import numpy as np

from . import config


def estimar(amostra):
    """amostra: LhCfPoseSample com o drone na origem. Devolve {estação (0-index): Pose no referencial da sala}.
    Levanta ValueError se uma estação não der uma solução plausível."""
    from cflib.localization.lighthouse_types import LhDeck4SensorPositions
    amostra.augment_with_ippe(LhDeck4SensorPositions.positions)
    poses = {}
    for bs in sorted(amostra.ippe_solutions):
        pose = max(amostra.ippe_solutions[bs], key=lambda p: p.rot_matrix[2, 2])   # eixo z da estação mais vertical
        p = pose.translation
        if p[2] < config.ALTURA_MIN_ESTACAO or np.abs(p).max() > 10 or pose.rot_matrix[2, 2] < 0.2:
            raise ValueError(f"estação {bs + 1}: solução implausível em {np.round(p, 2)} m. Confira se o drone está "
                             "parado na origem, plano, e se vê a estação sem obstáculo")
        poses[bs] = pose
    return poses


if __name__ == "__main__":      # autoteste: as sessões gravadas têm a origem; compara com o mapa da sala
    import glob
    from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager
    from cflib.localization.lighthouse_geo_estimation_manager import LhGeoInputContainer
    from cflib.localization.lighthouse_types import LhDeck4SensorPositions
    sala, _, _ = LighthouseConfigFileManager.read(str(config.MAPA_SALA))
    for arquivo in sorted(glob.glob(str(config.PASTA_REGISTROS / "lh_geo_sessions" / "*.yaml"))):
        c = LhGeoInputContainer(LhDeck4SensorPositions.positions)
        with open(arquivo, encoding="utf8") as f:
            c.populate_from_file_yaml(f)
        erros = {bs + 1: round(float(np.linalg.norm(p.translation - sala[bs].origin)) * 100, 1)
                 for bs, p in estimar(c.get_data_copy().origin).items()}
        print(arquivo[-24:-5], "distância ao mapa da sala (cm):", erros)
