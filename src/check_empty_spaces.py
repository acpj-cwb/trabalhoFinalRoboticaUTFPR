import os
import numpy as np

# Caminhos na pasta output do projeto WorldAntonio
pasta_output = os.path.expanduser("~/ros2_ws/src/WorldAntonio/output")
arquivo_mapa = os.path.join(pasta_output, "mapa_world_antonio.txt")
arquivo_saida = os.path.join(pasta_output, "coordenadas_livres.txt")

# Parâmetros da grade (mesmos do explorer_node.cpp)
resolucao = 0.10
origem_x = -12.5
origem_y = -12.5
raio_cel = 3               # 3 células = 0.30 m de folga ao redor do robô
ESPACAMENTO_MINIMO_M = 1.0 # Distância mínima exigida entre coordenadas na lista final (metros)

# 1. Carrega o mapa binário (0 = livre, 1 = obstáculo)
mapa = np.loadtxt(arquivo_mapa, dtype=int)
altura, largura = mapa.shape

# 2. Coleta todas as coordenadas livres com folga de segurança
candidatas = []
for r in range(raio_cel, altura - raio_cel):
    for c in range(raio_cel, largura - raio_cel):
        vizinhanca = mapa[r - raio_cel : r + raio_cel + 1, c - raio_cel : c + raio_cel + 1]
        if np.all(vizinhanca == 0):
            wx = origem_x + (c + 0.5) * resolucao
            wy = origem_y + (altura - 1 - r + 0.5) * resolucao
            candidatas.append([round(wx, 2), round(wy, 2)])

pontos = np.array(candidatas, dtype=float)

# 3. Ordena por proximidade (vizinho mais próximo a partir de (0.0, 0.0))
#    e filtra pontos que estejam a menos de ESPACAMENTO_MINIMO_M de algum ponto já escolhido
ordenados = []
if len(pontos) > 0:
    visitados = np.zeros(len(pontos), dtype=bool)
    ponto_atual = np.array([0.0, 0.0])

    for _ in range(len(pontos)):
        diffs = pontos - ponto_atual
        dists = np.hypot(diffs[:, 0], diffs[:, 1])
        dists[visitados] = np.inf

        idx_prox = int(np.argmin(dists))
        if np.isinf(dists[idx_prox]):
            break

        visitados[idx_prox] = True
        candidato = pontos[idx_prox]

        # Verifica distância mínima contra todos os pontos já aceitos na lista final
        if len(ordenados) == 0:
            aceito = True
        else:
            aceitos_arr = np.array(ordenados, dtype=float)
            dists_aceitos = np.hypot(aceitos_arr[:, 0] - candidato[0], aceitos_arr[:, 1] - candidato[1])
            aceito = bool(np.all(dists_aceitos >= ESPACAMENTO_MINIMO_M))

        if aceito:
            ordenados.append([float(candidato[0]), float(candidato[1])])

        # Avança o ponto de referência para o candidato avaliado
        ponto_atual = candidato

# 4. Grava o resultado em formato de lista no arquivo texto na pasta output
with open(arquivo_saida, "w", encoding="utf-8") as f:
    f.write("[\n")
    for i, coord in enumerate(ordenados):
        virgula = "," if i < len(ordenados) - 1 else ""
        f.write(f"  [{coord[0]:.2f}, {coord[1]:.2f}]{virgula}\n")
    f.write("]\n")

print(f"Total de coordenadas livres salvas (espacamento >= {ESPACAMENTO_MINIMO_M:.2f} m): {len(ordenados)}")
print(f"Arquivo gerado em: {arquivo_saida}")