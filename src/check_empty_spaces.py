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
raio_cel = 3  # 3 células = 0.30 m de folga ao redor do robô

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

# 3. Ordena por proximidade (algoritmo do vizinho mais próximo a partir de (0.0, 0.0))
ordenados = []
if len(pontos) > 0:
    visitados = np.zeros(len(pontos), dtype=bool)
    ponto_atual = np.array([0.0, 0.0])

    for _ in range(len(pontos)):
        # Calcula distância euclidiana de todos os pontos até o ponto atual
        diffs = pontos - ponto_atual
        dists = np.hypot(diffs[:, 0], diffs[:, 1])
        dists[visitados] = np.inf

        idx_prox = int(np.argmin(dists))
        visitados[idx_prox] = True
        ponto_atual = pontos[idx_prox]
        ordenados.append([float(ponto_atual[0]), float(ponto_atual[1])])

# 4. Grava o resultado em formato de lista no arquivo texto na pasta output
with open(arquivo_saida, "w", encoding="utf-8") as f:
    f.write("[\n")
    for i, coord in enumerate(ordenados):
        virgula = "," if i < len(ordenados) - 1 else ""
        f.write(f"  [{coord[0]:.2f}, {coord[1]:.2f}]{virgula}\n")
    f.write("]\n")

print(f"Total de coordenadas livres salvas: {len(ordenados)}")
print(f"Arquivo gerado em: {arquivo_saida}")