import os
import numpy as np
import matplotlib.pyplot as plt

# Caminhos dos arquivos na pasta output do projeto
pasta_output = os.path.expanduser("~/ros2_ws/src/WorldAntonio/output")
arquivo_txt = os.path.join(pasta_output, "mapa_world_antonio.txt")
arquivo_png = os.path.join(pasta_output, "mapa_world_antonio.png")

# Carrega a matriz 250x250 de texto plano (0 = livre, 1 = obstáculo)
matriz_mapa = np.loadtxt(arquivo_txt, dtype=int)

# Configura a figura
plt.figure(figsize=(8, 8), dpi=300)

# cmap="binary" pinta 0 em branco (livre) e 1 em preto (obstáculo)
# extent mapeia os índices da grade (250x250 com 0.10m/célula) para metros (-12.5m a +12.5m)
plt.imshow(
    matriz_mapa,
    cmap="binary",
    vmin=0,
    vmax=1,
    extent=[-12.5, 12.5, -12.5, 12.5],
    interpolation="nearest"
)

plt.title("Mapa da Livraria (AWS Bookstore) - WorldAntonio")
plt.xlabel("X (metros)")
plt.ylabel("Y (metros)")
plt.grid(True, which="both", color="lightgray", linestyle="--", linewidth=0.5)

# Salva a imagem em alta resolução e fecha a figura
plt.savefig(arquivo_png, bbox_inches="tight")
plt.close()

print(f"Mapa salvo com sucesso em: {arquivo_png}")