import numpy as np
import matplotlib.pyplot as plt
import pandas as pd

def plot_map_from_traj(traj_file="data/traj.csv"):  # Caminho relativo
    # Ler os dados do arquivo traj.csv
    try:
        data = pd.read_csv(traj_file)
    except FileNotFoundError:
        print(f"Erro: O arquivo {traj_file} não foi encontrado.")
        return

    # Obter as colunas de posição (x, y)
    x = data['x'].values
    y = data['y'].values

    # Definições do mapa
    size_m = 8.0  # Tamanho do mapa em metros
    resolution = 0.05  # Resolução do mapa
    n = int(size_m / resolution)

    # Inicializar o mapa
    grid = np.full((n, n), -1, dtype=np.int8)  # -1: desconhecido

    # Preencher o mapa com base nas posições do trajeto
    for i in range(len(x)):
        ix = int((x[i] + 4.0) / resolution)  # Converter para índice
        iy = int((y[i] + 4.0) / resolution)  # Converter para índice
        if 0 <= ix < n and 0 <= iy < n:
            grid[ix, iy] = 0  # Marcar como livre (0)

    # Plotar o mapa
    plt.figure(figsize=(8, 8))
    plt.imshow(grid, cmap='gray', origin='lower', extent=[-4, 4, -4, 4])
    plt.title("Mapa de Ocupação do Robô a partir de traj.csv")
    plt.xlabel("X (metros)")
    plt.ylabel("Y (metros)")
    plt.colorbar(label='Estado da Célula')
    plt.show()  # Mostra o gráfico

if __name__ == "__main__":
    plot_map_from_traj()  # Chama a função para plotar o mapa