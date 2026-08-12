# Resumo de Conceitos — ROS, SLAM e Robótica

## 1. Rosbag (`.bag`)
Arquivo onde o ROS grava todas as mensagens publicadas em tópicos durante uma sessão real (sensores, câmeras, lidar, odometria, TF, etc). Permite reprocessar os mesmos dados quantas vezes for necessário, sem depender do hardware físico.

**Comandos principais:**
```bash
rosbag record -a                  # grava todos os tópicos
rosbag info bag.bag                # inspeciona conteúdo
rosbag play bag.bag                # reproduz ("roda") a bag
rosbag play -r 0.5 bag.bag         # câmera lenta
rosbag play -l bag.bag             # loop
rosbag play --clock bag.bag        # publica /clock (útil com use_sim_time)
```

**Utilidade:** reprodutibilidade, debug sem robô físico, compartilhamento de dataset, economia de recursos (bateria, tempo de setup).

---

## 2. Mocap (Motion Capture)
Sistema de câmeras infravermelhas (Vicon, OptiTrack, Qualisys) que rastreia marcadores reflexivos no robô e gera pose (posição + orientação) de altíssima precisão. Usado como **ground truth** para avaliar a precisão de algoritmos de odometria/SLAM.

Tópicos típicos: `/vicon/robot/pose`, `/mocap/pose`.

---

## 3. Pose: Posição vs Orientação (Quaternion)
- **Posição (x, y, z):** 3 números — coordenadas no espaço 3D. Simples.
- **Orientação (x, y, z, w):** 4 números — um **quaternion**, forma de representar rotação sem o problema de *gimbal lock* que os ângulos de Euler (roll, pitch, yaw) têm.

**Intuição simplificada:**
- `x, y, z` → direção do eixo em torno do qual o robô girou (multiplicado por `sin(ângulo/2)`)
- `w` → relacionado a quanto ele girou (`cos(ângulo/2)`)
- Quaternion identidade (sem rotação): `x=0, y=0, z=0, w=1`

Não são valores binários — são números decimais (podem ser negativos/fracionários).

---

## 4. Slicing em Python/Pandas (`:`)
Em `.iloc[linhas, colunas]`, o `:` significa "selecione tudo" naquela dimensão.

```python
df.iloc[:, 10]     # todas as linhas, coluna de índice 10
df.iloc[0:5, :]    # linhas 0 a 4, todas as colunas
df.iloc[:, -1]     # todas as linhas, última coluna
```

---

## 5. RMSE (Root Mean Square Error)
Métrica que mede o erro médio entre uma trajetória **estimada** (odometria/SLAM) e o **ground truth** (mocap).

$$RMSE = \sqrt{\frac{1}{n}\sum_{i=1}^{n}(estimado_i - real_i)^2}$$

- Eleva o erro ao quadrado antes de tirar a média → penaliza mais erros grandes (picos).
- No contexto de trajetórias, geralmente chamado de **ATE (Absolute Trajectory Error)**.
- Quanto menor, melhor: ex. RMSE = 0.05 m é ótimo; RMSE = 0.5 m é ruim para navegação de precisão.

---

## 6. Como o LiDAR funciona
Dispara pulsos de laser em várias direções e mede o tempo de ida e volta da luz refletida:

$$distância = \frac{velocidade\ da\ luz \times tempo}{2}$$

Uma varredura completa ("scan") gera uma nuvem de pontos ao redor do sensor, no **frame local do robô**.

---

## 7. Scan Matching / LiDAR Odometry (ex: ICP)
Compara dois scans consecutivos (t-1 e t) para descobrir qual transformação (translação + rotação) alinha um scan ao outro. Essa transformação é usada como estimativa de movimento do robô (delta de pose) — mais precisa que odometria de rodas, pois usa o próprio ambiente como referência, e não sofre com escorregamento de roda.

**Algoritmo comum:** ICP (Iterative Closest Point).

---

## 8. Fusão de Odometria com LiDAR
Quando a odometria (rodas/IMU) é corrigida/fundida com scan matching de LiDAR, o sistema fica muito mais preciso que rodas puras — é uma espécie de "mini-SLAM sem loop closure". Ainda pode haver drift, especialmente em áreas com poucas features geométricas (corredores simétricos, salas vazias).

---

## 9. Construção do mapa (grid de ocupação por hits)
Fluxo geral:

```
Scans brutos (frame local) → Scan matching (ICP) → Pose estimada
                                                          │
Pontos de cada scan transformados pro frame global ──────┘
                                                          │
                                                          ▼
                              Acumulados numa grade 2D (mapa de hits)
```

Cada célula da grade conta quantos pontos de LiDAR (de vários scans) caíram ali. Fórmula de transformação:

$$ponto_{global} = pose_{robô}(t) \times ponto_{local}(t)$$

**Interpretação visual de um mapa desse tipo:**
- Linhas nítidas e finas (paredes) → pose bem estimada, pouco drift.
- Linhas borradas/duplicadas → drift acumulado ou erro de pose.
- Arcos concêntricos → objetos vistos de múltiplos ângulos/poses ao longo do percurso.
- Escala de cor logarítmica → necessária porque a distribuição de hits é muito desigual (paredes acumulam muito mais hits que bordas).

---

## 10. Avaliação de qualidade (próximo passo prático)
Comparar a trajetória estimada (odometria fundida com LiDAR) contra o mocap (ground truth):
1. Alinhar as duas trajetórias por timestamp.
2. Calcular RMSE (posição e, idealmente, também orientação/yaw — odometria costuma driftar mais em rotação).
3. Plotar as trajetórias sobrepostas para inspeção visual.
