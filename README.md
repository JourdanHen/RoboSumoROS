# RoboSumoROS — Simulação Otimizada e Controle Clássico vs. Machine Learning para Mini-Sumô Autônomo

Plataforma de simulação física no **ROS 1 Noetic** e **Gazebo Classic 11** para combate autônomo de robôs da categoria **Mini-Sumô Internacional (`500 g`, `10,0 × 10,0 cm`)**, projetada desde a base para **máximo desempenho computacional (*Real Time Factor* elevado)** tanto em lutas visuais em tempo real quanto em treinamento acelerado (*headless*) de agentes de **Inteligência Artificial**.

> Projeto irmão de [`SeguidorDeLinhaROS`](https://github.com/JourdanHen/SeguidorDeLinhaROS), expandindo a modelagem física e o comparativo entre controle clássico e aprendizado de máquina para um cenário **multiagente competitivo e adversário**.
>
> 📄 **Guias rápidos do repositório:**
> - [**`COMANDOS.md`**](COMANDOS.md) — Todos os comandos de terminal, argumentos e atalhos.
> - [**`ESTRATEGIAS.md`**](ESTRATEGIAS.md) — Documentação das **6 estratégias de combate e uso tático das bandeiras** (`padrao`, `tornado`, `arco_flanco`, `matador`, `woodpecker`, `emboscada`).

---

## 🎥 Demonstração em Vídeo & Galeria do Simulador

[![Assistir demonstração do RoboSumoROS no YouTube](https://img.youtube.com/vi/6OiMLKfddI0/hqdefault.jpg)](https://youtu.be/6OiMLKfddI0)

▶️ **Assista no YouTube:** [https://youtu.be/6OiMLKfddI0](https://youtu.be/6OiMLKfddI0)

### Modelo Mini-Sumô `500 g` (100% Primitivas ODE) & Bandeiras Articuladas

| Largada (`10 × 10 cm`, bandeiras erguidas a `0°`) | Expansão Tática (bandeiras abertas a `90°`) |
|:--------------------------------------------------:|:-------------------------------------------:|
| ![Mini-Sumô com bandeiras erguidas](Prints/Captura%20de%20tela%202026-12-26%20123641.png) | ![Mini-Sumô com bandeiras abertas](Prints/Captura%20de%20tela%202026-12-26%20123708.png) |

### Duelo 1x1: IA (PPO — Azul Ciano) vs. Controlador Clássico (Vermelho)

| Posição Inicial atrás das linhas *Shikiri* | Vitória da IA empurrando pela rampa e freando na borda |
|:------------------------------------------:|:------------------------------------------------------:|
| ![Duelo 1x1 na largada](Prints/Captura%20de%20tela%202026-12-26%20123718.png) | ![IA expulsando oponente pela rampa](Prints/Captura%20de%20tela%202026-12-26%20123735.png) |

### Batalha Todos Contra Todos (7 Robôs) & Arena Multi-Ringues

| Todos Contra Todos: 6 Estratégias Clássicas + IA (Azul Ciano) | Arena Multi-Ringues (`Ø 55, 77, 105 e 154 cm`) + Caixas `500 g` |
|:-------------------------------------------------------------:|:---------------------------------------------------------------:|
| ![Batalha Todos Contra Todos 7 robôs](Prints/Captura%20de%20tela%202026-12-26%20124724.png) | ![Arena Multi-Ringues com caixas de 500g](Prints/Captura%20de%20tela%202026-12-26%20124748.png) |

---

## 1. Visão e Objetivos do Projeto

O objetivo central do **RoboSumoROS** é desenvolver, comparar e colocar em duelo direto no mesmo ringue (**Dojô**) duas famílias de controladores autônomos operando exatamente sobre os mesmos sensores e atuadores físicos:

1. **Controlador Convencional (Determinístico / Máquina de Estados + Controle Reativo):**
   - Lógica explícita estruturada em estados táticos (*Largada & Abertura de Bandeiras*, *Busca/Varredura*, *Perseguição & Alinhamento PD na Rampa*, *Empurrão Máximo* e *Evasão de Emergência na Borda Branca*).
   - Uso deliberado das **duas bandeiras laterais articuladas** para finta na largada ou distração dos sensores laterais/frontais do adversário.
2. **Controlador de Machine Learning (Reinforcement Learning / Imitação + *Self-Play*):**
   - Ambiente compatível com `gymnasium.Env` integrado ao Gazebo em modo acelerado (`gui:=false`), recebendo o vetor consolidado de sensores (`5` distâncias do oponente + `4` sensores binários de borda + estado das bandeiras) e comandando velocidades linear/angular (`v`, `ω`) e posição das bandeiras.
   - Treinamento progressivo: inicialmente contra alvos/controlador convencional (ou *Behavioral Cloning* inicial) e posteriormente via **PPO (*Proximal Policy Optimization*) com *Self-Play*** para descoberta autônoma de políticas de esquiva, flanqueamento e finta.

---

## 2. Especificações do Robô (`Mini-Sumô 500 g`)

O modelo [`urdf/robo_sumo.urdf.xacro`](urdf/robo_sumo.urdf.xacro) segue as regras internacionais de Mini-Sumô (e diretrizes de ringue da CoRA/UFMG):

| Parâmetro | Especificação no Modelo | Regra Mini-Sumô |
|-----------|-------------------------|-----------------|
| **Dimensões na largada** | `9,6 × 9,8 cm` (bandeiras erguidas a `90°` para cima) | Máx. `10,0 × 10,0 cm` (altura livre) |
| **Massa total** | `~0,496 kg` (centro de massa rebaixado em `z = 14 mm`) | Máx. `0,500 kg` (`500 g`) |
| **Geometria frontal** | Cunha/rampa inclinada (`~28,6°`), lâmina a `0,7 mm` do solo ($\mu_1 = 0,15$) | Sem dispositivos perfurantes/vácuo |
| **Tração diferencial** | 2 rodas traseiras de silicone ($\mu_1 = 2,5$, $R = 16\text{ mm}$, $L = 82\text{ mm}$) | `VelocityJointInterface` |
| **Bandeiras táticas** | **2 bandeiras laterais independentes** (`0,0 rad` = vertical p/ cima; `1,57 rad` = aberta a `90°`) | Expansão permitida após início do round |
| **Sensores de oponente** | **5 sensores raycast IR/ToF** (`3` frontais na rampa + `2` laterais, `1,5–80 cm` @ `40 Hz`) | `libgazebo_ros_range.so` |
| **Sensores de borda** | **4 sensores ópticos inferiores** (`2` frontais + `2` traseiros, `8×8 px` @ `30 Hz`) | `libgazebo_ros_camera.so` |

### Por que Zero Modelos CAD/STL no Gazebo?
No motor físico *single-thread* ODE (`1.000 Hz`) do Gazebo Classic 11, malhas STL densas derrubam drasticamente o *Real Time Factor* (RTF) durante contatos entre múltiplos robôs. Neste projeto:
- **100% da colisão e da visualização** usam primitivas analíticas puras (`<box>`, `<cylinder>`, `<sphere>`), resultando em apenas **5 corpos rígidos dinâmicos por robô** (chassi fundido, 2 rodas e 2 bandeiras).
- Os 5 sensores de distância utilizam *raycast* direto na CPU (`3` raios por sensor, custo zero de GPU), e os 4 sensores inferiores de linha usam matrizes mínimas `8×8 px` (**52× menos pixels** que um arranjo clássico de 13 câmeras `32×32 px`).
- As tags `<collision>` do `base_link` seguem a regra sem atributo `name="..."`, garantindo que o conversor `urdf_to_sdf` preserve os coeficientes de baixo atrito ($\mu_1 = 0,15$) da rampa e dos apoios esféricos.

---

## 3. Arena (Dojô) e Mundos de Simulação

O projeto disponibiliza três mundos otimizados selecionáveis via `mapa:=treinos|pista|dojo`:

- [`worlds/arena_treinos.world`](worlds/arena_treinos.world) *(padrão — `mapa:=treinos`)*: Mapa 100% preto ultra-leve contendo **4 ringues (Dojôs) de diâmetros diferentes**, cada um equipado com uma **caixa dinâmica de `500 g` (`10 × 10 × 10 cm`)** em uma posição tática distinta para validar busca, giro de borda e impacto:
  - **Ringue 1 (`Ø 77 cm` — Oficial Mini-Sumô)** em `(0.0, 0.0)` — Caixa laranja na diagonal frontal-esquerda.
  - **Ringue 2 (`Ø 55 cm` — Compacto)** em `(0.0, 2.20)` — Caixa amarela levemente desalinhada à frente.
  - **Ringue 3 (`Ø 105 cm` — Intermediário)** em `(0.0, -2.30)` — Caixa vermelha a `90°` na lateral direita.
  - **Ringue 4 (`Ø 154 cm` — Grande / 3kg)** em `(2.60, 0.0)` — Caixa roxa atrás na diagonal (força busca + giro de `150°` na borda).
- [`worlds/pista_sumo.world`](worlds/pista_sumo.world) *(`mapa:=pista`)*: Reaproveita o mapa completo da pista CoRA (`models/pista_model`) com o Dojô plano oficial `Ø 77 cm` e caixa de `500 g` em `(0, 0)`.
- [`worlds/dojo_sumo.world`](worlds/dojo_sumo.world) *(`mapa:=dojo`)*: Mundo contendo apenas o Dojô oficial `Ø 77 cm` sem a textura `10000×10000 px` (`~400 MB` VRAM), dedicado a lutas rápidas e treinamento intensivo de IA.

---

## 4. Arquitetura ROS e Tópicos (Multi-Robô por Namespace)

Todo robô roda isolado sob seu próprio namespace (`/sumo1`, `/sumo2`, etc.), permitindo instanciar **Convencional vs. IA** na mesma arena sem alterar uma linha de código:

```text
/<robot_ns>/
 ├── cmd_vel                 (geometry_msgs/Twist)           -> Velocidade linear.x (m/s) e angular.z (rad/s)
 ├── flags/left              (std_msgs/Float64)              -> Servo bandeira esquerda [0.0 = cima, 1.5708 = aberta]
 ├── flags/right             (std_msgs/Float64)              -> Servo bandeira direita  [0.0 = cima, 1.5708 = aberta]
 ├── flags/both              (std_msgs/Float64)              -> Aciona ambas as bandeiras simultaneamente
 ├── opponent_sensors        (std_msgs/Float32MultiArray)    -> [front_left, front_center, front_right, side_left, side_right] (m)
 └── border_sensors          (std_msgs/Int32MultiArray)      -> [front_left, front_right, rear_left, rear_right] (1=branco, 0=preto)
```

---

## 5. Como Instalar e Executar (Ubuntu 20.04 / Windows 11 via WSL 2 + WSLg)

### Pré-requisitos (ROS 1 Noetic)
```bash
sudo apt update
sudo apt install -y ros-noetic-desktop-full ros-noetic-ros-control ros-noetic-ros-controllers \
  ros-noetic-gazebo-ros-control ros-noetic-xacro python3-numpy
```

### Compilação no Workspace Catkin
```bash
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/JourdanHen/RoboSumoROS.git robo_sumo
chmod +x ~/catkin_ws/src/robo_sumo/scripts/*.py
cd ~/catkin_ws && catkin_make
source ~/catkin_ws/devel/setup.bash
```

### Execução Rápida (Duelo de 2 Robôs ou Treino com Caixas — veja todos os detalhes em [`COMANDOS.md`](COMANDOS.md))

#### Opção A — Duelo 1v1 de 2 Robôs na Pista Grande (`Ø 154 cm`) ligando ao mesmo tempo:
1. **Terminal 1 (Gazebo + `sumo1` vs `sumo2` posicionados e aguardando largada):**
   ```bash
   roslaunch robo_sumo duelo.launch
   ```
   *(Ou `roslaunch robo_sumo duelo.launch auto_start:=true` para já saírem lutando direto!)*
2. **Terminal 2 (Painel de Comando Simultâneo — aperte `s` para largar os dois juntos, `p` para pausar, `r` para resetar, `1..4` para trocar de ringue):**
   ```bash
   rosrun robo_sumo sumo_arena.py
   ```
3. **Terminal 3 (Monitor Separado de Sensores, Estados e Vencedor do Round):**
   ```bash
   rosrun robo_sumo sumo_monitor.py
   ```

#### Opção B — Duelo IA (PPO Azul Ciano) vs. Qualquer Estratégia Clássica (`[1..7]` ao vivo):
```bash
# Terminal 1:
roslaunch robo_sumo duelo_ml.launch est2:=matador
# Terminal 2 ('e'/'t' escolhem 1..7 incluindo ml_ppo, 's' larga, 'r' reseta aleatório):
rosrun robo_sumo sumo_arena.py
# Terminal 3 (telemetria e placar):
rosrun robo_sumo sumo_monitor.py
```

#### Opção C — Batalha Todos Contra Todos (2 a 7 Robôs: 6 Clássicos + IA):
```bash
# Terminal 1:
roslaunch robo_sumo batalha_6.launch
# Terminal 2 (teclas 1..7 ativam/desativam cada robô, 'r' aleatório, 's' larga):
rosrun robo_sumo sumo_batalha6.py
```

#### Opção D — Treino de 1 Robô contra as 4 Caixas de `500 g`:
```bash
# Terminal 1:
roslaunch robo_sumo gazebo.launch controlador_v1:=true
# Terminal 2 (painel p/ trocar ringues 1..4 e resetar com 'r'):
rosrun robo_sumo sumo_arena.py _initial_ring:=1
# Terminal 3 (telemetria em tempo real):
rosrun robo_sumo sumo_monitor.py
```

---

## 6. Roadmap de Desenvolvimento

- [x] **Fase 1 (v0.1 — Fundação & Spawn):** Modelagem física 100% primitiva do Mini-Sumô `500 g` (rampa + 2 rodas + 2 bandeiras independentes iniciando erguidas), 5 sensores de distância + 4 sensores de borda, mundos otimizados e suporte nativo multi-robô (`/sumo1`, `/sumo2`).
- [x] **Fase 2.1 (v0.2 — Arena Multi-Ringues & Controlador Convencional Modo 1):** Mapa preto `arena_treinos.world` com 4 Dojôs de diâmetros distintos (`Ø 55`, `77`, `105` e `154 cm`) + alvos dinâmicos de `500 g` (`10×10×10 cm`), e controlador Modo 1 (`sumo_controller_v1.py`: busca lenta, evasão de borda com giro de `150°`, alinhamento no sensor central e ataque em potência máxima).
- [x] **Fase 2.2 (v0.4 — 6 Estratégias Competitivas & Seletor por Robô):** Implementação e documentação ([`ESTRATEGIAS.md`](ESTRATEGIAS.md)) das táticas `padrao`, `tornado`, `arco_flanco`, `matador` (toureiro com finta de bandeira assimétrica), `woodpecker` (pica-pau) e `emboscada`, configuráveis individualmente para `sumo1` e `sumo2` via `roslaunch` (`est1`/`est2`), teclado (`e`/`t` no `sumo_arena.py`) ou tópico ROS.
- [x] **Fase 3 (v0.7 — Controlador de Machine Learning / PPO em Currículo):** Mundo turbo destravado (`arena_rl_turbo.world`), ambiente `gymnasium.Env` (`rl/env_sumo.py`, 13 observações → 4 ações contínuas incluindo controle das 2 bandeiras), treinamento PPO em currículo (`rl/train_ppo.py`: Etapa 1 contra caixa `500 g` no ringue `Ø 55 cm` → Etapa 2 contra as 6 estratégias no ringue `Ø 154 cm` com spawn aleatório), nó de inferência `sumo_controller_ml.py` e `duelo_ml.launch` (**IA vs. Convencional**).

---

## Autor

**Jourdan Henrique Martins Pereira**  
Engenheiro de Sistemas — Universidade Federal de Minas Gerais (UFMG)
