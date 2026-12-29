# Guia Completo de Comandos do Terminal — RoboSumoROS

Este documento reúne **todos os comandos de terminal**, argumentos de `roslaunch`, scripts executáveis (`rosrun`), teclas de atalho e comandos diretos de tópicos ROS do projeto **RoboSumoROS**, explicando **o que cada comando faz** e **quais nós/recursos ele ativa**.

> **Pré-requisito em todo novo terminal WSL (`Ubuntu-20.04`):**
> ```bash
> source ~/catkin_ws/devel/setup.bash
> ```
> *(Se já estiver no seu `~/.bashrc`, não precisa repetir).*

---

## 1. Fluxos Rápidos Recomendados (3 Terminais Separados)

A arquitetura foi dividida em **3 papéis independentes** para que os logs não atrapalhem o teclado e você consiga ligar os **2 robôs exatamente no mesmo instante**:

1. **Terminal 1 (Simulação Gazebo + Robôs)**
2. **Terminal 2 (Painel de Comando / Largada Simultânea — teclado limpo)**
3. **Terminal 3 (Monitor de Telemetria, Sensores e Placar em Tempo Real)**

---

### Cenário A — Luta de 2 Robôs (`sumo1` vs `sumo2`) na Pista Grande (`Ø 154 cm`)

- **Terminal 1 — Abre o Gazebo com os 2 robôs já posicionados e PARADOS esperando a largada:**
  ```bash
  roslaunch robo_sumo duelo.launch
  ```
  - **O que faz:** Abre o mapa `arena_treinos.world`, retira a caixa de treino do meio do **Ringue 4 Grande (`Ø 154 cm`)**, faz o spawn de `sumo1` e `sumo2` frente a frente e já carrega os dois controladores em estado **`PARADO`** (nenhum robô anda antes do outro).
  - **Dica (1 comando só):** Se quiser que os dois já comecem a lutar imediatamente ao abrir o Gazebo sem precisar apertar tecla nenhuma, rode:
    ```bash
    roslaunch robo_sumo duelo.launch auto_start:=true
    ```

- **Terminal 2 — Abre a Central Completa de Configuração da Arena:**
  ```bash
  rosrun robo_sumo sumo_arena.py
  ```
  - **O que faz:** Abre um menu interativo completo em tela única onde você configura **tudo** sem precisar fechar o Gazebo: escolhe estratégia numerada (`1..6`) para `SUMO1` (**`e`**) e `SUMO2` (**`t`**) com pausa automática, muda de pista/ringue (**`1`..`4`**), alterna entre duelo de 2 robôs e treino com caixa de `500 g` (**`m`**), dispara largada simultânea (**`s`** ou contagem de `5s` **`c`**), pausa/retoma (**`p`** / **`s`**), reseta o round (**`r`**) e zera o placar (**`z`**).
  - **Parada Automática de Fim de Round:** O árbitro `sumo_referee.py` (iniciado automaticamente pelo launch) monitora o ringue a `30 Hz` e, no exato instante em que um robô (ou a caixa) sai da faixa branca, **trava os DOIS robôs parados (`FIM_ROUND`)** e atualiza o placar!

- **Terminal 3 — Abre o Monitor de Informações e Placar:**
  ```bash
  rosrun robo_sumo sumo_monitor.py
  ```
  - **O que faz:** Exibe um painel ao vivo (`10 Hz`) com estado atual (`PARADO`, `BUSCA`, `ALINHAR`, `ATACAR`, `BORDA_RECUO`, `BORDA_GIRO_150`), posição `(x, y)`, distância até a borda, leitura dos **5 sensores de oponente**, **4 sensores de borda**, ângulo das bandeiras e anuncia **quem venceu o round** (quem empurrou o outro para fora primeiro).

---

### Cenário B — Treino de 1 Robô contra as Caixas de `500 g` (`10×10×10 cm`)

- **Terminal 1 — Abre o Gazebo com 1 robô (`sumo1`) e as 4 caixas de `500 g`:**
  ```bash
  roslaunch robo_sumo gazebo.launch controlador_v1:=true
  ```
- **Terminal 2 — Painel para trocar de ringue (`1..4`), pausar (`p`), largar (`s`) e resetar a caixa (`r`):**
  ```bash
  rosrun robo_sumo sumo_arena.py _initial_ring:=1
  ```
- **Terminal 3 — Monitor de Sensores e Estados:**
  ```bash
  rosrun robo_sumo sumo_monitor.py
  ```

### Cenário C — Batalha Todos Contra Todos (2 a 7 Robôs: 6 Clássicos + IA PPO!) na Pista Grande (`Ø 154 cm`)

Modo independente que **não altera o fluxo de 2 robôs**: posiciona até **7 robôs** no Ringue 4 Grande (cada um com sua estratégia e cor de bandeira) e permite **ligar/desligar qualquer robô ao vivo pelas teclas `1..7`** para testar lutas com **2, 3, 4, 5, 6 ou 7 robôs**:
- **`[1]` Branco** (`sumo_padrao`) → `padrao`
- **`[2]` Vermelho** (`sumo_matador`) → `matador`
- **`[3]` Amarelo** (`sumo_tornado`) → `tornado`
- **`[4]` Verde** (`sumo_arco`) → `arco_flanco`
- **`[5]` Azul** (`sumo_woodpecker`) → `woodpecker`
- **`[6]` Cinza** (`sumo_emboscada`) → `emboscada`
- **`[7]` Azul Ciano `#00BFFF`** (`sumo_ia`) → **`ml_ppo` (IA PPO)**

- **Terminal 1 — Abre o Gazebo com os 7 robôs coloridos:**
  ```bash
  roslaunch robo_sumo batalha_6.launch
  ```
- **Terminal 2 — Abre o Painel + Árbitro do Todos Contra Todos:**
  ```bash
  rosrun robo_sumo sumo_batalha6.py
  ```
  - **`1`..`7`**: **Ativa `[ON]` ou Retira `[OFF]`** cada robô da arena (permite lutar com 2, 3, 4, 5, 6 ou 7 robôs em qualquer combinação!).
  - **`s`**: Largada simultânea de todos os robôs `[ON]` (ou retoma se pausado).
  - **`c`**: Contagem regressiva oficial de `5 segundos` → largada simultânea.
  - **`p`**: Pausa todos os robôs.
  - **`r`**: Reseta os robôs `[ON]` em **posições e ângulos aleatórios** espalhados pelo ringue grande (com bandeiras erguidas).
  - **`h`**: Reseta os robôs `[ON]` em polígono simétrico.
  - **`z`**: Zera o ranking de vitórias.
  - *(Cada robô que sai do ringue é parado individualmente na hora; quando restar apenas 1 sobrevivente, ele é coroado campeão e para automaticamente!)*

---

### Cenário D — Fase 3: Treinamento de IA (Reinforcement Learning / PPO) e Duelo IA vs. Convencional

#### 1. Treinar a IA em Currículo (Etapa 1 Caixa no Ringue `Ø 55 cm` → Etapa 2 Contra 6 Estratégias no Ringue `Ø 154 cm`)
- **Terminal 1 — Sobe o Gazebo em modo Turbo *headless* (clock destravado, sem janela 3D):**
  ```bash
  roslaunch robo_sumo treino_rl.launch
  ```
  *(Se quiser assistir à IA treinando ao vivo no Gazebo, passe `gui:=true`).*

- **Terminal 2 — Inicia o treinamento PPO (`stable-baselines3`):**
  ```bash
  # Treino completo em currículo (Etapa 1 caixa 20k passos -> Etapa 2 combate 40k passos com transfer learning):
  python3 ~/catkin_ws/src/robo_sumo/rl/train_ppo.py --stage full --steps 20000 --steps_combate 40000

  # Ou rodar apenas a Etapa 1 (caixa 500g no menor ringue Ø 55 cm, posições sempre aleatórias):
  python3 ~/catkin_ws/src/robo_sumo/rl/train_ppo.py --stage caixa --steps 20000

  # Ou continuar a partir de um modelo salvo na Etapa 2 (6 estratégias no maior ringue Ø 154 cm):
  python3 ~/catkin_ws/src/robo_sumo/rl/train_ppo.py --stage combate --steps 40000 --resume ~/catkin_ws/src/robo_sumo/rl/models/ppo_caixa_final.zip
  ```
  - **O que faz:** Treina a rede neural `MlpPolicy [128, 128]` recebendo os **13 valores reais dos sensores** (`5` distâncias, `4` bordas, `2` bandeiras, `v/ω` anteriores) e comandando continuamente `[v, ω, bandeira_esq, bandeira_dir]`. Salva checkpoints automáticos e o modelo final em `rl/models/ppo_sumo_latest.zip`.

#### 2. Assistir Duelo ao Vivo: Controlador IA (PPO) vs. Controlador Convencional
- **Terminal 1 — Sobe `sumo1` (IA PPO — Bandeira Azul) vs `sumo2` (Estratégia Convencional — Bandeira Vermelha):**
  ```bash
  roslaunch robo_sumo duelo_ml.launch est2:=matador
  ```
- **Terminal 2 — Central da Arena (mesmo painel: `s` larga juntos, `t` troca estratégia do convencional, `r` reseta aleatório, `1..4` muda de pista):**
  ```bash
  rosrun robo_sumo sumo_arena.py
  ```
- **Terminal 3 — Monitor de Telemetria e Placar:**
  ```bash
  rosrun robo_sumo sumo_monitor.py
  ```

### Cenário E — Jogar com Controle Xbox (Humano vs. IA ou Clássico / Todos Contra Todos)

1. **No PowerShell do Windows** (lê o controle Xbox/GameSir conectado no PC e envia para o WSL via UDP):
   ```powershell
   powershell -ExecutionPolicy Bypass -File "E:\Antigravity\RoboSumoROS\tools\xbox_bridge_windows.ps1"
   ```
2. **No WSL — 1x1 (Você no Controle vs. IA PPO ou Clássico):**
   ```bash
   # Terminal 1 (SUMO1 = IA PPO Azul Ciano | SUMO2 = Você no Controle Xbox!):
   roslaunch robo_sumo duelo_ml.launch est2:=controle_xbox

   # Terminal 2 (Central da Arena — ou aperte 'e'/'t' -> [8] controle_xbox em qualquer duelo!):
   rosrun robo_sumo sumo_arena.py

   # Terminal 3 (Monitor e Placar):
   rosrun robo_sumo sumo_monitor.py
   ```
3. **Mapeamento dos Botões do Controle Xbox:**
   - **`RT` / `LT`:** Frente / Ré (proporcional).
   - **Analógico Esquerdo `X`:** Direção (com `RT`/`LT` soltos, **gira no próprio eixo**).
   - **`LB` / `RB`:** Abre/fecha bandeira **esquerda** / **direita** (`90° ↔ 0°`).
   - **`A` ou `Y`:** Abre/fecha **ambas as bandeiras** juntas.
   - **`Start` / `Back`:** Largada simultânea (`start`) / Reset do round (`reset`).
4. **No Todos Contra Todos (`batalha_6.launch` + `sumo_batalha6.py`):**
   - O **8º robô (`[8]` Bandeira Laranja — `sumo_xbox`)** já entra no ringue com controle Xbox, podendo ser ativado/desativado pelas teclas **`1..8`**!

---

## 2. Referência de Todos os Comandos `roslaunch`

### 2.1. `roslaunch robo_sumo duelo.launch`
Prepara uma partida **1v1 entre dois robôs (`sumo1` vs `sumo2`)**.
- **O que ativa:** Gazebo (`gzserver` + `gzclient`), `spawn_sumo.launch` para `/sumo1` e `/sumo2` (URDF, `ros_control` das rodas e bandeiras, `robot_state_publisher`, `sumo_drive_controller.py`, `sumo_sensor_processor.py`), remove a caixa estática do ringue escolhido e inicia **duas instâncias** de `sumo_controller_v1.py` (`controller_sumo1` e `controller_sumo2`).

| Argumento | Padrão | Opções | O que faz / O que ativa |
|-----------|--------|--------|-------------------------|
| `ringue` | `4` | `1`, `2`, `3`, `4` | Escolhe em qual ringue os 2 robôs nascem: `4` = **Pista Grande (`Ø 154 cm`)**, `3` = Intermediário (`Ø 105 cm`), `1` = Oficial Mini-Sumô (`Ø 77 cm`), `2` = Compacto (`Ø 55 cm`). |
| `est1` | `matador` | `padrao`, `tornado`, `arco_flanco`, `matador`, `woodpecker`, `emboscada`, `ml_ppo`, `controle_xbox` | Define a estratégia inicial de combate do **`sumo1`** (detalhes em [`ESTRATEGIAS.md`](ESTRATEGIAS.md)). |
| `est2` | `padrao` | `padrao`, `tornado`, `arco_flanco`, `matador`, `woodpecker`, `emboscada`, `ml_ppo`, `controle_xbox` | Define a estratégia inicial de combate do **`sumo2`**. |
| `auto_start` | `false` | `true` / `false` | `false`: os dois robôs nascem **PARADOS** aguardando o comando `s` no `sumo_arena.py`. `true`: os dois robôs já ligam automaticamente juntos assim que nascem. |
| `mapa` | `treinos` | `treinos`, `pista`, `dojo` | Seleciona o arquivo `.world` carregado no Gazebo. |
| `gui` | `true` | `true` / `false` | `false` roda o Gazebo em modo *headless* (sem janela 3D, ideal para treino rápido de IA). |

**Exemplos prontos:**
```bash
# Duelo 2 robôs na pista grande (sumo1=matador vs sumo2=padrao), esperando 's' no sumo_arena.py:
roslaunch robo_sumo duelo.launch

# Duelo escolhendo estratégias específicas (arco_flanco vs tornado) já começando direto:
roslaunch robo_sumo duelo.launch est1:=arco_flanco est2:=tornado auto_start:=true

# Duelo no ringue oficial Mini-Sumô (Ø 77 cm) com woodpecker vs emboscada:
roslaunch robo_sumo duelo.launch ringue:=1 est1:=woodpecker est2:=emboscada
```

---

### 2.2. `roslaunch robo_sumo gazebo.launch`
Inicia o ambiente geral de simulação (por padrão com **1 robô `sumo1`** no mapa de treinos com as 4 caixas de `500 g`).
- **O que ativa:** Gazebo + mundo selecionado + `spawn_sumo.launch` do `sumo1` (+ `sumo2` opcional + `sumo_controller_v1.py` opcional).

| Argumento | Padrão | Opções | O que faz / O que ativa |
|-----------|--------|--------|-------------------------|
| `mapa` | `treinos` | `treinos`, `pista`, `dojo` | `treinos`: mapa preto com 4 círculos (`55/77/105/154 cm`) e 4 caixas de `500 g`. `pista`: pista completa do seguidor de linha + Dojô `77 cm`. `dojo`: apenas 1 Dojô `77 cm` ultra-leve. |
| `controlador_v1` | `false` | `true` / `false` | `true`: já inicia o nó `sumo_controller_v1.py` para o `sumo1` junto com o Gazebo. |
| `spawn_oponente` | `false` | `true` / `false` | `true`: instancia também o segundo robô (`sumo2`) no Ringue 1. |
| `gui` | `true` | `true` / `false` | Abre (`true`) ou oculta (`false`) a interface gráfica do Gazebo. |
| `paused` | `false` | `true` / `false` | Inicia a física do Gazebo pausada (`true`) ou rodando (`false`). |

**Exemplos prontos:**
```bash
# Abre mapa preto com os 4 ringues e 4 caixas de 500g (para controlar manual ou rodar controlador à parte):
roslaunch robo_sumo gazebo.launch

# Abre na pista antiga completa com Dojô:
roslaunch robo_sumo gazebo.launch mapa:=pista
```

---

## 3. Referência de Todos os Scripts (`rosrun robo_sumo ...`)

| Comando | O que faz | O que ativa / Tópicos utilizados |
|---------|-----------|----------------------------------|
| `rosrun robo_sumo sumo_arena.py` | **Central Completa de Controle da Arena (Menu Interativo — 1 ou 2 Robôs)** — escolhe estratégia `1..8` (6 clássicas + IA + Xbox) de cada robô (`e`/`t`), troca pista (`1..4`), alterna `2 Robôs ↔ Caixa 500g` (`m`), pausa/retoma (`p`/`s`), contagem 5s (`c`), reseta (`r`) e zera placar (`z`). | Publica em `/sumo_arena/command`, `/sumo_arena/active_ring`, `/sumo_arena/mode`, `/sumo1/set_strategy`, `/sumo2/set_strategy` e chama `/gazebo/set_model_state`. |
| `rosrun robo_sumo sumo_batalha6.py` | **Painel + Árbitro do Todos Contra Todos (2 a 8 Robôs)** — ativa/desativa qualquer robô pelas teclas `1..8` (6 clássicos + IA Ciano + Xbox Laranja), para individualmente quem sair do ringue, coroa o último sobrevivente e mantém ranking de vitórias. | Controla os 8 robôs (`sumo_padrao`..`sumo_ia`, `sumo_xbox`) via `/<ns>/ctrl_cmd` e `/sumo_arena/command`. |
| `rosrun robo_sumo xbox_ros_receiver.py` | *(Automático nos launches)* **Receptor UDP do Controle Xbox** — recebe os comandos de `tools/xbox_bridge_windows.ps1` (porta `9876`) e traduz em velocidade, bandeiras e largada/reset. | Publica `/xbox/cmd_vel`, `/xbox/flags`, `/sumo_arena/command` e `/sumo_arena/xbox_reset`. |
| `rosrun robo_sumo sumo_monitor.py` | **Monitor em Tempo Real (Dashboard em outro terminal)** — mostra placar oficial, estratégia ativa, estado da FSM, sensores de oponente/borda e vencedor do round. | Apenas leitura (`/sumo_arena/match_status`, `/gazebo/model_states`, `/<ns>/active_strategy`, `/<ns>/controller_state`, sensores). |
| `rosrun robo_sumo sumo_referee.py` | *(Automático nos launches)* **Árbitro Oficial da Partida** — detecta saída do ringue a `30 Hz`, **para imediatamente os dois robôs (`FIM_ROUND`)** na derrota e contabiliza o placar. | Lê `/gazebo/model_states` e publica `"finish"` em `/sumo_arena/command` + placar em `/sumo_arena/match_status`. |
| `rosrun robo_sumo sumo_controller_ml.py` | **Controlador de Machine Learning (Inferência PPO)** — carrega `rl/models/ppo_sumo_latest.zip` e controla velocidades + 2 bandeiras a `20 Hz` plug-and-play com `sumo_arena.py` e `sumo_monitor.py`. | Lê `/<ns>/opponent_sensors`, `/<ns>/border_sensors`, `/<ns>/joint_states`, `/sumo_arena/command`; publica `/<ns>/cmd_vel`, `/<ns>/flags/*` e `/<ns>/active_strategy` (`ml_ppo`). |
| `rosrun robo_sumo sumo_controller_v1.py` | **Controlador Convencional — Modo 1** (busca lenta `0,20 m/s`, recuo + giro de `150°` na borda, alinhamento central e ataque total `0,68 m/s`). Aceita `_robot_ns:=sumo1` ou `sumo2`. | Lê `/<ns>/opponent_sensors`, `/<ns>/border_sensors`, `/<ns>/joint_states` e `/sumo_arena/command`; publica `/<ns>/cmd_vel` e `/<ns>/controller_state`. |
| `rosrun robo_sumo sumo_teleop_test.py` | **Controle Manual pelo Teclado (`WASD`)** — permite dirigir um robô manualmente e testar cada bandeira separadamente (`1`, `2`, `Espaço`). Aceita `_robot_ns:=sumo2` para dirigir o robô 2! | Publica `/<ns>/cmd_vel`, `/<ns>/flags/left` e `/<ns>/flags/right`. |
| `rosrun robo_sumo sumo_drive_controller.py` | *(Automático no launch)* Converte `/cmd_vel` na velocidade angular das rodas e controla o ângulo `[0, 90°]` dos servos das bandeiras. | Publica nos `JointVelocityController` das rodas e `JointPositionController` das bandeiras. |
| `rosrun robo_sumo sumo_sensor_processor.py` | *(Automático no launch)* Agrupa os 5 sensores raycast de distância e as 4 câmeras `8×8 px` (`60 Hz`) de borda branca em vetores leves. | Publica `/<ns>/opponent_sensors` (`Float32MultiArray`) e `/<ns>/border_sensors` (`Int32MultiArray`). |

---

## 4. Teclas de Atalho do `sumo_arena.py` (Sem precisar apertar Enter)

| Tecla | Ação Executada |
|-------|----------------|
| **`s`** | **LARGADA / RETOMAR:** Liga `sumo1` e `sumo2` juntos (ou retoma a luta de onde foi pausada com `p`). |
| **`c`** | **CONTAGEM OFICIAL (5 segundos):** Pausa, conta `5..4..3..2..1` na tela e dispara largada simultânea. |
| **`p`** | **PAUSAR:** Congela imediatamente as rodas dos dois robôs (`PARADO`) no ponto atual. |
| **`r`** | **RESETAR ROUND:** Para os robôs, ergue as bandeiras para `0°` e reposiciona na largada do ringue atual. |
| **`z`** | **ZERAR PLACAR:** Reinicia o placar oficial (`SUMO1 [0] x [0] SUMO2`). |
| **`m`** | **ALTERNAR MODO:** Troca ao vivo entre **Duelo 2 Robôs (`sumo1 vs sumo2`)** e **Treino 1 Robô vs Caixa `500 g`**. |
| **`e`** | **ESCOLHER ESTRATÉGIA DO `SUMO1`:** Pausa a luta automaticamente e abre o seletor numerado **`[1..8]`** (`padrao`, `tornado`, `arco_flanco`, `matador`, `woodpecker`, `emboscada`, **`ml_ppo` [IA]**, **`controle_xbox`**). |
| **`t`** | **ESCOLHER ESTRATÉGIA DO `SUMO2`:** Pausa a luta automaticamente e abre o seletor numerado **`[1..8]`** (permite inclusive **`IA vs IA`** ou **Xbox vs IA**!). |
| **`1`** | Muda a luta/treino para o **Ringue 1 (`Ø 77 cm` — Oficial Mini-Sumô)** e reposiciona os modelos. |
| **`2`** | Muda a luta/treino para o **Ringue 2 (`Ø 55 cm` — Compacto)** e reposiciona os modelos. |
| **`3`** | Muda a luta/treino para o **Ringue 3 (`Ø 105 cm` — Intermediário)** e reposiciona os modelos. |
| **`4`** | Muda a luta/treino para o **Ringue 4 (`Ø 154 cm` — Pista Grande)** e reposiciona os modelos. |
| **`b`** | Abre (`90°`) ou levanta (`0°`) as duas bandeiras do **`sumo1`**. |
| **`n`** | Abre (`90°`) ou levanta (`0°`) as duas bandeiras do **`sumo2`**. |
| **`q`** | Pausa os robôs e fecha o painel com segurança. |

---

## 5. Comandos Diretos via Linha de Comando (`rostopic`)

Caso queira disparar comandos avulsos pelo terminal (ou por scripts futuros) sem usar o `sumo_arena.py`:

```bash
# Ligar os DOIS robôs exatamente ao mesmo tempo via tópico ROS:
rostopic pub -1 /sumo_arena/command std_msgs/String "data: 'start'"

# Pausar os DOIS robôs ao mesmo tempo:
rostopic pub -1 /sumo_arena/command std_msgs/String "data: 'pause'"

# Definir diretamente a estratégia de combate de cada robô:
rostopic pub -1 /sumo1/set_strategy std_msgs/String "data: 'matador'"
rostopic pub -1 /sumo2/set_strategy std_msgs/String "data: 'arco_flanco'"

# Baixar apenas a bandeira esquerda do sumo1 para 90 graus (1.5708 rad):
rostopic pub -1 /sumo1/flags/left std_msgs/Float64 "data: 1.5708"

# Levantar ambas as bandeiras do sumo1 de volta para cima (0.0 rad):
rostopic pub -1 /sumo1/flags/both std_msgs/Float64 "data: 0.0"

# Ler os 5 sensores de distância do sumo1 [FL, FC, FR, SL, SR]:
rostopic echo -n 1 /sumo1/opponent_sensors

# Ler os 4 sensores inferiores de borda do sumo1 [FL, FR, RL, RR]:
rostopic echo -n 1 /sumo1/border_sensors

# Conferir o desempenho físico da simulação (Real Time Factor no Gazebo):
gz stats -p
```

---

## 6. Compilação e Atualização no WSL

Sempre que atualizar arquivos ou puxar novidades do GitHub:
```bash
cd ~/catkin_ws/src/robo_sumo && git pull
chmod +x ~/catkin_ws/src/robo_sumo/scripts/*.py
cd ~/catkin_ws && catkin_make
source ~/catkin_ws/devel/setup.bash
```
