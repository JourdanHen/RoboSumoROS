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

- **Terminal 2 — Abre o Painel de Comando Simultâneo da Arena:**
  ```bash
  rosrun robo_sumo sumo_arena.py
  ```
  - **O que faz:** Abre o painel de teclado instantâneo (não precisa apertar `Enter`). Aperte **`s`** para **ligar os 2 robôs exatamente no mesmo milissegundo** (ou **`c`** para contagem oficial de `5s` antes de ligar os dois), **`p`** para pausar os dois, **`r`** para resetar a luta, ou **`1` / `2` / `3` / `4`** para levar a luta dos 2 robôs para qualquer um dos 4 tamanhos de ringue!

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

---

## 2. Referência de Todos os Comandos `roslaunch`

### 2.1. `roslaunch robo_sumo duelo.launch`
Prepara uma partida **1v1 entre dois robôs (`sumo1` vs `sumo2`)**.
- **O que ativa:** Gazebo (`gzserver` + `gzclient`), `spawn_sumo.launch` para `/sumo1` e `/sumo2` (URDF, `ros_control` das rodas e bandeiras, `robot_state_publisher`, `sumo_drive_controller.py`, `sumo_sensor_processor.py`), remove a caixa estática do ringue escolhido e inicia **duas instâncias** de `sumo_controller_v1.py` (`controller_sumo1` e `controller_sumo2`).

| Argumento | Padrão | Opções | O que faz / O que ativa |
|-----------|--------|--------|-------------------------|
| `ringue` | `4` | `1`, `2`, `3`, `4` | Escolhe em qual ringue os 2 robôs nascem: `4` = **Pista Grande (`Ø 154 cm`)**, `3` = Intermediário (`Ø 105 cm`), `1` = Oficial Mini-Sumô (`Ø 77 cm`), `2` = Compacto (`Ø 55 cm`). |
| `est1` | `matador` | `padrao`, `tornado`, `arco_flanco`, `matador`, `woodpecker`, `emboscada` | Define a estratégia inicial de combate do **`sumo1`** (detalhes em [`ESTRATEGIAS.md`](ESTRATEGIAS.md)). |
| `est2` | `padrao` | `padrao`, `tornado`, `arco_flanco`, `matador`, `woodpecker`, `emboscada` | Define a estratégia inicial de combate do **`sumo2`**. |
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
| `rosrun robo_sumo sumo_arena.py` | **Painel de Comando da Arena (Teclado)** — liga, faz contagem de 5s, pausa, reseta e troca de ringue (`1..4`) controlando **1 ou 2 robôs simultaneamente**. | Publica em `/sumo_arena/command`, `/sumo_arena/active_ring`, `/sumo1/flags/both`, `/sumo2/flags/both` e chama `/gazebo/set_model_state`. |
| `rosrun robo_sumo sumo_monitor.py` | **Monitor em Tempo Real (Dashboard em outro terminal)** — mostra estado da FSM, sensores de oponente, sensores de borda, bandeiras, raio atual e vencedor do round. | Apenas leitura (subscreve `/gazebo/model_states`, `/<ns>/controller_state`, `/<ns>/opponent_sensors`, `/<ns>/border_sensors`, `/<ns>/joint_states`). |
| `rosrun robo_sumo sumo_controller_v1.py` | **Controlador Convencional — Modo 1** (busca lenta `0,20 m/s`, recuo + giro de `150°` na borda, alinhamento central e ataque total `0,68 m/s`). Aceita `_robot_ns:=sumo1` ou `sumo2`. | Lê `/<ns>/opponent_sensors`, `/<ns>/border_sensors`, `/<ns>/joint_states` e `/sumo_arena/command`; publica `/<ns>/cmd_vel` e `/<ns>/controller_state`. |
| `rosrun robo_sumo sumo_teleop_test.py` | **Controle Manual pelo Teclado (`WASD`)** — permite dirigir um robô manualmente e testar cada bandeira separadamente (`1`, `2`, `Espaço`). Aceita `_robot_ns:=sumo2` para dirigir o robô 2! | Publica `/<ns>/cmd_vel`, `/<ns>/flags/left` e `/<ns>/flags/right`. |
| `rosrun robo_sumo sumo_drive_controller.py` | *(Automático no launch)* Converte `/cmd_vel` na velocidade angular das rodas e controla o ângulo `[0, 90°]` dos servos das bandeiras. | Publica nos `JointVelocityController` das rodas e `JointPositionController` das bandeiras. |
| `rosrun robo_sumo sumo_sensor_processor.py` | *(Automático no launch)* Agrupa os 5 sensores raycast de distância e as 4 câmeras `8×8 px` (`60 Hz`) de borda branca em vetores leves. | Publica `/<ns>/opponent_sensors` (`Float32MultiArray`) e `/<ns>/border_sensors` (`Int32MultiArray`). |

---

## 4. Teclas de Atalho do `sumo_arena.py` (Sem precisar apertar Enter)

| Tecla | Ação Executada |
|-------|----------------|
| **`s`** | **LARGADA SIMULTÂNEA IMEDIATA:** Ativa `sumo1` e `sumo2` ao mesmo tempo. |
| **`c`** | **CONTAGEM OFICIAL (5 segundos):** Pausa, conta `5..4..3..2..1` e ativa os dois robôs juntos. |
| **`p`** | **PAUSAR:** Para imediatamente as rodas dos dois robôs (`PARADO`). |
| **`r`** | **RESETAR ROUND:** Para os robôs, ergue as bandeiras para `0°` e reposiciona os 2 robôs frente a frente (ou o robô + caixa de `500 g`) no ringue atual. |
| **`e`** | **TROCAR ESTRATÉGIA DO `SUMO1`:** Alterna ao vivo entre `padrao` → `tornado` → `arco_flanco` → `matador` → `woodpecker` → `emboscada`. |
| **`t`** | **TROCAR ESTRATÉGIA DO `SUMO2`:** Alterna ao vivo entre `padrao` → `tornado` → `arco_flanco` → `matador` → `woodpecker` → `emboscada`. |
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
