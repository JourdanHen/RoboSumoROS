# Estratégias de Combate para Robô Mini-Sumô — RoboSumoROS

Este documento consolida a literatura competitiva de **Mini-Sumô Autônomo** (*All-Japan Robot-Sumo Tournament*, *JSumo*, *RoboGames* e torneios universitários como *CoRA/UFMG* e *Winter Challenge*) e detalha as **6 estratégias implementadas** em [`scripts/sumo_controller_v1.py`](scripts/sumo_controller_v1.py), que podem ser atribuídas **individualmente para cada robô (`sumo1` e `sumo2`)**.

---

## 1. Fundamentos de Combate e Guerra Sensorial (O Papel das Bandeiras)

Em partidas de Mini-Sumô (`500 g`, largada máxima `10,0 × 10,0 cm`, Dojô `Ø 77 cm` ou `Ø 154 cm`), os confrontos frequentemente se decidem no **primeiro segundo**. Por isso, equipes de alto nível combinam **rotinas de abertura pré-programadas** com **mecanismos de bandeira (*Flag / Side-Wing Systems*)**:

1. **Expansão Pós-Largada:** O regulamento exige que o robô caiba em `10 × 10 cm` antes do apito (sem limite de altura), permitindo expandir partes após o início do round desde que o robô permaneça uma peça única. Por isso as **2 bandeiras iniciam erguidas a `90°` para cima (`0.0 rad`)** e descem lateralmente (`1.5708 rad`) em milissegundos.
2. **Desvio Óptico / Falsa Silhueta (*Sensor Misdirection*):** Sensores ópticos/IR/ToF (simulados por *raycast* a `z = 18–20 mm`) travam no primeiro obstáculo detectado. Uma bandeira branca estendida a `12,5 cm` da lateral do chassi cria um **alvo fantasma** de apenas `8 gramas`: o oponente alinha e dispara contra a bandeira (ar vazio), expondo sua lateral sem rampa para o contra-ataque.
3. **Recolhimento no Impacto:** Quando o próprio robô trava o adversário no sensor central (`FC`) e entra em `ATACAR`, ele **recolhe as bandeiras (`0.0 rad`)** para não enroscar nem oferecer alavanca lateral durante o empurrão.

---

## 2. Hierarquia Estrita de Prioridades (Arquitetura de Subsunção)

Independentemente da estratégia escolhida, todo ciclo de `50 Hz` respeita 3 níveis invioláveis de prioridade:

1. **Nível 1 — Sobrevivência de Borda (`BORDA_RECUO` → `BORDA_GIRO_150`):** Se os sensores inferiores frontais (`60 Hz`) tocarem a faixa branca *Tawara*, qualquer abertura, finta ou ataque é abortado imediatamente para recuar (`-0,48 m/s` por `0,30 s`) e girar `150°` pelos encoders das rodas. Se os sensores traseiros tocarem a borda durante recuos táticos (`matador` / `emboscada`), o recuo é cortado na hora.
2. **Nível 2 — Engajamento e Reação ao Oponente (`MATADOR_ESQUIVA` / `ALINHAR` / `ATACAR`):** Alinhamento rápido (com memória de `0,45 s` para cruzar o arco cego entre sensor lateral `90°` e diagonal `15°`) e carga máxima (`0,68 m/s`) quando alinhado no sensor central `FC`.
3. **Nível 3 — Rotina de Abertura & Busca Tática:** Executada enquanto a arena está segura e o alvo ainda não foi travado no sensor central.

---

## 3. Catálogo das 6 Estratégias Implementadas

| Código (`est1` / `est2`) | Inspiração Competitiva | Uso das Bandeiras | Cinemática de Abertura e Busca | Forte Contra | Vulnerável Contra |
|--------------------------|------------------------|-------------------|--------------------------------|--------------|-------------------|
| **`padrao`** | *Direct Search & Charge* (Modo 1 base) | Sempre erguidas (`0°`) | Anda reto devagar (`0,20 m/s`), gira `150°` na borda e ataca de frente ao alinhar `FC`. | Alvos lentos, caixas estáticas | `arco_flanco`, `matador` |
| **`tornado`** | *Spin Search + Dual Wing Radar* (JSumo) | Abre **ambas (`90°`)** na busca (`25 cm` de largura); recolhe no bote | Permanece próximo ao centro girando em espiral rápida (`ω = 3,8 rad/s`, `v = 0,05 m/s`), varrendo `360°` continuamente sem se expor à borda. | `arco_flanco` (não dá as costas) | Ataque frontal pesado imediato |
| **`arco_flanco`** | *Arc Swing / 45° Flanking Opening* (All-Japan / CoRA) | Abre **apenas a bandeira esquerda (`90°`)** apontada para o centro como isca | Na largada, faz pivô rápido à direita (`-45°`) e acelera em curva (`v = 0,50 m/s`, `ω = 2,4 rad/s`) contornando o centro para pegar a lateral/costas do rival. | `padrao`, `emboscada` | `tornado` (gira junto no centro) |
| **`matador`** | *Matador / Toreador / Henka* (JSumo Matador Flag System) | Mantém **bandeira esquerda aberta (`90°`)** como "capa de toureiro" | Avança devagar provocando o rival; quando o oponente carrega de frente a `< 34 cm`, **esquiva de ré em curva (`v = -0,40 m/s`, `ω = 4,6 rad/s`)** deixando a bandeira no caminho e gira rápido para atacar o flanco de quem passou direto. | Atacantes frontais agressivos (`padrao`) | `woodpecker` (não cai de primeira na esquiva) |
| **`woodpecker`** | *WoodPecker (Pica-Pau) & Dribbling Feint* (Torneios Sul-Americanos / IEEE) | **Pulsa ambas as bandeiras** (`90°` no salto, `0°` na pausa) | Avança em pequenos botes intermitentes (`220 ms` andando a `0,34 m/s` em micro-ziguezague + `160 ms` parado lendo sensores sem vibração); ao chegar a `< 42 cm`, desfere o ataque contínuo. | `matador`, `emboscada` (provoca reação prematura) | `arco_flanco` rápido |
| **`emboscada`** | *Delayed / Reverse Bait* (RoboGames / JSumo) | Abre **ambas (`90°`)** enquanto recua e aguarda | Na largada, **recua (`-0,28 m/s` por `0,48 s`)** para perto da própria borda e aguarda parado até `1,35 s`, atraindo o rival em alta velocidade até a beirada antes de contra-atacar. | Atacantes apressados que perdem controle perto da borda | `arco_flanco`, `tornado` |

---

## 4. Como Definir a Estratégia de Cada Robô

Você pode escolher qualquer combinação (`sumo1` com uma estratégia vs `sumo2` com outra) de **3 maneiras**:

### A. Pelo `roslaunch` na hora de abrir o Duelo
```bash
# Exemplo: sumo1 usando MATADOR contra sumo2 usando PADRAO
roslaunch robo_sumo duelo.launch est1:=matador est2:=padrao

# Exemplo: sumo1 usando ARCO_FLANCO contra sumo2 usando TORNADO no ringue oficial (77 cm)
roslaunch robo_sumo duelo.launch ringue:=1 est1:=arco_flanco est2:=tornado
```

### B. Ao Vivo pelo Teclado no `sumo_arena.py` (sem reiniciar o Gazebo!)
Com `rosrun robo_sumo sumo_arena.py` aberto:
- Aperte **`e`** para trocar a estratégia do **`sumo1`** (`padrao` → `tornado` → `arco_flanco` → `matador` → `woodpecker` → `emboscada`).
- Aperte **`t`** para trocar a estratégia do **`sumo2`**.
- Aperte **`r`** para resetar a posição de largada (com bandeiras erguidas) e **`s`** para assistir ao novo confronto!

### C. Via Tópico ROS (linha de comando ou scripts de torneio/IA)
```bash
rostopic pub -1 /sumo1/set_strategy std_msgs/String "data: 'woodpecker'"
rostopic pub -1 /sumo2/set_strategy std_msgs/String "data: 'emboscada'"
```
