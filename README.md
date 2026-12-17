# Esfera GD70 — Controle 3-DOF, Visão Estéreo & Digital Twin

![Python](https://img.shields.io/badge/Python-3.10%2B-3776ab?style=flat-square&logo=python&logoColor=white)
![STM32F4](https://img.shields.io/badge/STM32F4-Black%20Pill%20200%20Hz-03234b?style=flat-square&logo=stmicroelectronics&logoColor=white)
![Raspberry Pi 5](https://img.shields.io/badge/Raspberry%20Pi%205-Vis%C3%A3o%20Est%C3%A9reo-c51a4a?style=flat-square&logo=raspberrypi&logoColor=white)
![Supervisório HTML](https://img.shields.io/badge/Supervis%C3%B3rio-HTML%20Offline%20%2F%20UniRC%207-f59e0b?style=flat-square&logo=html5&logoColor=white)
![Tests](https://img.shields.io/badge/Testes-66%20pytest%20%2B%20Host%20Sim%20C%2B%2B-10b981?style=flat-square)

---

## Sumário

- [Sobre o Projeto](#sobre-o-projeto)
- [Arquitetura do Sistema](#arquitetura-do-sistema)
- [Interface Web (Supervisório HTML)](#interface-web-supervisório-html)
- [Geometria 3-DOF, Atuadores e Hardware](#geometria-3-dof-atuadores-e-hardware)
- [Visão Estéreo na Raspberry Pi 5](#visão-estéreo-na-raspberry-pi-5)
- [Simulador, Digital Twin e Wizard de Motores](#simulador-digital-twin-e-wizard-de-motores)
- [Comandos e Telemetria (TEL v3)](#comandos-e-telemetria-tel-v3)
- [Estrutura do Repositório](#estrutura-do-repositório)
- [Instalação, Gravação e Deploy](#instalação-gravação-e-deploy)

---

## Sobre o Projeto

A **Esfera GD70** é um sistema robótico suspenso em configuração de pêndulo cujo controle de estabilização atua diretamente na extremidade do cabo, por meio de **3 motores brushless bidirecionais com hélices tangentes** distribuídos a 120° em torno do equador da esfera:

- **Heading ($\psi$):** alinha a orientação da esfera em torno do eixo vertical com o **cabo da linha de transmissão**, detectado em tempo real pelas câmeras estéreo voltadas para baixo;
- **Anti-balanço ($X, Y$):** atua como freio viscoso ativo sobre a velocidade do cabo e o bamboleio da esfera no pino de suspensão, drenando a energia de oscilação até o repouso no prumo;
- **Acoplamento mecânico:** após estabilizar o balanço e alinhar o heading, a esfera desce pela **polia monitorada por encoder magnético (AS5600)** e trava no cabo usando a **pinça motorizada** — contando ainda com **servo de corte de emergência** para soltura mecânica da corda.

Todo o ecossistema opera em **paridade de modelo, ganhos e protocolo**:

1. **Firmware STM32F4** (`firmware/main.cpp`) — controle em tempo real a 200 Hz e telemetria `TEL v3` a 25 Hz;
2. **Computação de Bordo — Raspberry Pi 5** (`Raspberry/`) — visão estéreo com filtragem estatística, rádio RC, reset físico (GPIO18), persistência de calibração (`calib.json`) e ponte de rede HTTP/SSE/MJPEG + TCP;
3. **Supervisório Web HTML** (`supervisorio_esfera.html` e `supervisorio_esfera_desktop.html`) — estação de operação offline para **UniRC 7 / Tablet** e **Desktop** com simulador RATTLE embarcado, **3 modos de Heading** (`OFF`, `VISÃO`, `MANUAL` com incrementos `±5/±10/±15°` e slider absoluto) e controle contínuo da polia via HTTP/1.1 Keep-Alive;
4. **Bancada Virtual Completa, Digital Twin e Host-Sim C++** (`simulador_bancada/`, `main.py`, `twin/`, `wizard.py`, `firmware/host_sim/`) — bancada virtual integrada com câmeras sintéticas fotorrealistas rodando a pipeline OpenCV real, simulação não-linear (RATTLE), visualização da esfera real sobreposta à simulada e validação automatizada do firmware real no PC.

---

## Arquitetura do Sistema

Em campo, a **Raspberry Pi 5 é a única dona da porta USB serial do STM32F4**. A ponte embutida (`Raspberry/bridge.py`) redistribui a telemetria e recebe comandos simultaneamente por **HTTP/SSE/MJPEG (porta 8080)** para o supervisório web e por **TCP puro (porta 9999)** para o Digital Twin e o Wizard no PC — sem disputa pela porta serial.

<p align="center">
  <img src="docs/images/arquitetura_sistema.png" alt="Diagrama de arquitetura do sistema Esfera GD70" width="960"/>
</p>

| Módulo | Hardware / Processo | Responsabilidade Principal | Interface |
|---|---|---|---|
| **Controle Embarcado** | STM32F401/F411 Black Pill (`firmware/main.cpp`) | Fusão IMU, malhas XY/Yaw a 200 Hz, ESCs, polia, pinça, servo de corte, bateria 3S | USB CDC (`115200 bps`) |
| **Visão & Ponte** | Raspberry Pi 5 (`Raspberry/main.py` + `bridge.py`) | Visão estéreo 720p, filtro estatístico 1D, rádio RC (CH12–16), reset GPIO18, persistência `calib.json` | HTTP `:8080` · TCP `:9999` |
| **Supervisório Web** | UniRC 7 / Navegador (`supervisorio_esfera.html`) | Operação em campo (Radar XY, vídeo ao vivo, bateria 3S, polia, pinça, ganhos, `k` e `F`) | SSE `/api/stream` · `/api/cmd` · `/api/video` |
| **Engenharia & Twin** | PC (`twin/`, `wizard.py`, `main.py`) | Digital Twin 3D, calibração de motores, simulação RATTLE e testes host-sim | TCP `:9999` ou USB `--serial` |

---

## Interface Web (Supervisório HTML)

O projeto possui **interfaces HTML 100% autocontidas (zero dependências externas/CDN)**, prontas para rodar offline em campo tanto no controle **UniRC 7** quanto em estação **Desktop**, com quatro fontes de dados selecionáveis: **Simulador v2 (RATTLE embarcado)**, **Raspberry Pi (HTTP/SSE + MJPEG)**, **Web Serial USB** e **WebSocket**.

### 1. Estação de Campo — UniRC 7 (`supervisorio_esfera.html`)

Interface padrão servida na raiz (`http://<IP_RASP>:8080/`), otimizada para tela paisagem do rádio-controle **UniRC 7** e tablets. Prioriza baixa latência e legibilidade sob operação em campo, substituindo a cena 3D por abas alternáveis de **Radar XY** e **Câmera ao vivo (MJPEG)**, barra superior com **Parada Geral (`k`)**, **Corte de Emergência (`F`)** e telemetria da **bateria 3S LiPo** (tensão, porcentagem e corrente), além dos painéis de malhas, polia (encoder AS5600 de 140 voltas) e pinça (fins de curso PB14/PB15).

<p align="center">
  <img src="docs/images/supervisorio_unirc7.png" alt="Print da interface HTML do Supervisório UniRC 7" width="940"/>
</p>

### 2. Estação Desktop & Digital Twin (`supervisorio_esfera_desktop.html`)

Versão estendida para bancada e análise de engenharia, incluindo **Cena 3D interativa** (pêndulo, empuxos dos 3 motores e linha de transmissão), **4 gráficos em tempo real** (inclinação $\theta_x/\theta_y$, velocidade no mundo, heading $\psi$ vs desejado e PWM dos 3 ESCs), **Radar XY / Câmera**, painel de **exportação CSV**, controle direto de mecanismos e injeção manual do contrato de visão `V<bearing> <D>`.

<p align="center">
  <img src="docs/images/supervisorio_desktop.png" alt="Print da interface HTML do Supervisório Desktop com Cena 3D e Gráficos" width="940"/>
</p>

> **Como abrir:**
> - **Conectado à Raspberry Pi:** acesse `http://<IP_DA_RASP>:8080/` (UniRC 7) ou `http://<IP_DA_RASP>:8080/supervisorio_esfera_desktop.html` (Desktop).
> - **Offline / Bancada:** abra qualquer arquivo `supervisorio_*.html` diretamente no Chrome/Edge para usar o **Simulador RATTLE embarcado** ou conectar diretamente ao STM32 via **Web Serial USB**.

> **Regra de segurança das interfaces:** em modo **Simulador**, teclas e botões afetam exclusivamente o simulador local; em modo **Real**, apenas enviam o comando ao STM32 e refletem o estado verdadeiro devolvido pelas `flags` da telemetria.

---

## Geometria 3-DOF, Atuadores e Hardware

Os 3 conjuntos motor+hélice estão montados tangencialmente a um braço $r_p = 0{,}70\text{ m}$ do eixo vertical. O **Motor C (TR, `PA1`)** possui hélice/ESC invertido de fábrica (`yaw_sign = -1.0`), já compensado nativamente no firmware e no simulador para desacoplar **Yaw** e **Anti-balanço** desde o boot.

<p align="center">
  <img src="docs/images/geometria_atuadores.png" alt="Geometria 3-DOF dos propulsores e curva quadrática dos ESCs" width="960"/>
</p>

### Mapeamento de Pinos — STM32F4 Black Pill (`firmware/main.cpp`)

| Subsistema | Pinos STM32 | Descrição |
|---|---|---|
| **Propulsores (ESCs)** | `PA0` (Motor A / BF · 0°), `PA15` (Motor B / AS · +120°), `PA1` (Motor C / TR · -120° CW) | PWM bidirecional 1050–1950 µs (neutro 1500 µs) |
| **Barramento I2C1** | `PB9` (SDA), `PB8` (SCL) | MPU6050 (`0x68`) + Encoder magnético AS5600 |
| **Polia (Ponte H1 BTS7960)** | `PB7` (EN_R), `PB10` (EN_L), `PB6` (RPWM), `PB5` (LPWM) | Watchdog deadman de **600 ms** (keepalive `120 ms`) |
| **Pinça (Ponte H2 BTS7960)** | `PB12` (EN_R), `PB13` (EN_L), `PA7` (RPWM), `PB0` (LPWM) | Fins de curso `PB14` (topo) e `PB15` (base) |
| **Sensores Auxiliares** | `PA5` / `PA6` (Sensor óptico de olhal LM393) | Detecção com debounce do olhal no mecanismo |
| **Bateria 3S (Pixhawk 2)** | `PA3` (Tensão — ADC), `PA2` (Corrente — ADC) | Leitura a 25 Hz publicada nos campos 26–27 da `TEL` |
| **Corte de Emergência** | `PB3` (Servo motor) | Comando `F`: aciona 180° por 1 s e retorna a 0° (não bloqueante) |
| **Reset Físico (Rasp)** | `NRST` ↔ Raspberry Pi `GPIO 18` (pino físico 12) | Reset automático no boot da Rasp e sob demanda via `!` |

---

## Visão Estéreo na Raspberry Pi 5

O aplicativo de bordo (`Raspberry/main.py`) processa duas câmeras USB 720p em escala `640×360` (captura assíncrona em MJPG com reconexão automática e fallback transparente para modo mono) para medir o **bearing angular** ($\Delta\psi$) e a **distância estereoscópica $D$** até o cabo da linha de transmissão.

> **Documentação ilustrada etapa por etapa (Antes → Depois):** [docs/PIPELINE_VISAO.md](docs/PIPELINE_VISAO.md)

### Pipeline de Detecção e Estimação (`Raspberry/camera_and_image_manipulation.py`)

1. **Retificação com Convergência Digital (*Toe-In*):** aplica as matrizes calibradas (`Raspberry/Calibration/`) com convergência digital centrada em `2,20 m` e recorta a **ROI circular central** (`r = 150 px`).
2. **Pré-Processamento Anti-Reflexo e Anti-Sombra:**
   - `CLAHE` suave (`clipLimit = 1.4`) → **abertura morfológica `5×5` em tons de cinza** antes do `GaussianBlur 5×5`, apagando o filete de reflexo especular solar no eixo de cabos metálicos (ACSR) sem fundir folhas vizinhas;
   - Interseção (`AND`) entre **Black-Hat separável** (`MORPH_RECT`, `k_base = 51`, `prominence ≥ 15`) e **Adaptive Threshold de média uniforme** (`ADAPTIVE_THRESH_MEAN_C`, `block_base = 65`, `C = 10`) — elimina sombras largas de torre/nuvem sem ocar o miolo de cabos próximos (`D ≤ 1,5 m`), seguido de limpeza morfológica compacta `3×3`.
3. **Crista Central, Refinamento e Validação de Vale Bilateral:**
   - `distanceTransform` com corte de meia-espessura máxima (`max_rope_r`) → extração de máximos locais da crista → `HoughLinesP` → agrupamento colinear de segmentos;
   - PCA ponderado por $d^2$ restrito ao *bounding box* dos top 10 clusters mais longos (com `np.partition`) e validação vetorizada de **vale bilateral** (escuro no centro, mais claro nos dois lados perpendiculares, rejeitando degraus de sombra) + **cobertura mínima contínua** (`coverage ≥ 48%`) contra manchas isoladas de vegetação/brita.
4. **Pareamento Estéreo Coerente e Profundidade 1D Subpixel:**
   - Avalia os top `5×5` pares (esquerda × direita) pontuados por **força simétrica** ($\sqrt{w_L w_R}$), **coerência angular** ($\Delta\theta$), **coerência espacial da disparidade** normalizada pelo ângulo (`eff_std`) e desempate suave em primeiro plano (evitando casamentos falsos com guias ou juntas de piso);
   - Centroide 1D subpixel ao longo de 30 scanlines; os estimadores secundários (correlação 1D subpixel para retas quase horizontais `|ângulo| > 72°` e interseção de planos) são executados de forma preguiçosa apenas quando o estimador principal 1D não fecha.
5. **Filtragem Estatística no Espaço da Disparidade (`Raspberry/filtros_estatisticos.py`):** como $Z = (f_{\text{rect}} \cdot B) / d$ é hiperbólica em $d$, toda a filtragem opera sobre a disparidade $d$ em pixels em 5 camadas — **MAD global**, **consistência linear $d(y) = a\cdot y + b$**, **média aparada (20%–80%)**, **Hampel + Kalman 1D temporal** e **filtro circular de ângulo**.

### Desempenho Validado da Pipeline (Benchmark 63 poses frias/cenário)

| Cenário Realista (Nadir) | Detecção | Ângulo ≤ 4° (MAE) | Distância ≤ 15% (MAE) | Custo vs Pipeline Original |
|---|:---:|:---:|:---:|:---:|
| **Mata (`vegetation`)** | **100,0%** (63/63) | **98,4%** (`1,04°`) | **96,8%** (`4,5 cm`) | +11,2% |
| **Brita / Subestação (`asphalt`)** | **100,0%** (63/63) | **100,0%** (`0,17°`) | **100,0%** (`1,6 cm`) | **−18,5%** |
| **Piso de Concreto (`lab`)** | **100,0%** (63/63) | **100,0%** (`0,07°`) | **98,4%** (`3,1 cm`) | **−47,9%** |
| **Média Geral (`detectar_e_reconstruir`)** | **100,0%** | **99,5%** | **98,4%** | **−23,4% mais rápida** (`−37,3%` no pré-proc.) |

### Contrato Visão → STM32 e Rádio RC
- **Visão → STM32:** envia `V<bearing_graus> <D_m>` a cada quadro válido (tecla `v` liga/desliga o envio). Como as câmeras são solidárias à IMU, o *bearing* é o erro direto de apontamento, imune à deriva de yaw do giroscópio; em modo **Heading VISÃO (`H1`)**, o STM32 aplica compensação de latência e atualiza o setpoint por evento enquanto o dado estiver fresco (`< 500 ms`). Em modo **Heading MANUAL (`H2`)**, o firmware ignora a visão no setpoint e segue comandos absolutos (`HA<graus>`) ou incrementais (`±5°/±10°/±15°`).
- **Rádio RC (`Raspberry/pwm_input.py`):** leitura direta dos canais PWM **CH12–CH16** (`w/s` pinça parando ao soltar, `a/d` polia repetindo a cada 100 ms para o watchdog, `p` anti-balanço).

---

## Simulador, Digital Twin e Wizard de Motores

### Bancada Virtual Completa (`simulador_bancada/`)

Ambiente isolado para testar manualmente no navegador — sem hardware físico — **toda a cadeia real integrada**: STM32F4 virtual a 200 Hz (`sim_stm32.py`), câmeras estéreo sintéticas rodando a **pipeline OpenCV real** (`sim_vision.py` + `Raspberry/camera_and_image_manipulation.py`) sobre fundos aéreos fotorrealistas nadir (**Mata**, **Brita**, **Piso** ou **foto enviada pelo usuário**), e os supervisórios reais (`UniRC 7` e `Desktop 3D`) em HTTP/1.1 Keep-Alive + SSE + MJPEG (`server.py` + `painel.html`).

```bash
python simulador_bancada/server.py          # ou duplo-clique em simulador_bancada/iniciar_simulador.bat
```

Permite validar em tempo real os **3 modos de Heading** (`OFF`/`VISÃO`/`MANUAL`), o **watchdog da polia (`600 ms` vs `250 ms` com injeção de latência/jitter/queda HTTP)**, efeitos ópticos realistas (reflexo especular solar, sombras de torre/esfera, nuvens dinâmicas, *motion blur*, ruído CMOS, oclusão e *spikes* de disparidade) a **30+ FPS** de capacidade (travado em 15 FPS no stream). Guia detalhado em [simulador_bancada/README.md](simulador_bancada/README.md).

### Simulador Físico (Python)

```bash
python main.py                              # cenário padrão com animação 3D
python main.py --interactive                # simulação ao vivo pelo teclado
python main.py --scenario gust              # rajadas de força externa
python main.py --compare                    # planta não-linear (RATTLE) vs linearizada
python main.py --calib calib.json           # usar calibração medida pelo wizard
python main.py --length 2.5 --inertia 1.4   # ajustar parâmetros da sessão
```

### Digital Twin (Real + Simulado na mesma janela)

```bash
python -m twin --sim                        # valida contra o STM simulado (sem hardware)
python -m twin --serial COM7                # STM32 conectado direto no USB do PC
python -m twin --tcp 192.168.0.50           # via ponte TCP (porta 9999) da Raspberry Pi
```

Exibe a **esfera fantasma** (estado real vindo da telemetria `TEL`), a linha de transmissão à distância $D$ fornecida pela visão e gráficos comparativos real vs simulado.

> **Nota sobre ganhos:** os índices `G3`–`G7` no firmware usam controle em torque (`N·m`), diferentemente do controlador Python do `twin`. Use o **Supervisório HTML** para ajustar os ganhos do hardware real.

### Wizard de Identificação por Motor (`wizard.py`)

Identifica a curva real de empuxo, zona morta e sinal de yaw de cada motor com a esfera suspensa e livre:

```bash
python wizard.py --sim                      # ensaio seguro contra o STM simulado
python wizard.py --serial COM7              # bancada direta via USB
python wizard.py --tcp 192.168.0.50 --push  # via Raspberry Pi + envio à RAM do STM
```

Fluxo guiado com parada manual entre motores: o wizard aguarda quietude real (`|rate_z| <= 1,0 °/s` e `|w_xy| <= 1,5 °/s` por 15 frames), faz contagem regressiva de 3 s drenando o buffer, dispara pulsos em `±100 / ±170 / ±240 µs` (600 ms cada, sincronizados por `FLAG_WIZARD = 16`), aguarda o repouso do pêndulo entre pulsos e gera a calibração saneada.

### Testes Automatizados e Host-Sim C++

O projeto conta com **66 testes automatizados** (`tests/`), incluindo `firmware/host_sim/`, que compila o `firmware/main.cpp` real com `g++/clang` e o executa em malha fechada contra um pêndulo físico (simples e duplo) no PC:

```bash
python -m pytest tests/ -q
```

### Desempenho Esperado (Simulador RATTLE)

| Métrica | Comportamento Esperado |
|---|---|
| Acomodação de velocidade (`15° + 0,3 m/s`) | ~1,7 s |
| Perturbação forte (`20°/−10° + 0,5/−0,4 m/s`) | ~2,7 s |
| Rajada lateral de `10 N` por `2 s` | Inclina ~5°, recupera completamente |
| Degrau de heading | ~1,75–2,5 s, sobressinal mínimo |
| Conservação de energia em oscilação livre (`20°`, `20 s`) | Desvio < 0,5% (sem drift numérico) |

---

## Comandos e Telemetria (TEL v3)

O projeto adota uma **tabela única de comandos sem aliases**: cada ação do STM32 possui exatamente uma letra, idêntica na serial, na Raspberry Pi, no Supervisório HTML, no Digital Twin e no rádio RC (validada automaticamente por `tests/test_comandos.py`).

**Referência completa:** [docs/COMANDOS.md](docs/COMANDOS.md)

| Comando | Ação | Comando | Ação |
|---|---|---|---|
| `k` | **Parada geral** (malhas off, ESCs `1500 µs`, polia/pinça paradas) | `F` | **Corte de emergência** (servo `PB3` em 180° por 1 s) |
| `p` | Liga / desliga **anti-balanço XY** | `y` | Liga / desliga **heading ($\psi$)** *(alterna OFF/VISÃO)* |
| `H0` / `H1` / `H2` | Modo de heading: **OFF** / **VISÃO** / **MANUAL** | `HA<graus>` | Define setpoint absoluto de heading no modo **MANUAL** |
| `w` / `s` / `x` | Pinça: subir / descer / parar | `a` / `d` / `c` | Polia: abrir / fechar / parar (watchdog `600 ms`) |
| `z` / `Z` | Calibra MPU (recusa movimento / força) | `t` / `L<m>` | Mede $L$ pelo período / define $L$ (`0,5–6,0 m`) |
| `<graus>` / `0` | Degrau relativo de heading / zera setpoint | `G<i> <v>` / `R` | Ajusta ganho `i` / lê todos os ganhos (`GAIN,...`) |
| `V<b> <D> [ms]` | Entrada da visão (bearing, distância, idade) | `e` / `E0` / `E<v>` | Lê encoder AS5600 / zera voltas / define 100% |
| `m` | Teste dos 3 motores (±200 µs, bloqueia ~18 s) | `!` *(Rasp)* | Reset físico do STM32 via `GPIO 18` |

### Formato da Telemetria (`TEL v3`, 25 Hz · 27 campos)

```text
TEL,t_ms,yaw,bearing,yaw_des,rate_z,sx,sy,wx,wy,pwm_a,pwm_b,pwm_c,L,D,flags,F_cmd_x,F_cmd_y,Tz,vhat_x,vhat_y,enc_ok,enc_voltas,enc_pct,enc_estado,v_batt,i_batt
```

- **Bitmask `flags`:** `1` yaw on · `2` anti-balanço on · `4` calib OK · `8` visão fresca · `16` wizard ativo · `32` falha MPU · `64` repouso no prumo · `128` yaw no alvo · `256` `vel_mode 1` · `512` `vel_mode 2` · `1024` pinça subindo · `2048` pinça descendo · `4096` fim de curso topo · `8192` fim de curso base · `16384` heading em modo **MANUAL** (`H2`).

---

## Estrutura do Repositório

```text
GD70-Controle-de-esfera/
├── firmware/
│   ├── main.cpp                         # Firmware consolidado STM32F4 (200 Hz, TEL v3 27 campos)
│   ├── platformio.ini                   # Build PlatformIO (Black Pill STM32F401CE, ST-Link / DFU)
│   └── host_sim/                        # Stubs Arduino + harness C++ para rodar firmware no PC
├── Raspberry/
│   ├── main.py                          # App principal: visão estéreo, HUD, link serial, rádio RC
│   ├── bridge.py                        # Ponte TCP (:9999) + Servidor HTTP/SSE/MJPEG (:8080)
│   ├── camera_and_image_manipulation.py # Retificação, ROI circular e detecção do cabo
│   ├── filtros_estatisticos.py          # Filtragem 1D na disparidade (MAD, reta, Hampel, Kalman)
│   ├── serial_communication.py          # Auto-reconexão USB + reset físico GPIO18
│   ├── calibration_manager.py           # Persistência JSON com checksum XOR (CAL_SAVE/CAL_LOAD)
│   ├── pwm_input.py                     # Leitura dos canais do rádio RC (CH12–16)
│   ├── video_streamer.py                # Captura assíncrona MJPG e streamer RTSP opcional
│   ├── configs.py                       # Matrizes estéreo, escalas e configuração headless/VNC
│   └── Calibration/                     # Scripts de calibração estéreo e parâmetros das câmeras
├── supervisorio_esfera.html             # Supervisório Web padrão (layout UniRC 7 sem 3D, offline)
├── supervisorio_esfera_desktop.html     # Supervisório Desktop completo (Cena 3D + 4 gráficos)
├── supervisorio_esfera_unirc7_sem_3d.html # Espelho dedicado UniRC 7 servido pela bridge.py
├── simulador_bancada/                   # Bancada virtual isolada (STM32 virtual + OpenCV real + fundos nadir)
│   ├── server.py / painel.html          # Servidor HTTP/SSE/MJPEG/TCP e painel interativo de bancada
│   ├── sim_stm32.py / sim_vision.py     # Física 200 Hz + síntese estéreo fotorrealista SIMD (30+ FPS)
│   └── backgrounds/                     # Texturas aéreas nadir (vegetation.jpg, asphalt.jpg, lab.jpg)
├── twin/                                # Digital Twin Python (protocol.py, transport, simstm, window)
├── simulation.py / actuators.py         # Planta física (RATTLE + linear) e modelo quadrático por motor
├── controller.py / pid_controller.py    # Controladores Python em paridade com o firmware
├── main.py / interactive.py / animation.py / scenarios.py / wizard.py
├── tests/                               # 66 testes unitários e de integração (física, twin, firmware, Rasp)
├── docs/
│   ├── BRINGUP.md                       # Guia passo a passo de bancada (Etapas 0 a 8)
│   ├── COMANDOS.md                      # Tabela única oficial de comandos, teclas e ganhos
│   ├── PIPELINE_VISAO.md                # Explicação visual passo a passo (Antes → Depois) da visão estéreo
│   ├── guia_esfera.pdf                  # Manual técnico compilado em PDF
│   └── images/                          # Ilustrações, diagramas, etapas de visão e prints das interfaces HTML
└── AUDITORIA_CONTROLE.md                # Auditoria completa de controle e decisões técnicas (SC-xx)
```

---

## Instalação, Gravação e Deploy

### 1. Ambiente Python no PC (Simulador, Twin, Wizard e Testes)

Requer **Python 3.10+**:

```bash
python -m venv .venv
.venv\Scripts\activate          # Windows (Linux/macOS: source .venv/bin/activate)
pip install -r requirements.txt
python -m pytest tests/ -q
```

### 2. Gravação do Firmware no STM32F4 (PlatformIO)

Abra a pasta `firmware/` no PlatformIO ou execute pelo terminal (ST-Link padrão; suporta DFU via `BOOT0`):

```bash
cd firmware
pio run -t upload
pio device monitor -b 115200
```

### 3. Deploy na Raspberry Pi 5

```bash
git clone https://github.com/iNeewbie/esfera.git && cd esfera

# Ambiente virtual herdando os pacotes GPIO do sistema (executar uma única vez)
python3 -m venv .venv --system-site-packages
source .venv/bin/activate
pip install -r Raspberry/requirements.txt

# Execução a partir da raiz do repositório
python Raspberry/main.py
```

Para operação headless (via SSH, sem janela OpenCV local — mantendo o stream web ativo em `:8080`):

```bash
ESFERA_GUI=0 python Raspberry/main.py
```
