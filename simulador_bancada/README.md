# Bancada Virtual Completa — Esfera GD70

Pasta isolada para testar manualmente, sem hardware físico, **todo o ecossistema em malha fechada**:
- **STM32F4 Virtual** (`sim_stm32.py`): física 200 Hz, telemetria `TEL v3` de 27 campos a 25 Hz, 3 modos de Heading (`H0`/`H1`/`H2`/`HA`/`±step` + flag `16384`), watchdog real da polia (`600 ms`, alternável para `250 ms`), AS5600, pinça com fins de curso, servo de corte `F` (`PB3`) e bateria 3S.
- **Visão Estéreo Virtual** (`sim_vision.py`): gera par estéreo fotorrealista sobre fundos aéreos nadir em `backgrounds/` (**Mata**, **Brita**, **Piso** ou **foto própria via upload**) com paralaxe real de solo vs cabo, rotação pelo `yaw`, balanço, sombra de torre/esfera, reflexo especular solar, nuvens dinâmicas, *motion blur*, ruído CMOS em SIMD (`30+ FPS` de capacidade), mancha escura, oclusão e spikes. Se `cv2` estiver instalado, executa a **pipeline real otimizada de `Raspberry/camera_and_image_manipulation.py`**; sem `cv2`, usa automaticamente o motor leve puro-Python (stdlib + PNG stream).
- **Supervisórios Reais embutidos** (`painel.html` + `server.py`): roda os arquivos reais `supervisorio_esfera.html` (UniRC 7) e `supervisorio_esfera_desktop.html` (Desktop 3D) sobre HTTP/1.1 Keep-Alive + SSE + `/api/video` + TCP `:9999`.

---

## Como Iniciar

Pelo terminal na raiz do repositório:

```bash
python simulador_bancada/server.py
```

Ou no Windows dê duplo-clique em **`simulador_bancada/iniciar_simulador.bat`**.

O navegador abrirá automaticamente em **`http://127.0.0.1:8080/simulador_bancada/painel.html`**.
Você também pode conectar o Digital Twin Python simultaneamente:

```bash
python -m twin --tcp 127.0.0.1
```

---

## Roteiro de Testes Manuais das Últimas Alterações

### 1. Modo Heading OFF / VISÃO / MANUAL (`H0` / `H1` / `H2` / `HA` / `±5, ±10, ±15`)
1. No supervisório à esquerda, confirme que o heading inicia em **OFF** e o bloco **Heading Manual** aparece esmaecido/travado.
2. Clique em **`👁️ VISÃO`** (`H1`): observe no vídeo da câmera à direita o cabo (em `+25°`) girar até alinhar na vertical (`0.0°`) conforme a esfera acompanha a visão. Mova o slider **Ângulo Real do Cabo no Mundo** para `-45°` ou `+65°` e veja a esfera seguir automaticamente.
3. Clique em **`🎛️ MANUAL`** (`H2`): o bloco **Heading Manual** acende em âmbar e libera o slider + botões **`-15° / -10° / -5° / +5° / +10° / +15° / 0°`**.
   - Mova o slider do **Ângulo Real do Cabo** à direita: confirme que a visão continua medindo o cabo na tela, mas a esfera **ignora a visão no setpoint**!
   - Clique várias vezes em `+5°`, `+10°`, `+15°` ou arraste o slider: confirme no **Monitor Serial** os comandos `+5.0` / `HA...` e o giro suave no Radar XY e na câmera.
4. Clique em **`⚪ OFF`** (`H0`): confirme que o heading desliga e trava novamente o painel manual.

### 2. Teste do Watchdog da Polia (Correção do "Abre, Para, Abre, Para")
1. No supervisório à esquerda, **mantenha pressionado `↻ Abrir`** na Polia:
   - Observe à direita a barra **Watchdog da Polia**: com `600 ms (Novo)`, ela reseta suavemente por volta de `~120 ms` e **Desarmes do Watchdog permanece `0`**.
2. Suba **Latência Base HTTP** para `120 ms` e **Jitter HTTP** para `150 ms`:
   - Em **`600 ms (Novo)`**, segurar `↻ Abrir` continua contínuo sem falhar.
   - Clique em **`250 ms (Antigo)`** e segure `↻ Abrir` novamente com o mesmo jitter: você reproduzirá imediatamente o comportamento antigo de **abre, para, abre, para** com os desarmes subindo!
3. Volte para **`600 ms (Novo)`** e ative **`🔌 Queda de Link HTTP`** enquanto segura `↻ Abrir`: confirme que o watchdog corta o motor com segurança em `600 ms`.

### 3. Visão Estéreo Realista, Anti-Sombra e Hampel + Kalman 1D
1. Alterne os cenários reais (**🌿 Mata**, **🪨 Brita**, **🏢 Piso** ou envie uma foto aérea em **📷 Carregar foto**) e observe a consistência da detecção em `Bin1/Bin2` e no mapa de crista ao vivo.
2. Alterne **`🌑 Sombra Larga`**, **`✨ Reflexo Solar`**, **`☁️ Luz Dinâmica`**, **`💨 Motion Blur`** e **`⚫ Mancha Escura`** para validar a segmentação anti-reflexo (`MORPH_OPEN 5×5`) e anti-sombra (`Black-Hat MORPH_RECT + MEAN_C + vale bilateral`).
3. Mova **Distância Real do Cabo (D)** de `0,60 m` até `3,00 m` e clique em **`⚡ Injetar Spike (-42px)`**: observe o filtro Hampel + Kalman 1D segurar a distância estável sem pular.
4. Ative **`🙈 Oclusão`** para testar a perda de alvo (flag de visão cai após `500 ms`).

### 4. Anti-Balanço (`p`), Pinça (`w/s/x`), Corte (`F`) e Falha MPU
1. Ative **`🛡️ ANTI-BALANÇO`** e clique em **`💨 Rajada +X / +Y`** para observar o amortecimento no Radar XY (ou na Cena 3D trocando para **🖥️ Desktop 3D** no topo).
2. Teste **Pinça** (fins de curso topo/base), **Corte (`F`)** (badge `PB3: 180° ATIVO!` por 1 s) e **`⚠️ Falha MPU`** (desarma todas as malhas automaticamente).
