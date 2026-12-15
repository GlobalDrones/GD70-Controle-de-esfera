# Pipeline de Visão Computacional Estéreo — Esfera GD70

Este documento descreve, passo a passo, todas as etapas da pipeline de visão computacional executada na **Raspberry Pi 5** para detectar o cabo da linha de transmissão, rejeitar sombras e falsos positivos, estimar a orientação relativa (*bearing* $\Delta\psi$) e calcular a distância estereoscópica $D$ enviada em tempo real ao controlador embarcado **STM32F4**.

Para tornar a progressão transparente, **todas as ilustrações de Antes e Depois abaixo foram processadas sobre a mesma cena** (um cabo fino escuro inclinado a $+14{,}5^\circ$ a $D \approx 1{,}42\text{ m}$, cruzando uma **sombra diagonal larga** e acompanhado de uma **mancha escura lateral**), permitindo acompanhar exatamente o que cada algoritmo preserva e o que elimina.

Ao final do capítulo, **todas as 9 etapas são reunidas novamente em sequência contínua**, uma atrás da outra, para visualização completa do começo ao fim de uma só vez.

---

## Mapa do Código-Fonte e Parâmetros Estéreo

| Módulo | Responsabilidade na Pipeline |
|---|---|
| `Raspberry/video_streamer.py` | Captura assíncrona V4L2/MJPG (`AsyncCamera`), rotação $180^\circ$ e reconexão automática |
| `Raspberry/configs.py` | Matrizes intrínsecas e extrínsecas calibradas (`load_params`), baseline e validação |
| `Raspberry/camera_and_image_manipulation.py` | Retificação com Toe-In digital, pré-processamento anti-sombra, crista, PCA, vale bilateral e scanlines 1D |
| `Raspberry/filtros_estatisticos.py` | Filtragem espacial intra-frame (MAD + reta linear + Trimmed Mean) e temporal (Hampel + Kalman 1D + Circular) |
| `Raspberry/main.py` | Orquestração em tempo real, fallback mono/estéreo, HUD de diagnóstico e transmissão serial `V<bearing> <D>` |

**Geometria estéreo calibrada (`Raspberry/configs.py`):**
- Resolução nativa das câmeras: $1280 \times 720$ (escala operacional padrão `50%` $\rightarrow 640 \times 360$);
- Distância focal retificada: $f \approx 1577{,}07\text{ px}$ @ $100\%$ ($f_{\text{rect}} \approx 788{,}5\text{ px}$ @ $50\%$);
- *Baseline* físico entre câmeras: $B \approx 0{,}2509\text{ m}$ ($25{,}1\text{ cm}$);
- Convergência digital (*Toe-In*): $Z_{\text{conv}} = 2{,}2\text{ m}$ (`DIGITAL_CONVERGENCE_DIST_M`).

---

## Etapa 1 — Captura Assíncrona Estéreo, Rotação 180° e Escalonamento

**Módulos:** `AsyncCamera` (`video_streamer.py`), `ScaleManager` (`camera_and_image_manipulation.py`) e `main.py`.

As duas câmeras USB são lidas em *threads* independentes via backend **V4L2** com compressão **MJPG** e *buffer* unitário (`CAP_PROP_BUFFERSIZE = 1`), evitando a saturação do barramento USB 2.0 (que ocorreria em YUYV sem compressão) e eliminando filas de quadros atrasados.

Como o conjunto óptico é montado fisicamente invertido sob a esfera, cada quadro recebe imediatamente `cv2.rotate(frame, cv2.ROTATE_180)`. Em seguida, o quadro é redimensionado para a escala de trabalho definida pelo `ScaleManager` (padrão `50%` $\rightarrow 640 \times 360$, reduzindo em $4\times$ o volume de pixels processados na Raspberry Pi) enquanto `scale_intrinsics()` ajusta proporcionalmente $f_x, f_y, c_x, c_y$.

- **Antes:** quadro bruto $1280 \times 720$ de ponta-cabeça em relação ao referencial da esfera.
- **Depois:** par alinhado ao referencial do corpo em $640 \times 360$ com matrizes intrínsecas compatíveis.

<p align="center">
  <img src="images/visao/etapa01_captura_escala.png" alt="Etapa 1: Antes e Depois — Captura, rotação 180° e escalonamento" width="960"/>
</p>

---

## Etapa 2 — Retificação Estéreo e Envesgamento Digital (*Toe-In* em 2,2 m)

**Função:** `build_rectification()` (`camera_and_image_manipulation.py`) + `cv2.remap()` (`main.py`).

Antes da retificação, a distorção radial das lentes curva retas reais e pequenas diferenças mecânicas entre as duas câmeras deslocam pontos correspondentes na vertical ($\Delta y \neq 0$). A função `cv2.stereoRectify(flags=CALIB_ZERO_DISPARITY, alpha=0)` alinha ambos os planos de imagem para que toda correspondência estéreo ocorra rigorosamente na mesma linha horizontal ($y_L = y_R$).

Entretanto, com *baseline* de $25{,}1\text{ cm}$ e distância focal longa ($f \approx 788{,}5\text{ px}$ a $50\%$), um cabo a $1{,}4\text{ m}$ apresenta disparidade próxima de $140\text{ px}$ — o que faria o cabo sair da região central (ROI circular) em pelo menos uma das câmeras. Para resolver isso sem inclinar fisicamente as lentes, o sistema aplica o **Envesgamento Digital (*Digital Toe-In*)** convergindo os campos de visão em $Z_{\text{conv}} = 2{,}2\text{ m}$:

$$\Delta u = \text{clip}\!\left(\frac{f_{\text{rect}} \cdot C_{2,x}}{2 \, Z_{\text{conv}}},\; \pm 0{,}28 \, W\right), \qquad P_1[0,2] \leftarrow P_1[0,2] - \Delta u, \qquad P_2[0,2] \leftarrow P_2[0,2] + \Delta u$$

O deslocamento introduzido é registrado em `cx_offset = K1[0,2] - K2[0,2]` para ser descontado exatamente no cálculo da disparidade física. Os mapas `map1x/y` e `map2x/y` são pré-calculados uma única vez por escala e aplicados por `cv2.remap()`.

- **Antes:** distorção radial, linhas epipolares desalinhadas verticalmente e cabo deslocado para as bordas da ROI.
- **Depois:** retas geometricamente retas, epipolares rigorosamente horizontais e cabo centralizado simultaneamente nas duas ROIs.

<p align="center">
  <img src="images/visao/etapa02_retificacao_toein.png" alt="Etapa 2: Antes e Depois — Retificação estéreo e envesgamento digital" width="960"/>
</p>

---

## Etapa 3 — Recorte da ROI Circular, Escala de Cinza, CLAHE e Gaussian Blur

**Funções:** `detectar_candidatas()` e `_preprocessar_recorte()` (`camera_and_image_manipulation.py`).

Como a esfera controla seu alinhamento em torno do eixo vertical abaixo da pinça, não há necessidade de segmentar o quadro inteiro. O algoritmo recorta apenas a subjanela quadrada centrada em $(c_x, c_y)$ com raio $r_{\text{ROI}} = 300 \cdot \text{escala}$ ($150\text{ px}$ a $50\%$, recorte $300 \times 300$).

Sobre esse recorte são aplicadas três operações em sequência:
1. Conversão para tons de cinza (`cv2.COLOR_BGR2GRAY`);
2. **CLAHE moderado** (`clipLimit = 1.4`, grade `8×8`): equaliza localmente o contraste entre cabo e fundo sem amplificar excessivamente sombras suaves (por isso `1.4` em vez do padrão `2.0`);
3. **Suavização Gaussiana $5 \times 5$** (`cv2.GaussianBlur`): atenua ruído de sensor e microtexturas de alta frequência antes da segmentação.

- **Antes:** imagem retificada completa ($640 \times 360$ BGR) com elementos periféricos e ruído fino de sensor.
- **Depois:** recorte compacto da ROI em escala de cinza, com contraste local equilibrado e textura suavizada.

<p align="center">
  <img src="images/visao/etapa03_roi_clahe.png" alt="Etapa 3: Antes e Depois — Recorte ROI, escala de cinza, CLAHE e Gaussian Blur" width="960"/>
</p>

---

## Etapa 4 — Segmentação Anti-Sombra (Black-Hat $\cap$ Adaptive Threshold + Morfologia)

**Função:** `_preprocessar_recorte()` (`camera_and_image_manipulation.py`).

Em ambiente externo ou industrial, um limiar simples confunde o cabo escuro com sombras largas projetadas por torres, postes ou pela própria esfera. A pipeline resolve isso combinando **dois ramos paralelos** por interseção lógica (`cv2.bitwise_and`):

1. **Ramo 1 — Filtro Morfológico Black-Hat:** calcula $\text{BlackHat}(I) = \text{Close}(I, K_{\text{elipse}}) - I$ com kernel elíptico de largura $k_{\text{bh}} = \max(9, \text{round}(23 \cdot s)\mid 1)$. Estruturas escuras **mais finas** que $k_{\text{bh}}$ (como o cabo) desaparecem no fechamento morfológico e, ao subtrair $I$, emergem com alto destaque; já **sombras largas e manchas grandes** sobrevivem ao fechamento e resultam em $\approx 0$ após a subtração. Aplica-se limiar mínimo de proeminência (`BLACKHAT_MIN_PROMINENCE = 12`).
2. **Ramo 2 — Adaptive Threshold Gaussiano de janela curta:** (`ADAPTIVE_BLOCK_SIZE = 21`, `ADAPTIVE_C = 10`, `THRESH_BINARY_INV`) identifica quedas bruscas locais de luminosidade ignorando gradientes lentos de penumbra.
3. **Fusão e Limpeza Morfológica:** só permanecem brancos os pixels aprovados **simultaneamente** pelos dois filtros (`bitwise_and`), seguidos de abertura (`MORPH_OPEN`, elipse $3 \times 3$) para remover ruído puntiforme, fechamento (`MORPH_CLOSE`, elipse $3 \times 3$) para unir micro-falhas no cabo e recorte pela máscara circular da ROI.

- **Antes:** ROI suavizada contendo cabo escuro, sombra diagonal larga e mancha escura lateral.
- **Depois:** máscara binária limpa com a sombra larga e o fundo escuro eliminados, restando o cabo contínuo em branco.

<p align="center">
  <img src="images/visao/etapa04_segmentacao_antisombra.png" alt="Etapa 4: Antes e Depois — Segmentação anti-sombra com Black-Hat e Adaptive Threshold" width="960"/>
</p>

---

## Etapa 5 — Transformada de Distância ($L_2$), Filtro de Espessura e Crista Central

**Função:** `detectar_candidatas()` (`camera_and_image_manipulation.py`).

Mesmo após a binarização, estruturas espessas residuais ou variações na largura aparente do cabo precisam ser tratadas antes da detecção de retas. Para isso, a máscara binária passa pela **Transformada de Distância Euclidiana** (`cv2.distanceTransform(bin_crop, DIST_L2, 3)`), na qual o valor de cada pixel branco passa a representar sua distância até a borda mais próxima (ou seja, a **meia-espessura local**).

1. **Corte por espessura máxima (`max_rope_r`):** qualquer pixel cuja distância à borda ultrapasse `MAX_ROPE_RADIUS_BASE` ($9{,}5\text{ px}$ @ $100\%$, $\approx 4{,}75\text{ px}$ @ $50\%$) é zerado em `bin_crop` e `dist_crop`, eliminando manchas largas residuais;
2. **Extração da Crista Central (*Ridge*):** seleciona apenas os máximos locais numa vizinhança $3 \times 3$:
   $$\text{ridge}(x,y) = 255 \iff d(x,y) \ge \text{dilate}_{3\times 3}(d)(x,y) - 0{,}15 \;\land\; 1{,}1 \le d(x,y) \le r_{\max}$$

O resultado duplo desta etapa é fundamental: a **crista de 1 pixel** evita que a Transformada de Hough gere duas retas paralelas (uma em cada borda do cabo), enquanto o **mapa contínuo `dist_crop`** é guardado em `roi_meta` para ponderar o ajuste de eixo (Etapa 6) e o centroide subpixel estéreo (Etapa 7).

- **Antes:** máscara binária espessa do cabo (e eventuais manchas mais largas que o raio máximo da corda).
- **Depois:** mapa contínuo de espessura ($L_2$) filtrado + esqueleto central de 1 pixel exatamente no eixo do cabo.

<p align="center">
  <img src="images/visao/etapa05_distancia_crista.png" alt="Etapa 5: Antes e Depois — Transformada de distância L2 e extração da crista central" width="960"/>
</p>

---

## Etapa 6 — Hough Probabilística, Clustering Colinear, PCA Ponderado e Vale Bilateral

**Funções:** `detectar_candidatas()`, `_refinar_eixo_ponderado_por_crista()` e `_validar_vale_bilateral()` (`camera_and_image_manipulation.py`).

A extração da reta única do cabo ocorre em quatro subpassos rigorosos:

1. **Hough Probabilística (`cv2.HoughLinesP`):** executada sobre a crista fina (`threshold = 15`, comprimento mínimo $0{,}3 \cdot r_{\text{ROI}}$, `maxLineGap = 45`), produzindo diversos segmentos fragmentados;
2. **Agrupamento Colinear (*Clustering*):** funde segmentos que compartilhem orientação ($\Delta\theta \le 10^\circ$, respeitando periodicidade de $180^\circ$) e distância perpendicular $\le 12\text{ px}$ à reta de referência;
3. **Refinamento PCA Ponderado por $d^2$:** em vez de depender dos extremos ruidosos da Hough, cria um corredor de $\pm 8\text{ px}$ ao longo do cluster e ajusta o eixo principal por matriz de covariância ponderada pelo **quadrado da transformada de distância** ($w_i = d_i^2$), concentrando o peso no miolo exato do cabo e definindo os extremos pelos percentis $1\%$ e $99\%$;
4. **Validação por Vale Bilateral (Rejeição de Borda de Sombra):** amostra 12 seções transversais perpendiculares ao eixo refinado, comparando o brilho do centro $I_c$ com os dois lados a uma distância $r_{\text{est}} + 4{,}5\text{ px}$ ($I_{\text{esq}}, I_{\text{dir}}$). Um **cabo real** forma um **vale em U** (escuro no centro e claro dos **dois** lados), exigindo:
   $$\min\!\big(\text{med}(I_{\text{esq}} - I_c),\; \text{med}(I_{\text{dir}} - I_c)\big) \ge 7{,}5$$
   Já uma **borda de sombra** é um **degrau unilateral** (claro de um lado e escuro do outro), falhando imediatamente no mínimo bilateral e sendo descartada. As candidatas aprovadas recebem ainda bônus por contraste e continuidade angular em relação ao quadro anterior (`1.35×` se $\Delta\theta < 10^\circ$).

- **Antes:** múltiplos segmentos fragmentados da Hough, potencialmente misturados com falsos positivos de borda de sombra.
- **Depois:** reta única com coordenadas subpixel (`segment_subpx`) sobre o eixo verdadeiro do cabo e *bearing* $\Delta\psi \in (-90^\circ, +90^\circ]$.

<p align="center">
  <img src="images/visao/etapa06_hough_pca_vale.png" alt="Etapa 6: Antes e Depois — Hough, clustering, PCA ponderado e validação por vale bilateral" width="960"/>
</p>

---

## Etapa 7 — Pareamento Estéreo e Estimação de Disparidade 1D Subpixel por Scanlines

**Funções:** `detectar_e_reconstruir()`, `estimar_profundidade_scanline_1d()` e `_centroide_subpixel_crista_1d()` (`camera_and_image_manipulation.py`).

Com as candidatas refinadas separadamente em Cam0 e Cam1, o algoritmo testa até $3 \times 3$ pares exigindo consistência angular ($\Delta\theta \le 18^\circ$) e calcula o *bearing* médio ponderado. Para obter a disparidade estéreo, adota uma **hierarquia de três estimadores** (sem contaminar o principal com estimadores mais ruidosos):

1. **Estimador Principal — Scanlines 1D Subpixel na Crista (`|bearing| <= 72°`):** amostra `DISTANCE_SAMPLES = 30` linhas epipolares horizontais na faixa vertical comum $[y_{\min}, y_{\max}]$. Em cada scanline $y_i$, percorre uma janela horizontal de $\pm 10\text{ px}$ sobre `dist_crop` em ambas as câmeras e calcula o **centroide subpixel ponderado por $d^2$** (usando apenas pixels $\ge 0{,}4 \cdot d_{\max}$):
   $$u_{\text{sub}} = \frac{\sum x \, d(x)^2}{\sum d(x)^2}, \qquad d_i = \big|(u_{L,i} - u_{R,i}) - c_{x,\text{offset}}\big|$$
   Scanlines onde a crista falhou em qualquer uma das câmeras são **descartadas** (nunca substituídas pela reta inclinada bruta).
2. **Fallback 1 (Cabos quase horizontais):** correlação normalizada de *templates* (`cv2.matchTemplate`, `TM_CCOEFF_NORMED` sobre `0.45·CLAHE + 0.55·dist_crop`) em 6 pontos com ajuste parabólico subpixel.
3. **Fallback 2 (Reserva Geométrica):** interseção 3D dos dois planos de retroprojeção (`reconstruir_par`) quando o seno do ângulo entre planos supera `0.08`.

- **Antes:** duas retas 2D independentes em Cam0 e Cam1, ainda sem correspondência de profundidade.
- **Depois:** nuvem de até 30 amostras brutas de disparidade subpixel $(y_i, u_{L,i}, u_{R,i}, d_i)$ ao longo do cabo.

<p align="center">
  <img src="images/visao/etapa07_scanline_disparidade.png" alt="Etapa 7: Antes e Depois — Pareamento estéreo e 30 scanlines subpixel 1D" width="960"/>
</p>

---

## Etapa 8 — Filtragem Estatística Espacial (Intra-Frame) no Espaço da Disparidade

**Função:** `filtrar_disparidades_espaciais()` (`Raspberry/filtros_estatisticos.py`).

### Por que filtrar em pixels de disparidade ($d$) e não em metros ($Z$)?

Na geometria estéreo retificada, a profundidade segue uma lei **hiperbólica**:

$$Z = \frac{f_{\text{rect}} \cdot B}{d}$$

Um erro simétrico $\pm\Delta d$ em pixels gera um erro **fortemente assimétrico** em metros: quando $d$ aumenta, $Z$ cai pouco; quando $d$ cai, o denominador aproxima-se de zero e $Z$ explode formando uma **distribuição de cauda longa** (ex.: $1{,}40\text{ m} \to 2{,}15\text{ m}$). Tirar média em metros enviesa a estimativa para cima. Por isso, toda rejeição de outliers ocorre **estritamente sobre a disparidade $d$ em pixels**, em três estágios:

- **Estágio A — Corte por MAD Global:** calcula a mediana $d_{\text{med}}$ e o desvio padrão robusto $\sigma_{\text{MAD}} = \max(0{,}30,\; 1{,}4826 \cdot \text{MAD})$, removendo scanlines com $|d_i - d_{\text{med}}| > 2{,}0\,\sigma_{\text{MAD}}$;
- **Estágio B — Consistência Geométrica Linear $d(y) = a\cdot y + b$:** como o cabo é fisicamente reto dentro da ROI, sua disparidade varia linearmente com $y$. Ajusta-se uma reta (`np.polyfit`) aos inliers do Estágio A e descartam-se pontos com resíduo $> 2{,}2\,\sigma_{\text{res}}$ (típicos das extremidades da ROI circular);
- **Estágio C — Média Aparada (*Trimmed Mean* 20%–80%):** descarta as caudas inferiores e superiores dos inliers geométricos e calcula a média do miolo central (`best_disp_px`) junto com o desvio padrão espacial `std_inliers_px`.

- **Antes:** 30 amostras brutas de disparidade contaminadas por outliers de borda/oclusão.
- **Depois:** nuvem geometricamente consistente aderente à reta $d(y)$, produzindo `best_disp` limpo e sua incerteza espacial `std_inliers`.

<p align="center">
  <img src="images/visao/etapa08_filtro_espacial_mad.png" alt="Etapa 8: Antes e Depois — Filtragem estatística espacial MAD, reta linear e média aparada" width="960"/>
</p>

---

## Etapa 9 — Filtragem Temporal (Hampel + Kalman 1D + Circular), Triangulação 3D e Envio Serial

**Classes/Funções:** `RobustDisparityKalmanFilter`, `CircularAngleFilter` (`filtros_estatisticos.py`), `_disparidade_para_distancia_3d()` (`camera_and_image_manipulation.py`) e `send_ang_serial()` (`serial_communication.py`).

Antes de converter a disparidade do quadro em distância física, o sistema aplica duas filtragens temporais inter-frame:

1. **Hampel Deslizante + Filtro de Kalman Escalar 1D (`RobustDisparityKalmanFilter`):**
   - **Hampel (janela de 9 frames, $k = 2{,}0$):** se a disparidade do quadro atual desviar mais de $2{,}0\,\sigma_{\text{MAD}}$ da mediana temporal (ex.: perda momentânea de pixels), o *spike* é substituído pela mediana e a variância de observação $R$ é penalizada em $4\times$;
   - **Kalman 1D Adaptativo ($Q = 0{,}06$, $R_{\text{base}} = 0{,}50$):** incorpora diretamente a dispersão intra-frame da Etapa 8 ($R_{\text{eff}} = R_{\text{base}} + \sigma_{\text{espacial}}^2$), aplica um *Innovation Gate* ($3{,}0\,\sigma_{\text{MAD}} \Rightarrow R_{\text{eff}} \times 3$) contra degraus bruscos e preserva a estimativa por até 10 quadros sem detecção (`max_missed_frames = 10`).
2. **Filtro Circular de Ângulo (`CircularAngleFilter`):** como um cabo não orientado tem período de $180^\circ$ ($-89^\circ$ e $+89^\circ$ diferem em apenas $2^\circ$), o ângulo é projetado no círculo unitário duplicado $(\sin 2\theta, \cos 2\theta)$, passa por mediana deslizante de 7 quadros e suavização exponencial ($\alpha = 0{,}45$), retornando $\theta_{\text{filt}} = \tfrac{1}{2}\operatorname{atan2}(s_{\text{est}}, c_{\text{est}})$ sem saltos em $\pm 90^\circ$.
3. **Triangulação 3D e Transmissão Serial:** somente agora a disparidade filtrada $d_{\text{Kalman}}$ é convertida em metros:
   $$Z = \frac{f_{\text{rect}} \cdot B}{d_{\text{Kalman}}}, \qquad X = \frac{(m_x - c_x)\, Z}{f_{\text{rect}}}, \qquad Y = \frac{(m_y - c_y)\, Z}{f_{\text{rect}}}, \qquad D = \sqrt{X^2 + Y^2 + Z^2}$$
   Por fim, a Raspberry Pi envia o pacote ASCII `V<bearing> <D>\n` pela serial USB ao STM32F4 (precisão validada de **~10% abaixo de 1,5 m**) e publica o grid de 3 linhas (`Cam1/Cam2 | Bin1/Bin2 | Painel Crista+Kalman`) no stream MJPEG (`:8080/api/video`).

- **Antes:** série temporal frame a frame com *spikes* hiperbólicos de distância e ruído/descontinuidade angular em $\pm 90^\circ$.
- **Depois:** distância $D$ suave e *bearing* contínuo entregues diretamente à malha de controle de heading do STM32.

<p align="center">
  <img src="images/visao/etapa09_filtro_temporal_3d.png" alt="Etapa 9: Antes e Depois — Filtro temporal Hampel + Kalman 1D + Circular e saída 3D para o STM32" width="960"/>
</p>

---

## Visão Completa Ponta a Ponta — Todas as Etapas em Sequência

Para visualizar todo o percurso **do começo ao fim de uma só vez**, a prancha abaixo reúne as **9 etapas encadeadas sobre a mesma cena**, seguida pela sequência visual completa colocada uma etapa atrás da outra e pela tabela consolidada de entradas e saídas.

### Mapa Panorâmico Contínuo (Etapas 01 → 09)

<p align="center">
  <img src="images/visao/pipeline_completa_ponta_a_ponta.png" alt="Visão panorâmica ponta a ponta de todas as 9 etapas da pipeline de visão computacional" width="1000"/>
</p>

---

### Sequência Passo a Passo Contínua (Uma Etapa Atrás da Outra)

**1. Captura Assíncrona, Rotação 180° e Escalonamento (50%)** — `1280×720 invertido` $\longrightarrow$ `640×360 orientado`
<p align="center"><img src="images/visao/etapa01_captura_escala.png" alt="Etapa 1 — Captura e escalonamento" width="880"/></p>

**2. Retificação Estéreo e Envesgamento Digital (Toe-In em 2,2 m)** — `par bruto desalinhado` $\longrightarrow$ `epipolares horizontais + ROI centrada`
<p align="center"><img src="images/visao/etapa02_retificacao_toein.png" alt="Etapa 2 — Retificação e Toe-In digital" width="880"/></p>

**3. Recorte da ROI Circular, Escala de Cinza, CLAHE e Gaussian Blur** — `frame 640×360 BGR` $\longrightarrow$ `ROI 300×300 realçada e suavizada`
<p align="center"><img src="images/visao/etapa03_roi_clahe.png" alt="Etapa 3 — ROI, CLAHE e Gaussian Blur" width="880"/></p>

**4. Segmentação Anti-Sombra (Black-Hat $\cap$ Adaptive Threshold + Morfologia)** — `ROI com sombra larga` $\longrightarrow$ `máscara binária limpa`
<p align="center"><img src="images/visao/etapa04_segmentacao_antisombra.png" alt="Etapa 4 — Segmentação anti-sombra" width="880"/></p>

**5. Transformada de Distância ($L_2$), Corte de Espessura e Crista Central** — `máscara espessa` $\longrightarrow$ `mapa L2 + crista de 1 px`
<p align="center"><img src="images/visao/etapa05_distancia_crista.png" alt="Etapa 5 — Distância L2 e crista central" width="880"/></p>

**6. Hough Probabilística, Clustering, PCA Ponderado e Vale Bilateral** — `segmentos quebrados + sombra` $\longrightarrow$ `eixo único subpixel`
<p align="center"><img src="images/visao/etapa06_hough_pca_vale.png" alt="Etapa 6 — Hough, PCA e vale bilateral" width="880"/></p>

**7. Pareamento Estéreo e 30 Scanlines 1D Subpixel** — `retas 2D independentes` $\longrightarrow$ `30 disparidades brutas d(y)`
<p align="center"><img src="images/visao/etapa07_scanline_disparidade.png" alt="Etapa 7 — Scanlines 1D subpixel" width="880"/></p>

**8. Filtragem Estatística Espacial (MAD + Reta Linear + Trimmed Mean)** — `30 amostras com outliers` $\longrightarrow$ `disparidade espacial limpa + std`
<p align="center"><img src="images/visao/etapa08_filtro_espacial_mad.png" alt="Etapa 8 — Filtro espacial MAD e reta linear" width="880"/></p>

**9. Filtragem Temporal (Hampel + Kalman 1D + Circular) e Saída 3D** — `série ruidosa com spikes` $\longrightarrow$ `V<bearing> <D> estável ao STM32`
<p align="center"><img src="images/visao/etapa09_filtro_temporal_3d.png" alt="Etapa 9 — Filtro temporal e triangulação 3D" width="880"/></p>

---

### Tabela Consolidada da Pipeline (Começo ao Fim)

| # | Etapa | Função / Classe | Entrada (Antes) | Saída (Depois) |
|---:|---|---|---|---|
| **01** | Captura, Rotação e Escala | `AsyncCamera` · `ScaleManager` | Frame bruto `1280×720` invertido $180^\circ$ | Par `640×360` orientado + intrínsecas escaladas |
| **02** | Retificação + Toe-In Digital | `build_rectification` · `cv2.remap` | Par com distorção e paralaxe deslocada | Epipolares horizontais + cabo centrado ($Z_{\text{conv}}=2{,}2\text{ m}$) |
| **03** | ROI Circular + CLAHE + Blur | `_preprocessar_recorte` | Frame retificado inteiro (BGR) | Recorte `300×300` em cinza, CLAHE `1.4`, Blur `5×5` |
| **04** | Segmentação Anti-Sombra | `_preprocessar_recorte` | ROI com sombras largas e ruído | Máscara binária (`Black-Hat ∩ Adaptive` + Open/Close) |
| **05** | Distância $L_2$ e Crista | `detectar_candidatas` | Máscara binária espessa | Mapa `dist_crop` ($r \le r_{\max}$) + crista central de `1 px` |
| **06** | Hough, PCA e Vale Bilateral | `_refinar_eixo_ponderado_por_crista` · `_validar_vale_bilateral` | Micro-segmentos + falsos positivos de sombra | Eixo único subpixel aprovado no teste de vale em U |
| **07** | Scanlines 1D Subpixel | `estimar_profundidade_scanline_1d` | Retas 2D em Cam0 e Cam1 ($\Delta\theta \le 18^\circ$) | Até 30 amostras brutas $(y_i, u_L, u_R, d_i)$ |
| **08** | Filtro Espacial (Disparidade) | `filtrar_disparidades_espaciais` | 30 disparidades com outliers de borda | `best_disp` limpo (MAD + reta $d(y)$ + Trim 20–80%) + `std` |
| **09** | Filtro Temporal + 3D + Serial | `RobustDisparityKalmanFilter` · `CircularAngleFilter` · `send_ang_serial` | Disparidade/ângulo ruidosos frame a frame | Distância 3D $D$, *bearing* circular e comando `V<b> <D>` |
