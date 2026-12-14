# VA 2026/2027 | Grupo 09 — Câmara RGB frontal

Aquisição, perceção e manobras (seguimento e ultrapassagem) com a câmara frontal do **ATLASCAR2** (ROS 2 Jazzy em Docker).

O relatório do trabalho está em [`docs/Relatorio_VA_G09.pdf`](docs/Relatorio_VA_G09.pdf).

---

Implementação das duas partes para uma câmara RGB Logitech V-U0018, identificada provisoriamente no relatório original como C270. Inclui aquisição ROS 2 Jazzy, perceção reutilizável em Docker, reprodução MCAP, simulação de seguimento e ultrapassagem de veículo parado, testes e relatório.

**Estado da entrega:** o núcleo e a visão foram testados localmente e num contêiner Linux ROS 2 Jazzy. Foram construídas a imagem Docker e o pacote colcon, e verificadas a circulação de mensagens, gravação MCAP e exportação de imagens. Não foram fornecidas bags reais, calibração, medidas de montagem, imagem base dos docentes ou convenções do repositório comum. A aquisição USB continua a exigir validação em Ubuntu 24.04 nativo e com a imagem dos docentes. Os resultados em `results/` são exclusivamente sintéticos. O código não comunica com atuadores do carro.

## Experimentar já sem ROS nem Docker

Na raiz desta pasta, com Python 3.10 ou superior:

```bash
python -m unittest discover -s tests -v
python -m g9.simulation --scenario all --output results
```

O simulador e dez dos testes usam apenas a biblioteca padrão. Seis testes de visão e de desenho são executados quando existem OpenCV e NumPy; caso contrário, aparecem como `skipped`, não como validados. Os quatro CSV e `summary.json` são regenerados, por isso conserva uma cópia se comparares versões. O teste de imagem integrado também pode ser executado com `python -m g9.camera_simulation`.

Para experimentar já a demonstração ROS com sensores sintéticos, sem preencher os dados dos docentes:

```bash
docker compose -f compose.demo.yaml up --build
# Ultrapassagem em vez de seguimento, num terminal bash:
SCENARIO=overtake MANOEUVRE=overtake docker compose -f compose.demo.yaml up
```

Em PowerShell, definir `$env:SCENARIO='overtake'` e `$env:MANOEUVRE='overtake'` antes do segundo comando. Esta demonstração usa um domínio isolado e uma base ROS oficial com digest registado. Serve para simulação; a aquisição no carro segue a configuração comum abaixo.

## Organização

O processamento e a representação visual estão em nós ROS separados, como recomenda o guia de avaliação:

* `perception` (processamento): subscreve a imagem comprimida e `camera_info`; publica `lane_path` (métrico, só com calibração e TF), `lane_pixels` (faixa em píxeis, sem calibração) e `detections`. Não desenha nada.
* `visualiser` (representação): subscreve a imagem e os resultados, emparelha-os pelo instante e publica a imagem anotada e um mapa local 2D da trajetória da faixa. Com `save_dir` grava as imagens anotadas em disco.
* `image_folder` (fonte de dados): publica uma pasta de imagens gravadas como tópico da câmara, respeitando os intervalos dos instantes nos nomes dos ficheiros.

`lane_pixels` contém 9 valores: `[left_valid, left_a, left_b, left_v_top, right_valid, right_a, right_b, right_v_top, score]`, cada linha `u = a·v + b` em píxeis. Como `Float32MultiArray` não tem cabeçalho, o instante da imagem (`sec_nsec`) segue no rótulo da primeira dimensão.


* `g9/control.py`: ACC, máquina de estados e modelo cinemático de bicicleta.
* `g9/simulation.py`: sensores virtuais, ray casting, colisões e cenários determinísticos.
* `g9/vision.py`: marcações da via, projeção no solo, HOG de peões e suporte opcional a YOLOv5 ONNX.
* `g9/evaluate.py`: precisão e recall a partir de caixas anotadas.
* `ros2_ws/src/g9_camera/`: adaptadores ROS, launch de aquisição e simulação.
* `scripts/`: gravação, reprodução, leitura MATLAB e entrypoint.
* `config/`: exemplo de calibração deliberadamente inválido, QoS, esquema de anotação e RViz.

## Estrutura do repositório

```Plaintext
.
├── Dockerfile, compose*.yaml        # Imagem ROS 2 Jazzy e serviços (driver, processing, demo, GUI)
├── config/                          # Calibração de exemplo, QoS, anotações e RViz
├── data/                            # Bags MCAP gravadas (inclui uma bag de demonstração sintética)
├── docs/
│   └── Relatorio_VA_G09.pdf         # Relatório final
├── g9/                              # Núcleo Python (sem ROS)
│   ├── control.py                   # ACC, máquina de estados e modelo de bicicleta
│   ├── simulation.py                # Sensores virtuais, ray casting e cenários
│   ├── vision.py                    # Faixas, projeção no solo, HOG e YOLOv5 ONNX opcional
│   ├── images.py, overlay.py        # Processamento de imagens gravadas e desenho
│   ├── camera_simulation.py         # Teste de imagem integrado
│   └── evaluate.py                  # Precisão e recall
├── models/                          # Modelos ONNX (não incluídos)
├── results/                         # Resultados da simulação e das imagens gravadas
├── ros2_ws/src/g9_camera/           # Pacote ROS 2: nós, launch de aquisição e simulação
├── scripts/                         # Gravação, reprodução, smoke tests e leitura em MATLAB
└── tests/                           # Testes unitários
```

## Parte 1 Aquisição em Ubuntu nativo

1. Clonar esta pasta para o repositório comum. Instalar apenas Docker no anfitrião, conforme o enunciado. Sincronizar a hora do portátil por NTP nas definições do sistema. Não fazer a aquisição em Windows, WSL ou numa VM.
2. Copiar `.env.example` para `.env`. Preencher `BASE_IMAGE` com a imagem dos docentes e `ROS_DOMAIN_ID` com o valor do repositório comum. Confirmar a implementação DDS e os nomes dos tópicos com os outros grupos. Os nomes incluídos são uma proposta, não uma convenção já acordada.
3. Criar `models`. As bags são gravadas em `data/`; para usar um SSD externo, indicar o seu diretório em `BAG_DIR`. Identificar o dispositivo USB pelo caminho estável `/dev/v4l/by-id/...`; colocá-lo em `CAMERA_DEVICE`. Para inspecionar os modos, executar dentro do contêiner:

```bash
docker compose build
docker compose run --rm driver v4l2-ctl -d /dev/video0 --list-formats-ext
```

4. Ajustar resolução, frequência e formato aos modos efetivamente anunciados. A configuração inicial é 640×480 a 30 Hz, com `mjpeg2rgb`, sujeita a verificação. USB MJPEG e compressão ROS são etapas diferentes: `usb_cam` descodifica e `image_transport` publica JPEG para gravação. Não assumir que todos os modos da C270 comercial estão disponíveis na unidade real.
5. Obter uma calibração intrínseca à resolução escolhida. Com o driver a correr e acesso ao X11 autorizado pelo utilizador, pode usar-se `ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 --ros-args -r image:=/sensors/camera_front/image_raw -r camera:=/sensors/camera_front`. **8×6 e 25 mm são exemplos**: substituir pelo número de cantos interiores e lado real do padrão. Guardar o YAML real em `config/camera_info.yaml`, confirmar `camera_name: camera_front` e definir `CAMERA_INFO_URL=file:///config/camera_info.yaml`. A montagem X11 opcional está em `compose.gui.yaml`.
6. Medir a transformação de `base_link` para `camera_front_link`. Preencher os seis parâmetros `CAMERA_X/Y/Z/ROLL/PITCH/YAW` em metros e radianos, ou usar a árvore TF do URDF comum. Não ativar as duas fontes para o mesmo filho. O launch publica também a conversão fixa para o referencial ótico REP 103. O exemplo de calibração contém focais zero para impedir a sua utilização acidental.

```bash
docker compose --profile camera_frente up -d driver processing
docker compose run --rm processing ros2 topic list -t
docker compose run --rm processing ros2 topic hz /sensors/camera_front/image_raw/compressed
docker compose run --rm processing ros2 run tf2_ros tf2_echo base_link camera_front_optical_frame
docker compose run --rm processing ros2 run g9_camera preflight
docker compose --profile record run --rm recorder
```

Terminar a gravação com Ctrl+C e esperar a finalização do MCAP. O `preflight` exige imagens, CameraInfo com focais positivas e uma transformação TF disponível. Não substitui a inspeção da qualidade de calibração, nem mede perdas de frames. `ros2 bag info /data/NOME` confirma os tópicos e a duração. Guardar também resolução, modelo/VID/PID, condições de iluminação, percurso, configurações e versão do código.

## Tópicos e mensagens propostos

| Tópico | Tipo | Referencial |
|---|---|---|
| `/sensors/camera_front/image_raw/compressed` | sensor_msgs/msg/CompressedImage | camera_front_optical_frame |
| `/sensors/camera_front/camera_info` | sensor_msgs/msg/CameraInfo | camera_front_optical_frame |
| `/perception/camera_front/lane_path` | nav_msgs/msg/Path | base_link |
| `/perception/camera_front/detections` | vision_msgs/msg/Detection2DArray | camera_front_optical_frame |
| `/perception/camera_front/lane_pixels` | std_msgs/msg/Float32MultiArray | píxeis da imagem (instante no rótulo da dimensão) |
| `/visualization/camera_front/annotated/compressed` | sensor_msgs/msg/CompressedImage | camera_front_optical_frame |
| `/visualization/camera_front/local_map/compressed` | sensor_msgs/msg/CompressedImage | vista de topo em base_link |
| `/tf` e `/tf_static` | tf2_msgs/msg/TFMessage | árvore comum |

Um `Path` vazio representa perceção indisponível. Não representa via livre. As caixas têm coordenadas de imagem; não fornecem profundidade nem uma trajetória de ultrapassagem. O HOG incluído deteta apenas peões e pode falhar. A versão base não anuncia deteção de veículos sem um modelo adicional.

## Deteção opcional de veículos

O algoritmo de faixas e o HOG funcionam sem pesos externos. Para veículos, colocar um modelo próprio/licenciado em `models/yolov5s.onnx` e definir `YOLO_MODEL=/models/yolov5s.onnx`. O adaptador exige YOLOv5 COCO ONNX com saída **[1,N,85]**, entrada RGB letterbox 640×640, sem NMS integrada. Não suporta diretamente YOLOv8 ou modelos com outro contrato; falha explicitamente nesses casos. Filtra pessoa, bicicleta, carro, mota, autocarro e camião. A confiança HOG resulta de uma transformação logística da margem SVM, limitada a [0,1], e não é uma probabilidade calibrada.

## Reprodução e análise

Parar a aquisição para evitar dois publicadores da mesma câmara. Executar os comandos seguintes em terminais separados:

```bash
docker compose --profile camera_frente stop driver processing
docker compose run --rm processing ros2 run g9_camera perception --ros-args -p use_sim_time:=true
docker compose run --rm processing bash /opt/g9/scripts/replay.sh /data/NOME_DA_BAG
```

O replay publica `/clock` e exclui os resultados antigos para evitar mistura com o reprocessamento. Para visualizar resultados já gravados sem recalcular, usar `ros2 bag play /data/NOME_DA_BAG --clock`. Para MATLAB, ver `scripts/read_camera_mcap.m`: ROS Toolbox R2024a ou posterior suporta MCAP. Esse exemplo não foi executado em MATLAB.

Há também dois scripts MATLAB que não precisam de toolboxes e funcionam em Windows:

* `scripts/ver_imagens_gravadas.m`: mostra as imagens do Grupo 2 com as faixas e os peões calculados por `g9.images`.
* `scripts/ver_simulacao.m`: gráficos dos quatro cenários e animação em vista de topo das manobras, a partir dos CSV de `g9.simulation`.

Foram escritos sem acesso a MATLAB e ainda não foram executados. Foxglove abre MCAP diretamente; RViz pode correr no contêiner com X11 no Linux. Gazebo não é necessário para esta implementação.

## Imagens gravadas do ATLASCAR2 (`ATLAS_records`)

As gravações fornecidas como imagens soltas (`g02_camera_front_AAAAMMDD_HHMMSS_<stamp_ns>.jpg`, 964×724, cerca de 1 imagem/s, 2188 imagens em 8 sessões de 4 e 19 de novembro) são processadas sem ROS por `g9/images.py`:

```bash
python -m g9.images CAMINHO/ATLAS_records --output results/atlas_records
# só faixas:            --no-detect
# uma em cada N imagens: --every N
# deteções já calculadas: --predictions-from results/atlas_records/predictions_hog.csv
# vídeo MP4 com todas as imagens anotadas: --video results/atlas_records/video.mp4 --video-fps 5 (não incluído no repositório)
```

Estas imagens foram gravadas pelo Grupo 2 (prefixo `g02`) com a câmara GigE Point Grey Flea3 FL3-GE-28S4C-C (CCD Sony ICX687, máximo 1928×1448), não com a Logitech do grupo; os 964×724 são exatamente metade da resolução máxima em cada eixo (binning 2×2 ou redução na gravação, não registado). Não vêm acompanhadas de calibração nem de transformação para `base_link`. Por isso não se usa `lane_path` (métrico). Usa-se `lane_markings_image`, que devolve as linhas da faixa do ego-veículo em **píxeis** (`u = a·v + b`). Este resultado não dá posição lateral em metros e não deve comandar o controlador. A sessão de laboratório `20261119_165911` não serve para calibrar: o padrão da parede só é detetado em três imagens, sempre na mesma posição, e o padrão segurado à mão nunca é detetado por completo.

A mesma cadeia corre em ROS 2 com os três nós (`image_folder` → `perception` → `visualiser`):

```bash
docker compose -f compose.demo.yaml --profile records up --build records
# outra pasta: IMAGES_DIR=/caminho/para/imagens; mais rápido: SPEED=20
```

As imagens anotadas ficam em `results/records_annotated/`. Num anfitrião Linux com X11, `rqt_image_view` ou RViz mostram `/visualization/camera_front/annotated/compressed` e `/visualization/camera_front/local_map/compressed`.

Saídas em `results/atlas_records/`: `frames.csv`, `predictions.csv` (formato de `g9.evaluate`), `lanes.csv`, `annotation_sample.csv` (uma imagem em cada 30, para anotar à mão), `annotated/` (uma em cada 10) e `summary.json`.

Resultado nas 2188 imagens: duas linhas em 26,6 % das imagens, uma linha em 45,0 %, nenhuma em 28,4 %; 221 caixas de peão HOG em 203 imagens. As contagens não são precisão nem recall. Na inspeção visual há falsos positivos HOG em troncos e postes, e a sessão de laboratório `165911` produz "linhas" falsas. Para métricas, anotar as imagens de `annotation_sample.csv` no esquema de `config/annotations.example.csv` e correr `g9.evaluate`.

As deteções HOG desta execução foram calculadas com OpenCV 5.0 sobre cópias a 640 px de largura, que é a escala a que o detetor reduz a imagem internamente, e reescaladas para 964×724 (`predictions_hog.csv`). As faixas foram calculadas nas imagens originais. As rodas pip do OpenCV 5.1 já não incluem `HOGDescriptor`; nesse caso o `Detector` indica o erro e `g9.images` continua só com faixas. A imagem Docker (OpenCV 4.x) inclui o HOG.

## Parte 2 Duas manobras

O simulador incluído é bidimensional e usa um modelo de bicicleta. O enunciado apresenta Gazebo como sugestão, pelo que se fornece um simulador autónomo com integração ROS 2. Não é um mundo Gazebo nem reproduz a dinâmica completa do ATLASCAR2.

* **Seguimento de veículo:** velocidade desejada até 6 m/s; distância de referência `5 + 1.4*v` metros; o veículo da frente abranda e volta a acelerar.
* **Ultrapassagem de veículo parado:** confirmação de alvo aproximadamente imóvel durante 1,5 s; faixa esquerda livre no corredor observado; mudança à esquerda, passagem, verificação de regresso e retorno à faixa inicial. A autorização legal da manobra é uma premissa do cenário.

O controlo usa LaserScan e odometria, que representam informação a obter dos restantes grupos, mais uma observação de faixa. Nos quatro testes determinísticos de `g9.simulation`, esta faixa é virtual. No launch ROS e em `g9.camera_simulation`, a faixa é extraída das imagens sintéticas pelo algoritmo real de perceção. O tópico `/simulation/lane_path` mantém-se disponível para ensaios isolados, ativado com `lane_topic:=/simulation/lane_path`. Os resultados de imagem usam marcações ideais, sem texturas ou ruído; não medem a precisão em dados reais. A ligação ao carro requer remapeamentos e transformações coerentes. O adaptador atual exige `scan` em `base_link`, `odom` alinhado com uma estrada reta e os parâmetros geométricos do simulador.

```bash
# Imagem dos docentes e domínio comum preenchidos na configuração
SCENARIO=follow MANOEUVRE=follow docker compose --profile simulation up simulation
SCENARIO=overtake MANOEUVRE=overtake docker compose --profile simulation up simulation
SCENARIO=blocked MANOEUVRE=overtake docker compose --profile simulation up simulation
```

Nunca correr os perfis de aquisição e simulação em simultâneo no mesmo domínio: usam os mesmos nomes de sensores. Se só se pretender experimentar a simulação ROS sem a imagem dos docentes, `BASE_IMAGE=ros:jazzy-ros-base` pode ser usado como base de demonstração, com um domínio ROS de teste explicitamente escolhido. Esta alternativa não substitui a imagem comum na entrega operacional de aquisição.

O comando `/simulation/cmd_vel` é `geometry_msgs/Twist`, com velocidade longitudinal e velocidade angular. Não é um comando Ackermann nem uma interface de atuação do carro. A simulação converte-o em direção de bicicleta, limita aceleração/travagem e pára se o comando expirar após 0,5 s. O controlador também pára perante dados inválidos, ausência de faixas ou ocupação dos corredores laterais.

## Validação dos dados reais

Anotar uma amostra independente de imagens das bags, separada das usadas para ajustar parâmetros. Criar CSV no esquema `config/annotations.example.csv`, com `frame_id` coerente entre ficheiros, classe, x, y, largura e altura em píxeis; nas previsões, acrescentar a confiança. Em frames sem objetos, não adicionar caixas. A tabela de verdade deve representar a amostra integral avaliada, incluindo frames sem deteções.

Para exportar imagens e deteções gravadas: `docker compose run --rm processing ros2 run g9_camera export_bag /data/NOME_DA_BAG /data/amostra --every 30`. O exportador amostra uma em cada 30 imagens elegíveis, ou seja, imagens com uma mensagem de execução do detetor, mesmo que contenha zero caixas. As previsões são filtradas pelos mesmos timestamps. Anotar apenas as imagens de `frames.csv`. Para avaliação em todas as imagens, reprocessar com `-p detection_every_n:=1` e gravar também os novos resultados.

```bash
python -m g9.evaluate anotacoes.csv previsoes.csv --iou 0.5 --output results/real_detection_metrics.json
```

O avaliador faz associação individual por classe e imagem, na ordem de confiança, e calcula TP, FP, FN, precisão e recall. Não calcula mAP. Deve-se avaliar também o erro lateral das faixas, erro de reprojeção da calibração, percentagem de imagens com faixa válida, tempos de processamento e perdas de aquisição. As métricas reais não foram preenchidas porque não existem dados anexados.

## Verificações e limites

Foram executados 12 testes automáticos locais e no contêiner Linux na versão inicial; a versão atual tem 16 testes, executados em Linux com OpenCV 5.1 (sem repetir o contêiner ROS). A cadeia `image_folder` → `perception` → `visualiser` foi exercitada com módulos ROS simulados sobre 367 imagens gravadas, mas não num ROS 2 real. A versão inicial incluía três testes com OpenCV e NumPy, quatro cenários determinísticos de 40 s e um ensaio de 40 s com perceção de imagem ligada ao controlo. Ver `results/summary.json`, `camera_overtake.json`, os ficheiros `ros_smoke_*.json` e o relatório. O build da imagem ROS e do pacote colcon passou. O suporte YOLO requer o modelo indicado e não foi validado com pesos reais. MATLAB e hardware USB não foram testados.

`data/bag_smoke_verified/` contém uma bag de demonstração **sintética**, com imagens, CameraInfo, deteções, TF e TF estática. `data/bag_smoke_verified_export/` contém amostras exportadas e o manifesto. Não são dados recolhidos no ATLASCAR2. Os scripts `ros_smoke.py`, `ros_bag_smoke.py` e `ros_replay_smoke.py` repetem as verificações de integração dentro do contêiner. O replay foi verificado com 54 mensagens de trajetória, 53 delas não vazias; ver `results/ros_replay_smoke.json`.

A ultrapassagem usa corredores conservadores, não predição geral de tráfego. Os cenários não cobrem todos os limites de visibilidade, curvas, aderência, declives, travagem de emergência ou múltiplos alvos. Os parâmetros de dimensão do veículo e distância entre eixos são valores do simulador, não medições do ATLASCAR2. A distância monocular e TTC não são usados para comandar estas manobras.

## Entrega ao repositório comum

Integrar esta pasta como `grupos/g9_camera` e ajustar os caminhos de build/volumes no compose global. Associar os dois serviços `driver` e `processing` ao perfil `camera_frente` global. Confirmar `ROS_DOMAIN_ID`, DDS, tópicos, árvore URDF/TF e rede antes de recolhas conjuntas. Nas câmaras USB não são necessários IP próprio nem jumbo frames. Uma aquisição conjunta grava todos os sensores e as TF num único portátil, com imagens comprimidas e controlo da capacidade do SSD/USB/rede. Executar a calibração extrínseca comum antes da fusão.

As dependências apt são registadas no Dockerfile; para uma reprodução final, guardar o digest da imagem base e o inventário `dpkg-query -W`, além do commit do projeto. Os pacotes apt não estão fixados a versões binárias imutáveis nesta entrega.
