# Prática 5.2 — SLAM

Execute os comandos a partir de `src/Robotica` (a pasta que contém `run.sh`).
Usa ROS 2 Humble, Gazebo Classic e o mesmo robô/cenário da prática anterior.

## Preparar

```bash
cd /home/erick/erick_ws/src/Robotica
./run.sh deps       # primeira instalação do workspace
./run.sh deps052    # slam_toolbox, teleop, RViz, plugins e OBS
./run.sh test
```

A instalação usa sudo. Não execute duas simulações ao mesmo tempo. Encerre cada
ensaio com Ctrl+C antes de iniciar outro, para reconstruir o mapa do zero.

## Exercícios 1.1 e 2.1 — Lidar com ruído e SLAM

```bash
./run.sh pratica052 case:=lidar
```

Abrem Gazebo e RViz. Espere o robô aparecer e os dois controladores ficarem ativos.
No RViz, `Fixed Frame` deve ser `map`; `Mapa SLAM`, `Lidar 2D` e `RobotModel`
devem ficar sem erros depois das primeiras leituras. O Lidar é frontal (180°),
então é preciso girar o robô para observar todo o cenário.

Em outro terminal, na mesma pasta:

```bash
./run.sh teleop
```

Mantenha o foco nesse terminal: `i` avança, `j`/`l` giram, `k` para.
Use `z` algumas vezes para reduzir as velocidades para aproximadamente 0,2 m/s
e 0,4 rad/s, conforme o valor mostrado pelo teleop. `q` aumenta ambas.
O controlador para após 1 segundo sem comandos; segure a tecla de movimento.
Comece girando 360°, percorra uma volta pelo interior das paredes, observe a
caixa no canto e retorne ao ponto inicial. Evite colisões; não há desvio automático.

Para conferir os dados, em outro terminal:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /scan --once
ros2 run tf2_ros tf2_echo map chassis
```

O `slam_toolbox` recebe `/scan` (`LaserScan`) e a cadeia TF
`map → odom → chassis → lidar_link`. Ele é o único responsável por `map → odom`.
Não se inicia o estimador GPS nem a transformação fixa `map → odom` da prática 5.

## Exercício 2.2 — três ensaios

Execute um comando por vez, repetindo o mesmo percurso e velocidades:

```bash
./run.sh pratica052 case:=ideal seed:=42
./run.sh pratica052 case:=lidar seed:=42
./run.sh pratica052 case:=both seed:=42
```

| Caso | Lidar | Odometria usada pelo SLAM |
|---|---|---|
| `ideal` | Sem ruído | Ground truth relativo à pose inicial |
| `lidar` | Gaussiano, desvio de 0,03 m | Ground truth relativo à pose inicial |
| `both` | Gaussiano, desvio de 0,03 m | Dead reckoning das rodas, com erros |

No caso `both`, integra-se `/odom` do encoder: erro de escala linear de +3%,
angular de −3%, acoplamento angular de 0,01 × velocidade linear e ruído gaussiano
proporcional ao movimento (3% linear e 2% angular). Não se usa pose ground truth,
GPS ou posição absoluta nesse caso. O ruído do Lidar é aplicado pelo Gazebo
diretamente nas distâncias; a saída PointCloud2 das práticas anteriores continua
como padrão quando `lidar_scan` não é habilitado.

A semente fixa repete os geradores de ruído, mas teleop e física podem variar entre
execuções. A comparação é qualitativa; o roteiro abaixo não mede RMSE automaticamente.

### Salvar o resultado antes de encerrar cada ensaio

Pare com `k` e aguarde alguns segundos para o mapa atualizar. Em outro terminal:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
CASO=ideal   # troque para lidar ou both conforme a simulação aberta
ENSAIO="$PWD/resultados/pratica052/${CASO}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$ENSAIO"
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
  "{name: {data: '$ENSAIO/mapa'}}"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$ENSAIO/mapa'}"
ls -lh "$ENSAIO"
```

Confira o sucesso das duas chamadas e os arquivos gerados: imagem + YAML do mapa
e `mapa.posegraph` + `mapa.data`. Anote o caminho do ensaio `both`: ele será usado
no teste de sequestro. A pasta com data evita sobrescrever os mapas anteriores.

Compare os mapas na mesma escala do RViz e preencha com o que realmente observou:

| Caso | Paredes nítidas ou duplicadas? | Deriva ao retornar ao início? | Corrigiu ao fechar a volta? |
|---|---|---|---|
| ideal | | | |
| lidar | | | |
| both | | | |

É esperado que o ruído dificulte o alinhamento, mas o scan matching e o fechamento
de laço podem corrigir boa parte do erro. Não conclua que houve piora sem observar
o mapa e o vídeo. Registre também travamentos, perda de alinhamento e colisões.

## Exercício 3.1 — robô sequestrado

Primeiro termine o mapeamento `both`, salve os dois formatos e encerre o launch.
Reabra com o mapa construído, agora em localização para não alterar as paredes
durante a avaliação. Substitua o caminho pelo ensaio que acabou de salvar:

```bash
./run.sh pratica052 case:=both mode:=localization \
  map_file:=/home/erick/erick_ws/src/Robotica/resultados/pratica052/both_DATA_HORA/mapa
```

`map_file` é um caminho absoluto **sem extensão**, acompanhado de `.posegraph`
e `.data`; o YAML sozinho não contém o grafo necessário à localização.
O robô reinicia na origem do mesmo cenário, e a pose inicial informada é `[0, 0, 0]`.

1. Aguarde o mapa aparecer e confirme que as leituras vermelhas coincidem com as paredes.
2. Abra o teleop em outro terminal; avance um pouco, pare com `k` e mantenha-o parado.
3. Comece a gravação mostrando Gazebo e RViz lado a lado.
4. Pause pelo botão de pausa na barra inferior do Gazebo.
5. Selecione o modelo inteiro `my_robot` (pela árvore de modelos, se necessário),
   ative a ferramenta de translação e arraste pelas setas X/Y para o outro lado
   do mapa. Por exemplo, próximo de `x=-2,5`, `y=-3,0`, em área livre. Preserve Z
   e a orientação; não arraste apenas uma roda ou sensor.
6. Retome pelo botão Play. A odometria de rodas não recebe esse deslocamento.
7. Observe por 20–30 segundos. Faça giros lentos e pequenos avanços para gerar
   novas observações e mostre se o Lidar volta a coincidir com as paredes.
8. Registre se recuperou sozinho, quanto tempo levou e se ficou preso em uma
   posição incorreta. Compare a posição no Gazebo com a exibida no RViz.

O `slam_toolbox` faz busca local; um salto grande pode não recuperar sozinho.
Essa falha é um resultado válido do experimento. Se quiser demonstrar a recuperação
assistida, primeiro registre a falha; depois use **2D Pose Estimate** no RViz:
clique na nova posição e arraste indicando a orientação. Isso publica `/initialpose`
no modo de localização. Identifique no vídeo que essa etapa teve intervenção manual.

## Gravar e entregar os vídeos

Abra `obs` pelo menu de aplicativos ou pelo terminal. No assistente inicial, escolha
otimizar para gravação. Em **Fontes → + → Captura de tela**, selecione o monitor
(em Wayland, a opção costuma mencionar PipeWire e abre o seletor de compartilhamento).
Coloque Gazebo e RViz lado a lado e deixe o terminal teleop visível ou acessível.
O foco do teclado precisa voltar ao terminal teleop para mover o robô.

Em **Configurações → Saída → Gravação**, escolha a pasta e formato MKV.
Em **Vídeo**, use 1280×720 e 30 FPS para reduzir a carga. Clique **Iniciar gravação**,
faça o percurso e clique **Parar gravação** ao final. Para entregar MP4, use
**Arquivo → Remuxar gravações** e selecione o MKV. Assista ao início e ao fim do MP4
para conferir imagem, duração e eventual narração.

Grave quatro vídeos:

- `01_ideal.mp4`: diga o caso, mostre a formação do mapa, a volta e o resultado final.
- `02_lidar.mp4`: repita o percurso e mostre o mapa com ruído no Lidar.
- `03_both.mp4`: repita com odometria e Lidar ruidosos; mostre o fechamento da volta.
- `04_sequestro.mp4`: mostre o alinhamento inicial, pausa, translação, retomada e
  recuperação ou falha; anuncie qualquer uso de `2D Pose Estimate`.

Salve também capturas dos três mapas finais e a tabela de observações.
O vídeo precisa mostrar o que ocorreu; não há duração obrigatória no PDF.

## Se algo não aparecer

- `Package 'slam_toolbox' not found`: execute `./run.sh deps052` e tente novamente.
- Mapa vazio: mova/gire o robô; confira `/scan` e `tf2_echo map chassis`.
  Confirme os dois controladores ativos com `ros2 control list_controllers`.
- TF conflitante: encerre os launches das práticas anteriores antes de abrir este.
- Teleop não move: volte o foco ao terminal, confira os controladores e pressione `i`.
- Gazebo lento: reduza a resolução/FPS do OBS e evite exibir a câmera no RViz.
- Mapa ausente em localização: confira os dois arquivos serializados e o caminho
  absoluto sem extensão, além das mensagens de erro no terminal do launch.

Referências: [configuração oficial Humble](https://github.com/SteveMacenski/slam_toolbox/blob/humble/config/mapper_params_online_async.yaml)
e [localização e `/initialpose`](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_localization.cpp).
