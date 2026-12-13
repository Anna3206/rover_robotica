# Rover — Exploração Marciana Semiautônoma

## 1. Contextualização

Inspirado nos rovers marcianos da NASA — Sojourner, Curiosity e Perseverance — este projeto consiste no desenvolvimento de um veículo robótico cuja missão é simular a coleta remota de amostras em Marte. O projeto foi desenvolvido no âmbito da disciplina ENG4061 da PUC-Rio, em parceria com a Fundação Planetário da Cidade do Rio de Janeiro, localizada na Gávea.

O objetivo é resgatar o maior número possível de amostras distribuídas em uma arena, combinando navegação autônoma e operação remota. O operador não possui visão direta da arena, dependendo das imagens transmitidas pelas câmeras e das informações disponibilizadas pela estação de controle ("ground station").

A navegação é orientada por marcadores visuais denominados AprilTags, que permitem ao robô localizar as regiões de coleta e descarga. A identificação das amostras é realizada por meio de um modelo de visão computacional YOLO, treinado para reconhecer diferentes formatos de artefatos.

Uma vez identificada a amostra, o operador assume o controle do braço robótico para realizar a coleta. Após essa etapa, o rover retoma a navegação autônoma em direção à área de resgate.

O desenvolvimento do projeto integra diferentes áreas da engenharia, incluindo mecânica, eletrônica, sistemas embarcados, comunicação, visão computacional e controle, possibilitando a aplicação prática dos conceitos estudados ao longo da disciplina.

## 2. Mecânica

<p align="center">
  <img src="Images/rover_montagem.jpeg" width="600">
  <br>
  <em>Figura 1 – Modelagem final do rover.</em>
  <br>
</p>

A estrutura mecânica do rover foi desenvolvida considerando as dimensões da arena, a mobilidade do veículo e a necessidade de manipular amostras com diferentes formatos.

### Locomoção

O sistema de locomoção utiliza dois motores LEGO Mindstorms NXT, acionados independentemente. Essa configuração permite realizar movimentos de avanço, ré e rotação por meio do controle diferencial das rodas.

Os encoders integrados aos motores possibilitam a medição da velocidade de rotação de cada roda, utilizada posteriormente pelo sistema de controle.

<p align="center">
  <img src="Images/base_rover.jpeg" width="550">
  <br>
  <em>Figura 2 – Base da locomoção do rover.</em>
  <br>
</p>

### Braço robótico

O braço robótico foi projetado com três graus de liberdade, utilizando componentes modelados para fabricação por impressão 3D.

<p align="center">
  <img src="Images/braco_rover.jpeg" width="550">
  <br>
  <em>Figura 3 – Braço robótico articulado do rover.</em>
  <br>
</p>

O acionamento é realizado por quatro servomotores:

- Dois MG996R, destinados às regiões que exigem maior torque.
- Dois MG90, utilizados em regiões com menor demanda de torque.
- Três dos servomotores são destinados à movimentação das articulações e um ao acionamento da ferramenta de coleta.

A escolha dos atuadores foi pensada com base no peso da estrutura, no comprimento do braço e no torque necessário para a manipulação das amostras.

### Ferramentas de coleta

Durante o desenvolvimento mecânico, foram consideradas duas ferramentas para atender às diferentes geometrias das amostras:

- **Garra flexível:** projetada em TPU, permitindo melhor adaptação ao formato dos artefatos durante a coleta.
- **Caçamba bivalve:** concebida para recolher múltiplos objetos pequenos simultaneamente.

<p align="center">
  <img src="Images/cacamba.jpeg" width="40%">
  <img src="Images/garra.jpeg" width="44%">
  <br>
  <em>Figuras 4 e 5 – Caçamba bivalve/Garra flexível</em>
</p>

A proposta de uma estrutura modular permite a utilização de diferentes ferramentas de acordo com as características das amostras.

## 3. Eletrônica

A arquitetura eletrônica foi dividida entre dois dispositivos principais: um Raspberry Pi 3, responsável pelo processamento de alto nível, e um Arduino Uno R3, responsável pelo controle dos atuadores e pela aquisição de dados dos sensores.

Essa divisão permite separar as tarefas de processamento de imagens e comunicação das atividades que exigem controle periódico dos componentes físicos.

### Componentes

| Componente | Função |
|---|---|
| Raspberry Pi 3 | Processamento embarcado, navegação e comunicação |
| Arduino Uno R3 | Controle dos motores, servos e sensores |
| L298N | Acionamento dos motores de locomoção |
| Motores LEGO NXT | Movimentação do rover |
| Encoders incrementais | Medição da rotação das rodas |
| PCA9685 | Geração dos sinais PWM dos servomotores |
| MG996R | Acionamento das articulações de maior torque |
| MG90 | Acionamento das articulações de menor torque |
| Câmera USB | Captura de imagens e transmissão de vídeo |
| HC-SR04 | Medição de distância por ultrassom |
| MPU6050 | Sensor inercial previsto na arquitetura e suportado pelo firmware |
| Bateria LiPo 3S | Alimentação do sistema |
| Conversores step-down | Adequação das tensões de alimentação |

### Alimentação

<p align="center">
  <img src="Images/diagrama_alimentacao.png" width="750">
  <br>
  <em>Figura 6 – Diagrama da alimentação do rover.</em>
  <br>
</p>

O sistema utiliza uma bateria LiPo de três células, com capacidade de 4400 mAh, tensão nominal de 11,1 V e tensão máxima de 12,6 V.

Conversores DC-DC do tipo step-down são utilizados para adequar a tensão da bateria às necessidades dos componentes eletrônicos e dos atuadores.

Os circuitos de alimentação e controle compartilham uma referência de terra comum, necessária para o funcionamento adequado dos sinais entre os dispositivos.

### Acionamento dos motores e servos

Os motores de locomoção são acionados por uma ponte H L298N, permitindo controlar o sentido de rotação e a velocidade por PWM.

Os servomotores são controlados pelo módulo PCA9685, conectado ao Arduino por meio do protocolo I2C. Cada servo possui limites individuais de largura de pulso, definidos experimentalmente de acordo com as restrições mecânicas do braço.

## 4. Comunicação

A comunicação do sistema é distribuída entre o Arduino, o Raspberry Pi, a ground station e o servidor da competição.

Cada dispositivo possui responsabilidades específicas dentro da arquitetura.

### Arduino e Raspberry Pi

A comunicação entre o Arduino e o Raspberry Pi é realizada por meio de uma conexão serial USB, com taxa de transmissão de 115200 baud.

O Raspberry Pi envia comandos relacionados à locomoção, ao posicionamento dos servomotores e aos modos de operação. O Arduino executa esses comandos e retorna informações de telemetria, incluindo velocidades, contagens dos encoders, valores de PWM e leituras dos sensores disponíveis.

### Raspberry Pi e Ground Station

A comunicação entre o rover e o computador do operador ocorre por meio de uma rede Wi-Fi.

O Raspberry Pi executa um servidor HTTP desenvolvido com Flask, responsável por receber os comandos enviados pela ground station e disponibilizar as informações de telemetria.

A ground station possui uma interface web que permite:

- Controlar manualmente a locomoção.
- Movimentar individualmente os servomotores.
- Alternar entre os modos manual e automático.
- Visualizar as imagens transmitidas pelo rover.
- Acompanhar o estado da missão e a telemetria.
- Confirmar eventos de coleta e descarga.
- Acionar a parada de emergência.

<p align="center">
  <img src="Images/groundstation.png" width="750">
  <br>
  <em>Figura 7 – Interface da grounds station.</em>
  <br>
</p>

### Transmissão de vídeo

A captura de vídeo é realizada por uma câmera USB conectada ao Raspberry Pi.

O FFmpeg é utilizado para capturar e codificar o vídeo em H.264, enquanto o MediaMTX disponibiliza o fluxo para os demais componentes do sistema.

O vídeo é utilizado simultaneamente pela navegação autônoma no Raspberry Pi e pela ground station, que recebe as imagens por WebRTC utilizando WHEP.

A ground station também realiza o encaminhamento do fluxo de vídeo ao servidor da competição por meio do protocolo WHIP.

### Comunicação com o servidor da competição

O protocolo MQTT é utilizado para transmitir informações da missão ao servidor da competição.

Entre as informações publicadas estão:

- Status de conexão do rover.
- Modo de operação.
- Estado atual da missão.
- Identificação dos artefatos detectados.
- Informações de bateria, quando disponíveis.

## 5. Visão Computacional

A visão computacional do projeto foi dividida em duas tarefas principais: localização das AprilTags e reconhecimento das amostras.

### Detecção de AprilTags

As AprilTags são marcadores visuais que possuem identificadores individuais e permitem estimar sua posição e orientação em relação à câmera.

<p align="center">
  <img src="Images/apriltag.png" width="250">
  <br>
  <em>Figura 8 – AprilTag.</em>
  <br>
</p>

No rover, a detecção é realizada pelo Raspberry Pi utilizando as bibliotecas OpenCV e pupil-apriltags.

A partir das imagens capturadas, são obtidas informações como:

- Identificador da AprilTag.
- Coordenadas do marcador na imagem.
- Distância estimada entre a câmera e o marcador.
- Deslocamento horizontal em relação ao centro da imagem.

Essas informações são utilizadas pelo algoritmo de navegação para determinar os movimentos necessários à aproximação do alvo.

A AprilTag de identificador 0 representa a área de descarga das amostras e recebe um tratamento específico durante a missão.

### Calibração da câmera

A calibração da câmera foi baseada no método de Zhang, utilizando imagens de um padrão quadriculado capturadas em diferentes posições e orientações.

O procedimento permite determinar a matriz de parâmetros intrínsecos da câmera e os coeficientes de distorção da lente.

Esses parâmetros são utilizados na correção das imagens e na estimativa da posição relativa das AprilTags.

### Reconhecimento de amostras com YOLO

<p align="center">
  <img src="Images/artefatos.jpeg" width=700">
  <br>
  <em>Figura 9 – Artefatos da missão.</em>
  <br>
</p>

A identificação dos artefatos é realizada por um modelo YOLO (You Only Look Once), utilizando a biblioteca Ultralytics.

O treinamento foi direcionado ao reconhecimento das diferentes geometrias das amostras, considerando imagens em variadas condições de iluminação, distância, orientação e cor.

Diferentemente da detecção de AprilTags, executada no Raspberry Pi, a inferência do YOLO é realizada no computador da ground station, reduzindo a carga computacional do sistema embarcado.

O modelo é ativado quando o rover se aproxima de uma amostra e entra no estado `BUSCA_ARTEFATO`.

A identificação é confirmada quando uma mesma classe é reconhecida acima de um limiar de confiança durante um intervalo de tempo configurável.

Após a confirmação, o sistema publica a detecção, interrompe a etapa de busca e altera o estado da missão para `ARTEFATO_ENCONTRADO`.

## 6. Controle

O controle do rover foi dividido em três partes: controle de velocidade dos motores, posicionamento dos servomotores e navegação autônoma.

### Controle PID

O controle de velocidade dos motores é implementado no Arduino por meio de um controlador PID em malha fechada.

Os encoders integrados aos motores fornecem informações sobre o deslocamento angular das rodas. A partir da variação das contagens dos encoders ao longo do tempo, é estimada a velocidade de cada motor.

O erro utilizado pelo controlador é definido pela diferença entre a velocidade de referência e a velocidade medida.

A ação de controle é composta por três termos:

- **Proporcional (P):** atua sobre o erro instantâneo.
- **Integral (I):** atua sobre o erro acumulado ao longo do tempo.
- **Derivativo (D):** considera a variação do erro.

A saída do controlador determina o sinal PWM aplicado à ponte H.

O algoritmo também inclui mecanismos de compensação antecipativa (feedforward), limitação da ação integral (anti-windup), filtragem da velocidade medida e aplicação gradual da referência de velocidade.

Cada roda possui seu próprio controlador, permitindo compensar diferenças entre os motores e melhorar a estabilidade da trajetória.

### Controle do braço robótico

O posicionamento das articulações é realizado por meio da alteração da largura dos pulsos enviados aos servomotores pelo PCA9685.

Os movimentos são comandados individualmente pela ground station. O Raspberry Pi converte os comandos do operador em referências de posição e os encaminha ao Arduino.

Cada articulação possui limites de movimentação definidos no software para evitar que os servomotores ultrapassem as regiões de operação estabelecidas durante os testes.

### Navegação autônoma

A navegação utiliza a posição relativa das AprilTags para orientar o deslocamento do rover.

Inicialmente, o robô realiza movimentos de rotação em busca de marcadores. Após identificar um alvo, utiliza seu deslocamento em relação ao centro da imagem para determinar se deve avançar ou corrigir sua orientação.

Ao atingir a distância de aproximação definida, o rover realiza a centralização final do marcador e interrompe a locomoção para iniciar a identificação da amostra pelo YOLO.

A coleta é realizada manualmente pelo operador.

Após a confirmação da coleta, o robô retorna ao modo automático e passa a procurar exclusivamente a AprilTag 0, correspondente à área de descarga.

Ao chegar à região de descarga, a locomoção é interrompida e o controle retorna ao operador.

### Estados da missão

O funcionamento do rover é organizado por uma máquina de estados.

| Estado | Descrição |
|---|---|
| `IDLE` | Rover aguardando comandos ou parado na área de descarga |
| `BUSCA` | Busca por AprilTags |
| `NAVEGACAO` | Deslocamento em direção ao marcador selecionado |
| `BUSCA_ARTEFATO` | Identificação da amostra por visão computacional |
| `ARTEFATO_ENCONTRADO` | Amostra identificada e rover parado |
| `COLETA` | Manipulação da amostra pelo operador |

O Raspberry Pi mantém o estado da missão, enquanto a ground station acompanha suas alterações e transmite as informações ao servidor da competição.

### Montagem final

Ao final, o rover conseguiu concluir a missão, capturando 3 das 5 amostras da arena. A sua navegação até elas foi autônoma e a coleta/descarga foi manual. Segue abaixo uma foto da montagem final:

<p align="center">
  <img src="Images/rover_final.jpeg" width=700">
  <br>
  <em>Figura 10 – Montagem final do rover.</em>
  <br>
</p>

## 7. Códigos

O repositório está organizado em três diretórios principais, correspondentes aos dispositivos responsáveis pela execução do sistema.

### Arduino

Diretório: `Arduino/`

Contém o firmware desenvolvido em C++ para o Arduino Uno R3.

| Arquivo | Descrição |
|---|---|
| Arquivo `.ino` | Firmware principal, responsável pela comunicação serial, controle PID, leitura dos encoders, acionamento dos motores e servomotores, aquisição de dados dos sensores e envio de telemetria. |

Principais funcionalidades:

- Controle independente dos motores.
- Decodificação dos encoders em quadratura.
- Controle de velocidade em malha fechada.
- Acionamento dos servomotores por I2C.
- Processamento dos comandos recebidos pela serial.
- Interrupção automática da locomoção por ausência de comandos.

### Raspberry Pi

Diretório: `RaspberryPi/`

Contém os programas executados no sistema embarcado, responsáveis pela integração entre a ground station, a câmera e o Arduino.

| Arquivo | Descrição |
|---|---|
| `servidor_rasp.py` | Servidor Flask, comunicação serial, detecção de AprilTags, navegação autônoma e gerenciamento dos estados da missão. |
| `iniciar_robo.sh` | Script de inicialização dos serviços e processos executados no Raspberry Pi. |
| `robo.service` | Configuração do serviço systemd para inicialização automática do sistema. |

O Raspberry Pi também utiliza FFmpeg e MediaMTX para disponibilizar o fluxo de vídeo capturado pela câmera.

### Ground Station

Diretório: `GroundStation/`

Contém a aplicação executada no computador do operador, responsável pelo controle remoto, processamento do modelo YOLO e comunicação com o servidor da competição.

| Arquivo | Descrição |
|---|---|
| `ground_station_argon.py` | Programa principal da ground station. Integra a interface web, o recebimento de vídeo, a inferência YOLO e a comunicação com o Raspberry Pi. |
| `index.html` | Interface gráfica de operação e acompanhamento da missão. |
| `mqtt_gs.py` | Comunicação MQTT, publicação de telemetria e confirmação das detecções do YOLO. |
| `whip_relay.py` | Encaminhamento do fluxo de vídeo ao servidor da competição utilizando WHIP. |
| `config_gs.py` | Carregamento e tratamento das configurações de comunicação. |
| `fluxo_gs.py` | Sincronização dos modos de operação e estados da missão entre o Raspberry Pi e a ground station. |
| `telemetria_rasp.py` | Tratamento das informações de telemetria recebidas do Raspberry Pi. |
| `config.json` | Configurações locais de conexão entre os dispositivos. |
| `weights.pt` | Pesos do modelo YOLO treinado para a identificação das amostras. |

### Tecnologias utilizadas

- C/C++
- Python
- HTML, CSS e JavaScript
- Arduino
- Raspberry Pi
- Flask
- aiohttp
- OpenCV
- Ultralytics YOLO
- AprilTags
- PySerial
- MQTT
- WebRTC
- WHIP e WHEP
- FFmpeg
- MediaMTX

---

Projeto desenvolvido em 2026, voltado à aplicação integrada de conceitos de robótica móvel, sistemas embarcados, controle e visão computacional em uma missão simulada de exploração marciana.
