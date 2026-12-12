
# Raspberry Pi

O Raspberry Pi é responsável pela comunicação entre a Ground Station e o Arduino, pelo processamento das imagens para detecção de AprilTags, pela navegação autônoma e pela transmissão de vídeo do rover.

## 1. Organização dos arquivos

| Arquivo | Descrição |
|---|---|
| `servidor_rasp.py` | Servidor de comunicação, navegação autônoma e processamento de AprilTags. |
| `iniciar_robo.sh` | Script de inicialização e monitoramento dos processos. |
| `robo.service` | Serviço de inicialização automática do sistema. |
| `testes/` | Códigos auxiliares utilizados durante o desenvolvimento e os testes do rover. |

## 2. Servidor do Raspberry Pi

O arquivo `servidor_rasp.py` utiliza Flask para receber comandos HTTP da Ground Station e encaminhá-los ao Arduino por comunicação serial.

Suas principais funções são:

- Recepção dos comandos de locomoção e movimentação dos servos;
- Alternância entre os modos manual e automático;
- Gerenciamento dos estados da missão;
- Detecção de AprilTags e estimativa de distância;
- Navegação autônoma até as regiões de coleta;
- Retorno à área de descarga após a coleta;
- Recepção e disponibilização da telemetria do Arduino;
- Interrupção do movimento em caso de perda de comunicação.

### Comunicação

A comunicação com a Ground Station ocorre pela rede Wi-Fi, utilizando requisições HTTP. A comunicação com o Arduino é realizada por uma conexão USB serial, configurada a 115200 baud.

| Rota | Método | Função |
|---|---|---|
| `/comando` | POST | Recebe comandos e eventos da Ground Station. |
| `/telemetria` | GET | Disponibiliza os dados do Arduino e o estado da missão. |

### Navegação autônoma

A detecção de AprilTags é realizada com as bibliotecas OpenCV e pupil-apriltags, em threads independentes do laço principal de controle.

O rover utiliza a posição e a distância estimada dos marcadores para determinar sua direção de movimento. Ao se aproximar da região de coleta, realiza a centralização diante do marcador e aguarda a identificação do artefato pelo modelo YOLO executado na Ground Station.

Após a confirmação da coleta, o rover passa a buscar a AprilTag de ID 0, correspondente à área de descarga.

## 3. Transmissão de vídeo

O arquivo `iniciar_robo.sh` inicializa três processos:

- **MediaMTX:** servidor de distribuição de vídeo por RTSP e WebRTC;
- **FFmpeg:** captura e codificação das imagens da câmera;
- **Flask:** servidor de comandos e telemetria.

O vídeo disponibilizado pelo MediaMTX é utilizado tanto pela Ground Station quanto pelo detector de AprilTags executado no Raspberry Pi.

### Configuração do vídeo

| Parâmetro | Valor |
|---|---|
| Resolução | 640 x 480 pixels |
| Taxa de quadros | 15 FPS |
| Codec | H.264 |
| Perfil | Baseline |
| Bitrate configurado | 1000 kbps |
| Porta RTSP | 8554 |
| Porta WebRTC | 8889 |
| Porta Flask | 5000 |

O script também monitora os processos e tenta reiniciá-los automaticamente em caso de falha. Os registros de execução são armazenados na pasta `logs/`.

## 4. Dependências

Para executar o sistema, é necessário instalar:

- Python 3;
- Flask;
- PySerial;
- OpenCV;
- pupil-apriltags;
- FFmpeg;
- MediaMTX.

As dependências Python podem ser instaladas em um ambiente virtual:

```bash
python3 -m venv venv
source venv/bin/activate
pip install flask pyserial opencv-python-headless pupil-apriltags
```

O FFmpeg pode ser instalado com:

```bash
sudo apt install ffmpeg
```

O MediaMTX deve ser instalado separadamente, utilizando a versão compatível com a arquitetura do Raspberry Pi.

## 5. Inicialização do sistema

Antes da execução, confira a porta serial do Arduino, o dispositivo da câmera e o caminho de instalação do MediaMTX no arquivo `iniciar_robo.sh`.

Para iniciar os processos manualmente:

```bash
chmod +x iniciar_robo.sh
./iniciar_robo.sh
```

### Inicialização automática

O arquivo `robo.service` permite que os processos sejam iniciados automaticamente ao ligar o Raspberry Pi, sem a necessidade de acesso remoto ao terminal.

Após ajustar o usuário e os caminhos de instalação no arquivo, execute:

```bash
sudo cp robo.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now robo
```

Para consultar o estado do serviço:

```bash
sudo systemctl status robo
```

Para reiniciar:

```bash
sudo systemctl restart robo
```

Para interromper:

```bash
sudo systemctl stop robo
```

## 6. Testes

A pasta `testes/` contém códigos auxiliares que permitem verificar o funcionamento dos componentes independentemente da Ground Station.

### Controle pelo terminal

O arquivo `controle_rasp.py` permite controlar diretamente os motores e os servos por meio do teclado.

Antes de executá-lo, interrompa o serviço principal para liberar a porta serial do Arduino.

```bash
sudo systemctl stop robo
python3 testes/controle_rasp.py /dev/ttyUSB0
```

Substitua `/dev/ttyUSB0` pela porta correspondente ao Arduino.

| Tecla | Função |
|---|---|
| W | Frente |
| A | Esquerda |
| S | Ré |
| D | Direita |
| Espaço | Parar |
| 1 e 2 | Servo da base |
| 3 e 4 | Servo do braço 1 |
| 5 e 6 | Servo do braço 2 |
| 7 e 8 | Abertura e fechamento da garra |
| Z e X | Ajuste de velocidade |
| Q | Encerrar |

### Diagnóstico das AprilTags

Também é possível verificar a detecção dos marcadores sem movimentar o rover, mantendo a fonte de vídeo ativa:

```bash
python3 servidor_rasp.py tags
```

O terminal apresenta os identificadores dos marcadores detectados, suas distâncias estimadas, posições em relação ao centro da imagem e informações sobre o processamento dos quadros.
