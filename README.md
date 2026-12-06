[README.md](https://github.com/user-attachments/files/35948020/README.md)
# Mesa Balanceadora (2-DOF)

Projeto semestral das disciplinas **Instrumentação** e **Microcontroladores**.

A Mesa Balanceadora é uma plataforma com dois graus de liberdade de rotação que posiciona e equilibra uma esfera sobre um prato. A posição da esfera é medida por uma câmera com um detector YOLO. Dois motorredutores DC com encoder inclinam o prato, controlados por uma **Raspberry Pi Pico (RP2040)** com **FreeRTOS**. Uma IMU GY-521 (MPU-6050) mede a orientação do prato, e quatro fins de curso delimitam o curso dos motores.

## Equipe

| Nome | RA |
|---|---|
| Diogo Ebert Gatti | 22.01331-8 |
| Erich Abreu Serafim | 23.10022-2 |
| João Pedro da Silva | 23.01416-4 |
| Luana Weizmann Hudler | 22.00415-7 |

## Arquitetura

```
Câmera ──► Computador (Python)
             • detecção da esfera (YOLO / OpenCV)
             • controle da posição da esfera
                    │  USB-CDC (serial)
                    ▼
           Raspberry Pi Pico (RP2040 + FreeRTOS SMP)
             • controle de posição dos motores
             • leitura de encoders, IMU e fins de curso
                    │
        Ponte H L298N ──► Motores M1 e M3 (12 V, encoder)
```

O desenvolvimento seguiu três etapas:

1. **Bancada:** cada motor foi ensaiado sozinho, sem carga, para identificar o modelo e projetar o controle de posição.
2. **Primeira versão integrada:** os dois motores, os sensores e a visão foram reunidos pela primeira vez na mesa montada.
3. **Versão final:** os motores foram identificados de novo, já acoplados à mesa, e passaram a usar um PIDF aplicado direto ao PWM, com compensação da zona morta.

## Estrutura do repositório

```
.
├── ensaio/                       # Etapa de bancada: identificação dos motores
│   ├── motor_data_collector/     # Firmware de aquisição (Pico + FreeRTOS)
│   ├── logs/                     # Dados dos ensaios (motores 1 a 4)
│   ├── model_identifier.m        # Identificação do modelo (MATLAB)
│   ├── pidf_tuner_2ms_15000s.m   # Sintonia do PIDF com Ts = 2 ms
│   ├── pidf_tuner_20ms_4000s.m   # Sintonia do PIDF com Ts = 20 ms
│   ├── notes_pidf.txt            # Notas sobre o script de sintonia
│   └── dynamic_sys.txt           # Parâmetros das esferas (raio, massa, inércia)
├── controle_via_potenciometro/   # Controle de posição de um motor em bancada
├── imu_test/                     # Teste integrado de IMU, encoders e fins de curso
│   ├── imu_test.c                # Firmware (Pico + FreeRTOS SMP)
│   ├── quadrature_encoder.pio    # Decodificação x4 por PIO
│   ├── encoder_channel.pio       # Contagem de bordas por canal (diagnóstico)
│   ├── visualizar_imu.py         # Interface de telemetria (Tkinter + Matplotlib)
│   └── RM-MPU-6000A.pdf          # Mapa de registradores do MPU-6050
└── processamento_pc/             # Visão computacional e modelos (Python)
    ├── ping_pong_opencv*.py      # Detecção por cor (HSV) com OpenCV
    ├── ping_pong_yolo*.py        # Detecção com YOLO (Ultralytics)
    ├── orchestrator.py           # Câmera → modelos → ângulos dos motores
    ├── table_ball_model.py       # Modelo dinâmico esfera-prato
    ├── motor_table_model.py      # Cinemática motor-prato (mecanismo de barras)
    ├── com.py                    # Envio dos ângulos à Pico pela serial
    ├── model_convert.py          # Conversão do modelo .pt para ONNX/TensorRT
    ├── process_timer.py, Timer.py  # Medição do tempo de cada etapa da visão
    └── find_cam.py               # Lista as câmeras disponíveis
```

### `ensaio/`: identificação dos motores

O firmware `motor_data_collector` aplica ao motor um sinal de excitação e grava a posição pelo encoder, com amostragem de 2 ms. O sinal é escolhido no código: degrau com reversão, seno, PRBS, multisseno, chirp ou multinível bipolar. Ao fim do ensaio, os dados são enviados por USB em CSV, e os registros ficam em `logs/`. O script `model_identifier.m` usa a System Identification Toolbox para estimar modelos de primeira ordem da velocidade em função do PWM. Os scripts `pidf_tuner_*.m` discretizam esses modelos e buscam os ganhos do PIDF.

### `controle_via_potenciometro/`: controle de posição em bancada

Controla um motor por um PIDF, com a referência dada por um potenciômetro (0 a 360°). O FreeRTOS executa quatro tarefas:

| Tarefa | Período | Prioridade |
|---|---|---|
| Controle | 20 ms | Maior |
| Leitura do potenciômetro | 20 ms | Intermediária |
| Telemetria | 50 ms | Menor |
| LED | 1 Hz | Sozinha no núcleo 1 |

Ganhos: Kp = 185, Ki = 8, Kd = 14 e Tf = 0,0001 s. O controlador também tem compensação de atrito de 13 %, integral condicional e rampa de referência.

### `imu_test/`: teste de sensores na mesa montada

Lê os dois encoders em x4 pelos blocos PIO, a IMU por I²C e os quatro fins de curso. Envia a telemetria por USB a cada 40 ms. O script `visualizar_imu.py` mostra a orientação do prato em 3D, as posições e velocidades dos motores e o estado dos fins de curso.

### `processamento_pc/`: visão e modelos

Contém duas abordagens de detecção: cor (HSV) com OpenCV e YOLO com Ultralytics. Contém também os modelos da esfera sobre o prato e da cinemática do mecanismo. O `orchestrator.py` encadeia captura, inferência, modelo da esfera e cinemática para calcular os ângulos dos motores. O envio à Pico (`com.py`) está desativado nesse script.

> Os pesos do modelo YOLO (`*.pt`, `*.onnx`, `*.engine`) não são versionados (ver `.gitignore`). Coloque o arquivo treinado, por exemplo `yolo26n.pt`, na pasta `processamento_pc/` antes de executar.

## Mapa de pinos (Raspberry Pi Pico)

| GPIO | Função |
|---|---|
| 2 / 3 | Ponte H: IN1 / IN2 (bancada) |
| 4 / 5 | IMU: SDA / SCL (I²C0, 100 kHz) |
| 6 / 7 | Encoder do M3, canais A / B (na bancada, encoder do motor ensaiado) |
| 8 / 9 | Encoder do M1, canais A / B |
| 10 / 11 | Fins de curso do M1 (mínimo / máximo) |
| 12 / 13 | Fins de curso do M3 (mínimo / máximo) |
| 26 | Potenciômetro (ADC0, bancada) |

PWM dos motores: 20 kHz (125 MHz / 6250).

## Como compilar o firmware

Requisitos: [Pico SDK](https://github.com/raspberrypi/pico-sdk) 2.x, CMake, Ninja e o toolchain `arm-none-eabi-gcc`. O caminho mais simples é a extensão **Raspberry Pi Pico** do VS Code, já configurada nas pastas `.vscode/`. Cada projeto de firmware traz a sua cópia do kernel do FreeRTOS em `FreeRTOS_Kernel/`, com a porta SMP para o RP2040.

```bash
cd imu_test            # ou controle_via_potenciometro, ou ensaio/motor_data_collector
mkdir build && cd build
cmake -G Ninja ..
ninja
```

Para gravar, conecte a Pico segurando o botão BOOTSEL e copie o arquivo `.uf2` gerado para a unidade `RPI-RP2`. A comunicação com o computador é feita pela própria USB (USB-CDC); os scripts em Python abrem a porta a 115200 baud.

## Como executar os programas em Python

```bash
python -m venv .venv
# Windows: .venv\Scripts\activate    Linux/macOS: source .venv/bin/activate
pip install -r imu_test/requirements.txt      # matplotlib, numpy, pyserial
pip install ultralytics opencv-python         # visão computacional

python imu_test/visualizar_imu.py             # telemetria da IMU e dos encoders
python processamento_pc/find_cam.py           # descobrir o índice da câmera
python processamento_pc/ping_pong_yolo.py     # detecção YOLO ao vivo
```

Ajuste a porta serial (por exemplo, `COM5`) e o índice da câmera nas constantes no início de cada script.

## Licenças de terceiros

- Kernel do FreeRTOS: licença MIT (ver `FreeRTOS_Kernel/LICENSE.md`).
- `quadrature_encoder.pio`: Raspberry Pi, licença BSD-3-Clause (ver `imu_test/quadrature_encoder.LICENSE`).
