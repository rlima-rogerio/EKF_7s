# Arquitetura Atual e Plano de Modularizacao

## Funcionamento geral do firmware legado

O `main()` em `firmware/f28335/source/app_main.c` inicializa clock, watchdog, GPIO, PIE, timers, SCI, SPI, I2C e interrupcoes do F28335. Depois inicializa sensores I2C, cria o estado do EKF e entra em `Escalonador()`, um loop infinito cooperativo.

No loop principal:

1. O watchdog e atendido.
2. Quando `I2CRead_flag` e sinalizado por interrupcao/timer, os sensores I2C sao lidos para `i2c_dat`.
3. Quando `GpsMessageReady` e sinalizado pela SCI, a mensagem GPS e processada para `gps_dat`.
4. `FillSensorDataStruct()` combina IMU/magnetometro/GPS em `RawSensorData`.
5. `ConvertRawSensorData()` converte contagens brutas para unidades fisicas, aplica calibracao simples de magnetometro e calcula velocidades no corpo a partir do GPS.
6. `EKF_Estimate_States()` executa `Prediction()` e `Correction()`.
7. `Fill_SCI_Array()` e `SPI_Gumstix()` empacotam a estimativa para comunicacao externa.

O vetor de estados do EKF tem sete componentes:

- quaternion de atitude `qib = [q0 q1 q2 q3]`;
- bias dos giroscopios `[bias_p bias_q bias_r]`.

A predicao usa as velocidades angulares medidas e os bias estimados para propagar o quaternion e a covariancia. A correcao usa acelerometro para roll/pitch, magnetometro para yaw e uma pseudo-medida de norma unitaria do quaternion.

## Problemas criticos encontrados neste primeiro passe

- `app_main.c` chamava `EKF_Estimate_States()` e em seguida chamava novamente `Prediction()` e `Correction()`, duplicando o passo do filtro a cada ciclo.
- `ConvertRawSensorData()` calculava `V_dot` com `W - V_ant` e `W_dot` com `V - W_ant`, trocando eixos nas derivadas usadas na correcao por acelerometro.
- `Correction()` declarava `U_dot`, `V_dot` e `W_dot`, mas o trecho que os carregava do estado estava dentro de comentario; isso podia usar lixo de pilha no calculo de gravidade.
- A atualizacao dos bias substituia o bias pelo incremento de Kalman, em vez de somar o incremento ao estado.
- `quat_norm()` dividia por zero se recebesse quaternion nulo.
- O Jacobiano de `asin()` podia sair do dominio numerico quando o argumento ficava ligeiramente fora de `[-1, 1]`.

## Direcao de modularizacao

O firmware deve ser separado em camadas:

- `ekf_core`: tipos, matriz, quaternion, predicao e correcao sem dependencia de DSP.
- `sensor_model`: conversao/calibracao de IMU, GPS e magnetometro.
- `platform_f28335`: inicializacao, registradores, ISR, SCI/SPI/I2C e empacotamento legado.
- `host_io`: leitura/escrita CSV, replay de logs e testes automatizados.
- `matlab`: geracao de cenarios, ground truth, ruido, bias e comparacao grafica.

As dependencias de plataforma `DSP_I2C.h` e `nmea_translator.h` foram movidas para `platform_sensor_adapter.h`. O header `ekf.h` agora declara apenas a API do filtro e pode ser usado por codigo de host sem puxar perifericos do F28335.

## MATLAB

A pasta `matlab/` contem duas partes:

- `generate_synthetic_sensors.m`: gera IMU, magnetometro, GPS e ground truth.
- `ekf7_*.m` e `run_ekf7_csv.m`: implementam o EKF de sete estados corrigido para replay de CSV.

O estado MATLAB segue a mesma estrutura conceitual do firmware: quaternion `[q0 q1 q2 q3]` e bias dos giroscopios `[bp bq br]`. A implementacao usa Jacobianos numericos para reduzir o risco de erro algebraico durante a validacao inicial, mantendo o modelo de predicao/correcao do firmware.
