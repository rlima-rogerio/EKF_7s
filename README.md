# EKF_7s

Firmware legado para um EKF de atitude com sete estados, originalmente feito para o DSP TI F28335/Code Composer Studio, com uma bancada inicial para testes em host e MATLAB.

## Organizacao recomendada

Use um unico repositorio com diretorios, nao branches nem submodules, para as variantes que precisam evoluir juntas:

- `firmware/f28335/`: firmware legado do F28335, incluindo fontes, headers, bibliotecas e arquivos de projeto CCS.
- `host_c/`: executavel C portatil para ler dados de sensores em CSV e gerar estimativas em CSV.
- `matlab/`: geracao de dados sinteticos, ground truth, EKF de sete estados corrigido e scripts de comparacao.
- `data/`: arquivos CSV de entrada/saida de testes locais.
- `docs/`: notas de arquitetura, riscos e plano de modularizacao.

Branches devem ficar para linhas de desenvolvimento temporarias. Submodules so valem a pena para dependencias externas independentes; neste caso, o C de host, o MATLAB e o firmware compartilham modelos e formatos de dados, entao um monorepo e mais simples.

## Compilacao do `host_c`

A partir da raiz do repositorio:

```sh
cd /home/lima/codes/c/EKF_7s
make -C host_c
```

Ou entrando diretamente no diretorio do host:

```sh
cd /home/lima/codes/c/EKF_7s/host_c
make
```

O executavel sera gerado em:

```sh
host_c/build/ekf7_host
```

Para limpar os arquivos de build:

```sh
make -C host_c clean
```

## Dados sinteticos

Para gerar dados sinteticos de IMU, magnetometro, GPS e ground truth:

```sh
cd /home/lima/codes/c/EKF_7s
matlab -batch "run('matlab/generate_synthetic_sensors.m')"
```

Esse comando gera:

- `data/synthetic_sensors.csv`: medicoes sinteticas dos sensores.
- `data/synthetic_truth.csv`: ground truth do cenario simulado.

## Executando o `host_c`

Com dados sinteticos gerados pelo MATLAB:

```sh
cd /home/lima/codes/c/EKF_7s
./host_c/build/ekf7_host data/synthetic_sensors.csv data/host_estimate.csv
```

Com o CSV minimo de exemplo versionado no repositorio:

```sh
cd /home/lima/codes/c/EKF_7s
./host_c/build/ekf7_host data/sample_sensors.csv data/sample_host_estimate.csv
```

O segundo argumento e sempre o arquivo CSV de saida com os estados estimados.

## EKF MATLAB

Para gerar o cenario sintetico e executar o EKF MATLAB corrigido:

```sh
cd /home/lima/codes/c/EKF_7s
matlab -batch "run('matlab/verify_synthetic_ekf.m')"
```

Esse script escreve `data/matlab_ekf7_estimate.csv` e imprime o RMSE em graus para roll, pitch e yaw.

## Estado do repositorio

Este repositorio foi reinicializado como um monorepo. A estrutura antiga do CCS foi mantida em `firmware/f28335/`; saidas de build antigas ficam ignoradas pelo Git.
