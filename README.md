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

## Primeiro teste em host

```sh
make -C host_c
matlab -batch "run('matlab/generate_synthetic_sensors.m')"
./host_c/build/ekf7_host data/synthetic_sensors.csv data/host_estimate.csv
```

O script MATLAB gera `data/synthetic_sensors.csv` e `data/synthetic_truth.csv`. O programa C escreve `data/host_estimate.csv`.

Para executar o EKF MATLAB corrigido no cenario sintetico:

```sh
matlab -batch "run('matlab/verify_synthetic_ekf.m')"
```

## Estado do repositorio

Este repositorio foi reinicializado como um monorepo. A estrutura antiga do CCS foi mantida em `firmware/f28335/`; saidas de build antigas ficam ignoradas pelo Git.
