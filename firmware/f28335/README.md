# Firmware F28335

Esta pasta guarda o firmware legado do DSP TI F28335.

## Conteudo

- `source/`: codigo C da aplicacao, drivers, ISR e EKF. A entrada da aplicacao fica em `app_main.c`.
- `include/`: headers da aplicacao, headers TI DSP2833x e tipos do EKF.
- `lib/`: bibliotecas usadas pelo projeto antigo.
- `ccs/`: arquivos do projeto Code Composer Studio antigo, logs e informacoes de link.
- `28335_RAM_lnk.cmd`: script de linker RAM do projeto original.
- `ccs_12_8/`: guia de migracao/importacao para Code Composer Studio 12.8.1.

## Observacoes

O codigo foi movido para dentro do monorepo. Ao abrir o projeto no Code Composer Studio, pode ser necessario atualizar os caminhos de include, source, bibliotecas e linker para apontar para `firmware/f28335`.

As correcoes funcionais aplicadas no primeiro passe foram mantidas:

- uma chamada de EKF por ciclo no escalonador;
- derivadas `U_dot`, `V_dot` e `W_dot` coerentes com seus respectivos eixos;
- uso explicito das derivadas de velocidade na correcao;
- atualizacao acumulativa dos bias dos giroscopios;
- protecao contra quaternion de norma zero;
- protecao numerica no termo usado pelo Jacobiano do `asin`.
