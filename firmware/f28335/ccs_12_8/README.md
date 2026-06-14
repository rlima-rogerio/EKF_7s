# Code Composer Studio 12.8.1

Use esta pasta como guia para recriar/importar o projeto do firmware no CCS 12.8.1.

## Estrutura recomendada do projeto CCS

- Nome do projeto: `ekf7_f28335`
- Device family: `C2000`
- Device: `TMS320F28335`
- Output format: `legacy COFF` se o toolchain antigo/bibliotecas exigirem compatibilidade; caso contrario, avaliar `EABI` em uma etapa separada.
- Linker command file: `firmware/f28335/28335_RAM_lnk.cmd`
- Include paths:
  - `firmware/f28335/include`
  - `firmware/f28335/include/DSP2833x_headers/include`
  - `firmware/f28335/include/DSP2833x_common/include`
- Library paths:
  - `firmware/f28335/lib`
  - `firmware/f28335/include/DSP2833x_common/lib`

## Fontes da aplicacao

Os arquivos da aplicacao ficam em `firmware/f28335/source`. O arquivo de entrada foi renomeado de `main.c` para `app_main.c`; o simbolo C continua sendo `void main(void)`.

Use `source_files.txt` como checklist dos arquivos a adicionar ao projeto CCS.

## Refatoracao ja aplicada

- Arquivos EKF renomeados para `snake_case`: `ekf.h`, `ekf_types.h`, `ekf_matrix.h`, `ekf_quat.h`, `ekf_init.c`, `ekf_predict.c`, `ekf_update.c`, `ekf_matrix.c`, `ekf_quat.c`.
- Tradutor NMEA renomeado para `nmea_translator.h/.c`.
- API pura do EKF separada em `ekf.h`.
- Adaptacao dependente de I2C/GPS/SCI movida para `platform_sensor_adapter.h`.

## Proxima etapa no CCS

Crie um projeto vazio para F28335 no CCS 12.8.1 e adicione os arquivos por link relativo. Evite copiar os arquivos para dentro de uma workspace do Eclipse, pois isso duplica fontes e dificulta o controle de versao.
