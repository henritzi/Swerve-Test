# Swerve-Test

Projeto mínimo só com a swerve (YAGSL) para testes. As configs em `src/main/deploy/swerve` foram copiadas do Smash-5.5.

## Controle (Xbox, porta 0)

| Botão | Ação |
|---|---|
| Analógico esq. | Translação (field-relative) |
| Analógico dir. X | Rotação |
| RB / LB (segurar) | Velocidade 100% / 30% (padrão 70%) |
| Back | Zera o giroscópio |
| B (segurar) | Dirige robot-relative |
| Y (segurar) | Robô olha para onde o analógico direito aponta |
| X (segurar) | Trava as rodas em X |
| A (segurar) | Todos os módulos a 0° (conferir offsets) |

Telemetria: `Heading`, `Pose/*` e `Absolute/<modulo>` no SmartDashboard, e `Pose` (struct) no NetworkTables.
