# MANIFEST — odometry-reliability D21 — START físico −47 mm (host + gate)

> Feature: `odometry-reliability` · Fase: `F2-G` · Fecha: 2026-12-20
> Rama: `feat/odometry-reliability` · Base: `main@26edea9` · Estado: árbol consolidado pre-squash
> Árbol de código sin cambios respecto al gate verde (sin instrumentación
> D26–D29). `LOG_DEBUG_ENABLED=0`. Sin robot, pista, EEPROM ni merge/push.
> `validation_pass=false` · `closure_pass=false`: no implica PASS F3/D11/F2-B.

| Test | Comando | Resultado | Fichero(s) | SHA-256 |
|---|---|---|---|---|
| D21-HOST | `tools/verify_odometry_reliability.sh host evidence/odometry-reliability/D21` | PASS — `VERIFY: PASS (host)`; config 69.490/125.640, `LOG_DEBUG_ENABLED=0`; `odometry_pose_test` 12/12 + 5/5 + source checks; reconstruct 66/66; fidelity 19/19; compare_rtmap 13/13; plot 86/86; overlay 159/159; bench self-test PASS | `host.txt`, `ANALYSIS.md` | `host.txt` `77a98882576c7dca82793aad512d815f03ffac5a51150949bfeab995f6e7d64d`; `ANALYSIS.md` `8d202d1e1ddfb775390e26a8024437aedc17288d1b1dc26e14af537c5c75b16a` |
| D21-GATE | `./tools/gate.sh` | PASS — `SUCCESS` sin warnings; `LOG_DEBUG_ENABLED=0`; ELF MD5 `cfcfb79359ef23fb70dafbfbad784e32`; BIN MD5 `31222d4ec8bbb8bb61c6e9f2203992b8`; RAM 95676/131072 B; Flash 70996/786432 B; no implica PASS F3/D11/F2-B | `gate.txt`, `md5.txt` | `gate.txt` `c04b528c9d04e6a93cef1db6fc2a5bd3ac7c3e9c8484ec9d6414e3f45d591f88`; `md5.txt` `35183df6770a081d2d66b1c4334ea1c6f52616280944b32d82877a747c1f1360` |
| FINAL | Informe final consolidado de la feature (baseline, F1/D22/D23, descartes D24–D29, D21, gate/host, limitaciones) | documental — resume D21-HOST/D21-GATE y datos medidos; `validation_pass=false` | `../../../evidence/odometry-reliability/FINAL.md` | `e0d638654caa0a40e3d45697e6d1542231a281b73eb793591d87d748f4ed4241` |

## Ficheros

- `host.txt`: salida literal de `tools/verify_odometry_reliability.sh host` (host PASS).
- `gate.txt`: salida literal de `./tools/gate.sh` (SUCCESS, RAM/Flash, sin warnings).
- `md5.txt`: salida literal de `md5sum` sobre `.pio/build/.../firmware.elf` y `firmware.bin`.
- `ANALYSIS.md`: contrato D21, tests host, gate y pendientes.
- `FINAL.md` (un nivel arriba): informe final de la consolidación de la feature.

## Notas

- Los SHA-256 se calcularon con `sha256sum` sobre los ficheros copiados sin editar
  desde la ejecución real; los MD5 ELF/BIN son los del build de ese gate.
- Review D21 `pass` con 3 findings `low` cerrados. **Pendiente**: captura nueva
  en pista con `frame=start_mark`/offset 0; D11/O3/F3/F2-B/F2-C/F2-E/F2-E2/D26–D29
  siguen FAIL o sin PASS.
