---
id: ADR-0003
title: Persistencia del mapa y la trayectoria en flash interna
status: accepted
date: 2026-11-20
deciders: [robotaleh]
supersedes: null
superseded_by: null
related: [robotracer_map]
---

# ADR-0003 — Persistencia del mapa y la trayectoria en flash interna

## Contexto

El Robotracer explora una pista y debe reutilizar el mapa en una sesión posterior, incluso después de apagar el robot y perder la SRAM externa. El STM32F405 no tiene EEPROM dedicada; la flash interna se usa como EEPROM emulada. La EEPROM histórica de DragonBot2 no tenía checksum ni versión, y un guardado bloquea la flash durante un tiempo que impide hacerlo con el robot en movimiento.

## Decisión

- Persistir el **mapa de sectores** en el **sector flash 11** (`0x080E0000`, 128 KB).
- Persistir la **trayectoria densa `x/y/θ` y las anclas** en el **sector flash 10** (`0x080C0000`, 128 KB), independiente del mapa de sectores.
- La cabecera persistente incluye **versión de formato**, **checksum** y **huella de calibración** (`wheel_scale`, `wheel_separation`). Un mapa con huella incompatible o checksum inválido se rechaza.
- El guardado se hace **con el robot parado** (estado `SAVE_MAP`), nunca desde la ISR ni en movimiento.
- `RUN` carga el mapa y se bloquea si no hay un mapa válido. No se guarda una lista de cruces: solo el flag por sector.
- La interfaz de volcado de trayectoria queda preparada; el volcado desde menú no se conecta en esta primera versión.

## Alternativas consideradas

- **Solo SRAM**: rechazado porque no sobrevive a un corte de alimentación.
- **EEPROM externa/SD**: rechazado por hardware y coste; la flash interna es suficiente.
- **Guardar el mapa sin checksum ni versión**: rechazado; impide detectar corrupción y evolución de formato.
- **Guardar desde la ISR o en movimiento**: rechazado por el bloqueo de flash y el riesgo de corrupción.

## Consecuencias

- El mapa y la trayectoria sobreviven a un apagado completo.
- Cambiar el formato obliga a subir la versión y migrar o invalidar mapas antiguos.
- La calibración de geometría forma parte de la validez del mapa; recalibrar puede invalidarlo.
- El guardado introduce una parada controlada y un tiempo de bloqueo aceptable solo con el robot detenido.

## Enlaces

- `.work/features/robotracer_map/DESIGN.md` (documento legado) §2.5 y §6.
- `src/robotracer_map.c`, `src/eeprom.c`, `include/robotracer_map.h`.
