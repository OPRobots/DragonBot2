# .work — Convención de source_code

Este proyecto usa la convención global de OpenCode para documentar features, bugs y decisiones. Las plantillas **no** viven aquí: se generan desde la skill global `project-docs`.

`.work/` es el workspace de trabajo y se versiona con el código. Solo la evidencia grande o binaria se ignora o va a Git LFS.

## Reglas

- Este directorio es la **raíz del proyecto**: contiene `.work/` y es donde se abre OpenCode.
- Feature viva: `.work/features/<slug>/` con `ROADMAP.md` y `PROGRESS.md`.
- Refactor: `.work/features/<slug>/` con `type: refactor` en el ROADMAP.
- Bug importante: `.work/bugs/YYYY-MM-DD-<slug>/` con `DEBUG.md`.
- ADR de proyecto: `.work/adr/ADR-NNNN-<slug>.md` (solo decisiones transversales).
- Evidencia: `.work/features/<feature>/evidence/YYYY-MM-DD-<qué>.<ext>`.
- Revisiones de feature: `.work/features/<feature>/reviews/YYYY-MM-DD-F<N>.md` y `YYYY-MM-DD-final.md`.
- Revisiones de bug: `.work/bugs/<carpeta>/reviews/YYYY-MM-DD.md`.
- Índice: `.work/INDEX.md` (ordenado por `updated`).

## Git

- Base branch: `main` (cámbialo si el proyecto usa `master`, `develop` o una release).
- Rama por item: `feat/<slug>`, `fix/<slug>`, `refactor/<slug>`.
- El primer `/phase`, `/debug` o `/improve` crea la rama y arrastra los `.work/` pendientes.
- Cada fase se commitea en la rama; el review compara el working tree con `base` (`git diff <base>`) e incluye los untracked.
- No empieces una fase con código sin commitear.
- Tras un merge, regenera `.work/INDEX.md` y `.work/adr/README.md`; no resuelvas esos conflictos a mano.

## Gate del proyecto

```bash
./tools/gate.sh
```

Tests rápidos: no hay suite de unit tests; la evidencia es compilación + banco/pista/log.

El arquitecto no ejecuta el gate; lo ejecutan `/phase` y `/review`, salvo petición explícita del usuario.

## Tiers

- T0 pequeño: 1–2 ficheros, sin `.work/` ni rama.
- T1 medio: `ROADMAP.md` corto + `PROGRESS.md`; rama de trabajo.
- T2 grande: ROADMAP + PROGRESS + ADRs + evidencia + reviews; rama de trabajo.
- Bug importante: `DEBUG.md` + evidencia; rama `fix/<slug>`.
- Refactor multi-paso: tests de caracterización; rama `refactor/<slug>`.

## Crear artefactos

```bash
python3 ~/.config/opencode/skills/project-docs/scripts/workspace.py feature <slug> "Título"
python3 ~/.config/opencode/skills/project-docs/scripts/workspace.py refactor <slug> "Título"
python3 ~/.config/opencode/skills/project-docs/scripts/workspace.py bug <slug> "Título"
python3 ~/.config/opencode/skills/project-docs/scripts/workspace.py adr <slug> "Título"
python3 ~/.config/opencode/skills/project-docs/scripts/workspace.py review <feature> "Fase 1" --phase F1
python3 ~/.config/opencode/skills/project-docs/scripts/workspace.py review <feature> "Cierre" --phase final
python3 ~/.config/opencode/skills/project-docs/scripts/workspace.py index
```

Los ADRs transversales se crean en la rama base; las decisiones locales se quedan
en el ROADMAP.

## Rama de trabajo

```bash
~/.config/opencode/skills/git-workflow/scripts/start-work.sh --type feature --slug <slug>
~/.config/opencode/skills/git-workflow/scripts/start-work.sh --type bug --slug <slug>
~/.config/opencode/skills/git-workflow/scripts/start-work.sh --type refactor --slug <slug>
```

Creado: 2026-11-20.
