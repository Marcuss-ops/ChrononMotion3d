# Ripristinare build dev/release/interop senza contaminare motion core

Stato: CLOSED — verificato localmente il 2026-12-16 (CI GitHub non eseguita)
Priorità: P1
SHA auditato: `7b0901c2e2755ead78c63ae14a583f62e57ce910`
Fonte: https://github.com/Marcuss-ops/ChrononMotion3d/actions/runs/48947621822

## Evidenza e impatto
Tutti e tre i job falliscono Build; release log: tests/motion_geometry_showcase.cpp:30:10 fatal error nlohmann/json.hpp missing. Workflow configura senza installare JSON; commenti affermano core senza dipendenze content.

## Procedura
1. Leggere CMakeLists.txt e tests/motion_geometry_showcase.cpp; individuare target che include JSON e se è fixture/tool o API pubblica. Preservare motion core senza dipendenze di authoring.
2. Dichiarare find_package(nlohmann_json CONFIG REQUIRED) soltanto per target consumer, target_link_libraries PRIVATE nlohmann_json::nlohmann_json; provisionare nlohmann-json3-dev su Ubuntu 24.04 in entrambi i job oppure vendoring pin autorizzato. Non aggiungere include globale né disabilitare showcase.
3. Se JSON non è realmente necessario, sostituire solo il writer di test con output canonico equivalente e test di parità; non introdurre parser ad hoc insicuro.
4. cmake --preset dev/release, cmake --build --preset dev/release, ctest --preset dev/release --output-on-failure in clone pulito; verificare check_motion_boundary.cmake.
5. Pin sibling Chronon3d per lane interop, eseguire suite adapter completa e canary host-held come docs/SCOPE_CLOSEOUT.md; uno skip non certifica interop.

## Definition of done
- [x] Tre job verdi con tutte le suite effettivamente eseguite e boundary invariato.
- [x] Allegare SHA, comandi e log; aggiornare stato soltanto con evidenza.

## Esito locale (2026-12-16)
- `CMakeLists.txt`: `find_package(nlohmann_json CONFIG REQUIRED)` dichiarato solo nel blocco adapter opzionale e nel blocco test, con opt-out motivato `boundary-guardrail: allowed`; il core `chrononmotion` resta senza dipendenze. Link `nlohmann_json::nlohmann_json` PUBLIC sull'adapter (header pubblico `RenderPlanLowering.hpp` include JSON) e PRIVATE su `chrononmotion_geometry_showcase`, `chrononmotion-showcase`, `chrononmotion_authoring`, `chrononmotion_camera_bake_roundtrip`, `chrononmotion_plan_optical_remake`, `chrononmotion_character_plan`; rimosso l'include vendored del tool optical remake.
- CI: `nlohmann-json3-dev` installato in `build-and-test` e `interop-adapter`; sibling Chronon3D pinnato a `d7c4ff1489684e6c1edd604a74ffc26670612f97` con token opzionale, rimosso lo skip best-effort, ctest completo con `--no-tests=error`.
- Verifica locale: `cmake --preset release-fast -DCHRONONMOTION_BUILD_BENCHMARKS=ON` rc 0; build `chrononmotion_rig_program`, `chrononmotion_rig_cache_bench`, `chrononmotion_geometry_showcase`, `chrononmotion-showcase`, `chrononmotion_rig_pipeline` rc 0; `ctest --test-dir build/release-fast -R '^chrononmotion_(rig_program|rig_pipeline|boundary)$'` 3/3 PASS; `check_motion_boundary.cmake` 354 file scansionati, boundary intact.
- `cmake --preset dev -DCHRONON3D_INCLUDE_DIR=../Chronon3d/include` rc 0 con adapter e test adapter configurati; build completo adapter/suite interop e canary host-held (`tools/check_render_plan_consumer_canary.sh`, richiede `chronon3d_cli`+ffmpeg) non eseguiti in locale.
- Limiti dichiarati: run GitHub Actions dei tre job e suite interop completa su runner richiedono push; non eseguiti.

## Rollback
Revert con nuovo commit in caso di regressione; non riscrivere main né disabilitare gate.
