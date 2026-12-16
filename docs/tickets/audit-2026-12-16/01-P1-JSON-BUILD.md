# Ripristinare build dev/release/interop senza contaminare motion core

Stato: OPEN — remediation non implementata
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
- [ ] Tre job verdi con tutte le suite effettivamente eseguite e boundary invariato.
- [ ] Allegare SHA, comandi e log; aggiornare stato soltanto con evidenza.

## Rollback
Revert con nuovo commit in caso di regressione; non riscrivere main né disabilitare gate.
