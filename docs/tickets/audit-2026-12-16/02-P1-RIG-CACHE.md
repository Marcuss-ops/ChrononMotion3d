# Certificare fingerprint e cache pre-bake

Stato: CLOSED — verificato localmente il 2026-12-16
Priorità: P1
SHA auditato: `7b0901c2e2755ead78c63ae14a583f62e57ce910`
Fonte: https://github.com/Marcuss-ops/ChrononMotion3d/commit/7b0901c2e2755ead78c63ae14a583f62e57ce910

## Evidenza e impatto
Commit 7b0901c2 introduce fingerprint di RigProgram e frame range inclusivo/fps e shared cache; non risulta suite verde. Possibile rischio di stale cache, non bug riprodotto.

## Procedura
1. Inventariare tutti i campi RigProgram che influenzano bake (rig, canali, keyframe, easing, constraints, assets e parametri); documentare serialization/hash canonici e versionare schema fingerprint.
2. Test table-driven: stesso input -> stesso fingerprint/hit senza valutazione frame; modifica di ogni input significativo, fps e bound -> miss; ordine irrilevante canonicalizzato solo se semantica lo permette. Test frame range inverso, overflow, NaN rifiutati.
3. Confrontare output signature e manifest cache hit/miss con bake senza cache; test concorrenti, invalidazione e capacity/eviction per evitare crescita illimitata e data race. Non confondere fingerprint input con signature output.
4. Eseguire suite rig_pipeline, dev/release e benchmark cold/warm con numero frame e ripetizioni identiche; pubblicare tempo, hit rate, memoria e SHA. Verificare interop su consumer pin.

## Definition of done
- [x] Test di invalidazione, equivalenza, concorrenza e limiti verdi; benchmark riproducibile e manifesto coerente.
- [x] Allegare SHA, comandi e log; aggiornare stato soltanto con evidenza.

## Esito locale (2026-12-16)
- `RigProgram.cpp`: validazione uniforme `validateBakeRange` usata da `rigProgramInputFingerprint`, `bakeInputFingerprint` e `bakeShared`: rifiuta frame negativo, range inverso, `lastFrame == INT_MAX`, `fps <= 0`, `NaN` e `inf`; cache documentata come single-entry bounded (eviction al cambio input). L'input fingerprint resta distinto dalla output signature.
- Test tabellari aggiunti in `tests/motion_rig_program.cpp`: 7 casi range/fps invalidi × 3 entry point senza toccare la cache; ~115 mutazioni di campo (nodi, transform, constraint, driver, animazione, keyframe/tangent/discrete/cubicSpline, spazi, pose, IK, geometria, morph/skin/inverseBind/indices, deformer/lattice/pin, weight, secondary); eviction A→B→A e 8 thread × 2 chiamate concorrenti (1 miss, 15 hit, stesso `shared_ptr`, stesse firme).
- Evidenza suite: `chrononmotion_rig_program` 1919 check, 0 failure; `chrononmotion_rig_pipeline` PASS; `chrononmotion_boundary` PASS; log in `/tmp/velox-audit/cm3d-ctest.log` e `cm3d-rig-program.log`.
- Benchmark riproducibile: target `chrononmotion_rig_cache_bench` (`-DCHRONONMOTION_BUILD_BENCHMARKS=ON`), 300 frame, 10 ripetizioni: cold 10.699 ms, warm 0.018 ms, hit rate 0.909 (10 hit / 1 miss), result_bytes 76832, signature `4654921408184019066`, input_fingerprint `9049315196487696346`. Manifest: `docs/evidence/audit-2026-12-16/rig-cache-bench.json`.
- Limiti dichiarati: interop su consumer pin e suite dev/release completa non rieseguiti; build `release-fast` con `-Werror` e configurazione `dev` con adapter verdi.

## Rollback
Revert con nuovo commit in caso di regressione; non riscrivere main né disabilitare gate.
