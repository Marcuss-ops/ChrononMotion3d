# Certificare fingerprint e cache pre-bake

Stato: OPEN — remediation non implementata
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
- [ ] Test di invalidazione, equivalenza, concorrenza e limiti verdi; benchmark riproducibile e manifesto coerente.
- [ ] Allegare SHA, comandi e log; aggiornare stato soltanto con evidenza.

## Rollback
Revert con nuovo commit in caso di regressione; non riscrivere main né disabilitare gate.
