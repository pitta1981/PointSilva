# Task: rendere parametrici (e serializzati) i parametri di costruzione dell'octree

## Contesto

In `OocCloud.h` ci sono tre costanti compile-time che governano la forma
dell'octree, nessuna delle quali è giustificata da una derivazione documentata:

```cpp
static constexpr int INTERNAL_MAX = 8000;   // points kept at each internal node
static constexpr int LEAF_MAX     = 50000;  // max points in a leaf
static constexpr int MAX_LEVEL    = 10;     // safety depth cap
```

Sono numeri scelti empiricamente e mai motivati nel codice. Vanno trasformati in
parametri di build espliciti, scelti dall'utente, validati, e **scritti nel file
`.ooc`**, perché sono proprietà del dataset costruito, non del binario che lo
legge: un file costruito con `LEAF_MAX=20000` deve restare leggibile e
interpretabile correttamente anche da una build compilata con altri default.

## Cosa ho già verificato nel codice (non riverificare, ma non fidarti ciecamente: conferma se qualcosa non torna)

**1. `INTERNAL_MAX` NON influisce sulla dimensione totale dei dati punto.**
L'octree è flat/non-duplicante (`ICloudSource.h:67-70`, "Each point belongs to
EXACTLY ONE node"), quindi i byte di payload sono sempre `N × sizeof(Point3f)`
qualunque sia la ripartizione tra nodi interni e foglie. Non è un parametro di
compressione né di overhead di storage.

**2. Il numero di nodi — e quindi la dimensione dell'array `NodeDesc` — dipende
in pratica da `LEAF_MAX`, non da `INTERNAL_MAX`.**
In un albero realistico le foglie dominano: `nodi ≈ (8/7)·N/LEAF_MAX`.
Attenzione: `treeNodeBound()` (`OocCloud.cpp:149-185`) calcola invece un **upper
bound worst-case distribution-independent** basato su `INTERNAL_MAX`, usato per
pre-allocare l'array di nodi prima della fase parallela. Sono due cose diverse e
vanno tenute distinte: il bound serve alla correttezza dell'allocazione, la
stima serve al dimensionamento. Il commento in quel blocco spiega anche perché
una stima basata sulla distribuzione uniforme era sbagliata (dato clusterizzato
→ "Node count exceeded estimate") — non reintrodurre quell'errore.

**3. L'unico punto del codice dove `INTERNAL_MAX` produce un numero con
significato operativo è il preload di avvio.** In `LodManager.cpp:111-118`:

```
// Level 1: ≤8 nodes, ~64 k pts,  ~1 MB
// Level 2: ≤64,      ~512 k pts, ~8 MB   → instant with mmap page cache
preloadTopLevels(2);
```

`64 × 8000 = 512.000` punti = ~8 MB. Questa aritmetica è scritta lì ma **non è
mai collegata esplicitamente** alla costante in `OocCloud.h`: è ricostruibile
solo incrociando due file. Se qualcuno cambia `INTERNAL_MAX`, quei commenti
diventano silenziosamente falsi e il costo del preload cambia senza che nulla lo
segnali.

**4. C'è un conflitto reale, potenzialmente un bug, tra questo preload e il
budget interattivo.** `interactBudgetFor()` (`LodManager.cpp:75-80`) fa:

```cpp
return std::clamp<int64_t>(stillBudget / 10, 300'000, 1'000'000);
```

Su una macchina con poca RAM disponibile il budget interattivo scende al floor
di **300.000 punti**, mentre il preload garantito di livello 2 vale **512.000
punti**. Il solo set di nodi che il sistema si impegna a tenere caricato eccede
il budget di rendering durante il drag, prima di qualunque raffinamento. Va
verificato se questo rompe davvero l'invariante di copertura in modalità
interact (vedi `selectNodes()`, `LodManager.cpp:370+`) o se il selettore degrada
comunque in modo corretto. **Questa verifica è parte del task.**

## Obiettivo

### A. Trasformare le costanti in parametri di build

Introdurre una struct di parametri di costruzione, es.:

```cpp
struct OocBuildParams {
    uint32_t internalMax = ...;   // punti tenuti a ogni nodo interno
    uint32_t leafMax     = ...;   // tetto punti in una foglia
    uint32_t maxLevel    = ...;   // cap di profondità
};
```

passata a `OocCloud::build()` e `OocCloud::buildStreaming()`
(`OocCloud.h:47,56`) invece di leggere le costanti globali.

I default **non devono restare numeri nudi**: ogni default va accompagnato in
`OocCloud.h` da un commento che dichiara da quale vincolo deriva, nello stesso
stile del blocco già presente sopra `treeNodeBound()` (che è un buon esempio di
come si documenta un bound in questo codebase). In particolare per
`internalMax`, i due vincoli candidati che ho identificato sono:

- **(A) budget di preload allo startup:** `8^L × internalMax × 16 B ≤ budget_byte`, con `L=2`
- **(B) garanzia di copertura in interact mode:** `8^L × internalMax ≤ budget interattivo minimo` (300.000)

I due vincoli sono in conflitto con i valori attuali: (A) è soddisfatto da 8000,
(B) no (richiederebbe `internalMax ≲ 4687`). **Decidere quale dei due è
vincolante e motivarlo nel commento** — se (B) è una questione di correttezza
(l'invariante di copertura) e (A) solo di latenza percepita all'avvio, allora (B)
domina, ma verifica prima il punto 4 sopra prima di dare per scontato che (B)
sia davvero violato in pratica.

Alternativa da valutare e, se preferibile, proporre: derivare `internalMax` a
runtime dal budget invece di fissarlo, e usare il valore serializzato solo come
proprietà descrittiva del file.

### B. Serializzare i parametri nel file `.ooc`

`OocHeader` (`OocCloud.h:21-30`) è attualmente 48 byte:

```
magic(4) version(4) totalPoints(8) globalBmin(12) globalBmax(12) nodeCount(4) pad(4)
```

C'è solo 4 byte di padding, insufficiente per tre `uint32`. Serve quindi:

- bump di `OOC_VERSION` da 1 a 2;
- estensione dell'header con i tre campi (più eventuale padding per mantenere
  l'allineamento dei dati che seguono — **attenzione all'allineamento a 64 byte
  della sezione dati punto**, citato in `OocCloud.h:29`);
- percorso di lettura retrocompatibile: un file v1 non contiene i parametri, e
  va caricato assumendo i valori storici (8000/50000/10) — non i nuovi default,
  altrimenti si reinterpreta un file esistente con parametri sbagliati;
- rifiuto pulito (messaggio d'errore, non crash) di versioni future ignote.

Verifica quali code path leggono l'header e dipendono dalla sua dimensione
esatta — inclusi `mapFile()`, `load()`, `openOutput()` con il suo
`reserveBytes`, e il punto in cui l'header placeholder viene sovrascritto a fine
build streaming (`OocCloud.cpp` ~1380).

Verifica inoltre se qualcuno **legge** `INTERNAL_MAX`/`LEAF_MAX` a runtime dopo
il load (non solo in fase di build): da un grep sembra che l'uso a read-time sia
minimo/assente, ma confermalo — se esiste, deve passare a leggere il valore dal
file, non la costante compile-time.

### C. Esporre i parametri all'utente

I parametri vanno scelti al momento dell'import/conversione. Guarda come
`MainWindow` gestisce oggi il dialogo di conversione e la progress dialog, e
aggiungi i controlli lì, con:

- valori di default = quelli derivati al punto A;
- validazione dei range con messaggi che spiegano la conseguenza della scelta
  (non solo "valore non valido"): es. `leafMax` basso → più nodi → array
  `NodeDesc` più grande, `internalMax` alto → preload di avvio più pesante;
- vincolo di coerenza già assunto dal codice: `internalMax < leafMax` — è
  esplicitamente richiesto dal ragionamento di `treeNodeBound()` ("internal
  nodes have count > LEAF_MAX > INTERNAL_MAX, so the subsample always fills").
  Se questa relazione viene violata dall'utente, il bound di allocazione non
  vale più. Va imposta, non solo suggerita.

Esporre i parametri effettivi del file caricato in `formatDetails()`
(`OocCloud.h:78`), che è già il punto in cui il pannello metriche mostra le
specificità di formato.

## Vincoli

- Non rompere la lettura dei `.ooc` esistenti (v1).
- Non toccare gli altri backend (`CopcCloud`, `Potree1Cloud`, `Potree2Cloud`):
  l'interfaccia `ICloudSource` non deve acquisire concetti specifici di OOC1.
- Il bound di allocazione dei nodi deve restare distribution-independent: se
  `internalMax` diventa variabile, `treeNodeBound()` deve usare il valore
  effettivo del build, non la costante.
- La fase di build parallela usa bump allocator atomici su un array di nodi
  pre-dimensionato (`OocCloud.h:110-119`): se il bound cambia, verifica che il
  pre-dimensionamento resti corretto, altrimenti si riapre il bug "Node count
  exceeded estimate" citato nel commento.

## Deliverable

1. Le modifiche al codice di cui sopra.
2. In `OocCloud.h`, accanto ai default, la derivazione esplicita di ciascuno —
   la regola, non il numero.
3. Una risposta motivata alla domanda del punto 4: il conflitto preload
   (512k) vs floor del budget interattivo (300k) è un bug reale? Se sì,
   correggerlo o documentarlo esplicitamente come limite noto.
4. Se non riesci a determinare un vincolo difendibile per uno dei tre parametri,
   **dillo esplicitamente invece di inventare una formula plausibile**: un
   default dichiarato "empirico, non derivato, da tarare con misure" è
   preferibile a una giustificazione costruita a posteriori.
