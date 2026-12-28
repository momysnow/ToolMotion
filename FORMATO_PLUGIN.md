# Plugin di ToolMotion

Un plugin insegna all'app a leggere gli utensili di un altro programma, porta altre macchine, o tutte e due le cose. È una cartella con un file `plugin.json` che lo descrive e:

- per gli utensili, un programma, scritto in qualsiasi linguaggio, che riceve un file e scrive gli utensili in JSON;
- per le macchine, una cartella `machines/` (vedi [Macchine](#macchine)).

Un esempio completo è in [`esempi/plugin-csv`](esempi/plugin-csv); vuole Python 3 (su Windows parte da `importa.cmd`).

## Installare

Libreria utensili → Importa → «Cartella dei plugin» apre `<dati>/plugins/`. Copia lì la cartella del plugin e riapri il menu Importa: la voce c'è, senza riavviare l'app.

> Un plugin è un programma che gira con i tuoi permessi: installa solo quelli di cui ti fidi. L'app non ne avvia nessuno da sola. Aprendo il menu legge solo `plugin.json`; il programma parte quando scegli la voce e un file.

## plugin.json

```json
{
  "format": "toolmotion-plugin",
  "version": 1,
  "name": "Tabella CSV",
  "description": "Una fresa per riga",
  "toolImport": { "extensions": ["csv"], "program": "importa" }
}
```

| Campo | Significato |
|---|---|
| `name`, `description` | La voce nel menu Importa e la riga sotto (`description` è facoltativa) |
| `toolImport.extensions` | Le estensioni dei file che si possono scegliere |
| `toolImport.program` | Il programma, dentro la cartella del plugin: niente percorsi assoluti né `..`. Su Windows l'app cerca prima `importa.exe`, poi `importa.cmd` |

Su macOS e Linux il programma deve essere eseguibile (`chmod +x`); uno script comincia con la riga `#!`.

`toolImport` manca in un plugin di sole macchine.

## Macchine

Ogni cartella dentro `machines/` è una macchina nel formato di [`FORMATO_MACCHINA.md`](FORMATO_MACCHINA.md), con il modello. All'avvio l'app le mostra nella libreria macchine, in una libreria con il nome del plugin: si usano e si copiano, non si modificano. Il nome della cartella identifica la macchina nei programmi salvati: non cambiarlo. Può avere lettere senza accento, cifre, `-` e `_` (al più 80 caratteri) e non può essere quello di una macchina di base. Una macchina che non si legge non compare, e il motivo va sull'uscita degli errori dell'app.

## Il programma

L'app lo avvia così, nella cartella del plugin:

```
importa <percorso completo del file scelto>
```

- **Se riesce** finisce con 0 e scrive in uscita, in UTF-8, `{ "tools": [ … ], "warnings": [ … ] }`. Dopo l'importazione l'app mostra il primo avviso (sono facoltativi) e quanti altri ce ne sono.
- **Se fallisce** finisce con un numero diverso da 0; quello che ha scritto sull'uscita degli errori, in UTF-8, è il messaggio per l'utente: su una riga e al massimo 400 caratteri.
- Ha 20 secondi e 16 MB di uscita; oltre, l'app ferma lui e i programmi che ha avviato, e non importa niente. Al massimo 5000 utensili.

## Un utensile

Lunghezze in mm, angoli in gradi, avanzamenti in mm/min. Sono gli stessi campi della libreria esportata in JSON: per vedere un esempio di un tipo, esporta una libreria che ne ha uno.

| Campo | Significato |
|---|---|
| `name` | Nome |
| `type` | `end-mill`, `ball-mill`, `bull-nose`, `face-mill`, `drill`, `chamfer-mill`, `t-slot`, `lollipop`… |
| `diameter`, `cornerRadius`, `shankDiameter` | Diametro, raggio di punta (0 se vivo), diametro del gambo |
| `cuttingLength`, `shoulderLength`, `overallLength` | Tagliente, parte utile fino al gambo, lunghezza totale |
| `stickout` | Sporgenza dal portautensile |
| `flutes` | Numero di taglienti |
| `tipAngle`, `neckDiameter` | Angolo di punta (punte e smussatori), diametro del collo (frese a T e lollipop) |
| `presets` | Almeno uno: `name`, `spindle` (giri/min), `feed`, `plungeFeed`, `coolant` (`off`, `flood`, `mist`, `air`, `tool`, `air-tool`, `suction`, `flood-mist`, `flood-tool`) |
| `holderId` | Facoltativo, uno fra `none`, `er16-sk40`, `er25-sk40`, `er32-sk40`, `er40-sk40`, `shrink-6-hsk63`, `shrink-12-hsk63`, `shrink-20-hsk63`, `weldon-20-sk40`, `arbor-22-sk40`; se manca lo sceglie l'app dal gambo |
| `description`, `vendor`, `productId`, `productUrl` | Facoltativi |

Un campo facoltativo che non serve si toglie: non si scrive `null`. Le misure devono stare insieme:

- tagliente ≤ parte utile ≤ lunghezza totale, e tagliente ≤ sporgenza ≤ lunghezza totale;
- `cornerRadius` metà del diametro per `ball-mill` e `lollipop`, minore per `bull-nose`, 0 per `end-mill`, `face-mill`, `drill` e `chamfer-mill`;
- `lollipop`: `cuttingLength` uguale al diametro; `t-slot` e `lollipop`: `neckDiameter` minore del diametro;
- `tipAngle` da 60 a 175, `flutes` intero da 1 a 100, nome di al massimo 120 caratteri.

Gli utensili da tornio (`turning`, `boring`, `grooving`, `threading`) vogliono anche `insert`, l'inserto: per i suoi campi esporta la libreria con una copia di un utensile di base del tornio.

Gli utensili vanno nella libreria aperta, con il primo numero libero; id e numero li assegna l'app. Una misura che manca o non è possibile non viene inventata: l'app rifiuta tutto il file e dice quale utensile non va.
