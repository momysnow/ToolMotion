# Cartella macchina di ToolMotion

Una macchina vera è una cartella normale. Si importa da Libreria macchine → «Importa cartella macchina». L'app copia nei suoi dati solo i file elencati qui sotto (`<dati>/machines/<id>/`). Il resto della cartella (documenti, sorgenti, progetto CAD) resta dov'è e viene ignorato.

| File | Contenuto |
|---|---|
| `*.urdf` + mesh STL | Geometria e giunti, in unità SI come da standard URDF. Le mesh sono relative alla cartella. |
| `macchina.tmm` | Collegamento assi CNC ↔ giunti, mandrino, tavola, cambio utensile, corpi per le collisioni. TOML. |
| `controllo.tmc` | Come il controllo legge i programmi: un lettore di ToolMotion e le sue regole. TOML, facoltativo. |

Unità dei file nostri: mm, gradi, mm/min (°/min per i rotativi).

## macchina.tmm

```toml
formato = "toolmotion-macchina"
versione = 1
nome = "Centro verticale 3 assi"
costruttore = "Officina Esempio" # facoltativo
modello = "V-800"                # facoltativo
descrizione = "…"               # facoltativo
controllo = "Fanuc"             # Fanuc | Heidenhain TNC | Siemens Sinumerik | Haas NGC | Mazak Mazatrol | Okuma OSP | Fidia | Selca | Generico ISO
struttura = "vertical"          # vertical | horizontal | gantry | router
urdf = "macchina.urdf"

[riferimenti]
naso = "spindle_nose"           # corpo URDF del naso mandrino (riferimento della lunghezza utensile)
pezzo = "table_top"             # corpo URDF che porta il pezzo: la G54 proposta è la sua origine
piano = "table_plane"           # facoltativo, con un divisore sulla tavola: corpo URDF al centro della zona libera del
                                # piano tavola, per i programmi che non usano il divisore; si muove con la tavola

[assi]                          # X Y Z obbligatori, A B C se ci sono
X = { giunto = "x_axis", segno = -1, rapido = 25400 }
B = { giunto = "b_axis", segno = 1 }   # rapido omesso: dalla velocity dell'URDF

[mandrino]
giri_min = 0                    # facoltativo
giri_max = 8100
potenza = 22.4                  # kW, facoltativo
cono = "CT40"                   # SK30 SK40 SK50 BT30 BT40 BT50 CT40 CT50 HSK-A40 HSK-A63 HSK-A100 "CAPTO C6" "ER (pantografo)"

[cambio_utensile]               # facoltativo
tasche = 20
tempo = 4.2                     # s

[cambio_utensile.magazzino]     # facoltativo: il magazzino del modello, animato nel cambio utensile
giunto = "magazine_index"       # il giunto rotativo che gira il disco: a 0 il posto 1 è sul punto di presa
posto = "magazine_pocket"       # corpo (solo un sistema) figlio del disco: la posa del naso quando prende il posto 1
cambio = { Z = -110 }           # quote macchina del cambio (X, Y, Z): si raggiungono nell'ordine Z, Y, X
sfilo = 110                     # mm per sfilare il cono, salendo in Z
slitta = { giunto = "magazine_slide", corsa = 250 }   # facoltativa: accosta il disco al mandrino; con assiale = true sfila lei il cono
# braccio = { giro = "arm_swing", sfilo = "arm_lift", aggancio = 90, bicchiere = "pot_tilt", ribaltamento = 90 }
                                # al posto di slitta: braccio di scambio a doppia pinza (gradi), vedi sotto
utensili = "magazine_tools"     # facoltativo: il corpo con gli utensili generici, nascosto in simulazione

[tavola]                        # facoltativo
x = 660
y = 356
carico = 1361                   # kg

[collisioni]                    # facoltativo
utensile = ["spindle_head", "spindle_rotor"]
pezzo = ["table", "saddle", "base"]   # anche le parti fisse: basamento, carenatura
```

Regole verificate all'import:

- **Assi lineari.** La quota macchina vale `segno × giunto`, con il giunto in mm. +1 mm di quota deve spostare il naso di +1 mm lungo lo stesso asse rispetto al pezzo.
- **Corse.** Si leggono dai limiti dell'URDF. Un giunto `continuous` diventa un asse continuo.
- **Assi rotativi:**
  - un asse sulla testa ruota il naso attorno a +A, +B o +C;
  - un asse sulla tavola fa girare il pezzo attorno a −A, −B o −C (convenzione ISO);
  - il centro di rotazione si ricava dall'URDF per la G54 del setup.
- **Testa o tavola.** Un giunto deve muovere solo il naso oppure solo il pezzo.
- **Cinematiche gestite:** 3 assi, tavola A, tavola B, tavola A/C, tavola B/C, testa B con tavola C, testa A/C.
- **Magazzino.** Cambio senza braccio: il mandrino prende l'utensile da sé. Alle quote di `cambio`, con la slitta accostata (o ferma, se `assiale`), `posto` deve coincidere con `naso`, posizione e assi. Nella pausa del cambio gli assi vanno alle quote di `cambio`, il disco si accosta, il cono si sfila di `sfilo` (sale la Z, oppure con `assiale` si sposta la slitta), il disco gira per la via più corta e tutto torna indietro. Ogni utensile del programma sta nel posto con il suo numero T; se i numeri sono doppi o oltre le `tasche`, nell'ordine del programma. Il posto dell'utensile in lavoro resta vuoto. È solo nella vista: gli urti durante il cambio non si controllano. Senza questa tabella, nel cambio la testa sale e basta.
- **Braccio di scambio.** Con `braccio` il mandrino resta fermo alle quote di `cambio`. Il giunto `bicchiere` ribalta di `ribaltamento` gradi il posto in presa, `giro` porta il braccio di `aggancio` gradi sui due utensili, `sfilo` lo fa scendere della quota `sfilo` del magazzino, poi mezzo giro, risalita e ritorno. A bicchiere ribaltato il mezzo giro del braccio deve portare `posto` su `naso`, posizione e assi. L'utensile vecchio finisce nel posto del nuovo. Il bicchiere mobile è un corpo solo, figlio del disco: il disco va disegnato uguale a ogni posto, e il braccio uguale a sé stesso dopo mezzo giro.
- **Collisioni.** Ogni corpo di `utensile`, l'utensile e il portautensile si provano contro ogni corpo di `pezzo`; i corpi di `utensile` anche contro staffaggi e grezzo. Sui torni il grezzo è il pezzo com'è lavorato in quel momento, e lo provano anche stelo e portautensile (non la parte che taglia). Tra i corpi del pezzo vanno messe pure le parti che non portano il pezzo ma in cui l'utensile può entrare: basamento, carenatura, carri sotto la tavola. Due corpi che si toccano già con gli assi a zero (la testa sulle sue guide del basamento) non si controllano mai fra loro: utensile e portautensile contro quel corpo sì. Sul tornio con la contropunta in presa gli assi a zero si guardano con la contropunta già avanzata: se lì slitta X o carro Z la toccano, quell'urto non viene segnalato. Conta solo ciò che è in uno dei due gruppi: una porta o un magazzino fuori dai gruppi si attraversano senza avvisi.

### Torni

Con `tipo = "tornio"` (il predefinito è `"fresa"`) cambiano queste parti; il resto è uguale.

```toml
tipo = "tornio"
struttura = "lathe-flat"        # lathe-flat | lathe-slant | lathe-vertical

[riferimenti]
naso = "tool_tip"               # la punta dell'utensile in posizione di lavoro
pezzo = "spindle_face"          # un corpo che gira con il mandrino, con l'origine sul suo asse: lo zero pezzo proposto

[assi]                          # solo X e Z
X = { giunto = "x_axis", segno = -1 }
Z = { giunto = "z_axis", segno = 1 }

[mandrino]
giunto = "spindle"              # il giunto che fa girare il pezzo
giri_max = 4000
potenza = 11                    # kW, facoltativo

[torretta]                      # al posto di cono, [cambio_utensile] e [tavola]
posizioni = 4
tempo = 1.5                     # s
attacco_assiale = "axial_mount" # facoltativo: la faccia della stazione in lavoro, dove si fissano i portautensili
giunto = "toolpost_index"       # facoltativo: il giunto rotativo che gira la torretta

[autocentrante]                 # facoltativo
griffe = "jaws"                 # facoltativo: il corpo dell'URDF con le griffe del modello
numero = 3                      # griffe (2..8)
diametro = 250                  # mm, dell'autocentrante
altezza = 50                    # mm, dalla faccia dell'autocentrante a quella delle griffe

[contropunta]                   # facoltativa
giunto = "tailstock"            # prismatico, con i limiti: porta la contropunta lungo il bancale
canotto = "quill"               # prismatico, con i limiti: fa uscire il canotto
punta = "quill_tip"             # corpo sulla punta del centro
```

Regole verificate all'import:

- **Direzioni.** X e Z sono le direzioni dei loro giunti, quindi l'URDF resta com'è (anche con il bancale inclinato). Devono essere perpendicolari, e Z parallelo all'asse del mandrino.
- **Segni.** +X allontana la punta dall'asse del mandrino, +Z la allontana dall'autocentrante.
- **Quota X.** La quota macchina X è la posizione vera della slitta, sul raggio. Nel programma la X è sul diametro (vedi sotto).
- **Riferimenti.** L'origine di `pezzo` sta sull'asse del mandrino e la punta `naso` è alla sua altezza.
- **Contropunta.** Si mette in presa dal setup («Contropunta in presa»): la punta del centro va sulla faccia libera della barra, con il canotto a metà corsa; se la contropunta non ci arriva, va a fine corsa e il canotto fa il resto. Se nemmeno così ci arriva è una segnalazione delle corse. Mettere `tailstock` e `quill` tra i corpi del pezzo in `[collisioni]`.
- **Portautensili.** `attacco_assiale` è un corpo dell'URDF nel centro della faccia della stazione in lavoro; deve muoversi con la punta `naso`. Il programma disegna da sé un portautensile per tipo d'utensile, fissato a quella faccia: esterno (blocco che stringe lo stelo quadro di tornire, gole e filetti), interno (blocco assiale di bareni e di punte e frese ferme, 60 mm lungo Z attorno al punto, 15 mm attorno all'utensile), motorizzato (blocco e motore, assiale o radiale, per punte e frese a mandrino fermo). Fa parte dell'utensile anche nel controllo degli urti. Un utensile più lungo del posto fra la punta e il suo blocco tiene la torretta più lontana dal pezzo, nella vista e negli urti: un bareno finisce al più sul dorso del blocco, una punta comincia dove finisce la sua sporgenza. Il punto va quindi verso il davanti della torretta: a più di 85 mm dietro la punta vale come se mancasse per la distanza della torretta. Su un tornio verticale è il centro della sede in fondo allo slittone, 60 mm lungo Z, dove finiscono anche gli steli esterni. Senza, gli utensili restano senza sostegno.
- **Torretta.** `giunto` è un giunto rotativo dell'URDF che gira la torretta e non deve portare la punta `naso`: a 0 è in lavoro la stazione 1, ogni stazione è a 360°/`posizioni` dalla precedente. La T del programma (`T0505`: stazione 5) la porta alla sua stazione, e nella pausa del cambio utensile gira per la via più corta; vista e controllo degli urti usano lo stesso angolo. Con la macchina in vista ogni utensile del programma sta sulla sua stazione e gira con la torretta.
- **Autocentrante.** L'app disegna le sue griffe a gradini, chiuse sul diametro di presa del setup (la barra, se non lo si cambia), oppure quelle importate come modelli «Griffa» (una sola griffa si ripete `numero` volte). Quando la presa le porterebbe fuori dall'autocentrante (oltre Ø100 su un Ø250) le griffe a gradini si montano rovesciate: gradino alto fuori, quelli bassi verso l'asse sotto la barra. Le griffe del modello (`griffe`) allora si nascondono. In quel corpo vanno solo le griffe a gradini: le griffe di base nelle cave dell'autocentrante stanno nel corpo del mandrino, così le cave restano piene (fa eccezione il tornio verticale: le sue griffe di base sono alte e seguono la presa, quindi stanno in `griffe`). Se il mandrino è in `[collisioni]` contano come ingombro, ma il controllo le vede nelle posizioni in cui sono modellate, non come l'anello che spazzano girando. Griffe e staffaggi girano con il pezzo: urti con utensile, portautensile e torretta.
- **Torni verticali.** `struttura = "lathe-vertical"`: Z è l'asse del mandrino in verticale, gli utensili scendono dal carro (slittone).
- **Asse C.** `C = { giunto = "...", segno = ... }` nelle `[assi]`, sullo stesso giunto del `[mandrino]`: il mandrino fermo in posizione per gli utensili motorizzati. C è l'angolo dell'utensile attorno al pezzo visto dalla contropunta (il segno si verifica all'import, come per le tavole rotanti delle frese).
- **Senza URDF.** Un tornio senza modello (come «Tornio senza modello» tra le macchine di base) ha solo assi X, Z ed eventualmente C, con le corse nel file e una `g54` = faccia delle griffe: si vedono griffe e utensile, senza macchina.

Lettura dei programmi su un tornio (ISO Fanuc e Haas, codici del sistema A):

- X sul diametro, U e W incrementali; piano ZX; `T0101` = posto 1 con il correttore 1, il cambio avviene alla T. Avvisi: una stazione oltre le `posizioni` della torretta, e la stessa stazione chiamata con due utensili diversi nei commenti (si simula il primo).
- `G96`/`G97` velocità di taglio costante o giri, `G50 S` giri massimi (senza, il massimo del mandrino); `G98`/`G99` avanzamento al minuto o al giro (all'accensione al giro).
- Cicli: `G90`, `G92`, `G94` semplici; `G32` e `G76` filettatura; `G71`, `G72`, `G73` sgrossatura di un profilo e `G70` finitura; `G74`, `G75` a tratti. Su due blocchi (Fanuc) o su uno (Haas: `D`, `I`, `K`).
- Asse C (macchina con C): la C posiziona il mandrino; `M154`/`M155` inseriscono e tolgono l'asse C, `M133`/`M134`/`M135` l'utensile motorizzato, `M19` orienta il mandrino. Da un `M154`, `M133`, `M19` o da una C il mandrino è fermo e punte e frese lavorano motorizzate; `M3`/`M4` tornano alla tornitura. `G112`/`G113` (Haas) e `G12.1`/`G13.1` (Fanuc): interpolazione polare, X Y (o X C) sono la punta nel pezzo sul piano della faccia, con X sul diametro. Nei cicli di foratura un blocco con la sola C fa il foro nella nuova posizione (C in rapido). Fori radiali, lungo X alla Z e alla C dove si trova l'utensile, con X il fondo: Fanuc `G87` (a tratti con Q), `G88`, `G89` con R distanza dal livello iniziale; Haas `G241`–`G249`, `G195`/`G196` con R quota sul diametro. A mandrino fermo il piano `G19` vuol dire utensile radiale.
- Non ancora: compensazione del raggio di punta `G41`/`G42` (resta il percorso programmato), smussi e raccordi scritti sul `G1`, sgrossatura delle tasche (tipo II), codici dei sistemi B e C (`G90`/`G91` assoluto e incrementale), programmi Siemens, Okuma e Mazak da tornio.

Simulazione su un tornio (sempre in 3D, con il grezzo asportato):
- Barra: cilindro attorno a Z dal commento del programma (`GREZZO D50 L80`, `STOCK Ø50 L80`), altrimenti dal raggio massimo delle lavorazioni; faccia a Z +1 (il sovrametallo da sfacciare). Il riferimento `pezzo` è la faccia delle griffe: la barra vi entra al più 20 mm e le griffe restano 25 mm prima dell'ultima lavorazione (lo spazio per torretta e portautensile). Il programma parte con l'utensile allo zero macchina.
- Utensili dal commento: inserti ISO (`CNMG 120408` → rombo 80°, raggio di punta 0,8), sgrossatori e finitori (tornitura esterna), bareni (interna), gole e troncatori (larghezza da `3MM`, `W3`), filettatori 60°. Punte e frese restano utensili assiali sull'asse del mandrino.
- Punto programmato: la punta immaginaria dell'inserto (il centro del raggio di punta è a r, r dal punto); per gole e troncatori lo spigolo verso il mandrino (−Z).
- Ogni passata asporta la rivoluzione dell'area spazzata dalla sagoma dell'inserto; i rapidi dentro il pezzo sono collisioni.
- Stelo, portautensile e torretta contro il pezzo: vale il profilo dopo la passata in corso (al più 8 mm), ristretto di 0,3 mm. Troncato, il pezzo cade. Dove ha lavorato un utensile motorizzato tutto l'anello attorno alla cava conta come vuoto: lì un urto può non vedersi. La punta sta sempre su `naso`, quindi torretta e slittone restano alla distanza del modello anche con un utensile più lungo; solo bareni e utensili che girano, se la macchina ha `attacco_assiale`, li allontanano di quanto sporgono in più; senza `attacco_assiale` con quegli utensili torretta e slittone contro il pezzo non si provano, e l'esito lo dice. Con gli utensili esterni sul tornio verticale di base lo slittone, 42 mm sopra la punta, tocca la faccia oltre quella profondità.
- A mandrino fermo (asse C) punte e frese tagliano come su una fresa, con il pezzo girato di C: assiali sulla faccia, radiali (piano G19 e cicli radiali) lungo X verso l'asse. Sul tornio la lunghezza di punte e frese non si somma alle quote: il correttore della torretta misura già la punta.
- Non ancora: il filetto a elica (si vedono anelli al passo giusto), gli utensili fermi sulla torretta nel controllo degli urti (e tutti con la punta sul naso, senza i correttori di ognuno), il centro della contropunta nella barra, interpolazione cilindrica `G107` (fresature sul cilindro), contromandrino.

## controllo.tmc

```toml
formato = "toolmotion-controllo"
versione = 1
linguaggio = "haas"                  # auto | fanuc | haas | okuma | mazak | siemens | heidenhain | heidenhain-iso | generic
quote_senza_punto = "unita-minime"   # mm (X100 = 100 mm) | unita-minime (X100 = 0,1 mm)
compensazione_raggio = "automatica"  # automatica | sul-contorno | centro-utensile
assi_rotativi = "programma"          # programma (TCP con G43.4/G234/M128/TRAORI) | tcp | assi
```

Il linguaggio scelto a mano nel setup prevale su quello del file. Una chiave sconosciuta in uno dei due file è un errore, così un nome scritto male non passa inosservato.
