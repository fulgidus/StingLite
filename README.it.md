<div align="center">

# StingLite

**Un cugino piccolo ed economico di [EFF Rayhunter](https://github.com/EFForg/rayhunter) su ESP32-S3: LTE
passivo, con le priorità broadcast dei SIB che rendono visibile un downgrade verso il 2G.**

<sub>Fork di [NoModem](https://github.com/jonathanmuller/NoModem): il modem e lo scanner di celle sono di
upstream; questo fork aggiunge la decodifica delle priorità SIB3/5/6/7 allo scanner. AGPL-3.0-or-later, come
upstream.</sub>

</div>

> **English:** [README.md](README.md)

## In un minuto

Un ESP32-S3 di solito fa Wi-Fi e Bluetooth. [NoModem](https://github.com/jonathanmuller/NoModem) usa la sua radio
come **telefono LTE**: il Wi-Fi diventa un software-defined radio (SDR), lo stack LTE gira sul chip, una SoftSIM
prende il posto della SIM fisica. Risultato: una normale interfaccia di rete ESP-IDF — `getaddrinfo()`, UDP e
TCP come su Wi-Fi. Tutto upstream, non è cambiato in questo fork.

StingLite è il fork "piccolo e leggero" di quel lavoro. L'obiettivo è diverso da Rayhunter: niente caccia
attiva né UI da hotspot, ma un **osservatore passivo** che riceve le broadcast LTE e mostra quello che vede.

## Cosa aggiunge questo fork: le priorità broadcast dei SIB

Lo scanner di celle di upstream legge SIB1 (PLMN, TAC, identità di cella). Questo fork decodifica anche le
priorità di cella broadcast in **SIB3** (frequenza di servizio), **SIB5** (vicini LTE inter-frequenza), **SIB6**
e **SIB7** (vicini legacy 3G/2G): sono gli stessi valori che un IMSI catcher sfrutta quando spinge un telefono
sul 2G. Si leggono dalla broadcast (niente SIM, niente attach) e vengono stampati con la scan:

```
   MHz   band  PCI  type  width   ports  signal (dB, relative)  SNR (dB)  details
  2140.0    1   37  FDD   10 MHz      2                  -47.8       9.6  PLMN 001/01 TAC 4321 cell 26113 | prio lte 5 legacy 7 (prefers legacy)
```

Il tag tra parentesi è il verdetto: `prefers legacy` quando la priorità legacy è più alta di quella LTE
(indicatore del downgrade 2G), `legacy only` quando sono pubblicizzati solo vicini legacy senza priorità LTE,
`none` altrimenti. La regola è una funzione sola, `scan_verdict.c`, testata sull'host.
Ogni cella ha anche una riga JSON con `"lte_prio"`, `"legacy_prio"` e `"downgrade"`. Il messaggio SI
viene percorso entry per entry (`esp_sdr_si_scan`), quindi il consueto bundle SIB2 + SIB3 nello stesso
messaggio dà comunque SIB3, e ogni entry SI ha il proprio periodo e la propria finestra (SIB5 sta spesso
in una finestra successiva).

Una cella forte (sync CRS sicuro) prende il MIB al primo frame; una debole (`no MIB (weak?)`) lo legge su
più frame e lo conferma solo quando due frame concordano sull'identità della cella (larghezza, porte,
PHICH; l'SFN è quello del frame che chiude l'accordo) — `scan_mib_combine()`, testato sull'host.

Viene anche segnalato un SIB1 con una sola voce in `schedulingInfoList` (l'euristica `incomplete_sib` di
Rayhunter: una cella vera di solito annuncia più messaggi SI): ` | sib1 incomplete` sulla riga della scan e
`"sib1_incomplete":true` nel JSON. Altre due anomalie del SIB1: più di una PLMN nello stesso SIB1
(` | multi-plmn`, `"sib1_multi_plmn":true`) e una cella barrata che schedula comunque SI (` | barred with
SI`, `"sib1_barred_si":true`). Viene anche controllato lo schedule SI: una finestra che sborda oltre il suo
periodo (` | si window overlaps`, `"si_window_overlap":true`) e un SIB annunciato in SIB1 ma mai
decodificato nella scansione della SI window (` | announced SIB unseen`, `"si_unseen":true`). Due
avvisi soft sulle priorità completano il quadro: una priorità legacy (SIB6/7) a 0 (` | legacy prio 0`,
`"legacy_prio_zero":true`) e una priorità LTE a 0 con una legacy presente > 0 (` | lte prio 0 with
legacy`, `"lte_prio_zero":true`). Viene controllata anche l'identità della cella: il
`freqBandIndicator` del SIB1 contro la banda della frequenza sintonizzata (` | band mismatch (SIB1 N)`,
`"band_mismatch":true`) e un PCI fuori da 0..503 (` | pci out of range`, `"pci_out_of_range":true`). Quando
il SIB2 decodifica, gli RA-RNTI della cella seguono dal suo `prach-ConfigIndex` (` | ra-rnti 5,10`,
`"ra_rnti":[...]`) — l'inizio dell'RNTI chase del random access di una UE altrui. Un
`SecurityModeCommand` o `RRCConnectionReconfiguration` (`securityConfigHO`) che chiede alla UE `EEA0`
(cipheringAlgorithm 0, nessuna cifratura) è un null cipher — ` | null cipher`, `"null_cipher":true`, LED
rosso (`VERDICT_HS_NULL_CIPHER`) — decodificato dalla chain DL di una UE altrui. Un
`RRCConnectionRelease` che redirige la UE su GERAN o UTRA invece che su un'altra portante LTE è un
connection redirect: ` | redirect geran`, `"redirect":"geran"`. Una NAS Identity Request per IMSI o
IMEI fuori da una sequenza di attach valida (dopo auth, dopo una disconnessione, disconnessione dopo
l'identità senza auth, o nessuna auth entro 50 messaggi) è ` | imsi request` / `"imsi_request":"high"`
(o `"info"`).

La scansione chiude con una riga di riepilogo, `verdict: N cells, clean C, not read U, hint H,
legacy only L, downgrade D, redirect R, identity asked I, cipher stripped S (worst: <verdict>)`, guidata dal motore di
rilevamento (`scan_detect()` in `scan_verdict.c`): un verdetto per cella, il reperto peggiore per primo —
`cipher stripped` > `identity asked` > `redirect` > `downgrade` > `legacy only` > `hint` > `not read` >
`clean` (il tag è anche nel JSON della cella come `"verdict"`, tranne `clean`). `not read` è una cella di cui
non si è decodificato il SIB1: non se ne sa nulla, quindi non conta mai come pulita. Una scansione che non sente
nessuna cella chiude con `worst: none`. Il LED RGB WS2812 della SuperMini (GPIO48;
`VERDICT_LED_GPIO`, `-1` lo spegne) mostra la stessa cosa a colpo d'occhio: un arcobaleno veloce
all'avvio, poi rosso per cipher stripped / identity asked / redirect / downgrade (o per un handshake con
cifratura tolta), ambra per hint o solo-legacy, bianco se non c'è nulla di strano ma qualche cella
non è stata letta, verde se tutte le celle sentite sono state lette e sono pulite, blu per cinque secondi
quando è stato catturato un handshake pulito, spento se non ha sentito nessuna cella. Su molte schede un
LED rosso semplice sta sullo stesso GPIO e si accende con i dati del RGB.

Il decoder segue lo stile di `lte_phy` di upstream: le funzioni `esp_sdr_sib3_parse` / `sib5` / `sib6` / `sib7`
in `components/common/lte_phy/system_info.c`, la lettura nella finestra SI in `components/modem/phy10/phy10_si.c`, la lettura
dello scanner in `apps/cell_scan/main/scan.c`, e la maschera di schedulazione dal `schedulingInfoList` di SIB1 in
`apps/cell_scan/main/sib1.c`. I test host con golden vector (senza radio né ESP-IDF; `make -C tests test`) alimentano i parser con payload UPER veri generati dall'ASN.1 3GPP (`tests/vectors/rrc_8_6_0.asn`, `scripts/gen_sib_vectors.py`).

## Provarlo in 5 minuti

Basta **ESP32-S3** e un cavo USB (nessuna SoftSIM). Lo scanner non trasmette: il build lo controlla
(`no_tx.cmake`). Ricevere la parte broadcast di LTE, quello che ogni telefono legge prima di registrarsi, è
permesso nella maggior parte dei paesi; verifica le regole locali.

**1. Flash** dal browser (Chrome o Edge, [pagina flash](https://fulgidus.github.io/StingLite/it.html), un click), oppure compila (il primo build
richiede un po' di tempo):

```sh
cd apps/cell_scan
idf.py set-target esp32s3
idf.py build flash monitor
```

**M5Stack Cardputer ADV:** lo stesso scanner gira anche sulla Cardputer ADV (240x135, tastiera TCA8418, icona
batteria): `sh scripts/make_cardputer_bin.sh` produce `cell_scan-cardputer.bin`, che si installa dall'M5
Launcher; schermate e tasti sono descritti in [Getting started](docs/getting-started.md#cardputer-adv). Non
ancora provato su hardware finché non arriva una prova sul campo.

**2. Dalla console `lte>`:**

| Comando | Cosa |
|---|---|
| `scan` | Tutti i 100 kHz delle bande FDD che la radio raggiunge (1840-1880, 1930-2020, 2110-2200, 2350-2360, 2620-2690 MHz) |
| `scan <band>` | Una banda, es. `scan 1` |
| `scan <from> <to>` | Un intervallo in MHz, es. `scan 2110 2170` |
| `lock <MHz> [PCI]` | Misuratore di segnale per la cella più forte lì (o quella PCI), una riga circa ogni secondo |
| `xtal` / `xtal clear` | Mostra / dimentica la correzione del quarzo salvata |
| `selftest` | Celle finte attraverso il rilevatore: deve finire con `0 wrong` e `0 phantoms` |

## Collegarsi a una rete reale (lab)

> **Trasmettere: solo in lab.** La scheda parla lo stesso LTE standard di un telefono, e il protocollo non ha
> scorciatoie da lab. Ma le frequenze LTE sono licenziate: trasmettere senza il permesso dell'operatore è
> **illegale** quasi ovunque e può disturbare telefoni veri. Quindi: lab schermato, la scheda collegata via cavo
> a una cella di test che sei autorizzato a usare, e permesso di trasmettere sulle sue frequenze. È così che
> abbiamo costruito e testato, e l'unico modo che supportiamo. La trasmissione è **spenta per default** in ogni
> build.

Tutto quello che riguarda il tuo lab sta in una cartella, `private/`, in cima al repo: arriva con valori di
esempio, sostituiscili con i tuoi e non committare mai quelli reali. I dettagli (scheda, SoftSIM, cella, tabelle)
sono in [Getting started](docs/getting-started.md).

## Differenza da Rayhunter

Rayhunter gira su hotspot mobili (Orbic, Mudi) e ragiona sul traffico *diag* del modem Qualcomm con una SIM
dentro: per questo vede IMSI Request, null cipher, redirect unicast. StingLite sta su un **ESP32-S3 da pochi
euro**, in ascolto passivo: vede le broadcast LTE — SIB1/3/5/6/7 — e le dell'UE che si attacca (con SoftSIM, in
lab). Le heuristiche che richiedono il traffico diag del modem non si applicano qui; la priorità 2G sul broadcast
sì, ed è quella che inculca tutti gli UE nell'area, non solo chi è in 5G.

## Docs

- [Getting started](docs/getting-started.md): cosa comprare, build, flash, la tua cella, troubleshooting.
- [How it works](docs/how-it-works.md): i pezzi e come si stabilisce una connessione.
- [Sockets over LTE](docs/sockets.md): l'API (`lte_netif_*`), gli eventi e i limiti per la tua app.
- [Roadmap](docs/roadmap.md): cosa viene dopo.

## Licenza

**GNU AGPL-3.0** ([LICENSE](LICENSE)), come upstream: usala, modificala, condividila; tieni i crediti, e
pubblica il codice di ciò che ci costruisci sopra, anche se è usato solo via rete. Parti vengono da
[srsRAN 4G](https://github.com/srsran/srsRAN_4G) (AGPL-3.0) e da [ESPARGOS esp-sdr](https://github.com/ESPARGOS/esp-sdr)
(GPL-3.0-or-later, `components/esp_sdr`). Vedi [README.md](README.md) per il progetto originale NoModem.
