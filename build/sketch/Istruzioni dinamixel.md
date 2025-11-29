#line 1 "C:\\Users\\franc\\Desktop\\isaac\\isaac-repos\\dxl_sniffer\\Istruzioni dinamixel.md"
### Istruzioni Dynamixel (Protocol 2.0)

| Istruzione | HEX | Descrizione | Cosa contiene il packet (master → servo) | Broadcast consentito? | Cosa riceve lo sniffer (reply) | Note utili sullo sniffer |
| :-- | :-- | :-- | :-- | :-- | :-- | :-- |
| Ping | 0x01 | Verifica presenza del device; chiede al servo di rispondere | Header, ID, Length (3), Instr=0x01, CRC | Sì ma no reply se indirizzo broadcast (0xFE) | Status packet dal servo (Instruction = 0x55) se target singolo. | Usalo per vedere se il motore risponde; misura latenza TX→RX. [ROBOTIS e-Manual] |
| Read (Read Data) | 0x02 | Richiede la lettura di n byte da un indirizzo della Control Table | Params: Address (2 bytes LSB/MSB), Read Length (2 bytes) | No (non sensato in broadcast) | Status packet con params = dati letti | Cerca LEN per sapere quanti parametri aspettare; la risposta contiene Error + params. [ROBOTIS e-Manual] |
| Write (Write Data) | 0x03 | Scrive bytes in Control Table (immediato) | Params: Address (2 bytes), Data (N bytes) | Sì (broadcast per scrivere a tutti) | Se ID != broadcast: Status packet; se broadcast: no reply | Attento al broadcast: nessuna risposta — il sniffer vedrà solo il packet TX. [ROBOTIS e-Manual] |
| Reg Write | 0x04 | Scrive in registro “registrato” (non esegue subito) | Params: Address (2), Data (N) | Sì (broadcast possibile) | Quando usato: nessuna azione immediata; dopo Action i servos eseguono | Se vedi Reg Write, aspetta Action per esecuzione; utile per group move. [ROBOTIS e-Manual] |
| Action | 0x05 | Fa eseguire a tutti i device con RegWrite i valori registrati | Nessun param | Sì (broadcast tipico) | Status packet singolo per ID target (se non broadcast) | Packet corto; spesso usato dopo RegWrite. [ROBOTIS e-Manual] |
| Factory Reset | 0x06 | Reset della Control Table a valori di fabbrica (attenzione) | Params: 1 byte (option) | NO (non usare broadcast) | Status packet (se non broadcast) | Robotis segnala cautela; non usare su 0xFE. [jensd.dk] |
| Reboot | 0x08 | Riavvia il servo | no params | No (non usare broadcast) | Status packet | Usato raramente; verifica che non sia indirizzato ad 0xFE. [ROBOTIS e-Manual] |
| Status Packet (return) | 0x55 | Non è un'istruzione master: valore usato nel field Instruction dei pacchetti di risposta | N/A (status packet fields: ID, LEN, Instr=0x55, ERR, PARAMS, CRC) | N/A | Questo è il packet che il servo invia in risposta — cerca Instr=0x55 per riconoscerlo. | I pacchetti di status hanno campo Error (bitfield) e parametri: vedi tabella errori. [ROBOTIS e-Manual] |
| Sync Read | 0x82 | Legge simultaneamente più servo (fast group read) | Params: StartAddr(2), DataLen(2), (list of IDs) | Sì (per letture multiple) | I servos rispondono con i loro status — attenzione alle collisioni se più servos rispondono simultaneamente (PacketHandler gestisce timing) | Implementato in SDK / librerie (funzioni dedicate). [poppy-project.github.io] |
| Sync Write | 0x83 | Scrive simultaneamente più servo (one-to-many) | Params: StartAddr(2), DataLen(2), [ID1, Data1], [ID2, Data2], ... | Sì (tipico con broadcast / 0xFE) | Nessuna risposta dai servos (se inviato a broadcast) | Molto usato per controllo motori in gruppo (velocità/posizione). [poppy-project.github.io] |
| Bulk Read | 0x92 | Legge regioni disconnesse da più servo (bulk) | Params: \#items + (ID, Addr, Len) ... | Sì | Servos rispondono uno ad uno con status packet | Usato per leggere molti registri non contigui. [ROBOTIS e-Manual] |
| Bulk Write | 0x93 | Scrive regioni disconnesse su più servo | Params: \#items + (ID, Addr, Len, Data...) ... | Sì | Nessuna risposta (broadcast-like) | Utile per operazioni complesse in gruppo. [ROBOTIS e-Manual] |


***

### Tabella Bit campo Error nella Status Packet (Protocol 2.0)

| Bit (esadecimale) | Nome / flag | Significato (quando 1) |
| :-- | :-- | :-- |
| 0x80 (bit7) | ALERT | Problema hardware (consultare registro Device Status Check). [docs.ros.org] |
| 0x40 (bit6) | Instruction Error | Istruzione non riconosciuta o non permessa. [jensd.dk] |
| 0x20 (bit5) | Overload | Sovraccarico (torque insufficiente rispetto al carico). [ROBOTIS e-Manual] |
| 0x10 (bit4) | Checksum/Error Check | Checksum o CRC errato, pacchetto corrotto. [ROBOTIS e-Manual] |
| 0x08 (bit3) | Range | Valore fuori range consentito. [ROBOTIS e-Manual] |
| 0x04 (bit2) | Overheating | Surriscaldamento. [ROBOTIS e-Manual] |
| 0x02 (bit1) | Angle Limit | Superamento limitazione angolare. [ROBOTIS e-Manual] |
| 0x01 (bit0) | Input Voltage | Tensione di alimentazione fuori range. [ROBOTIS e-Manual] |
