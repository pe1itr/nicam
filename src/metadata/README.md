# NICAM-studioverbinding met UECP RadioText

Deze referentie beschrijft het private gebruik van AD0–AD10 door
`datv-transmitter` en `nicam-pluto-tx`. Iedere milliseconde komt één NICAM-frame
binnen. Lees de elf AD-bits **na descrambling**, direct na de vijf controlebits.
De audiodecoder kan het stereogeluid zelfstandig blijven verwerken.

| Woord | Betekenis |
| --- | --- |
| AD10 = 0 | AD0–2 vormen de positie 0–7 in de stationsnaam, AD3–10 vormen het ASCII-teken, laagste bit eerst. De zender herhaalt elke positie gedurende 120 ms. Een leeg standaardframe met AD=0 bevat geen teken. |
| AD10 = 1, AD9–8 = 0 | Eén UECP-byte in AD0–7, laagste bit eerst. |
| Overige waarden | Gereserveerd. |

Een volledig UECP-bericht begint iedere 240 ms en gebruikt afwisselende NICAM-frames.
De zender vult de tussenliggende frames met PS. De ontvanger kan op elk nieuw
startteken FE synchroniseren. Een pakket eindigt met FF en gebruikt
UECP-byte-stuffing met FD. Alleen een volledig vervangend RadioText-bericht
met geldige CRC mag naar de RDS-encoder. Herhaling herstelt een gemist bericht.
Een carriage return als enige tekst wist de titel. PS is de identificatie van
de studioverbinding. De FM-zender kan zijn eigen PS gebruiken.

## Integratie in linrad_dvb of een andere ontvanger

Compileer [uecp.c](uecp.c) als C en include [uecp.h](uecp.h) in de decoder.
Deze twee bestanden zijn zelfstandig bruikbaar vanuit C of C++.
De aanroeper beheert de UDP- of seriële uitgang. Houd één `NicamRtDecoder`
per ontvangen stream bij, geïnitialiseerd met nul, en reset die bij een nieuwe
afstemming. Na verlies van frames kun je `used` op nul zetten om een gedeeltelijk
bericht te laten vervallen.

```c
/* body[0..4] = controlebits; body[5..15] = AD0..AD10, elk 0 of 1. */
uint16_t ad = 0;
for (int bit = 0; bit < 11; ++bit)
    ad |= (uint16_t)body[5 + bit] << bit;
size_t n = nicam_rt_feed(&decoder, ad);
if (n) {
    /* decoder.packet[0..n-1] is één volledig UECP 5.1-datagram.
       decoder.text bevat de bijbehorende ASCII-tekst, inclusief lege tekst.
       Verwerk of kopieer het pakket vóór de volgende aanroep. */
}
```

Een testvector voor `Artist - Title` in hexadecimale UECP-bytes is

```text
FE 00 00 00 13 0A 00 00 0F 01 41 72 74 69 73 74 20 2D 20 54 69 74 6C 65 92 0B FF
```

Voer voor iedere byte `b` het AD-woord `0x400 | b` in. Tussenliggende
stations-ID-woorden veranderen de uitkomst niet. Op de laatste byte geeft
`nicam_rt_feed` 27 terug en bevat `decoder.packet` de bovenstaande bytes.

Stuur bij een gewijzigde titel de `n` bytes in één UDP-datagram naar de lokale
RDS-encoder. Herhaalde titels mogen worden onderdrukt na een succesvolle verzending.
De eerste ontvangen titel (ook leeg) en de eerste titel na een bronwisseling
moeten kunnen worden doorgegeven. De [referentie-ontvanger](../nicam_rx/nicam.c)
toont de verwerking. De [integratietest](../../tests/nicam_metadata.py) controleert
titelwisseling, stations-ID, stereo-uitvoer en de exacte bytes op de UDP-uitgang.
