# Open9700-Apps — Applications numériques carte SD pour Icom IC-9700 (by F4JGF)

Applications `.APP` (format **ICAP ABI 3**) pour **Icom IC-9700 (E 1.50)** équipé du firmware custom **[SQ6EMM `20261119v14`](https://github.com/sq6emm/icom-custom-firmware)**.

- **100 % sur carte SD (`\IC-9700\Apps\`)** : aucun flashage du poste, aucun fichier propriétaire Icom distribué.
- **Interface Web 1-clic :** https://sebradio.github.io/Open9700-Apps/
- **Chaîne audio validée sur matériel réel** : FI brute **6 kHz @ 24 kHz** sur `SSIF3_RX` (`LAN AF/IF Output = IF`) + sortie voix PCM **8 kHz** audible sur le haut-parleur interne (`SSIF3_TX`), buffers placés dans `icap_heap()` (244 Ko libres).

## Pack `v1.1` inclus

| Fichier | Mode | Vocodeur | Affichage |
|---|---|---|---|
| `DMR.APP` + `DMR.CFG` | **DMR** (4FSK, TS1/TS2) | AMBE+2 (8 kHz HP) | CC / TS / TG / PRIV / SRC |
| `NXDN.APP` + `NXDN.CFG` | **NXDN48 & NXDN96** | AMBE+2 (8 kHz HP) | RAN / TG / PRIV / SRC |
| `YSF.APP` + `YSF.CFG` | **C4FM / YSF** (V/D 1 & 2) | AMBE+2 (8 kHz HP) | Indicatif SRC / DST / DG-ID |
| `P25.APP` + `P25.CFG` | **P25 Phase 1** (C4FM) | IMBE (8 kHz HP) | NAC / TG / SRC |
| `DVTEST.APP` | Diagnostic audio & HP | Bip 1 kHz | Génère `DVTEST.LOG` + `DVRAW.BIN` |

*Notes :*
- **D-STAR** est déjà natif sur l'IC-9700.
- **TETRA** (canal 25 kHz, 18 ksym/s) n'est pas compatible avec le flux `LAN AF/IF` de l'IC-9700 limité à 24 kHz (bande passante max ±6 kHz autour de 6 kHz).

## Compilation & tests hôte (Linux / WSL)

```sh
./build.sh
gcc -O2 -Isrc/common -Isrc/dmr tests/test_if12_dmr.c \
  src/dmr/dmr_demod.c src/dmr/dmr_l2.c src/dmr/fsk4.c src/dmr/crc.c \
  src/dmr/txmod.c src/dmr/dsp_math.c src/dmr/ambe_dec.c src/dmr/ambe_frame.c \
  src/dmr/ambe_parms.c src/dmr/ambe_tables.c src/dmr/ambe_dstar_tables.c \
  src/dmr/vmath.c -lm -o build/test_if12_dmr && ./build/test_if12_dmr
```

## Crédits & Licences

Voir [`NOTICE.md`](NOTICE.md). Projet indépendant à usage radioamateur non commercial, non affilié à Icom.
