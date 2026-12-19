# Open9700-Apps — Applications numériques carte SD pour Icom IC-9700 (by F4JGF)

Applications `.APP` (format **ICAP ABI 3**) pour **Icom IC-9700 (E 1.50)** équipé du firmware custom **[SQ6EMM `20261119v14`](https://github.com/sq6emm/icom-custom-firmware)**.

- **100 % sur carte SD (`\IC-9700\Apps\`)** : aucun flashage supplémentaire du poste, aucun fichier propriétaire Icom distribué.
- **Interface Web simple (`docs/index.html`)** : installe les fichiers sur la carte SD en 1 clic et récupère le rapport retour `DVTEST.LOG`.

## Applications incluses (v1.0 — Phase de validation terrain)

| Fichier | Rôle |
|---|---|
| `DVTEST.APP` | Diagnostic audio 48 kHz (`SSIF0/1/3/4/5`), test bip haut-parleur (`SSIF3 TX`), écriture de `DVTEST.LOG` et capture 85 ms `DVRAW.BIN`. |
| `DMR.APP` | Récepteur **DMR 4FSK + vocodeur AMBE+2** depuis la FI 12 kHz @ 48 kHz (`LAN AF/IF Output = IF`), voix vers haut-parleur (`SSIF3 TX`) + affichage CC / TS / TG / SRC. |
| `DMR.CFG` | Paramètres modifiables sans recompiler (`ssif=`, `chan=`, `mode=`, `invert=`, `slot=`, `audio=`). |

*(Prochaines déclinaisons prévues après validation de `DVTEST.LOG` : `NXDN.APP`, `YSF.APP`, `P25.APP`, `M17.APP`. D-STAR est déjà natif sur l'IC-9700.)*

## Compilation & tests hôte (Linux / WSL)

```sh
./build.sh
gcc -O2 -Isrc/common -Isrc/dmr tests/test_if12_dmr.c \
  src/dmr/dmr_demod.c src/dmr/dmr_l2.c src/dmr/fsk4.c src/dmr/crc.c \
  src/dmr/txmod.c src/dmr/dsp_math.c src/dmr/ambe_dec.c src/dmr/ambe_frame.c \
  src/dmr/ambe_parms.c src/dmr/ambe_tables.c src/dmr/ambe_dstar_tables.c \
  src/dmr/vmath.c -lm -o build/test_if12_dmr && ./build/test_if12_dmr
```

## Publication GitHub Pages

1. Créez un dépôt vide sur GitHub (ex. `Sebradio/Open9700-Apps`).
2. Poussez ce dépôt :
   ```sh
   git remote add origin https://github.com/Sebradio/Open9700-Apps.git
   git push -u origin main
   ```
3. Dans **Settings › Pages**, sélectionnez **Branch: `main`**, dossier **`/docs`** → la page d'installation sera immédiatement en ligne sur `https://sebradio.github.io/Open9700-Apps/`.

## Crédits & Licences

Voir [`NOTICE.md`](NOTICE.md). Projet indépendant à usage radioamateur non commercial, non affilié à Icom.
