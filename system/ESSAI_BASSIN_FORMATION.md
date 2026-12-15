# Essai au bassin : formations mobiles

But : 5 Nemo font un triangle, traversent le bassin et gardent la forme et les distances. On mesure ce
qui se passe, puis on règle.

## Avant d'aller au bassin

- [ ] Flasher `MQTT_Async_Nemo_Protected/MQTT_Async_Nemo_Protected.ino` sur **les 5 Nemo** (sans le
      nouveau firmware, `desired_pos` est ignoré : les robots restent sur place en mode POSITION).
      Compilation vérifiée : `--fqbn esp32:esp32:esp32`, 65 % de la flash.
- [ ] Vérifier sur un robot hors de l'eau : `mosquitto_pub -t Nemo1/desired_pos -m "300,180"` puis
      `mosquitto_sub -t 'Nemo1/#' -v` ; pas d'erreur de parse dans le moniteur série.
- [ ] Batteries chargées, caméra calibrée comme pour le floc.

## Déroulé (du plus simple au plus dur)

Toujours : **Record video** avant **Go**, puis **Stop video** après. Chaque essai donne un
`Videos/swarm_*.jsonl` et sa vidéo.

| # | Essai | Réglages | Ce qu'on regarde |
|---|-------|----------|------------------|
| 1 | 1 robot, ligne de 1, 150 px de trajet | `--no-wall`, vitesse 3 | La cible avance-t-elle sans à-coups ? Le robot suit-il ? |
| 2 | 3 robots, ligne, sur place (A = B ≈ centre) | espacement 80 | Durée d'assemblage, erreur finale |
| 3 | 3 robots, ligne, 200 px | vitesse 3 puis 5 | Erreur de forme pendant le trajet |
| 4 | 5 robots, triangle, 200 px | vitesse 3 | L'essai demandé par le chef |
| 5 | 5 robots, triangle, bout à bout du bassin | vitesse 4–6 | Idem, pour la vidéo de démo |
| 6 | 5 robots, colonne à travers la porte | murs activés | Passe-t-elle sans toucher ? |

Arrêt immédiat : bouton **Stop** de l'onglet (STOP sur tous les robots de la formation). Un robot perdu
par la caméra plus de 3 s arrête aussi la formation.

## Après chaque essai

```bash
../venv/bin/python analyse_formation.py Videos/swarm_<date>.jsonl --plot Videos/swarm_<date>_formation.png
```

Donne : durée d'assemblage et de trajet, erreur de forme pendant le trajet (moyenne, p95, max), robots
perdus, et les distances entre chaque paire de robots à la fin comparées au modèle. Le PNG montre
l'erreur et la vitesse du centre dans le temps, et les trajectoires.

## Quoi régler, selon ce qu'on voit

Paramètres dans `core/formation.py` (`FormationParams`), la vitesse se règle aussi dans l'onglet.

| Symptôme | Réglage |
|----------|---------|
| Le centre avance puis s'arrête sans cesse (vitesse en dents de scie) | Baisser la vitesse, ou monter `error_stop` (40) |
| La forme se déforme mais le centre ne ralentit pas | Baisser `error_ok` (15) |
| Les robots restent toujours en retard d'une même distance dans le sens du trajet | `lead_s` = retard / vitesse (ex. 10 px de retard à 5 px/s → 2 s) |
| L'assemblage ne finit jamais | Par défaut (strict) : chaque robot à 15 px ou moins (`assemble_tol`) pendant 3 s d'affilée. Si un robot tourne autour de sa place ou reste un peu à côté, cocher **Assembly lenient** (même pendant l'essai) : erreur lissée sur 2 s, et 25 px suffisent après 45 s. Un robot toujours décalé du même côté : gains POSITION |
| Les robots s'arrêtent net à chaque nouvelle cible | `target_jump` trop bas : `mosquitto_pub -t NemoX/target_jump -m 50` |
| Oscillations autour de la place | Gains POSITION du firmware, comme d'habitude |

## Pour le chef

Chiffres à rapporter pour l'essai 4/5 : erreur de forme moyenne et max pendant le trajet, écart des
distances inter-robots à l'arrivée (en px, et en cm avec l'échelle de la caméra), durée totale, et la
vidéo.
