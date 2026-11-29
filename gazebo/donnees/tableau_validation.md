| Contrôle | Attendu | Obtenu Reco | Obtenu Olpha |
|---|---|---|---|
| Masse en vol (g) | 1178,0 / 1178,7 | 1178,0 | 1178,7 |
| Centre de gravité, tête à 30° (mm, repère FreeCAD) | [0.2, 1.5, 24.5] / [0.5, 0.5, 24.6] | [0.2, 1.5, 24.5] | [0.5, 0.5, 24.6] |
| Masse de la tête mobile (g) | ≈ 20,6 / ≈ 9,2 | 20,6 | 9,2 |
| Chargement sans erreur ni avertissement d'inertie | 0 | 0 | 0 |
| Posé au sol : hauteur de l'origine (m), roulis / tangage (rad) | 0,085 ; 0 / 0 | 0,085 ; 0,000 / 0,000 | 0,085 ; 0,000 / 0,000 |
| Stationnaire à 15 m : altitude (m) | 15,0 | 15,00 ± 0,01 | 15,00 ± 0,01 |
| Régime des rotors en stationnaire (tr/min) | 7272 / 7274 | 7269 (-0,0 %) | 7271 (-0,0 %) |
| Gaz en stationnaire (0 à 1) | 0,273 / 0,273 | 0,274 | 0,274 |
| Oscillation : écart-type roulis / tangage (°) | < 1 | 0,03 / 0,03 | 0,02 / 0,01 |
| Mission AUTO : points atteints, altitude mini / maxi (m) | 4 sur 4 ; 15 | 4 sur 4 ; 14,94 / 15,03 | 4 sur 4 ; 14,94 / 15,03 |
| RTL : posé et désarmé au point de départ | oui | oui | oui |
| Servo en vol : consignes 0 à 90° | angle = consigne | écart maxi 0,08° | écart maxi 0,10° |
| Servo : vitesse en temps simulé (°/s) | 600 (0,1 s pour 60°) | 600 | 600 |
| Caméra à 90° : axe de visée (z monde) | −1 | -1,0000 | -1,0000 |
| Caméra à 90° : aire de départ dans l'image (pixel prévu → vu) | identiques | [320.1, 243.0] → [319.5, 243.0] | [319.4, 243.9] → [319.0, 243.5] |
| Image sur ROS 2 | 640 × 480, 30 images/s simulées | 640 × 480, 23,1 images/s réelles (temps réel × 0,68) | 640 × 480, 25,6 images/s réelles (temps réel × 0,91) |
| Télémètre à 15 m, caméra à 0° (m) | hors portée | hors portée | sans télémètre |
| Télémètre à 15 m, caméra à 10° (m) | hors portée | hors portée | sans télémètre |
| Télémètre à 15 m, caméra à 20° (m) | 43,78 (15 / sin = 43,86) | 43,77 | sans télémètre |
| Télémètre à 15 m, caméra à 30° (m) | 29,87 (15 / sin = 30,00) | 29,89 | sans télémètre |
| Télémètre à 15 m, caméra à 45° (m) | 21,15 (15 / sin = 21,21) | 21,17 | sans télémètre |
| Télémètre à 15 m, caméra à 60° (m) | 17,27 (15 / sin = 17,32) | 17,27 | sans télémètre |
| Télémètre à 15 m, caméra à 75° (m) | 15,47 (15 / sin = 15,53) | 15,47 | sans télémètre |
| Télémètre à 15 m, caméra à 90° (m) | 14,94 (15 / sin = 15,00) | 14,94 | sans télémètre |
| Télémètre sur la valise (hauteur 0,22 m), à la verticale (m) | 14,72 | 14,72 (touche : valise) | sans télémètre |
| Deux drones ensemble : identifiants MAVLink, ports | 1 et 2, distincts | SYSID 1, UDP 14555 | SYSID 2, UDP 14565 |
| Deux drones : stationnaire simultané, écart-type roulis / tangage (°) | < 1 | 0,07 / 0,12 | 0,04 / 0,13 |
| Deux drones : Reco mesure la cible, Olpha la rejoint, retour des deux | télémètre 14,72 m ; écart < 1 m ; posés au départ | télémètre 14,72 m ; posé à 0,02 m du départ | à 0,01 m de la cible ; posé à 0,01 m du départ |
| Deux drones : facteur temps réel (sans fenêtre) | — | 0,64 | idem |
| Poussée / poids avec la limite de 40 A | ≈ 2,7 | 2,66 (modèle) | 2,66 (modèle) |
