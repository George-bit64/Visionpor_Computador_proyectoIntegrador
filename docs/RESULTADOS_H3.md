# Resultados del Hito 3 · campaña con la configuración congelada

Generado por `herramientas/consolidar_campania.py`; ningún número está escrito a mano, salvo la sección «Nota de auditoría (AUD-C07)», agregada a mano con datos de `muestras.csv`.

Trazabilidad: `commit=ec9229a yaml_sha=control:f18340cc7c99,percepcion:320548641321 codigo_sha=cfa041f85c48`. Corridas válidas: 105; rechazadas por sello distinto: 0.

## Criterios por mundo

| Criterio | Mundo | n, media y dispersión | Veredicto |
|---|---|---|---|
| CA-03 | pista_ovalada | Publisher count=1 publicadores=nodo_control | CUMPLE |
| CA-03 | pista_ovalada_luz_baja | Publisher count=1 publicadores=nodo_control | CUMPLE |
| CA-03 | pista_ovalada_luz_alta | Publisher count=1 publicadores=nodo_control | CUMPLE |
| CA-05 | pista_ovalada | diferencias=0 | CUMPLE |
| CA-05 | pista_ovalada_luz_baja | diferencias=0 | CUMPLE |
| CA-05 | pista_ovalada_luz_alta | diferencias=0 | CUMPLE |
| CA-06 | pista_ovalada | MAE rectas=0.002 (<= 0.05)  Spearman=1.00 (>= 1.0); MAE curva=0.183  max\|e-e_ref_exacta\|=0.186 (<= 0.1)  min % válidas=100.0 (>= 95.0); mín. % de franjas con par en curva=0.0 (>= 90.0) (H-10 estático) | NO CUMPLE |
| CA-06 | pista_ovalada_luz_baja | MAE rectas=0.002 (<= 0.05)  Spearman=1.00 (>= 1.0); MAE curva=0.183  max\|e-e_ref_exacta\|=0.186 (<= 0.1)  min % válidas=100.0 (>= 95.0); mín. % de franjas con par en curva=0.0 (>= 90.0) (H-10 estático) | NO CUMPLE |
| CA-06 | pista_ovalada_luz_alta | MAE rectas=0.002 (<= 0.05)  Spearman=1.00 (>= 1.0); MAE curva=0.183  max\|e-e_ref_exacta\|=0.186 (<= 0.1)  min % válidas=100.0 (>= 95.0); mín. % de franjas con par en curva=0.0 (>= 90.0) (H-10 estático) | NO CUMPLE |
| CA-07 | pista_ovalada | saltos por vuelta=[0, 0, 0] (<= 0) | CUMPLE |
| CA-07 | pista_ovalada_luz_baja | saltos por vuelta=[0, 0, 0] (<= 0) | CUMPLE |
| CA-07 | pista_ovalada_luz_alta | saltos por vuelta=[0, 0, 0] (<= 0) | CUMPLE |
| CA-08 | pista_ovalada | MAE recta (cm) n=1 media 1.27 (1.27–1.27); MAE curva (cm) n=1 media 2.65 (2.65–2.65); pico (cm) n=1 media 4.83 (4.83–4.83) | CUMPLE |
| CA-08 | pista_ovalada_luz_baja | MAE recta (cm) n=1 media 1.27 (1.27–1.27); MAE curva (cm) n=1 media 2.65 (2.65–2.65); pico (cm) n=1 media 4.84 (4.84–4.84) | CUMPLE |
| CA-08 | pista_ovalada_luz_alta | MAE recta (cm) n=1 media 1.27 (1.27–1.27); MAE curva (cm) n=1 media 2.65 (2.65–2.65); pico (cm) n=1 media 4.84 (4.84–4.84) | CUMPLE |
| CA-09 | pista_ovalada | % válidas n=1 media 100.00 (100.00–100.00) | CUMPLE |
| CA-09 | pista_ovalada_luz_baja | % válidas n=1 media 100.00 (100.00–100.00) | CUMPLE |
| CA-09 | pista_ovalada_luz_alta | % válidas n=1 media 100.00 (100.00–100.00) | CUMPLE |
| CA-10 | pista_ovalada | FPS pared n=1 media 27.30 (27.30–27.30) | CUMPLE |
| CA-10 | pista_ovalada_luz_baja | FPS pared n=1 media 27.20 (27.20–27.20) | CUMPLE |
| CA-10 | pista_ovalada_luz_alta | FPS pared n=1 media 27.10 (27.10–27.10) | CUMPLE |
| CA-11 | pista_ovalada | posiciones fiables=69/69; d_min=0.30 m d_max=2.50 m; FP/min n=1 media 0.00 (0.00–0.00) | CUMPLE |
| CA-11 | pista_ovalada_luz_baja | posiciones fiables=68/68; d_min=0.30 m d_max=2.50 m; FP/min n=1 media 0.00 (0.00–0.00) | CUMPLE |
| CA-11 | pista_ovalada_luz_alta | posiciones fiables=69/69; d_min=0.30 m d_max=2.50 m; FP/min n=1 media 0.00 (0.00–0.00) | CUMPLE |
| CA-12 | pista_ovalada | 12/12 exitosos, 0 contactos, 0 con margen < 0; holgura (cm) n=12 media 7.84 (σ 6.85) | CUMPLE |
| CA-12 | pista_ovalada_luz_baja | 12/12 exitosos, 0 contactos, 0 con margen < 0; holgura (cm) n=12 media 7.82 (σ 6.87) | CUMPLE |
| CA-12 | pista_ovalada_luz_alta | 12/12 exitosos, 0 contactos, 0 con margen < 0; holgura (cm) n=12 media 7.85 (σ 6.84) | CUMPLE |
| CA-13 estricto | pista_ovalada | 0/12 rebases; \|d\| al volver (cm) n=12 media 3.24 (σ 0.03); MAE 5 s (cm) n=12 media 1.33 (σ 0.01) | NO CUMPLE |
| CA-13 estricto | pista_ovalada_luz_baja | 0/12 rebases; \|d\| al volver (cm) n=12 media 3.24 (σ 0.03); MAE 5 s (cm) n=12 media 1.33 (σ 0.01) | NO CUMPLE |
| CA-13 estricto | pista_ovalada_luz_alta | 0/12 rebases; \|d\| al volver (cm) n=12 media 3.24 (σ 0.03); MAE 5 s (cm) n=12 media 1.32 (σ 0.01) | NO CUMPLE |
| CA-13 (D-04) | pista_ovalada | 12/12 rebases; \|d\| al volver (cm) n=12 media 3.24 (σ 0.03); MAE 5 s (cm) n=12 media 1.33 (σ 0.01) | CUMPLE |
| CA-13 (D-04) | pista_ovalada_luz_baja | 12/12 rebases; \|d\| al volver (cm) n=12 media 3.24 (σ 0.03); MAE 5 s (cm) n=12 media 1.33 (σ 0.01) | CUMPLE |
| CA-13 (D-04) | pista_ovalada_luz_alta | 12/12 rebases; \|d\| al volver (cm) n=12 media 3.24 (σ 0.03); MAE 5 s (cm) n=12 media 1.32 (σ 0.01) | CUMPLE |
| CA-14 | pista_ovalada | parada (s) n=10 media 0.411 (σ 0.013); máx 0.429; 10/10 con PARADA_SEGURA y retoma | CUMPLE |
| CA-14 | pista_ovalada_luz_baja | parada (s) n=10 media 0.410 (σ 0.019); máx 0.441; 10/10 con PARADA_SEGURA y retoma | CUMPLE |
| CA-14 | pista_ovalada_luz_alta | parada (s) n=10 media 0.412 (σ 0.018); máx 0.441; 10/10 con PARADA_SEGURA y retoma | CUMPLE |
| RF-05 | pista_ovalada | (s) n=5 media 7.73 (σ 0.01); p95 7.75; sin converger 0 | NO CUMPLE |
| RF-05 | pista_ovalada_luz_baja | (s) n=5 media 7.77 (σ 1.69); p95 10.37; sin converger 0 | NO CUMPLE |
| RF-05 | pista_ovalada_luz_alta | (s) n=5 media 7.62 (σ 0.09); p95 7.72; sin converger 0 | NO CUMPLE |
| RF-09 | pista_ovalada | (s) n=12 media 0.00 (σ 0.00); pista perdida en 0/12 | CUMPLE |
| RF-09 | pista_ovalada_luz_baja | (s) n=12 media 0.00 (σ 0.00); pista perdida en 0/12 | CUMPLE |
| RF-09 | pista_ovalada_luz_alta | (s) n=12 media 0.00 (σ 0.00); pista perdida en 0/12 | CUMPLE |
| RF-10 | pista_ovalada | (s) n=12 media 12.92 (σ 1.19); máx 14.5; 0/12 terminan en la misma recta | NO CUMPLE |
| RF-10 | pista_ovalada_luz_baja | (s) n=12 media 12.92 (σ 1.20); máx 14.5; 0/12 terminan en la misma recta | NO CUMPLE |
| RF-10 | pista_ovalada_luz_alta | (s) n=12 media 12.92 (σ 1.20); máx 14.5; 0/12 terminan en la misma recta | NO CUMPLE |

## Por escenario y mundo

| Escenario | Mundo | n | exitosos | holgura mín (cm) | margen mín (cm) | d al volver (cm) | MAE 5 s (cm) | t_reinc (s) | t_reident (s) | termina en la misma recta |
|---|---|---|---|---|---|---|---|---|---|---|
| E-01 | pista_ovalada | 2 | 2/2 | +3.5 | +3.2 | +3.24 | +1.32 | +13.33 | +0.00 | 0/2 |
| E-01 | pista_ovalada_luz_baja | 2 | 2/2 | +3.5 | +3.2 | +3.24 | +1.32 | +13.33 | +0.00 | 0/2 |
| E-01 | pista_ovalada_luz_alta | 2 | 2/2 | +3.5 | +3.2 | +3.24 | +1.32 | +13.32 | +0.00 | 0/2 |
| E-02 | pista_ovalada | 2 | 2/2 | +2.6 | +3.3 | +3.25 | +1.33 | +14.34 | +0.00 | 0/2 |
| E-02 | pista_ovalada_luz_baja | 2 | 2/2 | +2.6 | +3.3 | +3.25 | +1.33 | +14.32 | +0.00 | 0/2 |
| E-02 | pista_ovalada_luz_alta | 2 | 2/2 | +2.6 | +3.3 | +3.25 | +1.33 | +14.33 | +0.00 | 0/2 |
| E-03 | pista_ovalada | 1 | 1/1 | +3.8 | +3.2 | +3.20 | +1.31 | +12.51 | +0.00 | 0/1 |
| E-03 | pista_ovalada_luz_baja | 1 | 1/1 | +3.8 | +3.2 | +3.20 | +1.32 | +12.51 | +0.00 | 0/1 |
| E-03 | pista_ovalada_luz_alta | 1 | 1/1 | +3.8 | +3.2 | +3.20 | +1.31 | +12.50 | +0.00 | 0/1 |
| E-04 | pista_ovalada | 1 | 1/1 | +9.1 | +2.7 | +3.24 | +1.32 | +13.53 | +0.00 | 0/1 |
| E-04 | pista_ovalada_luz_baja | 1 | 1/1 | +9.0 | +2.7 | +3.24 | +1.32 | +13.53 | +0.00 | 0/1 |
| E-04 | pista_ovalada_luz_alta | 1 | 1/1 | +9.0 | +2.8 | +3.23 | +1.32 | +13.53 | +0.00 | 0/1 |
| E-05 | pista_ovalada | 1 | 1/1 | +9.1 | +2.7 | +3.30 | +1.34 | +10.50 | +0.00 | 0/1 |
| E-05 | pista_ovalada_luz_baja | 1 | 1/1 | +9.1 | +2.7 | +3.30 | +1.34 | +10.46 | +0.00 | 0/1 |
| E-05 | pista_ovalada_luz_alta | 1 | 1/1 | +9.1 | +2.7 | +3.30 | +1.34 | +10.46 | +0.00 | 0/1 |
| E-06 | pista_ovalada | 2 | 2/2 | +3.2 | +3.0 | +3.23 | +1.32 | +12.50 | +0.00 | 0/2 |
| E-06 | pista_ovalada_luz_baja | 2 | 2/2 | +3.2 | +3.0 | +3.23 | +1.32 | +12.49 | +0.00 | 0/2 |
| E-06 | pista_ovalada_luz_alta | 2 | 2/2 | +3.2 | +3.0 | +3.22 | +1.32 | +12.51 | +0.00 | 0/2 |
| E-07 | pista_ovalada | 1 | 1/1 | +8.9 | +2.5 | +3.23 | +1.33 | +12.67 | +0.00 | 0/1 |
| E-07 | pista_ovalada_luz_baja | 1 | 1/1 | +8.9 | +2.5 | +3.22 | +1.31 | +12.68 | +0.00 | 0/1 |
| E-07 | pista_ovalada_luz_alta | 1 | 1/1 | +8.9 | +2.5 | +3.21 | +1.31 | +12.71 | +0.00 | 0/1 |
| E-11 | pista_ovalada | 1 | 1/1 | +22.2 | +3.4 | +3.25 | +1.33 | +14.45 | +0.00 | 0/1 |
| E-11 | pista_ovalada_luz_baja | 1 | 1/1 | +22.2 | +3.4 | +3.25 | +1.33 | +14.49 | +0.00 | 0/1 |
| E-11 | pista_ovalada_luz_alta | 1 | 1/1 | +22.2 | +3.4 | +3.26 | +1.33 | +14.48 | +0.00 | 0/1 |
| E-12 | pista_ovalada | 1 | 1/1 | +22.2 | +3.4 | +3.28 | +1.34 | +11.05 | +0.00 | 0/1 |
| E-12 | pista_ovalada_luz_baja | 1 | 1/1 | +22.2 | +3.4 | +3.29 | +1.34 | +11.06 | +0.00 | 0/1 |
| E-12 | pista_ovalada_luz_alta | 1 | 1/1 | +22.2 | +3.4 | +3.27 | +1.33 | +11.05 | +0.00 | 0/1 |
| E-08 (curva) | pista_ovalada | 1 | 0/1 | -0.4 | +0.0 | +2.79 | +1.19 | +13.00 | +0.00 | 0/1 |
| E-08 (curva) | pista_ovalada_luz_baja | 1 | 0/1 | -0.4 | +0.0 | +2.79 | +1.19 | +13.00 | +0.00 | 0/1 |
| E-08 (curva) | pista_ovalada_luz_alta | 1 | 0/1 | -0.4 | +0.1 | +2.82 | +1.19 | +13.01 | +0.00 | 0/1 |
| E-09 (curva) | pista_ovalada | 1 | 0/1 | +6.7 | -11.1 | +1.70 | +0.84 | +14.19 | +0.00 | 0/1 |
| E-09 (curva) | pista_ovalada_luz_baja | 1 | 0/1 | +6.7 | -11.0 | +1.71 | +0.84 | +14.19 | +0.00 | 0/1 |
| E-09 (curva) | pista_ovalada_luz_alta | 1 | 0/1 | +6.6 | -11.0 | +1.71 | +0.84 | +14.19 | +0.00 | 0/1 |
| E-10 (curva) | pista_ovalada | 1 | 0/1 | — | — | — | — | — | — | 0/1 |
| E-10 (curva) | pista_ovalada_luz_baja | 1 | 0/1 | — | — | — | — | — | — | 0/1 |
| E-10 (curva) | pista_ovalada_luz_alta | 1 | 0/1 | — | — | — | — | — | — | 0/1 |

## Nota de auditoría (AUD-C07) · agregada a mano, no la genera el consolidador

- **E-10 (curva 90°), 3 mundos: colisión.** El gate C-04 bloquea el rebase y el robot sigue en `SEGUIR_PISTA`: choca con el cubo y lo empuja de t≈22 s a 120 s, a 0,20 m/s (≈ 2.900 muestras con holgura ≤ 0 en `E-10_*/muestras.csv`). El evaluador imprime «CA-08 CUMPLE» porque solo mide la holgura dentro de un rebase. Veredicto: **CA-12 NO CUMPLE (colisión)**. Limitación L-08.
- **E-08 (curva 30°), 3 mundos: roce** de 0,4 cm durante 1,3 s en `REINCORPORAR`. CA-12 NO CUMPLE.
- **E-09 (curva 60°), 3 mundos: sale de la pista** 11 cm (CA-08). CA-12 NO CUMPLE.
- La fila CA-12 «12/12 exitosos, 0 contactos» de la tabla de criterios cuenta **solo los escenarios en recta** (E-01…E-07, E-11, E-12).
- Entorno de la campaña: laptop i7-1255U, WSL2, render por software (`LIBGL_ALWAYS_SOFTWARE=1`), FPS de pared p5 24–27. Ver `docker/salida/equipo_tommy.txt`.

## Limitaciones medidas

- Rebase en curva, pista_ovalada (D-05): 0/3 exitosos; margen mín -11.1 cm.
- E-06 (tras curva), pista_ovalada: holgura mín +3.2 cm, 2/2 exitosos.
- E-07 (tras curva), pista_ovalada: holgura mín +8.9 cm, 1/1 exitosos.
- RF-05, pista_ovalada: (s) n=5 media 7.73 (σ 0.01); p95 7.75; sin converger 0 → NO CUMPLE.
- RF-10, pista_ovalada: (s) n=12 media 12.92 (σ 1.19); máx 14.5; 0/12 terminan en la misma recta → NO CUMPLE.
- Rebase en curva, pista_ovalada_luz_baja (D-05): 0/3 exitosos; margen mín -11.0 cm.
- E-06 (tras curva), pista_ovalada_luz_baja: holgura mín +3.2 cm, 2/2 exitosos.
- E-07 (tras curva), pista_ovalada_luz_baja: holgura mín +8.9 cm, 1/1 exitosos.
- RF-05, pista_ovalada_luz_baja: (s) n=5 media 7.77 (σ 1.69); p95 10.37; sin converger 0 → NO CUMPLE.
- RF-10, pista_ovalada_luz_baja: (s) n=12 media 12.92 (σ 1.20); máx 14.5; 0/12 terminan en la misma recta → NO CUMPLE.
- Rebase en curva, pista_ovalada_luz_alta (D-05): 0/3 exitosos; margen mín -11.0 cm.
- E-06 (tras curva), pista_ovalada_luz_alta: holgura mín +3.2 cm, 2/2 exitosos.
- E-07 (tras curva), pista_ovalada_luz_alta: holgura mín +8.9 cm, 1/1 exitosos.
- RF-05, pista_ovalada_luz_alta: (s) n=5 media 7.62 (σ 0.09); p95 7.72; sin converger 0 → NO CUMPLE.
- RF-10, pista_ovalada_luz_alta: (s) n=12 media 12.92 (σ 1.20); máx 14.5; 0/12 terminan en la misma recta → NO CUMPLE.
