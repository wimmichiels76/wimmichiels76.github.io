# wimmichiels76.github.io

Kleine verkeers- en mobiliteitstools die volledig in de browser draaien: https://wimmichiels76.github.io/

| Pad | Tool |
|---|---|
| `openlr-werkmelding/` | Werken in mijn straat: meldingen met OpenLR (binair v3) en DATEX II v3. Encoder/decoder in `openlr.js`. Gegenereerd met `_bouw/naar_github.py` uit de R&D-map. |
| `verkeerscentrum/` | Online verkeerscentrum (dashboard) en `app.html` (bewonersapp), demo Aarschot. Export met `R&D/naar_github.py`. |
| `hinderbeheer/` | Beheer wegenwerken en evenementen, demo Aarschot. Export met `R&D/naar_github.py`. |
| `parkeren-gent/` | Parkeren Gent live: rechtstreeks van data.stad.gent (CORS open); de MIV-laag van de lokale versie (miv_proxy.py) zit er niet in. Export met `R&D/naar_github.py`. |
| `tools/kilometre-statistics.html` | Kilometerstatistieken uit een ANYWAYS-rapportexport |
| `tools/masterplan-designer.html` | Masterplan Designer |
| `tools/isochrones.html` | Vergelijkende isochronen op een ANYWAYS-netwerkexport |
| `tools/anyways-sumo-routes.html` | ANYWAYS-matrix naar SUMO-routes (Geel) |

De `sprite-ANYWAYS*`-bestanden zijn kaartsprites; laten staan, ze kunnen extern ingeladen worden.

Bronnen: wegennet © OpenStreetMap-bijdragers (ODbL); ondergrond GRB © Digitaal Vlaanderen (Modellicentie Gratis Hergebruik).
