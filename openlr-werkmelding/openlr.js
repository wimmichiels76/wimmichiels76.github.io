/* OpenLR (binair formaat versie 3) — kleine encoder + decoder voor lijnlocaties op een eigen net.
 * Volgt de OpenLR White Paper v1.5 (TomTom). Werkt in de browser (window.OLR) en in Node (require).
 *
 * Net: {nodes:[[lat,lon]], edges:[[a,b,dir,frc,fow,name,ref,[lat,lon,...]]]}  (zie _bouw/build_net.py)
 * Een gerichte tak heeft id = 2*i (a->b) of 2*i+1 (b->a, enkel als dir==0).
 */
(function (root) {
  'use strict';
  const R = 6371008.8, RAD = Math.PI / 180;
  const DNP_STAP = 15000 / 256;          // 58,59 m per DNP-stap
  const BEAR_STAP = 360 / 32;            // 11,25 graden per bearing-stap
  const BEAR_AFSTAND = 20;               // bearing gemeten tot 20 m langs de lijn
  const FOW_NAAM = ['undefined', 'motorway', 'multipleCarriageway', 'singleCarriageway',
    'roundabout', 'trafficSquare', 'slipRoad', 'other'];

  // ---------- geometrie ----------
  function dist(p, q) {
    const dl = (q[0] - p[0]) * RAD, dn = (q[1] - p[1]) * RAD;
    const a = Math.sin(dl / 2) ** 2 + Math.cos(p[0] * RAD) * Math.cos(q[0] * RAD) * Math.sin(dn / 2) ** 2;
    return 2 * R * Math.asin(Math.min(1, Math.sqrt(a)));
  }
  function bearing(p, q) {
    const f1 = p[0] * RAD, f2 = q[0] * RAD, dn = (q[1] - p[1]) * RAD;
    const y = Math.sin(dn) * Math.cos(f2);
    const x = Math.cos(f1) * Math.sin(f2) - Math.sin(f1) * Math.cos(f2) * Math.cos(dn);
    return (Math.atan2(y, x) / RAD + 360) % 360;
  }
  function polyLen(pl) { let s = 0; for (let i = 1; i < pl.length; i++) s += dist(pl[i - 1], pl[i]); return s; }
  function pointAlong(pl, d) {
    if (d <= 0) return pl[0];
    for (let i = 1; i < pl.length; i++) {
      const s = dist(pl[i - 1], pl[i]);
      if (d <= s) { const t = s ? d / s : 0; return [pl[i - 1][0] + t * (pl[i][0] - pl[i - 1][0]), pl[i - 1][1] + t * (pl[i][1] - pl[i - 1][1])]; }
      d -= s;
    }
    return pl[pl.length - 1];
  }
  function subPoly(pl, d0, d1) {          // stuk van een polylijn tussen afstanden d0..d1
    const out = [pointAlong(pl, d0)]; let acc = 0;
    for (let i = 1; i < pl.length; i++) {
      acc += dist(pl[i - 1], pl[i]);
      if (acc > d0 && acc < d1) out.push(pl[i]);
    }
    out.push(pointAlong(pl, d1));
    return out;
  }
  // projectie van punt op een polylijn: {d (afstand langs lijn), off (loodrechte afstand), p}
  function project(pl, pt) {
    let best = { off: Infinity }, acc = 0;
    const k = Math.cos(pt[0] * RAD);
    for (let i = 1; i < pl.length; i++) {
      const a = pl[i - 1], b = pl[i];
      const ax = (a[1] - pt[1]) * k, ay = a[0] - pt[0], bx = (b[1] - pt[1]) * k, by = b[0] - pt[0];
      const dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy;
      let t = L2 ? -(ax * dx + ay * dy) / L2 : 0; t = Math.max(0, Math.min(1, t));
      const p = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
      const off = dist(p, pt);
      if (off < best.off) best = { off, p, d: acc + dist(a, p) };
      acc += dist(a, b);
    }
    return best;
  }

  // ---------- graaf ----------
  function Graph(net) {
    const g = { net, n: net.nodes.length, out: [], inc: [], geom: [], len: [] };
    for (let i = 0; i < g.n; i++) { g.out.push([]); g.inc.push([]); }
    net.edges.forEach((e, i) => {
      const pl = []; for (let k = 0; k < e[7].length; k += 2) pl.push([e[7][k], e[7][k + 1]]);
      g.geom[i] = pl; g.len[i] = polyLen(pl);
      g.out[e[0]].push(2 * i); g.inc[e[1]].push(2 * i);
      if (e[2] === 0) { g.out[e[1]].push(2 * i + 1); g.inc[e[0]].push(2 * i + 1); }
    });
    g.from = de => { const e = net.edges[de >> 1]; return de & 1 ? e[1] : e[0]; };
    g.to = de => { const e = net.edges[de >> 1]; return de & 1 ? e[0] : e[1]; };
    g.dlen = de => g.len[de >> 1];
    g.dgeom = de => (de & 1 ? g.geom[de >> 1].slice().reverse() : g.geom[de >> 1]);
    g.frc = de => net.edges[de >> 1][3];
    g.fow = de => net.edges[de >> 1][4];
    g.name = de => net.names[net.edges[de >> 1][5]];
    return g;
  }

  // Dijkstra van knoop s naar knoop t; filter(de) beperkt de bruikbare takken. Geeft {len, edges} of null.
  function shortest(g, s, t, filter, maxLen) {
    if (s === t) return { len: 0, edges: [] };
    const D = new Float64Array(g.n).fill(Infinity), prev = new Int32Array(g.n).fill(-1);
    const heap = [[0, s]]; D[s] = 0;
    const push = x => { heap.push(x); let i = heap.length - 1; while (i) { const p = (i - 1) >> 1; if (heap[p][0] <= heap[i][0]) break;[heap[p], heap[i]] = [heap[i], heap[p]]; i = p; } };
    const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let i = 0; for (;;) { const l = 2 * i + 1, r = l + 1; let m = i; if (l < heap.length && heap[l][0] < heap[m][0]) m = l; if (r < heap.length && heap[r][0] < heap[m][0]) m = r; if (m === i) break;[heap[m], heap[i]] = [heap[i], heap[m]]; i = m; } } return top; };
    while (heap.length) {
      const [d, u] = pop();
      if (d > D[u]) continue;
      if (u === t) break;
      if (maxLen && d > maxLen) return null;
      for (const de of g.out[u]) {
        if (filter && !filter(de)) continue;
        const v = g.to(de), nd = d + g.dlen(de);
        if (nd < D[v] - 1e-9) { D[v] = nd; prev[v] = de; push([nd, v]); }
      }
    }
    if (D[t] === Infinity) return null;
    const edges = []; for (let v = t; v !== s; v = g.from(prev[v])) edges.push(prev[v]);
    return { len: D[t], edges: edges.reverse() };
  }

  function lineBearing(g, de, back) {
    const pl = back ? g.dgeom(de).slice().reverse() : g.dgeom(de);
    return bearing(pl[0], pointAlong(pl, BEAR_AFSTAND));
  }

  // ---------- encoder ----------
  // pad: [gerichte takken], posOff/negOff in meter vanaf begin/einde van het pad
  function encode(g, path, posOff, negOff) {
    const n = path.length;
    const same = (a, b) => a.length === b.length && a.every((x, i) => x === b[i]);
    const cum = [0]; path.forEach(de => cum.push(cum[cum.length - 1] + g.dlen(de)));
    // LRP's op knoopindexen 0..n (knoop i = begin van pad[i], knoop n = einde)
    const lrp = [0];
    let cur = 0;
    for (let i = cur + 2; i <= n; i++) {
      // klopt het kortste pad (eerste tak vast) van LRP 'cur' tot knoop i nog met de locatie?
      let ok;
      if (cum[i] - cum[cur] > 15000) ok = false;
      else if (i < n) {
        const sp = shortest(g, g.to(path[cur]), g.from(path[i]));
        ok = sp && same([path[cur], ...sp.edges], path.slice(cur, i));
      } else {   // laatste LRP: inkomende lijn ligt ook vast
        const sp = shortest(g, g.to(path[cur]), g.from(path[n - 1]));
        ok = sp && same([path[cur], ...sp.edges, path[n - 1]], path.slice(cur, n));
      }
      if (!ok) { lrp.push(i - 1); cur = i - 1; }
    }
    lrp.push(n);

    const pts = lrp.map((k, j) => {
      const last = j === lrp.length - 1;
      const node = last ? g.to(path[n - 1]) : g.from(path[k]);
      const ll = g.net.nodes[node];
      let bear, frc, fow;
      // bearing langs de lijn zelf (encoder en decoder meten identiek; korter dan 20 m = tot het lijneinde)
      if (!last) { bear = lineBearing(g, path[k], false); frc = g.frc(path[k]); fow = g.fow(path[k]); }
      else { bear = lineBearing(g, path[n - 1], true); frc = g.frc(path[n - 1]); fow = g.fow(path[n - 1]); }
      const p = { lat: ll[0], lon: ll[1], frc, fow, bear, node };
      if (!last) {
        const k2 = lrp[j + 1];
        p.dnp = cum[k2] - cum[k];
        p.lfrcnp = Math.max(...path.slice(k, k2).map(de => g.frc(de)));
      }
      return p;
    });
    const loc = { lrps: pts, posOff, negOff, path, length: cum[n] - posOff - negOff };
    loc.binary = toBinary(loc);
    loc.base64 = b64(loc.binary);
    return loc;
  }

  // ---------- binair formaat ----------
  const sgn = x => (x > 0 ? 1 : x < 0 ? -1 : 0);
  const degToInt = d => Math.trunc(sgn(d) * 0.5 + d * (1 << 24) / 360);
  const intToDeg = i => (i - sgn(i) * 0.5) * 360 / (1 << 24);
  const bearVal = b => Math.min(31, Math.floor(b / BEAR_STAP));
  const dnpVal = d => Math.min(255, Math.floor(d / DNP_STAP));

  function toBinary(loc) {
    const B = [];
    const put = (v, n) => { for (let i = n - 1; i >= 0; i--) B.push((v >> (8 * i)) & 255); };
    B.push(0x0B);                                     // lijnlocatie, attributen, versie 3
    const L = loc.lrps;
    let pLat, pLon;
    L.forEach((p, j) => {
      const last = j === L.length - 1;
      if (j === 0) {
        put(degToInt(p.lon) & 0xFFFFFF, 3); put(degToInt(p.lat) & 0xFFFFFF, 3);
        pLon = intToDeg(degToInt(p.lon)); pLat = intToDeg(degToInt(p.lat));
      } else {
        const dLon = Math.round((p.lon - pLon) * 1e5), dLat = Math.round((p.lat - pLat) * 1e5);
        put(dLon & 0xFFFF, 2); put(dLat & 0xFFFF, 2);
        pLon += dLon / 1e5; pLat += dLat / 1e5;
      }
      B.push(((p.frc & 7) << 3) | (p.fow & 7));
      if (!last) {
        B.push(((p.lfrcnp & 7) << 5) | bearVal(p.bear));
        B.push(dnpVal(p.dnp));
      } else {
        const pf = loc.posOff > 0 ? 1 : 0, nf = loc.negOff > 0 ? 1 : 0;
        B.push((pf << 6) | (nf << 5) | bearVal(p.bear));
        if (pf) B.push(Math.min(255, Math.floor(loc.posOff * 256 / L[0].dnp)));
        if (nf) B.push(Math.min(255, Math.floor(loc.negOff * 256 / L[L.length - 2].dnp)));
      }
    });
    return B;
  }

  function fromBinary(bytes) {
    let i = 0;
    const get = n => { let v = 0; for (let k = 0; k < n; k++) v = (v << 8) | bytes[i++]; return v; };
    const s = (v, bits) => (v & (1 << (bits - 1)) ? v - (1 << bits) : v);
    const hdr = get(1);
    const info = { version: hdr & 7, attrFlag: (hdr >> 3) & 1, pointFlag: (hdr >> 5) & 1, areaFlag: ((hdr >> 6) & 1) * 2 + ((hdr >> 4) & 1) };
    if (info.version !== 3) throw new Error('Alleen OpenLR binaire versie 3 wordt ondersteund (deze code: versie ' + info.version + ').');
    if (info.pointFlag || info.areaFlag || !info.attrFlag) throw new Error('Geen lijnlocatie: deze demo ontleedt enkel lijnlocaties (header 0x' + hdr.toString(16) + ').');
    const nLrp = Math.floor((bytes.length - 9) / 7) + 1;   // 1 + 9 + (k-2)*7 + 6 (+0..2 offsetbytes)
    const lrps = [];
    let lon = intToDeg(s(get(3), 24)), lat = intToDeg(s(get(3), 24));
    for (let j = 0; j < nLrp; j++) {
      if (j > 0) { lon += s(get(2), 16) / 1e5; lat += s(get(2), 16) / 1e5; }
      const a1 = get(1), p = { lat, lon, frc: (a1 >> 3) & 7, fow: a1 & 7 };
      if (j < nLrp - 1) {
        const a2 = get(1); p.lfrcnp = a2 >> 5; p.bear = ((a2 & 31) + 0.5) * BEAR_STAP;
        p.dnp = (get(1) + 0.5) * DNP_STAP;
      } else {
        const a4 = get(1); p.bear = ((a4 & 31) + 0.5) * BEAR_STAP;
        p.pf = (a4 >> 6) & 1; p.nf = (a4 >> 5) & 1;
      }
      lrps.push(p);
    }
    const last = lrps[lrps.length - 1];
    // offsets: bucket/256 van de lengte tussen de eerste (laatste) twee LRP's; de decoder rekent met de echte padlengte
    const posBucket = last.pf ? get(1) : null, negBucket = last.nf ? get(1) : null;
    const posOff = posBucket === null ? 0 : (posBucket + 0.5) * lrps[0].dnp / 256;
    const negOff = negBucket === null ? 0 : (negBucket + 0.5) * lrps[lrps.length - 2].dnp / 256;
    if (i !== bytes.length) throw new Error('Onverwachte lengte (' + bytes.length + ' bytes) voor ' + nLrp + ' LRP\'s.');
    return { lrps, posOff, negOff, posBucket, negBucket };
  }

  // ---------- decoder: binaire code terug op het eigen net leggen ----------
  function decode(g, ref, opts) {
    opts = Object.assign({ radius: 35, bearTol: 45, frcTol: 2 }, opts || {});
    const L = ref.lrps;
    const bdiff = (a, b) => { const d = Math.abs(a - b) % 360; return d > 180 ? 360 - d : d; };
    // kandidaten: gerichte takken die in (of voor de laatste: tot) een knoop dicht bij het LRP lopen
    const cands = L.map((p, j) => {
      const last = j === L.length - 1, out = [];
      for (let v = 0; v < g.n; v++) {
        const dd = dist([p.lat, p.lon], g.net.nodes[v]);
        if (dd > opts.radius) continue;
        for (const de of (last ? g.inc[v] : g.out[v])) {
          const b = lineBearing(g, de, last);
          const db = bdiff(b, p.bear), df = Math.abs(g.frc(de) - p.frc);
          if (db > opts.bearTol || df > opts.frcTol) continue;
          out.push({ de, node: v, score: dd / opts.radius + db / opts.bearTol + df / 3 + (g.fow(de) === p.fow ? 0 : 0.3) });
        }
      }
      return out.sort((a, b) => a.score - b.score).slice(0, 5);
    });
    const leeg = cands.findIndex(c => !c.length);
    if (leeg >= 0) return { ok: false, reden: 'Geen passende weg gevonden bij LRP ' + (leeg + 1) + '.' };
    // routes tussen opeenvolgende LRP's: alle kandidatenparen scoren, de beste houden
    let path = [], prevEnd = null;
    const segLen = [];
    for (let j = 0; j < L.length - 1; j++) {
      const last = j + 1 === L.length - 1, p = L[j];
      const tol = DNP_STAP + 0.1 * p.dnp + 2 * opts.radius;
      const filt = de => g.frc(de) <= p.lfrcnp + opts.frcTol;
      let best = null;
      for (const a of cands[j]) {
        if (prevEnd !== null && a.node !== prevEnd) continue;
        for (const b of cands[j + 1]) {
          let edges;
          if (!last) {
            if (a.node === b.node) continue;
            const sp = shortest(g, g.to(a.de), b.node, filt, p.dnp + tol);
            if (!sp) continue; edges = [a.de, ...sp.edges];
          } else if (a.de === b.de) edges = [a.de];
          else {
            const sp = shortest(g, g.to(a.de), g.from(b.de), filt, p.dnp + tol);
            if (!sp) continue; edges = [a.de, ...sp.edges, b.de];
          }
          const len = edges.reduce((s, de) => s + g.dlen(de), 0);
          if (Math.abs(len - p.dnp) > tol) continue;
          const score = a.score + b.score + 2 * Math.abs(len - p.dnp) / tol;
          if (!best || score < best.score) best = { score, edges, len, next: last ? null : b.node };
        }
      }
      if (!best) return { ok: false, reden: 'Geen route tussen LRP ' + (j + 1) + ' en ' + (j + 2) + ' met de juiste lengte.' };
      path = path.concat(best.edges); prevEnd = best.next; segLen.push(best.len);
    }
    const posOff = ref.posBucket == null ? ref.posOff : (ref.posBucket + 0.5) * segLen[0] / 256;
    const negOff = ref.negBucket == null ? ref.negOff : (ref.negBucket + 0.5) * segLen[segLen.length - 1] / 256;
    return { ok: true, path, posOff, negOff };
  }

  // geometrie van een locatie (pad + offsets) als [[lat,lon],...]
  function locGeom(g, path, posOff, negOff) {
    const pl = [];
    path.forEach((de, k) => { const gg = g.dgeom(de); pl.push(...(k ? gg.slice(1) : gg)); });
    const L = polyLen(pl);
    return subPoly(pl, posOff, Math.max(posOff, L - negOff));
  }

  function b64(bytes) {
    if (typeof btoa === 'function') return btoa(String.fromCharCode(...bytes));
    return Buffer.from(bytes).toString('base64');
  }
  function unb64(s) {
    s = s.trim();
    if (typeof atob === 'function') return Array.from(atob(s), c => c.charCodeAt(0));
    return Array.from(Buffer.from(s, 'base64'));
  }

  const OLR = { Graph, shortest, encode, decode, toBinary, fromBinary, locGeom, b64, unb64,
    dist, bearing, project, pointAlong, polyLen, subPoly, FOW_NAAM, DNP_STAP, BEAR_STAP };
  if (typeof module !== 'undefined' && module.exports) module.exports = OLR; else root.OLR = OLR;
})(typeof window !== 'undefined' ? window : globalThis);
