// Collapse and parachutal-stall detection from an IGC file. Copied from the XC Planner (shared/collapse-detect.mjs).
/** Likely collapses on a real flight, from what the logger recorded: a sudden drop in the vario, a jolt on the g-meter, a sharp
 *  turn the pilot wasn't already making (a wing collapsed on one side turns towards it) and a drop in airspeed. Built from a
 *  club flight at Millington on 28 Aug 2023 (Oudie: VAR and ACZ every second), where the pilot reported asymmetric collapses
 *  at a thermal's edge. Loggers without a vario or g-meter in the file still get the turn, airspeed and baro signs, so at most
 *  "possible". An estimate from the trace, not a record: a hard turn into a thermal can look alike.
 *  Parachutal stalls too: airspeed well under normal for 3 s or more, sinking steadily, hardly turning (on that flight, the
 *  4 s straight after the asymmetric collapse, at about 26-28 km/h against a normal 37).
 *  Plain JavaScript so the wing simulator (a single page) can include it as it is. */

/** The extra fields of each B record, from the I record: name → [first, last] character (1-based, as the IGC spec). */
export function igcExtensions(text) {
  const m = /^I(\d{2})((?:\d{4}[A-Z0-9]{3})+)/m.exec(text); if (!m) return {};
  const out = {}; for (let k = 0; k < Number(m[1]); k++) { const s = m[2].slice(k * 7, k * 7 + 7); out[s.slice(4)] = [Number(s.slice(0, 2)), Number(s.slice(2, 4))]; }
  return out;
}
/** The fixes with any vario (VAR) and g-meter (ACZ) values, scaled to m/s and g by what they must be (the units differ by logger). */
export function igcFixes(text) {
  const ext = igcExtensions(text), fld = (l, k) => { const r = ext[k]; if (!r || l.length < r[1]) return null; const v = Number(l.slice(r[0] - 1, r[1])); return Number.isFinite(v) ? v : null; };
  const out = []; let add = 0, last = -1;
  for (const l of text.split(/\r?\n/)) { if (l[0] !== 'B' || l.length < 35) continue;
    let t = +l.slice(1, 3) * 3600 + +l.slice(3, 5) * 60 + +l.slice(5, 7) + add; if (t < last - 3600) { add += 86400; t += 86400; } last = t;
    let lat = +l.slice(7, 9) + +l.slice(9, 14) / 60000; if (l[14] === 'S') lat = -lat; let lon = +l.slice(15, 18) + +l.slice(18, 23) / 60000; if (l[23] === 'W') lon = -lon;
    if (!Number.isFinite(lat) || (lat === 0 && lon === 0)) continue;
    out.push({ t, lat, lon, pa: +l.slice(25, 30), ga: +l.slice(30, 35), var: fld(l, 'VAR') ?? fld(l, 'VAT'), acz: fld(l, 'ACZ') }); } // VAT: a total-energy vario, which some Oudie files log instead of VAR
  // scale: the vario against the barometer's own climb; the g-meter so that it reads about 1 g on average
  const vs = out.filter(p => p.var != null);
  if (vs.length > 30) { let best = 1, err = Infinity; for (const s of [1, 0.1, 0.01, 0.001]) { let e = 0; for (let i = 1; i < out.length - 1; i++) { const v = out[i].var; if (v == null) continue; const dz = (out[i + 1].pa - out[i - 1].pa) / Math.max(1, out[i + 1].t - out[i - 1].t); if (Number.isFinite(dz)) e += Math.abs(v * s - dz); } if (e < err) { err = e; best = s; } } for (const p of vs) p.var *= best; }
  else for (const p of out) p.var = null;
  const gs = out.filter(p => p.acz != null).map(p => Math.abs(p.acz)).sort((a, b) => a - b);
  if (gs.length > 30) { const med = gs[Math.floor(gs.length / 2)], s = [1, 0.1, 0.01, 0.001].reduce((b, k) => (Math.abs(med * k - 1) < Math.abs(med * b - 1) ? k : b), 1); for (const p of out) if (p.acz != null) p.acz *= s; if (Math.abs(med * s - 1) > 0.4) for (const p of out) p.acz = null; }
  else for (const p of out) p.acz = null;
  return out;
}
const wrap180 = d => ((d + 540) % 360) - 180;
const hmsOf = t => { const s = ((t % 86400) + 86400) % 86400; return `${String(Math.floor(s / 3600)).padStart(2, '0')}:${String(Math.floor(s / 60) % 60).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`; };
/** Score every second of the flight and return the likely and possible collapses. `fx`: from igcFixes. */
export function detectCollapses(fx, o = {}) {
  const n = fx.length; if (n < 60) return { events: [], hasVario: false, hasG: false, wind: null };
  const lat0 = fx[0].lat, kx = 111320 * Math.cos((lat0 * Math.PI) / 180), P = fx.map(p => ({ ...p, x: (p.lon - fx[0].lon) * kx, y: (p.lat - lat0) * 110540 }));
  for (let i = 0; i < n; i++) { const a = P[Math.max(0, i - 1)], b = P[Math.min(n - 1, i + 1)], dt = Math.max(1, b.t - a.t);
    P[i].vx = (b.x - a.x) / dt; P[i].vy = (b.y - a.y) / dt; P[i].gs = Math.hypot(P[i].vx, P[i].vy); P[i].trk = (Math.atan2(P[i].vx, P[i].vy) * 180) / Math.PI;
    P[i].vz = (b.pa - a.pa) / dt; }
  for (let i = 0; i < n; i++) { const a = P[Math.max(0, i - 1)], b = P[Math.min(n - 1, i + 1)]; P[i].turn = b.gs > 2 && a.gs > 2 ? wrap180(b.trk - a.trk) / Math.max(1, b.t - a.t) : 0; }
  // flying: from the first of 5 moving seconds to the last moving one; the first 10 s and the last 25 s don't count (launch, landing)
  let s0 = 0, s1 = n - 1; while (s0 < n - 6 && !P.slice(s0, s0 + 5).every(p => p.gs > 3)) s0++; while (s1 > s0 && P[s1].gs < 3) s1--;
  const from = s0 + 10, to = s1 - 25; if (to - from < 30) return { events: [], hasVario: false, hasG: false, wind: null };
  // the wind: the drift that makes the airspeed most nearly constant
  const F = P.slice(from, to); let best = { e: Infinity, wx: 0, wy: 0 };
  for (let a = -48; a <= 48; a += 2) for (let b = -48; b <= 48; b += 2) { const wx = a / 4, wy = b / 4; let s = 0, s2 = 0; for (const p of F) { const v = Math.hypot(p.vx - wx, p.vy - wy); s += v; s2 += v * v; } const e = s2 / F.length - (s / F.length) ** 2; if (e < best.e) best = { e, wx, wy }; }
  for (const p of P) p.tas = Math.hypot(p.vx - best.wx, p.vy - best.wy);
  const hasVario = P.some(p => p.var != null), hasG = P.some(p => p.acz != null), V = i => (P[i].var ?? P[i].vz);
  const take = P[s0].pa, raw = [];
  for (let i = from; i <= to; i++) {
    const r = [], p = P[i]; let sc = 0;
    const v0 = Math.max(...[1, 2, 3].map(k => V(Math.max(0, i - k)))), drop = v0 - V(i);
    if (V(i) <= -1.8 && drop >= 1.2) { sc += 1; r.push(`the vario fell ${drop.toFixed(1)} m/s to ${V(i).toFixed(1)}`); }
    if (hasG) { const g = [i - 1, i, i + 1].map(k => P[Math.max(0, Math.min(n - 1, k))].acz).filter(x => x != null);
      const big = Math.max(...g.map(x => Math.abs(x - 1))), jump = Math.max(...g.slice(1).map((x, k) => Math.abs(x - g[k])));
      if (big >= 0.35 || jump >= 0.45) { sc += big >= 0.6 ? 1.5 : 1; r.push(`a jolt of ${Math.max(...g).toFixed(2)} g then ${Math.min(...g).toFixed(2)} g`); } }
    const pre = P.slice(Math.max(0, i - 5), i).map(q => q.turn), post = P.slice(i, Math.min(n, i + 8)), kick = post.reduce((b, q) => (q.gs > 3 && Math.abs(q.turn) > Math.abs(b) ? q.turn : b), 0);
    const was = pre.reduce((a, x) => a + x, 0) / Math.max(1, pre.length);
    if (Math.abs(kick) >= 30 && (Math.abs(was) < 12 || Math.sign(was) !== Math.sign(kick))) { sc += 1; r.push(`it turned ${kick < 0 ? 'left' : 'right'} at ${Math.round(Math.abs(kick))}°/s without having been turning that way`); }
    const ts = P.slice(Math.max(0, i - 2), Math.min(n, i + 5)).map(q => q.tas), dv = Math.max(...ts.slice(0, 3)) - Math.min(...ts);
    if (dv >= 2.2) { sc += 0.5; r.push(`airspeed dropped about ${Math.round(dv * 3.6)} km/h`); }
    if (sc >= 2.5) raw.push({ i, sc, r, side: Math.abs(kick) >= 30 ? (kick < 0 ? 'left' : 'right') : null, drop });
  }
  for (const e of raw) e.kind = 'collapse';
  // parachutal stall: a run of 3+ s well under the usual airspeed, sinking, barely turning (the wind's estimate makes airspeed
  // uncertain by a few km/h, so it has to be well under: about a fifth less than usual, and at least 2.2 m/s)
  const tasF = P.slice(from, to).map(q => q.tas).sort((a, b) => a - b), tMed = tasF[Math.floor(tasF.length / 2)] ?? 10, slow = Math.min(0.78 * tMed, tMed - 2.2);
  for (let i = from; i <= to - 2; i++) { const w = P.slice(i, i + 3); if (!w.every((q, k) => q.tas <= slow && V(i + k) <= -1.2 && Math.abs(q.turn) < 25)) continue;
    let j = i + 2; while (j + 1 <= to && P[j + 1].tas <= slow && V(j + 1) <= -1.0 && Math.abs(P[j + 1].turn) < 25) j++;
    const seg = P.slice(i, j + 1), tas = seg.reduce((a, q) => a + q.tas, 0) / seg.length, sink = seg.reduce((a, q, k) => a + V(i + k), 0) / seg.length;
    const after = raw.filter(c => c.kind === 'collapse' && P[i].t - P[c.i].t >= 0 && P[i].t - P[c.i].t <= 12).sort((a, b) => b.sc - a.sc)[0], sc = 2 + (after ? 1.5 : 0) + (sink <= -2.5 ? 1 : 0);
    const r = [`airspeed about ${Math.round(tas * 3.6)} km/h for ${seg.length} s (usually about ${Math.round(tMed * 3.6)})`, `sinking ${(-sink).toFixed(1)} m/s`, 'hardly turning: the wing slow and mushing'];
    if (after) r.push(`straight after the collapse at ${P[after.i].t % 86400 >= 0 ? hmsOf(P[after.i].t) : ''}`);
    raw.push({ i, sc, r, side: null, kind: 'parachutal' }); i = j; }
  raw.sort((a, b) => a.i - b.i);
  const ev = []; for (const e of raw) { const l = ev[ev.length - 1]; if (l && l.kind === e.kind && P[e.i].t - P[l.i].t <= 10) { if (e.sc > l.sc) ev[ev.length - 1] = e; } else ev.push(e); }
  const need = hasG && hasVario ? 3.5 : hasG || hasVario ? 3 : Infinity;   // without either, never more than possible
  return { hasVario, hasG, wind: { fromDeg: Math.round(((Math.atan2(-best.wx, -best.wy) * 180) / Math.PI + 360) % 360), ms: Math.hypot(best.wx, best.wy) },
    events: ev.map(e => { const p = P[e.i]; return { t: p.t, lat: p.lat, lon: p.lon, alt: p.pa, aboveTakeoff: p.pa - take, score: e.sc, kind: e.kind, level: e.sc >= (e.kind === 'parachutal' ? (hasVario || hasG ? 3.5 : Infinity) : need) ? 'likely' : 'possible', side: e.side, reasons: e.r, vario: V(e.i), drop: e.drop ?? null, g: p.acz }; }).filter(e => o.all || e.level === 'likely' || e.score >= 2.5) };
}
