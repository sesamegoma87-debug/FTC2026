/*
 * PathPlanner（FRC向けの経路作成アプリ）の .path / .auto を BIOBUZZ Path Planner に取り込む。
 *   convert() … 計算だけ（画面なし）。ベジェ曲線を、このアプリの「止まらずに通る点」（drive.via）の列に直す
 *   open()    … 取り込みの画面
 * 長さは、PathPlanner が m、このアプリが in。角度はどちらも左回りが +。
 */
(function (root) {
  "use strict";
  const IN = 0.0254;
  const SAMPLES_PER_SEGMENT = 120;
  const MAX_VIA = 60;
  const r2 = (n) => Math.round(n * 100) / 100;
  const norm = (d) => { const x = ((d % 360) + 360) % 360; return x > 180 ? x - 360 : x; };
  const deg2 = (d) => r2(norm(d));
  const delta = (a, b) => norm(b - a);
  const num = (v, name) => {
    if (typeof v !== "number" || !Number.isFinite(v)) throw new Error(`${name} が数値ではありません`);
    return v;
  };
  const point = (p, name) => {
    if (!p || typeof p !== "object") throw new Error(`${name} がありません`);
    return { x: num(p.x, `${name}.x`), y: num(p.y, `${name}.y`) };
  };
  // Java のコメントに入れる名前。改行と \ を除く（Java では \u がコメントの中でも解釈される）
  const safe = (s) => String(s ?? "").replace(/[\r\n\u2028\u2029\\]+/g, " ").replace(/\*\//g, "* /").trim().slice(0, 80) || "名前なし";

  // ---------- 読み取り ----------
  function parseFile(name, text) {
    const base = name.split(/[\\/]/).pop();
    let j;
    try { j = JSON.parse(text.replace(/^\uFEFF/, "")); } catch (e) { throw new Error(`「${base}」を JSON として読めません`); }
    const title = base.replace(/\.(path|auto)$/i, "");
    if (/\.auto$/i.test(base)) {
      if (!j || !j.command) throw new Error(`「${base}」は PathPlanner の .auto ではありません（command がありません）`);
      if (j.choreoAuto) throw new Error(`「${base}」は Choreo の経路を使う auto なので、読み込めません`);
      return { kind: "auto", name: title, command: j.command };
    }
    if (!j || !Array.isArray(j.waypoints)) throw new Error(`「${base}」は PathPlanner の .path ではありません（waypoints がありません）`);
    if (j.waypoints.length < 2) throw new Error(`「${base}」の点が2つ未満です`);
    const w = j.waypoints.map((p, i) => ({
      a: point(p.anchor, `waypoints[${i}].anchor`),
      prev: p.prevControl ? point(p.prevControl, `waypoints[${i}].prevControl`) : null,
      next: p.nextControl ? point(p.nextControl, `waypoints[${i}].nextControl`) : null,
    }));
    const start = j.idealStartingState ?? j.previewStartingState ?? null; // 後ろは 2024 年の形式
    return {
      kind: "path", name: title, waypoints: w,
      startRot: num(start?.rotation ?? 0, "開始の向き"), hasStartRot: !!start,
      endRot: num(j.goalEndState?.rotation ?? 0, "終わりの向き"), endVel: num(j.goalEndState?.velocity ?? 0, "終わりの速さ"),
      targets: (j.rotationTargets ?? []).map((t) => ({ pos: num(t.waypointRelativePos ?? 0.5, "rotationTargets の位置"), deg: num(t.rotationDegrees ?? 0, "rotationTargets の角度") })),
      zones: (j.pointTowardsZones ?? []).map((z) => ({ p: point(z.fieldPosition, "pointTowardsZones の位置"), off: num(z.rotationOffset ?? 0, "rotationOffset"), min: num(z.minWaypointRelativePos, "minWaypointRelativePos"), max: num(z.maxWaypointRelativePos, "maxWaypointRelativePos") })),
      markers: (j.eventMarkers ?? []).map((m) => ({ name: m.name || commandNames(m.command).join(", ") || "名前なし", pos: num(m.waypointRelativePos ?? 0, "eventMarkers の位置") })),
      speedZones: (j.constraintZones ?? []).length,
    };
  }

  function commandNames(c) {
    if (!c) return [];
    if (c.type === "named") return [c.data?.name ?? "名前なし"];
    if (c.type === "wait") return [`待ち ${c.data?.waitTime ?? 0}秒`];
    return (c.data?.commands ?? []).flatMap(commandNames);
  }

  // auto の命令を、上から順の一覧にする
  function flatten(c, out, warn) {
    const d = c?.data ?? {};
    const kids = d.commands ?? [];
    switch (c?.type) {
      case "sequential": kids.forEach((k) => flatten(k, out, warn)); break;
      case "path": out.push({ type: "path", name: d.pathName }); break;
      case "wait": out.push({ type: "wait", sec: Math.max(0, num(d.waitTime ?? 0, "waitTime")) }); break;
      case "named": out.push({ type: "named", name: d.name ?? "名前なし" }); break;
      case "parallel": case "race": case "deadline": {
        const hasPath = (k) => k?.type === "path" || (k?.data?.commands ?? []).some(hasPath);
        const moving = kids.filter(hasPath);
        if (moving.length > 1) throw new Error("同時に走る経路が2つ以上ある auto は読み込めません");
        const names = kids.filter((k) => !hasPath(k)).flatMap(commandNames);
        if (moving.length) {
          if (names.length) out.push({ type: "note", text: `次の経路と同時: ${names.map(safe).join(", ")}`, names: names.map(safe) });
          flatten(moving[0], out, warn);
          if (c.type !== "parallel" && names.length) warn(`${c.type} グループの「途中で打ち切る」動きは再現しません（経路は最後まで走ります）`);
        } else {
          const only = (k) => (k?.type === "wait" ? num(k.data?.waitTime ?? 0, "waitTime") : k?.type === "sequential" ? (k.data?.commands ?? []).reduce((s, x) => s + only(x), 0) : 0);
          kids.flatMap(commandNames).filter((n) => !/^待ち /.test(n)).forEach((n) => out.push({ type: "named", name: n }));
          const sec = kids.map(only);
          const t = !sec.length ? 0 : c.type === "deadline" ? sec[0] : Math.max(...sec);
          if (t > 0) out.push({ type: "wait", sec: t });
        }
        break;
      }
      default: if (c) warn(`知らない命令「${safe(c.type)}」を飛ばしました`);
    }
    return out;
  }

  // ---------- 曲線 ----------
  // PathPlannerLib と同じ決め方: 向きの目標の間は、道のりに対してコサインの形で回る
  function sampleCurve(path, toField, startRotField, rotOffset) {
    const w = path.waypoints, pts = [];
    for (let i = 0; i + 1 < w.length; i++) {
      const p0 = w[i].a, p3 = w[i + 1].a, p1 = w[i].next ?? p0, p2 = w[i + 1].prev ?? p3;
      for (let k = i ? 1 : 0; k <= SAMPLES_PER_SEGMENT; k++) {
        const t = k / SAMPLES_PER_SEGMENT, u = 1 - t;
        const b = [u * u * u, 3 * u * u * t, 3 * u * t * t, t * t * t];
        const m = { x: b[0] * p0.x + b[1] * p1.x + b[2] * p2.x + b[3] * p3.x, y: b[0] * p0.y + b[1] * p1.y + b[2] * p2.y + b[3] * p3.y };
        pts.push({ ...toField(m), m, pos: i + t, rot: null });
      }
    }
    pts[0].s = 0;
    for (let i = 1; i < pts.length; i++) pts[i].s = pts[i - 1].s + Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    const last = pts.length - 1;
    for (const t of path.targets) {
      const i = Math.max(1, Math.min(last - 1, Math.round(t.pos * SAMPLES_PER_SEGMENT)));
      pts[i].rot = t.deg + rotOffset;
    }
    for (let i = 1; i < last; i++) {
      const z = path.zones.find((q) => pts[i].pos >= q.min && pts[i].pos <= q.max);
      if (z) pts[i].rot = (Math.atan2(z.p.y - pts[i].m.y, z.p.x - pts[i].m.x) * 180) / Math.PI + z.off + rotOffset;
    }
    pts[0].rot = startRotField;
    pts[last].rot = path.endRot + rotOffset;
    let prev = 0, h = pts[0].rot;
    pts[0].h = h;
    for (let i = 1; i <= last; i++) {
      if (pts[i].rot == null) continue;
      const d = delta(pts[prev].rot, pts[i].rot), L = pts[i].s - pts[prev].s;
      for (let k = prev + 1; k <= i; k++) {
        const t = L > 1e-9 ? (pts[k].s - pts[prev].s) / L : 1;
        pts[k].h = h + (d * (1 - Math.cos(Math.PI * t))) / 2;
      }
      h += d; prev = i;
    }
    return pts;
  }

  // 曲線の上から点を選ぶ。アプリが実際に走る道（角を丸めた道）と比べて、ずれが上限に入るまで点を足す
  function fit(pts, geom, tol, headTol) {
    const last = pts.length - 1, total = pts[last].s;
    const evaluate = (idx) => {
      const run = geom.pathOf({ x: pts[0].x, y: pts[0].y, h: pts[0].h }, idx.slice(1).map((i) => ({ x: pts[i].x, y: pts[i].y, h: pts[i].h })));
      const n = Math.max(60, Math.ceil(run.length / 0.5)), line = [];
      let s = 0;
      for (let k = 0; k <= n; k++) {
        const q = run.at((run.total * k) / n);
        if (k) s += Math.hypot(q.x - line[k - 1].x, q.y - line[k - 1].y);
        line.push({ x: q.x, y: q.y, h: q.h, s });
      }
      const len = Math.max(s, 1e-9), win = 0.06 * len + 3;
      let worst = { score: -1, i: 0 }, dev = 0, head = 0, from = 0;
      for (let i = 0; i <= last; i++) {
        const want = (pts[i].s / Math.max(total, 1e-9)) * len;
        while (from < n && line[from + 1].s < want - win) from++;
        let best = Infinity, bh = 0;
        for (let k = from; k < n && line[k].s <= want + win; k++) {
          const a = line[k], b = line[k + 1], dx = b.x - a.x, dy = b.y - a.y, l2 = dx * dx + dy * dy;
          const t = l2 > 1e-12 ? Math.max(0, Math.min(1, ((pts[i].x - a.x) * dx + (pts[i].y - a.y) * dy) / l2)) : 0;
          const d = Math.hypot(pts[i].x - a.x - dx * t, pts[i].y - a.y - dy * t);
          if (d < best - 1e-9) { best = d; bh = a.h + delta(a.h, b.h) * t; }
        }
        const he = Math.abs(delta(bh, pts[i].h));
        dev = Math.max(dev, best); head = Math.max(head, he);
        const score = Math.max(best / tol, he / headTol);
        if (score > worst.score) worst = { score, i };
      }
      return { dev, head, worst, line };
    };
    const MINGAP = 1; // in
    let idx = [0, last], e = evaluate(idx);
    while (e.worst.score > 1 && idx.length < MAX_VIA) {
      let k = idx.findIndex((v) => v > e.worst.i);
      if (k < 1) k = idx.length - 1;
      // 一番ずれている区間の、道のりの真ん中に点を足す。短い区間なら、次に長い区間を割る
      const gaps = [];
      for (let g = 1; g < idx.length; g++) gaps.push([Math.abs(g - k), -(pts[idx[g]].s - pts[idx[g - 1]].s), g]);
      gaps.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
      const pick = gaps.find((g) => -g[1] > 2 * MINGAP && idx[g[2]] - idx[g[2] - 1] > 1);
      if (!pick) break;
      const a = idx[pick[2] - 1], b = idx[pick[2]], mid = (pts[a].s + pts[b].s) / 2;
      let m = a + 1;
      while (m < b - 1 && pts[m].s < mid) m++;
      idx.splice(pick[2], 0, m);
      e = evaluate(idx);
    }
    if (e.worst.score <= 1) {
      for (let k = idx.length - 2; k >= 1; k--) { // なくても上限に入る点は消す
        const t = idx.filter((_, i) => i !== k), q = evaluate(t);
        if (q.worst.score <= 1) { idx = t; e = q; }
      }
    }
    return { idx, dev: e.dev, head: e.head, line: e.line, ok: e.worst.score <= 1 };
  }

  // ---------- 変換 ----------
  /** opt: origin "corner"|"center", rot 0/90/180/270, side (m), dx, dy (in), tol (in), headTol (deg) */
  function convert(files, target, opt, geom) {
    const warnings = [], warn = (m) => { if (!warnings.includes(m)) warnings.push(m); };
    const o = { origin: "corner", rot: 0, side: 3.6576, dx: 0, dy: 0, tol: 0.5, headTol: 5, inner: 70.58, ...opt };
    const c = o.origin === "corner" ? o.side / 2 : 0, q = (o.rot * Math.PI) / 180, cos = Math.round(Math.cos(q)), sin = Math.round(Math.sin(q));
    const toField = (p) => {
      const x = (p.x - c) / IN, y = (p.y - c) / IN;
      return { x: x * cos - y * sin + o.dx, y: x * sin + y * cos + o.dy };
    };
    const paths = new Map(files.filter((f) => f.kind === "path").map((f) => [f.name, f]));
    const items = target.kind === "auto" ? flatten(target.command, [], warn) : [{ type: "path", name: target.name }];
    const missing = [...new Set(items.filter((i) => i.type === "path" && !paths.has(i.name)).map((i) => i.name))];
    if (missing.length) throw new Error(`経路ファイルが足りません: ${missing.map((m) => `${m}.path`).join("、")}。一緒に選んでください`);
    if (!items.some((i) => i.type === "path")) throw new Error("この auto には経路が入っていません");

    const steps = [], parts = [];
    let n = 0, start = null, pose = null, comments = 0;
    const id = () => `pp${Date.now().toString(36)}_${n++}`;
    const raw = (text, pp) => { steps.push({ id: id(), type: "raw", text: `        ${text}`, ...(o.meta ? { pp } : {}) }); };
    const note = (text, pp) => { comments++; raw(`// PathPlanner: ${text}`, pp); };
    const drive = (p, via) => {
      const r = geom.relative(start, p);
      pose = { x: p.x, y: p.y, h: p.h };
      steps.push({ id: id(), type: "drive", x: r2(r.x), y: r2(r.y), h: deg2(r.h), ...(via ? { via: true } : {}) });
    };
    // 最初の経路の前に命令があっても、スタートの姿勢は最初の経路で決まる
    const first = paths.get(items.find((i) => i.type === "path").name);
    const f0 = toField(first.waypoints[0].a);
    start = { x: r2(f0.x), y: r2(f0.y), h: deg2(first.startRot + o.rot) };
    pose = { ...start };
    if (!first.hasStartRot) warn(`「${first.name}」に開始の向きが入っていないので、0° としました`);

    items.forEach((it, i) => {
      if (it.type === "wait") { if (it.sec > 0) raw(`sleep(${Math.round(it.sec * 1000)});`, { kind: "wait", sec: it.sec }); return; }
      if (it.type === "named") { note(`命令「${safe(it.name)}」をここで実行`, { kind: "named", name: safe(it.name) }); return; }
      if (it.type === "note") { note(it.text, { kind: "with", names: it.names }); return; }
      const p = paths.get(it.name), s = toField(p.waypoints[0].a);
      const gap = Math.hypot(s.x - pose.x, s.y - pose.y);
      if (gap > 0.5) { warn(`「${p.name}」の始まりが前の終わりから ${r2(gap)} in 離れているので、まっすぐつなぐ移動を足しました`); drive({ ...s, h: pose.h }, false); }
      if (parts.length && p.hasStartRot && Math.abs(delta(pose.h, p.startRot + o.rot)) > 2) warn(`「${p.name}」の始まりの向きが前の終わりと違うので、前の終わりの向きから回り始めます`);
      const pts = sampleCurve(p, toField, pose.h, o.rot);
      if (pts[pts.length - 1].s < 0.5) { warn(`「${p.name}」は長さがほとんどないので飛ばしました`); return; }
      const fitd = fit(pts, geom, o.tol, o.headTol);
      if (!fitd.ok) warn(`「${p.name}」は曲がりがきつく、ずれを上限（${o.tol} in・${o.headTol}°）に収められませんでした`);
      for (const m of p.markers) note(`「${p.name}」の途中（${Math.round((100 * pts[Math.max(0, Math.min(pts.length - 1, Math.round(m.pos * SAMPLES_PER_SEGMENT)))].s) / pts[pts.length - 1].s)}%）で「${safe(m.name)}」`, { kind: "marker", name: safe(m.name) });
      const nextIsPath = items[i + 1]?.type === "path" && !paths.get(items[i + 1].name).markers.length;
      const through = p.endVel > 0 && nextIsPath;
      if (p.endVel > 0 && !through) warn(`「${p.name}」は終わりの速さが 0 ではありませんが、ここでは止まります`);
      const k = fitd.idx;
      for (let j = 1; j < k.length; j++) drive(pts[k[j]], j < k.length - 1 || through);
      if (p.speedZones) warn("速さの制限（Constraint Zone）は使いません");
      if (pts.some((t) => Math.abs(t.x) > o.inner || Math.abs(t.y) > o.inner)) warn(`「${p.name}」がコートの外に出ています。原点・向き・一辺の長さを確かめてください（FRC のコートの大きさで描いた経路かもしれません）`);
      parts.push({ name: p.name, curve: pts.map((t) => ({ x: t.x, y: t.y })), run: fitd.line, via: k.length - 2, dev: fitd.dev, head: fitd.head, length: pts[pts.length - 1].s, anchors: p.waypoints.map((w) => toField(w.a)) });
    });
    if (!parts.length) throw new Error("走れる経路がありません");
    return { name: target.name, start: { alliance: start.x <= 0 ? "red" : "blue", ...start }, steps, parts, comments, warnings };
  }

  // ---------- 画面 ----------
  const CSS = `
  dialog.ppi { width: min(940px, 94vw); max-height: 92vh; border: 0; border-radius: 14px; padding: 0; color: var(--text); background: var(--panel); box-shadow: var(--shadow2); }
  dialog.ppi::backdrop { background: #17202e59; }
  .ppi-h { padding: 16px 20px; border-bottom: 1px solid var(--line); } .ppi-h b { font-size: 16px; }
  .ppi-b { display: grid; grid-template-columns: minmax(0, 1fr) 320px; gap: 20px; padding: 20px; }
  .ppi-b svg { width: 100%; display: block; border-radius: 10px; background: #edeff3; }
  .ppi-side { display: flex; flex-direction: column; gap: 12px; }
  .ppi-f { display: flex; justify-content: flex-end; gap: 8px; padding: 12px 20px; border-top: 1px solid var(--line); position: sticky; bottom: 0; background: var(--panel); }
  .ppi-k { font-size: 12px; color: var(--muted); display: flex; gap: 16px; margin-top: 8px; flex-wrap: wrap; } .ppi-k i { display: inline-block; width: 18px; height: 3px; vertical-align: middle; margin-right: 6px; }
  .ppi-w { margin: 0; padding: 8px 12px 8px 28px; border-radius: 8px; background: var(--warn-bg); font-size: 13px; } .ppi-e { padding: 8px 12px; border-radius: 8px; background: var(--red-bg); color: var(--red); font-size: 13px; }
  @media (max-width: 760px) { .ppi-b { grid-template-columns: minmax(0, 1fr); } }`;
  const el = (tag, props = {}, ...kids) => { const e = Object.assign(document.createElement(tag), props); e.append(...kids.filter((k) => k != null)); return e; };
  const svg = (tag, a) => { const e = document.createElementNS("http://www.w3.org/2000/svg", tag); for (const k in a) e.setAttribute(k, a[k]); return e; };

  function pickFiles(api) {
    const input = el("input", { type: "file", multiple: true, accept: ".path,.auto" });
    input.style.display = "none";
    input.onchange = () => { const f = [...input.files]; input.remove(); if (f.length) openFiles(f, api); };
    input.oncancel = () => input.remove();
    document.body.append(input); input.click();
  }

  async function openFiles(list, api) {
    const use = [...list].filter((f) => /\.(path|auto)$/i.test(f.name)), files = [], errors = [];
    for (const f of use) { try { files.push(parseFile(f.name, await f.text())); } catch (e) { errors.push(e.message); } }
    if (!files.length) { api.alert(errors.join("\n") || "PathPlanner の .path か .auto を選んでください"); return; }
    dialog(files, errors, api);
  }

  function dialog(files, errors, api) {
    if (!document.getElementById("ppi-css")) document.head.append(el("style", { id: "ppi-css", textContent: CSS + (api.css ?? "") }));
    const targets = [...files.filter((f) => f.kind === "auto"), ...files.filter((f) => f.kind === "path")];
    const opt = (v, t) => el("option", { value: v, textContent: t });
    const sel = (...o) => el("select", {}, ...o);
    const nums = (v, step) => el("input", { type: "number", value: v, step });
    const fld = (t, e) => el("label", { className: "fld" }, el("span", { className: "lab", textContent: t }), e);
    const what = sel(...targets.map((t, i) => opt(i, `${t.name}（${t.kind === "auto" ? "auto 全体" : "経路1本"}）`)));
    const origin = sel(opt("corner", "コートの左下の角"), opt("center", "コートの中心"));
    const rot = sel(...[0, 90, 180, 270].map((d) => opt(d, d ? `左に ${d}° 回す` : "そのまま")));
    const side = nums(3.6576, 0.001), dx = nums(0, 0.5), dy = nums(0, 0.5);
    const tol = sel(opt(0.25, "0.25 in（点が多い）"), opt(0.5, "0.5 in"), opt(1, "1 in（点が少ない）"), opt(2, "2 in"));
    tol.value = "0.5";
    const info = el("div", { className: "hint" }), warnBox = el("div"), view = svg("svg", { viewBox: "-76 -76 152 152" });
    const ok = el("button", { className: "primary", textContent: "取り込む" }), cancel = el("button", { textContent: "キャンセル" });
    const key = (c, t) => { const i = el("i"); i.style.background = c; return el("span", {}, i, t); };
    const d = el("dialog", { className: "ppi" },
      el("div", { className: "ppi-h" }, el("b", { textContent: "PathPlanner の経路を取り込む" })),
      el("div", { className: "ppi-b" },
        el("div", {}, view, el("div", { className: "ppi-k" }, key("#e08a1e", "PathPlanner の曲線"), key("#2563eb", "取り込んだ後に走る道"))),
        el("div", { className: "ppi-side" }, fld("取り込むもの", what), fld("PathPlanner の原点", origin), fld("コートの向き", rot), fld("PathPlanner でのコートの一辺 (m)", side),
          el("div", { className: "fields2" }, fld("右へずらす (in)", dx), fld("上へずらす (in)", dy)), fld("曲線とのずれの上限", tol), info, warnBox)),
      el("div", { className: "ppi-f" }, cancel, ok));
    let result = null;
    const draw = () => {
      view.replaceChildren();
      const g = svg("g", { transform: "scale(1,-1)" }), W = api.field.wall.inner;
      view.append(g);
      g.append(svg("rect", { x: -W, y: -W, width: 2 * W, height: 2 * W, fill: "#f8f9fb", stroke: "#8b94a5", "stroke-width": 1.2 }));
      for (const e of api.field.tileGrid.edges.slice(1, -1)) g.append(svg("path", { d: `M${e} ${-W}V${W}M${-W} ${e}H${W}`, stroke: "#dde1e8", "stroke-width": 0.4 }));
      for (const z of api.field.zones) if (z.kind !== "allianceArea") g.append(svg("rect", { x: z.rect[0], y: z.rect[1], width: z.rect[2] - z.rect[0], height: z.rect[3] - z.rect[1], fill: z.alliance === "red" ? "#c8322f33" : "#2563eb33" }));
      const top = api.state().robot.height + api.state().robot.margin;
      for (const ob of api.field.obstacles) for (const b of ob.boxes) if (b.z0 < top && b.z1 > 0) g.append(svg("rect", { x: b.x0, y: b.y0, width: b.x1 - b.x0, height: b.y1 - b.y0, fill: "#5d677a66" }));
      if (!result) return;
      const line = (p) => "M" + p.map((q) => `${r2(q.x)} ${r2(q.y)}`).join("L");
      for (const p of result.parts) {
        g.append(svg("path", { d: line(p.curve), fill: "none", stroke: "#e08a1e", "stroke-width": 2.4, opacity: 0.6 }), svg("path", { d: line(p.run), fill: "none", stroke: "#2563eb", "stroke-width": 0.9 }));
        for (const a of p.anchors) g.append(svg("circle", { cx: a.x, cy: a.y, r: 1.5, fill: "#fff", stroke: "#b56a10", "stroke-width": 0.7 }));
      }
      const s = result.start, a = (s.h * Math.PI) / 180;
      g.append(svg("circle", { cx: s.x, cy: s.y, r: 2.4, fill: "#1a7f45" }), svg("path", { d: `M${s.x} ${s.y}l${9 * Math.cos(a)} ${9 * Math.sin(a)}`, stroke: "#1a7f45", "stroke-width": 1.2 }));
    };
    const update = () => {
      result = null; warnBox.replaceChildren(); info.textContent = "";
      let err = null;
      try {
        const v = { side: side.valueAsNumber, dx: dx.valueAsNumber, dy: dy.valueAsNumber };
        if (!(v.side > 0) || !Number.isFinite(v.dx) || !Number.isFinite(v.dy)) throw new Error("数値を入れてください（一辺は 0 より大きい数）");
        result = convert(files, targets[+what.value], { ...v, origin: origin.value, rot: +rot.value, tol: +tol.value, inner: api.field.wall.inner, meta: !!api.extra }, api.geom());
        const mx = (k) => Math.max(...result.parts.map((p) => p[k])), sum = (k) => result.parts.reduce((t, p) => t + p[k], 0);
        info.textContent = `長さ ${sum("length").toFixed(1)} in、止まらずに通る点 ${sum("via")} 個。曲線とのずれは最大 ${mx("dev").toFixed(2)} in、向きは最大 ${mx("head").toFixed(1)}°。スタートは X ${result.start.x}, Y ${result.start.y}, ${result.start.h}°。速さは PathPlanner の値ではなく、このアプリの設定を使う。`;
      } catch (e) { err = e.message; }
      const all = [...(result?.warnings ?? [])];
      if (result && api.extra) all.push(...api.extra(result)); else if (result?.comments) all.push(`命令とイベントマーカー ${result.comments} 個は、Java にコメントとして入ります。機構を動かす行は自分で書いてください`);
      if (errors.length || err) warnBox.append(el("div", { className: "ppi-e", textContent: [...errors, err].filter(Boolean).join("\n") }));
      if (all.length) warnBox.append(el("ul", { className: "ppi-w" }, ...all.map((t) => el("li", { textContent: t }))));
      ok.disabled = !result; draw();
    };
    for (const i of [what, origin, rot, side, dx, dy, tol]) i.addEventListener("change", update);
    const close = () => { d.close(); d.remove(); };
    cancel.onclick = close; d.addEventListener("cancel", (e) => { e.preventDefault(); close(); });
    ok.onclick = async () => {
      const r = result; if (!r) return;
      if (api.state().steps.length && !(await api.confirm(`「${r.name}」を取り込みます。今の経路は置き換わります。よろしいですか？`))) return;
      const java = { ...api.state().java, compat: false };
      if (/^[A-Za-z_]\w*$/.test(r.name)) java.className = r.name;
      api.load({ name: r.name, start: r.start, steps: r.steps, java }); close();
      api.status(`「${r.name}」を取り込みました（${r.steps.length} ステップ）。Ctrl + Z で元に戻せます`);
    };
    document.body.append(d); update(); d.showModal();
  }

  root.PathPlannerImport = { parseFile, convert, pickFiles, openFiles };
})(typeof window === "undefined" ? globalThis : window);
