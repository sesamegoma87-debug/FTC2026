/* BIOBUZZ-Path-Planner.html（発射・タレットのノードがある版）に、PathPlanner の取り込みをつなぐ */
window.hivePathPlanner = function (h) {
  "use strict";
  const IN = 25.4, val = (k) => k.split(".").reduce((t, x) => t?.[x], h.S.cfg)?.value ?? null;
  const key = (n) => n.toLowerCase().replace(/[\s_\-()]/g, "");
  const TABLE = [
    ["SHOT", ["shoot", "shot", "fire", "launch", "発射", "照準して発射"]], ["SPIN", ["spinup", "spin", "shooteron", "startshooter", "シューター回転"]],
    ["SPIN_STOP", ["spinstop", "spindown", "shooteroff", "stopshooter", "シューター停止"]], ["TURRET_ON", ["turreton", "タレットon"]],
    ["TURRET_OFF", ["turretoff", "タレットoff"]], ["COLLECT_ON", ["collecton", "startcollect", "collect", "intakeon", "startintake", "intake", "回収on"]], ["COLLECT_OFF", ["collectoff", "stopcollect", "intakeoff", "stopintake", "回収off"]],
    ["AIM_WAIT", ["aim", "aimwait", "照準待ち"]]];
  const INSTANT = ["SPIN", "SPIN_STOP", "TURRET_ON", "TURRET_OFF", "COLLECT_ON", "COLLECT_OFF"];
  const typeOf = (n) => TABLE.find(([, names]) => names.includes(key(n)))?.[0] ?? null;
  // 取り込んだ手順を、このプランナーのノードにする
  const convert = (r) => {
    const nodes = [], used = [], lost = [];
    const act = (n, type) => { nodes.push(h.node(type)); used.push(`${n} → ${h.label(type)}`); };
    for (const s of r.steps) {
      if (s.type === "drive") { nodes.push(h.node("DRIVE", { x: s.x, y: s.y, h: s.h, ...(s.via ? { via: true } : {}) })); continue; }
      const p = s.pp;
      if (p.kind === "wait") nodes.push(h.node("WAIT", { sec: p.sec }));
      if (p.kind === "named") { const t = typeOf(p.name); t ? act(p.name, t) : lost.push(`${p.name}（対応するノードがない）`); }
      if (p.kind === "with") for (const n of p.names) { const t = typeOf(n); INSTANT.includes(t) ? act(n, t) : lost.push(`${n}（走りながらの動作は入れられない）`); }
      if (p.kind === "marker") lost.push(`${p.name}（経路の途中の動作は入れられない）`);
    }
    return { nodes, used, lost };
  };
  const box = (r) => ({ x0: r.x[0] / IN, x1: r.x[1] / IN, y0: r.y[0] / IN, y1: r.y[1] / IN, z0: 0, z1: 999 });
  const api = {
    get field() {
      const W = (val("field.wall_inner_half") ?? 1791.5) / IN, t = (val("field.tile_pitch") ?? 597) / IN;
      const zone = (k, kind) => (val(`field.${k}`) ?? []).map((z) => { const b = box(z); return { kind, alliance: z.alliance, rect: [b.x0, b.y0, b.x1, b.y1] }; });
      const ob = [val("field.hive_frame_footprint"), ...(val("field.flowers") ?? [])].filter(Boolean);
      return { wall: { inner: W }, tileGrid: { edges: [-W, -2 * t, -t, 0, t, 2 * t, W] }, zones: [...zone("loading_zones", "loading"), ...zone("gardens", "garden")], obstacles: [{ boxes: ob.map(box) }] };
    },
    state: () => ({ robot: { height: 18, margin: 0 }, steps: h.S.plan.nodes, java: {} }),
    geom: () => ({ relative: (_, p) => p, pathOf: h.pathOf }),
    status: h.toast, alert: h.toast,
    confirm: async () => true, // 取り込みは「元に戻す」で戻せる
    extra: (r) => { const c = convert(r), out = []; if (c.used.length) out.push(`ノードになる命令: ${c.used.join("、")}`); if (c.lost.length) out.push(`入らない命令: ${c.lost.join("、")}`); return out; },
    load: (r) => {
      const p = h.S.plan, name = /^[A-Za-z_]\w*$/.test(r.name) ? r.name : p.className;
      h.load({ alliance: r.start.alliance, start: { x: r.start.x, y: r.start.y, h: r.start.h }, podProfile: p.podProfile, className: name, opName: name, description: `PathPlanner の ${r.name.replace(/[\r\n]/g, " ")} を取り込んだ経路`, nodes: convert(r).nodes });
    },
    css: `
  dialog.ppi{--text:var(--ink);--muted:var(--mute);--shadow2:0 12px 32px #0004;--warn-bg:#fff3cc;--red-bg:#fbe9f4}
  .ppi .fld{display:flex;flex-direction:column;gap:3px;font-size:12px;color:var(--mute)}.ppi .fld>:is(input,select){font-size:13px;color:var(--ink);width:100%}
  .ppi .fields2{display:grid;grid-template-columns:1fr 1fr;gap:8px}.ppi button.primary{background:var(--ink);color:#fff;border-color:var(--ink)}.ppi button.primary:hover:not(:disabled){background:#3b474b}`,
  };
  const open = document.getElementById("ppopen");
  open.onclick = () => PathPlannerImport.pickFiles(api);
  // ファイルを画面に落としたとき（.path / .auto だけを受け取り、ほかは元の処理に渡す）
  document.addEventListener("drop", (e) => {
    const f = [...(e.dataTransfer?.files ?? [])];
    if (!f.some((x) => /\.(path|auto)$/i.test(x.name))) return;
    e.preventDefault(); e.stopImmediatePropagation(); PathPlannerImport.openFiles(f, api);
  }, true);
};
