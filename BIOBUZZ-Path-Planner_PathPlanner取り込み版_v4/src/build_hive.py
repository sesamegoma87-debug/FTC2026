"""BIOBUZZ-Path-Planner.html に、PathPlanner の取り込みと「止まらずに通る」を足す。
使い方: python build_hive.py BIOBUZZ-Path-Planner.html 経路計算の元になるindex.html 出力先.html"""
import sys, pathlib
src, base, out = sys.argv[1:4]
here = pathlib.Path(__file__).parent
s = open(src, encoding="utf-8", newline="").read()
b = open(base, encoding="utf-8", newline="").read()
# 角を丸めた1本の道の計算（Drivetrain.java の planPath と同じもの）
i = b.index("var My=.25,Sy="); wa = b[i:b.index("function Jh(", i)]
assert "function Wa(" in wa
def sub(old, new):
    global s
    assert s.count(old) == 1, (s.count(old), old[:80])
    s = s.replace(old, new)
js = "".join((here / f).read_text(encoding="utf-8") for f in ["pathplanner-import.js", "hive-adapter.js"])
assert "</script" not in js
sub('<script>(()=>{var zs=', "<script>\n" + js + "</script>\n<script>(()=>{var zs=")
sub('<button id="popen">経路を開く</button>', '<button id="ppopen" title=".path / .auto を読み込む">PathPlannerを開く</button><button id="popen">経路を開く</button>')
# 走る時間と位置の計算
sub('function xt(s){let e={...s.start},n=0,t=0,o=[];for(let r of s.nodes){',
    'var viaPath=(()=>{var kn=n=>n*Math.PI/180;' + wa + 'return Wa})();'
    'function viaChain(s,i,e){let n=s.nodes,k=i;for(;n[k].via&&n[k+1]?.type==="DRIVE";)k++;let p=n.slice(i,k+1);'
    'return k>i&&[e,...p].every(o=>[o.x,o.y,o.h].every(Number.isFinite))?{P:viaPath(e,p,ce),i,k,t:0}:null}'
    'function viaLeg(c,i){let j=i-c.i,t0=c.t,T=Math.max(0,c.P.stationsT[j]-t0),a=c.P.at(t0),b=c.P.at(t0+T);c.t=t0+T;'
    'return{T,D:Math.hypot(b.x-a.x,b.y-a.y),dH:c.P.headings[j+1]-c.P.headings[j],via:i<c.k,at:t=>c.P.at(t0+Math.max(0,Math.min(T,t)))}}'
    'function xt(s){let e={...s.start},n=0,t=0,o=[],vc=null;for(let[ri,r]of s.nodes.entries()){')
sub('if(r.type==="DRIVE")a=eo(i,r);else', 'if(r.type==="DRIVE"){vc??=viaChain(s,ri,i);a=vc?viaLeg(vc,ri):eo(i,r);vc&&ri===vc.k&&(vc=null)}else')
sub('u=p=a.T>0?a.T+ce.SETTLE_TIME:0', 'u=p=a.T>0?a.T+(a.via?0:ce.SETTLE_TIME):0')
# Java
sub('return[`drive.driveTo(${i}, ${a}, ${c});`,`座標(${i}, ${a})へ 向き${c}°`]',
    'return s.prof.via?[`drive.via(${i}, ${a}, ${c});`,`座標(${i}, ${a})を通って 向き${c}°（止まらない）`]:[`drive.driveTo(${i}, ${a}, ${c});`,`座標(${i}, ${a})へ 向き${c}°`]')
sub('前提: 問題3を直した Drivetrain.java（readPose() のある版）${o', '前提: 問題3を直した Drivetrain.java（readPose() のある版${t.steps.some(A=>A.prof?.via)?"に via を足したもの":""}）${o')
sub('修正版のDrivetrain.java${xe.hive', '${q.steps.some(A=>A.prof?.via)?"via を足した":"修正版の"}Drivetrain.java${xe.hive')
# Java の読み戻し（受入確認の照合）
sub('a[2]==="driveTo"?(t=', 'a[2]==="driveTo"||a[2]==="via"?(t=')
sub('(x?r(f.pose,p.to):', '(x?r(f.pose,p.to)&&(m.type!=="DRIVE"||f.call.startsWith(p.prof.via?"via(":"driveTo(")):')
# シューターの目標は HiveTeleOp と同じ本当の 1000 RPM。300 は PPR を直す前の表示値
sub('def:{rpm:300}', 'def:{rpm:1000}')
sub('Ae("SPIN",{rpm:300})', 'Ae("SPIN",{rpm:1000})')
sub('description:"HiveAutoV2と同じ経路。', 'description:"HiveAutoV2と同じ経路（RPMだけ1000）。')
sub('o("fatal","RPMは300〜1500（Shooter.javaの制限）",f))',
    'o("fatal","RPMは300〜1500（Shooter.javaの制限）",f),f.rpm>=300&&f.rpm<=400&&o("confirm",`[要確認: RPM] ${f.rpm} RPMはPPRを28に直す前の表示値とみられる。直す前の300は本当の約990、400は約1310（HiveTeleOp.javaの記載）。いまのHiveTeleOpは1000`,f))')
# 回収ON / OFF（FTC2026code の Collector.java の start() / stop() を呼ぶ）
sub('AIM_WAIT:{label:"照準待ち"', 'COLLECT_ON:{label:"回収ON",java:"Collector.start",def:{}},COLLECT_OFF:{label:"回収OFF",java:"Collector.stop",def:{}},AIM_WAIT:{label:"照準待ち"')
sub('"SPIN","SPIN_STOP","AIM_WAIT","FIRE","SHOT","WAIT"]]]', '"SPIN","SPIN_STOP","COLLECT_ON","COLLECT_OFF","AIM_WAIT","FIRE","SHOT","WAIT"]]]')
sub('"LimelightTurretController"],fo=["GeneratedAuto",', '"LimelightTurretController","Collector"],fo=["CollectTest","GeneratedAuto",')
# Java
sub('case"AIM_WAIT":return[`fireSequence(', 'case"COLLECT_ON":return["collector.start();","回収ON"];case"COLLECT_OFF":return["collector.stop();","回収OFF"];case"AIM_WAIT":return[`fireSequence(')
sub('let M=0;for(;M<m.length&&', 'let hasC=s.nodes.some(A=>A.type==="COLLECT_ON"||A.type==="COLLECT_OFF"),M=0;for(;M<m.length&&')
sub('    private HiveShotSystem shot;', '    private HiveShotSystem shot;${hasC?"\\n    private Collector collector;":""}')
sub('        shot  = new HiveShotSystem(hardwareMap);', '        shot  = new HiveShotSystem(hardwareMap);${hasC?"\\n        collector = new Collector(hardwareMap); // Config に collect_motor が要る":""}')
sub('        stopTicker();\n        shot.stop();', '        stopTicker();\n${hasC?"        collector.stop();\\n":""}        shot.stop();')
sub('LimelightTurretController.java":""}\n実機検証', 'LimelightTurretController.java":""}${s.nodes.some(A=>/^COLLECT_/.test(A.type))?"、Collector.java（Config に collect_motor）":""}\n実機検証')
sub('Shooter.java、LimelightTurretController.java":""}と組で使う。`', 'Shooter.java、LimelightTurretController.java":""}${b.plan.nodes.some(A=>/^COLLECT_/.test(A.type))?"、Collector.java":""}と組で使う。`')
# 読み戻し（最後の後片付けの stop() は手順として数えない）
sub('s.indexOf("waitForStart();"))),r=[]', 's.indexOf("waitForStart();"))).split("stopTicker();")[0],r=[]')
sub('(?:(drive|shot)\\.)?', '(?:(drive|shot|collector)\\.)?')
sub('a[2]==="driveTo"||a[2]==="via"?(t=', 'a[1]==="collector"?p(a[2]==="start"?"COLLECT_ON":"COLLECT_OFF"):a[2]==="driveTo"||a[2]==="via"?(t=')
# 検査
sub('f.type==="SPIN_STOP"&&(p=0),(f.type==="AIM_WAIT"', 'f.type==="SPIN_STOP"&&(p=0),f.type==="COLLECT_ON"&&(colOn?o("warn","もう回収ONになっている",f):colSeen||o("confirm","[要確認: 回収] 回る向き・強さ・拾える位置と時間は実機で未確認。先に Collect Test で確かめる。Config に collect_motor がないと INIT で止まる",f),colOn=colSeen=!0),f.type==="COLLECT_OFF"&&(colOn||o("warn","回収ONより前にある。何も止まらない",f),colOn=!1),(f.type==="AIM_WAIT"')
sub('let u=!1,p=0;return n.steps.forEach', 'let u=!1,p=0,colOn=!1,colSeen=!1;return n.steps.forEach')
# 再生中の表示
sub('let t=Q.INIT,o=!1,r=0,i=0,', 'let col=null,t=Q.INIT,o=!1,r=0,i=0,')
sub('f.type==="SPIN_STOP"&&(r=0);let M=', 'f.type==="SPIN_STOP"&&(r=0),f.type==="COLLECT_ON"&&(col=!0),f.type==="COLLECT_OFF"&&(col=!1);let M=')
sub('{ang:t,on:o,rpm:r,spin0:x,', '{ang:t,on:o,rpm:r,col,spin0:x,')
sub('RPMの指示`:"停止"}</b></p>${Kn(t)}`', 'RPMの指示`:"停止"}</b></p>${Kn(t)}${b.plan.nodes.some(r=>r.type==="COLLECT_ON")?`<p><b>回収 ${e.col?"ON":"OFF"}</b></p>`:""}`')
# 例: 2回倒して駐車するオート（auto/TwoTipParkAuto.java の、全部うまくいったときの順番）
sub('<option value="drive">GeneratedAutoと同じ経路</option>', '<option value="drive">GeneratedAutoと同じ経路</option><option value="twotip">2回倒して駐車（TwoTipParkAutoの順番）</option>')
sub('}),empty:()=>({', '}),twotip:()=>{let D=(x,y,h)=>Ae("DRIVE",{x,y,h}),S=cell=>Ae("SHOT",{timeout:2,cell}),W=sec=>Ae("WAIT",{sec});return{...structuredClone(Ct),className:"TwoTipParkPlan",opName:"TwoTipParkPlan",description:"2回倒して駐車するオートの、全部うまくいったときの順番（表示と計画用）。本番は TwoTipParkAuto.java を使う。この経路から出すJavaには、撃ち直し・時間切れの駐車・倒れたかの確認・弱い力での前進が入らない",nodes:[Ae("SPIN",{rpm:1000}),D(-14.5,-55.5,90),Ae("TURRET_ON"),S("start"),W(.3),D(-53,-23.4,180),Ae("COLLECT_ON"),D(-55.6,-23.4,180),W(2),Ae("COLLECT_OFF"),D(-38,55,90),S("tipped"),D(-23.4,53,90),Ae("COLLECT_ON"),D(-23.4,55.6,90),W(2),Ae("COLLECT_OFF"),D(-38,55,90),S("tipped"),D(-57,40,90)]}},empty:()=>({')
# 保存と読み込み
sub('.map(u=>[u,c[u]]))}))', '.map(u=>[u,c[u]])),...(c.type==="DRIVE"&&c.via?{via:!0}:{})}))')
sub('t.push(Ae(p.type,l))', 'p.type==="DRIVE"&&p.via===!0&&(l.via=!0),t.push(Ae(p.type,l))')
# 画面
sub('${k(n.x)}　Y ${k(n.y)}　${k(X(n.h))}°`;case', '${k(n.x)}　Y ${k(n.y)}　${k(X(n.h))}°${s.prof.via?"　通過":""}`;case')
sub('n("h","向き",t.h,"°",5);case"SPIN_TO"',
    'n("h","向き",t.h,"°",5)+`<label class="ck" style="grid-column:1/-1"><input type="checkbox" data-via="${e.id}"${e.via?" checked":""}>止まらずに通る（次も移動のときだけ。Javaは drive.via）</label>`;case"SPIN_TO"')
sub('let e=s.target;if(e.dataset.mv)', 'let e=s.target;if(e.dataset.via)ve(()=>{let n=ct(e.dataset.via);e.checked?n.via=!0:delete n.via});else if(e.dataset.mv)')
sub('fill:P?.42:.09,edge:P?1:.45', 'fill:P?.42:L.prof?.via?.02:.09,edge:P?1:L.prof?.via?.12:.45')
sub('window.__planner={S:b,', 'hivePathPlanner({S:b,node:Ae,label:e=>me[e].label,load:Us,toast:ie,pathOf:(e,n)=>viaPath(e,n,ce)});window.__planner={S:b,')
open(out, "w", encoding="utf-8", newline="").write(s)
