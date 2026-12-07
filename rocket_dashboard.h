//  Must be include as a sketch in hardwino!!!

#pragma once

static const char DASHBOARD_HTML[] PROGMEM = R"HTML(
<!doctype html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Atterrissage 2D</title>
<style>
:root{color-scheme:dark;--bg:#101820;--panel:#1b2935;--ink:#eef5f8;--muted:#a9bac5;--accent:#52d6a0;--danger:#ff6b6b;--line:#314553}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:16px system-ui,sans-serif}
main{max-width:1000px;margin:auto;padding:22px}h1{margin:0 0 6px;font-size:1.7rem}.muted{color:var(--muted)}
.card{background:var(--panel);border:1px solid var(--line);border-radius:14px;padding:18px;margin:16px 0}
.status{font-size:1.15rem;font-weight:700}.active{color:var(--accent)}.done{color:#ffc86b}.idle{color:var(--muted)}
.badge{display:inline-block;border:1px solid var(--line);border-radius:99px;padding:5px 10px;margin-top:0}
.statusRow{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(175px,1fr));gap:12px}
.metric{padding:12px;background:#12202a;border-radius:10px}.metric b{display:block;font-size:1.2rem;margin-top:4px}
label{display:block;color:var(--muted);font-size:.9rem}input{width:100%;margin-top:5px;padding:10px;border:1px solid #496170;border-radius:8px;background:#101820;color:var(--ink);font-size:1rem}
button{border:0;border-radius:9px;padding:12px 18px;font-weight:700;font-size:1rem;cursor:pointer;margin:8px 8px 0 0}
button:disabled{opacity:.5;cursor:not-allowed}[hidden]{display:none!important}
.launch{background:var(--accent);color:#09251a}.abort{background:var(--danger);color:#300b0b}
.fuel{height:12px;background:#354653;border-radius:99px;overflow:hidden;margin-top:10px}.fuel span{height:100%;display:block;background:var(--accent);width:0;transition:width .2s}
.graphWrap{width:100%;overflow:hidden}canvas{display:block;width:100%;height:330px;background:#101820;border-radius:10px}
.tableWrap{overflow-x:auto}table{width:100%;border-collapse:collapse;min-width:600px}th,td{text-align:left;padding:9px;border-bottom:1px solid var(--line)}th{color:var(--muted);font-weight:600}
.flightActions{display:flex;align-items:center;gap:12px;flex-wrap:wrap;max-width:1000px;margin:auto;padding:22px}.flightActions strong{font-size:1.1rem;color:var(--accent)}.flightActions .abort{margin:0}.flightLegend{flex-basis:100%;color:var(--muted);font-size:.9rem;line-height:1.5;padding:10px 12px;background:#12202a;border-radius:8px}
pre{white-space:pre-wrap;margin:0;color:var(--muted);font:14px ui-monospace,monospace}
</style></head><body><main id="dashboard" hidden>
<h1>Simulateur d’atterrissage 2D</h1>
<section class="card">
  <div class="statusRow"><div id="status" class="status idle">Aucune mission lancée</div><div id="outcome" class="badge">—</div></div>
  <div class="grid" style="margin-top:14px">
    <div class="metric">Position horizontale <b id="position">—</b></div>
    <div class="metric">Score (distance à la cible) <b id="score">—</b></div>
    <div class="metric">Temps de mission <b id="elapsed">—</b></div>
    <div class="metric">Carburant restant <b id="fuelText">—</b></div>
  </div>
</section>
<section class="card"><h2>Position de la navette</h2>
  <div class="muted">Point vert : cible. Ligne blanche : trajectoire. Flèche orange : nez de la navette.</div>
  <div class="muted">Alertes LCD : Gxx = vitesse verticale dangereuse près du sol (m/s); Sxx = vitesse max. latérale/verticale (m/s); Bxx = distance à la limite (m); OK = aucune alerte.</div>
  <div class="graphWrap"><canvas id="trajectory" width="900" height="330"></canvas></div>
</section>
<section class="card"><h2>Paramètres de la mission affichée</h2><pre id="missionParameters">Aucune mission lancée.</pre></section>
<section class="card"><h2>Configuration de la prochaine mission</h2>
  <form id="missionForm"><div class="grid">
  <label>Gravité (m/s²)<input name="gravity" type="number" min="0.01" step="any" required></label>
  <label>Vitesse max. d’ascension (m/s)<input name="up" type="number" min="0.01" step="any" required></label>
  <label>Vitesse max. de descente (m/s)<input name="down" type="number" min="0.01" step="any" required></label>
  <label>Vitesse latérale max. (m/s)<input name="side" type="number" min="0.01" step="any" required></label>
  <label>Carburant initial<input name="fuel" type="number" min="0" step="any" required></label>
  <label>Altitude de départ (m)<input name="altitude" type="number" min="0.1" step="any" required></label>
  <label>Vitesse d’impact max. (m/s)<input name="landing" type="number" min="0.01" step="any" required></label>
  <label>Freinage latéral (m/s²)<input name="drag" type="number" min="0" step="any" required></label>
  <label>Accélération des propulseurs (m/s²)<input name="thrust" type="number" min="0.01" step="any" required></label>
  <label>Consommation (unités/s)<input name="burn" type="number" min="0.01" step="any" required></label>
  <label>Limite horizontale (m)<input name="xlimit" type="number" min="1" step="any" required></label>
  <label>Limite verticale (m)<input name="ylimit" type="number" min="1" step="any" required></label>
  </div><button id="launch" class="launch" type="submit">Lancer la mission</button></form>
</section>
<section class="card"><h2>Historique des missions</h2><div class="tableWrap"><table>
  <thead><tr><th>#</th><th>Résultat</th><th>Score</th><th>Cible</th><th>Contact</th><th>Durée</th></tr></thead>
  <tbody id="history"><tr><td colspan="6" class="muted">Aucune mission terminée pendant cette session.</td></tr></tbody>
</table></div><div class="muted" style="margin-top:8px">Historique conservé en mémoire jusqu’au redémarrage de l’ESP32 (10 dernières missions).</div></section>
</main>
<main id="flightOnly" class="flightActions" hidden><strong>Mission en cours</strong><button id="abortActive" class="abort" type="button">Abandonner la mission en cours</button><div class="flightLegend"><b>Alertes LCD :</b> G## = vitesse de descente dangereuse près du sol (m/s); S## = vitesse la plus élevée (m/s); B## = distance à la limite la plus proche (m); OK = aucune alerte.</div></main>
<script>
const form=document.querySelector('#missionForm'),canvas=document.querySelector('#trajectory'),ctx=canvas.getContext('2d');
let plottedMissionId=-1,loadedTrajectoryMissionId=-1,historyRevision=-1,trajectory=[],lastState=null;
function secondsText(ms){const s=Math.floor(ms/1000);return `${Math.floor(s/60)}:${String(s%60).padStart(2,'0')}`}
function setText(id,value){document.querySelector('#'+id).textContent=value}
function configText(c){return `Gravité ${c.gravity} m/s² | Ascension ${c.up} m/s | Descente ${c.down} m/s | Latéral ${c.side} m/s\nCarburant ${c.fuel} | Départ ${c.altitude} m | Seuil d’impact ${c.landing} m/s\nFreinage ${c.drag} m/s² | Poussée ${c.thrust} m/s² | Consommation ${c.burn}/s\nLimites : ±${c.xlimit} m horizontalement, ${c.ylimit} m verticalement`}
function drawGraph(s){
  lastState=s;const rect=canvas.getBoundingClientRect(),dpr=window.devicePixelRatio||1;if(!rect.width)return;
  const w=Math.round(rect.width*dpr),h=Math.round(330*dpr);if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h}
  ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,rect.width,330);
  const left=48,right=14,top=16,bottom=34,pw=rect.width-left-right,ph=330-top-bottom;
  const xLimit=Math.max(1,s.limits.x),yLimit=Math.max(1,s.limits.y),px=x=>left+(x+xLimit)/(2*xLimit)*pw,py=y=>top+(1-Math.max(0,Math.min(yLimit,y))/yLimit)*ph;
  ctx.font='11px system-ui';ctx.lineWidth=1;ctx.strokeStyle='#2c3c48';ctx.fillStyle='#a9bac5';
  for(let i=0;i<=4;i++){const x=left+pw*i/4;ctx.beginPath();ctx.moveTo(x,top);ctx.lineTo(x,top+ph);ctx.stroke();ctx.fillText(String(Math.round(-xLimit+2*xLimit*i/4)),x-10,top+ph+16);const y=top+ph*i/4;ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(left+pw,y);ctx.stroke();ctx.fillText(String(Math.round(yLimit*(1-i/4))),4,y+4)}
  ctx.fillText('x (m)',left+pw/2-12,326);ctx.save();ctx.translate(13,top+ph/2);ctx.rotate(-Math.PI/2);ctx.fillText('y (m)',0,0);ctx.restore();
  if(!s.hasMission){ctx.fillStyle='#a9bac5';ctx.fillText('Lancez une mission pour afficher sa trajectoire.',left+12,top+24);return}
  ctx.strokeStyle='#52d6a0';ctx.lineWidth=2;ctx.setLineDash([5,4]);ctx.beginPath();ctx.moveTo(px(s.target),py(0));ctx.lineTo(px(s.target),py(Math.max(5,yLimit*.08)));ctx.stroke();ctx.setLineDash([]);
  ctx.fillStyle='#52d6a0';ctx.beginPath();ctx.arc(px(s.target),py(0),5,0,Math.PI*2);ctx.fill();
  if(trajectory.length>1){ctx.strokeStyle='#dce9ef';ctx.lineWidth=2;ctx.beginPath();trajectory.forEach((p,i)=>i?ctx.lineTo(px(p.x),py(p.y)):ctx.moveTo(px(p.x),py(p.y)));ctx.stroke()}
  const angle=s.roll*Math.PI/180,originX=px(s.x),originY=py(s.y),arrowLength=24;
  const tipX=originX+Math.sin(angle)*arrowLength,tipY=originY-Math.cos(angle)*arrowLength;
  ctx.strokeStyle='#ffbd4a';ctx.fillStyle='#ffbd4a';ctx.lineWidth=3;ctx.beginPath();ctx.moveTo(originX,originY);ctx.lineTo(tipX,tipY);ctx.stroke();
  const headLength=8,headAngle=.55;ctx.beginPath();ctx.moveTo(tipX,tipY);ctx.lineTo(tipX-headLength*Math.sin(angle-headAngle),tipY+headLength*Math.cos(angle-headAngle));ctx.lineTo(tipX-headLength*Math.sin(angle+headAngle),tipY+headLength*Math.cos(angle+headAngle));ctx.closePath();ctx.fill();
  ctx.fillStyle='#fff';ctx.beginPath();ctx.arc(px(s.x),py(s.y),6,0,Math.PI*2);ctx.fill();
}
async function refreshHistory(){const r=await fetch('/history?ts='+Date.now(),{cache:'no-store'});if(!r.ok)throw new Error('Historique indisponible');const h=await r.json();historyRevision=h.revision;const body=document.querySelector('#history');body.replaceChildren();if(!h.items.length){const row=body.insertRow(),cell=row.insertCell();cell.colSpan=6;cell.className='muted';cell.textContent='Aucune mission terminée pendant cette session.';return}for(const item of h.items){const row=body.insertRow();[item.number,item.result,`${item.score.toFixed(2)} m`,`${item.target.toFixed(1)} m`,`${item.finalX.toFixed(1)} m`,secondsText(item.elapsedMs)].forEach(v=>{row.insertCell().textContent=v})}}
async function loadMissionTrajectory(id){const r=await fetch('/trajectory?id='+id+'&ts='+Date.now(),{cache:'no-store'});if(!r.ok)throw new Error('Trajectoire indisponible');const t=await r.json();trajectory=t.points;loadedTrajectoryMissionId=id}
async function refresh(){try{
  const response=await fetch('/state?ts='+Date.now(),{cache:'no-store'});if(!response.ok)throw new Error('État indisponible');const s=await response.json();
  document.querySelector('#dashboard').hidden=s.active;document.querySelector('#flightOnly').hidden=!s.active;if(s.active)return;
  setText('status',!s.hasMission?'Aucune mission lancée':s.active?'Mission en cours':'Mission terminée');document.querySelector('#status').className='status '+(!s.hasMission?'idle':s.active?'active':'done');
  const reason=s.status.replace(/^(Succès|Échec|Abandon)\s*[:—-]\s*/i,'');
  setText('outcome',s.hasMission&&!s.active?`${s.outcome} — ${reason}`:s.hasMission?s.outcome:'—');
  setText('position',s.hasMission?`${s.x.toFixed(1)} m (cible ${s.target.toFixed(1)} m)`:'—');
  setText('score',s.hasMission?`${s.score.toFixed(2)} m`:'—');setText('elapsed',s.hasMission?secondsText(s.elapsedMs):'—');
  setText('fuelText',s.hasMission?`${s.fuel.toFixed(0)}/${s.fuelCapacity.toFixed(0)}`:'—');
  document.querySelector('#launch').disabled=s.active;document.querySelector('#launch').textContent=s.hasMission&&!s.active?'Lancer une nouvelle mission':'Lancer la mission';
  for(const name of ['gravity','up','down','side','fuel','altitude','landing','drag','thrust','burn','xlimit','ylimit']){const input=form.elements[name];input.disabled=s.active;if(document.activeElement!==input)input.value=s.config[name]}
  setText('missionParameters',s.hasMission?configText(s.missionConfig):'Aucune mission lancée. Les valeurs du formulaire sont celles de la prochaine mission.');
  if(s.missionId!==plottedMissionId){plottedMissionId=s.missionId;loadedTrajectoryMissionId=-1;trajectory=[]}
  if(s.hasMission&&!s.active&&loadedTrajectoryMissionId!==s.missionId)await loadMissionTrajectory(s.missionId);
  drawGraph(s);if(s.historyRevision!==historyRevision)await refreshHistory();
}catch(e){setText('status','Connexion à l’ESP32 interrompue');document.querySelector('#status').className='status done'}finally{setTimeout(refresh,250)}}
form.addEventListener('submit',async e=>{e.preventDefault();const launch=document.querySelector('#launch');launch.disabled=true;try{let r=await fetch('/config',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams(new FormData(form)),cache:'no-store'});if(!r.ok)throw new Error(await r.text());r=await fetch('/launch',{method:'POST',cache:'no-store'});if(!r.ok)throw new Error(await r.text());}catch(err){alert(err.message);launch.disabled=false}});
document.querySelector('#abortActive').addEventListener('click',async()=>{const r=await fetch('/abort',{method:'POST',cache:'no-store'});if(!r.ok)alert(await r.text())});
window.addEventListener('resize',()=>{if(lastState)drawGraph(lastState)});refresh();
</script></body></html>
)HTML";
