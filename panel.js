"use strict";
const byId = id => document.getElementById(id);
const all = selector => Array.from(document.querySelectorAll(selector));
const token = document.querySelector('meta[name="module-a"]').content;
const text = (id, value) => { byId(id).textContent = value; };
const objectLabels = {target_box_red:"Красный куб", target_box_green:"Зелёный куб", target_sphere:"Шар"};
const colors = {green:"#16854a",blue:"#286ab6",red:"#c63535",yellow:"#db9a11",off:"#72838b"};
let current = {}, axisMode, selectedCell = 1, gesture = null, errorText = "", lastError = 0;
let lastEvents = "", lastRecords = "";

function notify(message) {
  errorText = message;
  lastError = Date.now();
  text("notice", message);
}
async function command(action, params={}) {
  const response = await fetch("command",{method:"POST",headers:{"Content-Type":"application/json","X-Module-A":token},
    body:JSON.stringify({action,...params})});
  const reply = await response.json();
  if (!response.ok) throw new Error(reply.error || "Команда отклонена");
  return reply.result;
}
function run(action, params={}) {
  return command(action,params).catch(e=>notify(e.message));
}
function table(id, rows, empty) {
  const body = byId(id);
  body.replaceChildren();
  if (!rows.length) {
    const td = body.insertRow().insertCell();
    td.colSpan = 7;
    td.textContent = empty;
  } else {
    for (const row of rows) {
      const tr = body.insertRow();
      for (const value of row) tr.insertCell().textContent = value;
    }
  }
}
function finishGesture() {
  const g = gesture;
  gesture = null;
  if (!g) return;
  g.released = true;
  clearInterval(g.timer);
  if (g.id) run("stop",{gesture:g.id});
}
function holdButton(button, params, allowPulse=false) {
  const pulse = () => allowPulse && byId("jogStyle").value==="pulse";
  button.addEventListener("click",()=>{if(pulse() && !button.disabled) run("pulse",params());});
  async function start(e) {
    if (pulse() || button.disabled || gesture || (e.type==="pointerdown" && e.button!==0)) return;
    e.preventDefault();
    if (e.type==="pointerdown") button.setPointerCapture(e.pointerId);
    const g = {released:false};
    gesture = g;
    try {
      g.id = await command("jog",params());
      if (g.released) { await command("stop",{gesture:g.id}); return; }
      g.timer = setInterval(async()=>{
        if (g.sending || g.released) return;
        g.sending = true;
        try { await command("hold",{gesture:g.id}); }
        catch (err) { finishGesture(); notify(err.message); }
        finally { g.sending = false; }
      },90);
    } catch (err) {
      if (gesture===g) finishGesture();
      notify(err.message);
    }
  }
  button.addEventListener("pointerdown",start);
  for (const event of ["pointerup","pointercancel","lostpointercapture","blur"]) button.addEventListener(event,finishGesture);
  button.addEventListener("keydown",e=>{ if (e.key==="Enter" && !e.repeat) start(e); });
  button.addEventListener("keyup",e=>{ if (e.key==="Enter") finishGesture(); });
}
window.addEventListener("blur",finishGesture);
document.addEventListener("visibilitychange",()=>{ if (document.hidden) finishGesture(); });
function makeAxes(mode) {
  axisMode = mode;
  const cart = mode==="MoveL";
  text("axis-label",cart ? "Декартовы оси · основание" : "Сочленения манипулятора");
  const unit = cart ? "мм/с" : "°/с";
  byId("speed").replaceChildren(...(cart?[10,25,50,100]:[2,5,10,20]).map(v=>new Option(v+" "+unit,v)));
  byId("axes").replaceChildren();
  (cart?["X","Y","Z"]:["J1","J2","J3","J4","J5","J6"]).forEach((label,axis)=>{
    const row = document.createElement("div");
    row.className="axis";
    const name = document.createElement("b");
    name.textContent=label;
    row.append(name);
    for (const direction of [-1,1]) {
      const b = document.createElement("button");
      b.textContent=(direction===1?"+ ":"− ")+label;
      holdButton(b,()=>({mode,axis,direction,value:Number(byId("speed").value)}),true);
      row.append(b);
    }
    byId("axes").append(row);
  });
}
const allowed = {connect:["disconnected"],on:["off"],manual:["ready","pause"],pause:["ready","manual","home"],
  home:["ready","manual","pause"],off:["ready","manual","pause"],reset:["estop"]};
const fmt = (value,scale=1,places=1) => Number.isFinite(value)?(value*scale).toFixed(places):"—";
function render(s) {
  current=s;
  const d=s.data, powered=["ready","manual"].includes(s.phase), manual=s.phase==="manual";
  text("connection",s.connected?"●  Связь с MotionCore":"○  Без подключения");
  text("status",s.title+(s.pauseAfter?" · затем пауза":""));
  byId("beacon").style.background=colors[s.color];
  text("notice",s.fault || Object.values(s.errors).join(" · ") || (Date.now()-lastError<5000?errorText:""));
  for (const b of all("[data-act]")) {
    b.disabled = b.dataset.act==="estop"?!s.connected:!allowed[b.dataset.act].includes(s.phase);
    if (b.dataset.act==="connect" || b.dataset.act==="reset") b.hidden=b.disabled;
  }
  if (axisMode!==s.mode) makeAxes(s.mode);
  for (const b of all("[data-mode]")) {b.disabled=!manual;b.setAttribute("aria-pressed",String(b.dataset.mode===s.mode));}
  for (const b of all("#axes button,[data-rail],[data-step]")) b.disabled=!manual;
  byId("grip").disabled=!powered || s.gripBusy; byId("belt").disabled=!powered;
  byId("lamp").disabled=!powered && s.phase!=="pause";
  text("grip",d.grip?"Открыть схват":"Закрыть схват");text("gripState",s.connected?(d.grip?"Закрыт":"Открыт"):"—");
  const nearest = Object.entries(d.objects || {}).map(([name, p]) => ({
    name, z:p[2], distance:Math.hypot(...p.map((v, i) => v - d.tcp[i]))
  })).sort((a,b) => a.distance-b.distance)[0];
  text("gripObject",nearest ? `Ближайшая деталь: ${objectLabels[nearest.name]} · высота центра ${fmt(nearest.z,1000)} мм` : "");
  text("belt",d.belt?"Стоп":"Пуск");text("beltState",s.connected?(d.belt?"Команда «в движении»":"Остановлен"):"—");
  text("lamp",s.lamp?"Погасить":"Включить");
  const rgb = (d.rgb||[]).map(v=>Math.round(v)).join("");
  const lampColors={"000":"Погашена","100":"Красный","010":"Зелёный","001":"Синий","110":"Жёлтый"};
  text("lampState",s.connected?(lampColors[rgb]||"RGB "+d.rgb.join(" / ")):"—");
  text("rail",fmt(d.rail,1000)+" мм"+(s.moving==="rail"?" · в движении":""));
  const tcp=d.tcp||[];
  [...byId("pose").children].forEach((item,i)=>{item.lastChild.textContent=i<3?fmt(tcp[i],1000)+" мм":fmt(tcp[i],180/Math.PI)+"°";});
  table("joints",Array.from({length:6},(_,i)=>["J"+(i+1),fmt(d.joints?.[i],180/Math.PI,2),fmt(d.joints?.[i],1,4),d.ticks?.[i]??"—","—"]));
  table("objects",Object.entries(d.objects||{}).map(([key,v])=>[objectLabels[key],...v.map(n=>fmt(n,1000))]),"Ожидание телеметрии");
  const summary = Object.values(objectLabels).map(label=>[label,s.stats.filter(r=>r[3]===label).length]);
  summary.push(["Норма / брак",s.stats.filter(r=>r[4]==="Норма").length+" / "+s.stats.filter(r=>r[4]==="Брак").length],["Закрытия схвата",s.closed]);
  byId("totals").replaceChildren(...summary.map(([name,count])=>{const row=document.createElement("div");row.className="total";row.append(name);const b=document.createElement("b");b.textContent=count;row.append(b);return row;}));
  text("pending",s.pending?"К подтверждению · "+s.pending[3]+" · "+s.pending[2]+" с":"Ожидание переноса");
  byId("record").disabled=byId("discard").disabled=!s.pending || (!powered && s.phase!=="pause");
  const recordsKey=JSON.stringify(s.stats);
  if(recordsKey!==lastRecords){lastRecords=recordsKey;table("records",[...s.stats].reverse().map(r=>[r[1].slice(11,23),r[3],r[4],r[5],r[2],r[6]]),"Подтверждённых переносов пока нет");}
  const eventsKey=JSON.stringify(s.events.at(-1));
  if(eventsKey!==lastEvents){lastEvents=eventsKey;byId("events").replaceChildren(...[...s.events].reverse().map(([when,msg])=>{const line=document.createElement("div");line.className="event";const t=document.createElement("time");t.dateTime=when;t.textContent=when.slice(11,23);line.append(t,msg);return line;}));}
  for(const k of ["log","stats"]) byId(k+"Link").hidden=!s.paths[k];
  text("files",Object.values(s.paths).length?"Автосохранение · "+Object.values(s.paths).join(" / "):"");
}
async function poll(){
  try {
    const r=await fetch("state",{cache:"no-store",signal:AbortSignal.timeout(3500)});
    if(!r.ok)throw Error("Нет ответа");
    render(await r.json());
  } catch(e){
    finishGesture();
    text("connection","○  Нет связи с панелью");
    text("notice","Связь прервана. Показания устарели.");
    for(const b of all("[data-act],#axes button,[data-mode],[data-step],[data-rail],#grip,#belt,#lamp,#record")) b.disabled=true;
  } finally {setTimeout(poll,180);}
}
for(const b of all("[data-tab]")) b.onclick=()=>{
  finishGesture();
  for(const v of all(".view"))v.hidden=v.id!==b.dataset.tab;
  for(const t of all("[data-tab]"))if(t===b)t.setAttribute("aria-current","page");else t.removeAttribute("aria-current");
};
for(const b of all("[data-act]"))b.onclick=()=>{finishGesture();run(b.dataset.act);};
for(const b of all("[data-mode]"))b.onclick=()=>{finishGesture();run("mode",{mode:b.dataset.mode});};
for(const id of ["grip","belt","lamp"])byId(id).onclick=()=>run(id,{on:!(id==="lamp"?current.lamp:current.data[id])});
for(const b of all("[data-rail]"))holdButton(b,()=>({mode:"rail",axis:0,value:Number(byId("railV").value),direction:Number(b.dataset.rail)}));
for(const b of all("[data-step]"))b.onclick=()=>run("rail_step",{mode:"rail",value:Number(byId("railStep").value),direction:Number(b.dataset.step)});
function target(){text("target",byId("quality").value==="Брак"?"Сброс брака":"П"+byId("pallet").value+" / "+String(selectedCell).padStart(2,"0"));for(const b of all("#grid button"))b.setAttribute("aria-pressed",String(Number(b.textContent)===selectedCell));}
for(let i=1;i<=16;i++){const b=document.createElement("button");b.textContent=String(i).padStart(2,"0");b.onclick=()=>{selectedCell=i;target();};byId("grid").append(b);}
for(const id of ["quality","pallet"])byId(id).onchange=target;
byId("record").onclick=()=>run("record",{pallet:Number(byId("pallet").value),cell:selectedCell,quality:byId("quality").value});
byId("discard").onclick=()=>run("discard");
for(const b of all("[data-save]"))b.onclick=()=>run("save",{kind:b.dataset.save,path:byId(b.dataset.save+"Path").value});
for(const label of ["X","Y","Z","Rz","Ry","Rx"]){const box=document.createElement("div"),small=document.createElement("small"),value=document.createElement("strong");small.textContent=label;value.textContent="—";box.append(small,value);byId("pose").append(box);}
target();
poll();

const officialScene = new URL("https://vf72wi4tcktrqk7g.vm.motioncore.ru:3000/ru/app");
if (location.hostname.endsWith(".vm.motioncore.ru")) officialScene.hostname=location.hostname;
byId("sceneLink").href=officialScene.href;
function showScene(visible) {
  byId("scenePanel").hidden=!visible;
  byId("station").classList.toggle("split",visible);
  byId("sceneToggle").textContent=visible?"Скрыть 3D":"Показать 3D рядом";
  byId("sceneToggle").setAttribute("aria-pressed",String(visible));
  if (visible && !byId("sceneFrame").hasAttribute("src")) byId("sceneFrame").src=officialScene.href;
}
new ResizeObserver(([entry])=>{
  const w=entry.contentRect.width,h=entry.contentRect.height;
  if(w>0 && h>0){const scale=Math.min(1,w/1000);const el=byId("sceneFrame");el.style.width=w/scale+"px";el.style.height=h/scale+"px";el.style.transform="scale("+scale+")";}
}).observe(byId("sceneViewport"));
byId("sceneToggle").onclick=()=>showScene(byId("scenePanel").hidden);
showScene(window.innerWidth>=1000);
