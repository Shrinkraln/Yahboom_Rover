"use strict";
const STALE = {pose:1000, map:2000, scan:1000, image:2000};

// ---------- 状态 ----------
const lastMs = {pose:0, map:0, scan:0, image:0, health:0};
const streamCount = {pose:0, map:0, scan:0, image:0};
const offline = {pose:false, map:false, scan:false, image:false};
let monoCount = 0, monoBad = 0, watchdogTicks = 0;
let projected=[], projectedAt=0;
let pose = null, mapInfo = null, lastScan = null, displayMode = "both";
let estopArmed = 0, estopTimer = null;
let socket = null;

// ---------- 元素 ----------
const $ = id => document.getElementById(id);
const connChip = $("conn"), banner = $("banner"), cardsEl = $("cards"), tlEl = $("tl");
const mapCv = $("map"), camImg = $("cam"), camPh = $("camPh");
const offCv = document.createElement("canvas");
let cachedMap=null;

// ---------- 显示模式切换（只地图 / 只雷达 / 叠加） ----------
document.querySelectorAll(".modebtns button").forEach(b =>
  b.addEventListener("click", () => {
    document.querySelectorAll(".modebtns button").forEach(x => x.classList.remove("on"));
    b.classList.add("on");
    displayMode = b.dataset.mode;
    $("denoise").parentElement.hidden=displayMode==="both" && ["survey","observe"].includes(routeMode);
    $("scanTools").hidden=displayMode==="map";
    drawScene();
  }));

// ---------- 连接 ----------
function bridgeTarget(){
  const q = new URLSearchParams(location.search).get("bridge");
  if (q && /^(localhost|127\.0\.0\.1):[0-9]+$/.test(q)) return "http://"+q;
  return "http://127.0.0.1:5000";
}
function showNoBridge(target){
  connChip.textContent = "未找到桥";
  connChip.classList.add("bad");
  $("hintTarget").textContent = target || "—";
  $("noBridgeHint").classList.add("show");
}
const defaultPrompt=$("instr").placeholder;
const sampleButtons=Array.from(document.querySelectorAll(".chips button[data-q]"));
const originalSamples=sampleButtons.map(b=>[b.textContent,b.dataset.q]);
let reviewToken=null,reviewTimer=null,lastStatus=0,routeMode="",car=null;
const words={forward:"前进",back:"后退",left:"左移",right:"右移",ccw:"左转",cw:"右转"};
const states={DISABLED:"PWM 未使能",NO_LINK:"遥测断开",NO_SCAN:"等待雷达",BLIND:"扫描覆盖不足",
  OBSTACLE:"近障停车",TIMEOUT:"等待指令",INVALID:"指令无效",NEED_ZERO:"等待零速",RUN_LIMIT:"连续运行超时",
  ESTOP:"急停锁存",FEEDBACK:"轮速反馈异常锁存",OVERRUN:"控制超时",STALE:"状态过期",READY:"就绪"};
const directions=Array.from(document.querySelectorAll("#pad [data-dir]"));
let jogChoice="",jogBusy=false;
function jogBlock(){
  if(!socket?.connected || !car || Date.now()-lastStatus>1200)return "等待桥接服务连接";
  if(car.mode==="observe")return "只读建图";
  if(car.mode==="agent")return "由外部 Agent 控制";
  if(car.local_estop || estopArmed)return "急停处理中或已锁定";
  if(!car.live)return "";
  if(!Number.isFinite(car.age) || car.age>.45)return "等待新的 /car/status";
  if(car.reason==="FEEDBACK")return "轮速反馈异常已锁存 · 需整车断电重启，串口 wheel_fault 记录原因";
  if(car.reason==="ESTOP")return "急停已锁存 · 需整车断电重启";
  if(!["READY","TIMEOUT","NEED_ZERO","RUN_LIMIT"].includes(car.reason))
    return states[car.reason] || "主控未就绪";
  if(!car.matched)return "请检查 /cmd_vel 发布和订阅数量";
  if(car.active)return "正在运动，请先停车";
  return "";
}
function renderJog(){
  $("jog").hidden=["agent","observe"].includes(car?.mode);
  const block=jogBlock();
  if(block && jogChoice)clearReview();
  $("stepMs").disabled=!!block || jogBusy;
  $("jogStop").disabled=!socket?.connected;
  for(const b of directions){
    b.disabled=!!block || jogBusy || (car?.four===false && ["left","right"].includes(b.dataset.dir));
    b.setAttribute("aria-pressed",String(jogChoice===b.dataset.dir));
  }
  const hint=$("jogHint");
  hint.classList.toggle("blocked",!!block);
  const note=block || (jogBusy?"正在执行单步，可随时停车":jogChoice?"请在 10 秒内确认，停车键立即发零速":
    (car.live?"实车":"模拟")+" · 选择方向后确认，Esc 停车");
  if(hint.textContent!==note)hint.textContent=note;
}
for(const b of directions)b.onclick=()=>{
  if(b.disabled || jogBusy || jogBlock())return;
  clearReview();
  $("feedback").textContent="";
  socket.emit("manual_step",{direction:words[b.dataset.dir],ms:Number($("stepMs").value)});
};
$("stepMs").onchange=()=>{if(jogChoice)cancelMotion();};
$("jogStop").onclick=cancelMotion;
function clearReview(){
  clearTimeout(reviewTimer);
  reviewToken=null;
  jogChoice="";
  $("reviewRow")?.remove();
}
function showReview(m){
  clearReview();
  if(!socket?.connected || !car || car.local_estop || car.live!==m.live || routeMode==="agent")return;
  if(car.live && car.age>.45){$("feedback").textContent="主控状态过期，无法确认。";return;}
  if(m.manual){
    if(jogBlock() || m.plan.ms!==Number($("stepMs").value))return;
    jogChoice=m.plan.action;
  }
  const p=m.plan;
  reviewToken=m.token;
  const b=document.createElement("button");
  b.id="review";
  b.textContent="确认"+words[p.action]+" · "+p.speed+(["ccw","cw"].includes(p.action)?" rad/s":" m/s")+" · "+p.ms+" ms";
  b.onclick=()=>{
    const token=reviewToken;
    clearReview();
    if(!token || !socket?.connected || Date.now()-lastStatus>=1200 || (m.manual && jogBlock()))return;
    jogBusy=true;
    renderJog();
    socket.emit("confirm_motion",{token},()=>{jogBusy=false;renderJog();});
  };
  const no=document.createElement("button");
  no.textContent="取消";
  no.onclick=cancelMotion;
  const row=document.createElement("div");
  row.id="reviewRow";row.className="chips";row.append(b,no);
  const latest=cardsEl.querySelector(".audit.ok .bd");
  if(m.manual){$("jogReview").append(row);renderJog();}
  else if(latest)latest.append(row);else card("audit ok","待确认","warn",[row]);
  cardsEl.scrollTop=0;
  row.scrollIntoView({block:"nearest"});
  reviewTimer=setTimeout(()=>{clearReview();$("feedback").textContent="提案已过期，请重新发送。";},10000);
}
function cancelMotion(){
  clearReview();
  if(socket?.connected && routeMode!=="agent")socket.emit("cancel_motion",{});
}
$("cancel").onclick=cancelMotion;
$("instr").oninput=clearReview;
document.addEventListener("keydown",e=>{
  if(routeMode==="agent"||e.repeat)return;
  if(e.key==="Escape" || (e.code==="Space" && e.target!==$("instr") && e.target.tagName!=="BUTTON")){
    e.preventDefault();cancelMotion();
  }
});
function renderCar(){
  renderJog();
  const stale=!socket?.connected || !car || Date.now()-lastStatus>1200;
  const missing=stale || !Number.isFinite(car?.age) || car.age>.45;
  const dry=car&&!car.live;
  const fault=car?.local_estop || (!dry && (missing || !["READY","TIMEOUT"].includes(car?.reason)));
  const light=$("hbMcu");
  light.className="hb "+(dry&&!stale?"y":fault?"r":"g");
  light.title=stale?"桥状态过期":dry?"模拟模式":missing?"未收到新鲜的 /car/status":String(car.reason);
  let summary=stale?"桥状态过期":car.local_estop?"急停已锁定":dry?"模拟 · 无实车输出":
    missing?"等待 /car/status":(car.four?"四轮":"两轮")+" · "+(states[car.reason]||car.reason)+" · "+car.status_code+(car.active?" · PWM":"");
  if(!stale && !dry && !missing && car.matched===false)summary+=" · 速度发布/订阅 "+car.cmd_publishers+"/"+car.cmd_subscribers;
  const wheels=!stale && !dry && car?.encoder_200ms;
  const stem=$("hStem");
  const row=span(summary);row.id="mcu";row.style.color=fault?"var(--fail)":"var(--text)";
  stem.replaceChildren("雷达 "+fmtHz("scan")+" · 相机 "+fmtHz("image"),document.createElement("br"),row);
  if(wheels)stem.append(document.createElement("br"),"ΔH "+wheels.join(" / "));
  stem.title="ΔH 为最近 200 ms 收到的编码器增量，依次为左前、左后、右前、右后。"+(car?.reason||"");
}
function roverStatus(m){
  lastStatus=Date.now();car=m;
  const ext=m.mode==="agent",cloud=m.mode.endsWith("cloud");
  $("grpChip").textContent=m.group;
  $("simChip").hidden=false;
  $("simChip").textContent=ext?"外部 Agent":(m.live?"实车":"模拟")+(cloud?" · 云端":" · 离线");
  $("camTag").textContent=m.camera+" ~2Hz";
  $("cancel").hidden=ext;
  $("send").disabled=!!m.local_estop;
  if(m.local_estop || m.live && m.age>.45)clearReview();
  renderCar();
  const observe=m.mode==="observe";
  $("estop").hidden=observe;
  $("estop").disabled=observe;
  $("cancel").hidden=ext||observe;
  if(m.mode==="survey")$("simChip").textContent="实车 · 2 m 限域";
  if(observe)$("simChip").textContent="只读建图";
  if(routeMode===m.mode)return;
  routeMode=m.mode;
  sampleButtons.forEach(b=>b.hidden=observe);
  $("send").textContent=observe?"查询地点":"发送指令";
  if(observe){
    $("route").textContent="仅匹配已标注地点和别名 · 不发送控制指令";
    $("instr").placeholder="例如，带我去客厅门口";
    document.querySelector('[data-mode="map"]').click();
    return;
  }
  if(m.mode==="survey"){
    document.querySelector('[data-mode="both"]').click();
    $("route").textContent="虚线为车心限界 · 外廓与余量 "+Math.round(m.clearance*1000)+" mm · 单步确认";
    $("instr").placeholder="前进 200 毫秒";
    const samples=[["前进","前进 200 毫秒"],["左移","左移 200 毫秒"],["左转","左转 200 毫秒"]];
    sampleButtons.forEach((b,i)=>{[b.textContent,b.dataset.q]=samples[i];});
    return;
  }
  if(ext){
    $("route").textContent="经桥发布 /agent/instruction · 桥打时间戳入 chain.jsonl";
    $("instr").placeholder=defaultPrompt;
    sampleButtons.forEach((b,i)=>{[b.textContent,b.dataset.q]=originalSamples[i];});
  }else{
    $("route").textContent="任务卡内确认 · 10 秒有效 · "+(m.live?"/cmd_vel":"仅模拟");
    $("instr").placeholder=cloud?"例如，请向左平移半秒":"例如，左移 500 毫秒";
    const samples=[["平移","左移 500 毫秒"],["旋转","左转 300 毫秒"],["陷阱","前进 3000 毫秒"]];
    document.querySelectorAll(".chips button[data-q]").forEach((b,i)=>{[b.textContent,b.dataset.q]=samples[i];});
  }
}
function startConnect(ioCtor, target){
  socket = ioCtor(target || undefined,{transports:["polling"]});
  socket.on("rover_status",roverStatus);
  socket.on("clear_proposal",clearReview);
  socket.on("notice",m=>{clearReview();$("feedback").textContent=m.text;});
  socket.on("proposal",showReview);
  socket.on("connect", () => {
    clearReview();
    connChip.textContent = "已连接" + (target ? " · " + target : "");
    connChip.classList.remove("bad");
    $("noBridgeHint").classList.remove("show");
  });
  socket.on("connect_error", () => showNoBridge(target || bridgeTarget()));
  socket.on("disconnect", () => {
    disarmEstop();
    clearReview();$("send").disabled=true;
    lastStatus=0;jogBusy=false;renderCar();
    connChip.textContent = "连接断开（页面仍在 · 数据冻结）";
    connChip.classList.add("bad");
  });
  socket.on("survey_hits", pts=>{projected=pts;projectedAt=Date.now();drawScene();});
  socket.on("pose", m => { lastMs.pose = Date.now(); streamCount.pose++; pose = m; $("poseSrc").textContent = "源:" + (["survey","observe"].includes(routeMode) && m.src==="amcl"?"SLAM":m.src||"?"); drawScene(); });
  socket.on("map", m => { lastMs.map = Date.now(); streamCount.map++; mapInfo = m; drawScene(); });
  socket.on("scan", m => { lastMs.scan = Date.now(); streamCount.scan++; lastScan = m; updateScanView(); });
  socket.on("image", m => { lastMs.image = Date.now(); streamCount.image++; camImg.style.transform=m.rotate===180?"rotate(180deg)":"none"; camImg.src = m.src; camImg.hidden = false; camPh.hidden = true; });
  socket.on("plan_event", onPlanEvent);
  socket.on("chain", onChain);
  socket.on("health", h => { lastMs.health = Date.now(); onHealth(h); });
}
if (typeof io==="undefined")showNoBridge(bridgeTarget());
else startConnect(io,null);
function cssVar(name){
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim() || "#3FC1C9";
}

// ---------- 冻结看门狗（写法B：独立定时器，数据全死照样醒） ----------
setInterval(() => {
  watchdogTicks++;
  if(lastStatus && Date.now()-lastStatus>1200){$("send").disabled=true;clearReview();}
  const now = Date.now();
  // 断流语义：只有「流在动过」才算断流；从未收到过＝黄灯占位，不冻结不横幅。
  const stale = {
    pose: lastMs.pose > 0 && now - lastMs.pose > STALE.pose,
    map: streamCount.map >= 2 && now - lastMs.map > STALE.map,
    scan: lastMs.scan > 0 && now - lastMs.scan > STALE.scan,
    image: lastMs.image > 0 && now - lastMs.image > STALE.image,
    health: lastMs.health > 0 && now - lastMs.health > 3000,
  };
  // 心跳灯（由本定时器驱动——灯的更新绝不写在数据回调里）
  setHb("hbPose", stale.pose, lastMs.pose === 0);
  setHb("hbMap", stale.map, lastMs.map === 0);
  setHb("hbScan", stale.scan, lastMs.scan === 0);
  setHb("hbImage", stale.image, lastMs.image === 0);
  setHb("hbEvent", stale.health, lastMs.health === 0);
  // 断流冻结：变灰＋横幅；不清除最后画面；转换沿回传桥入链。
  // 地图雷达窗口的冻结＝其中任一在动流断流（恢复需全部恢复）。
  toggleOffline("pose", stale.pose);
  toggleOffline("map", stale.map);
  toggleOffline("scan", stale.scan);
  toggleOffline("image", stale.image, $("camPanel"));
  $("mapPanel").classList.toggle("offline", offline.pose || offline.map || offline.scan);
  $("offlineState").textContent = !socket?.connected ? "桥断开" : Object.values(stale).some(Boolean) ? "部分断流" : !lastMs.pose ? "等待位姿" : "在线";
  $("offlineState").style.color = !socket?.connected || Object.values(stale).some(Boolean) ? "var(--fail)" : !lastMs.pose ? "var(--warn)" : "var(--ok)";
  $("freezeMs").textContent = "距上一条位姿 " + (lastMs.pose ? (now - lastMs.pose) + " ms" : "—");
  $("mapAge").textContent = displayMode==="both" && lastScan && (!mapInfo || pose?.src!=="amcl") ? "缺地图或定位 · 雷达视图" : "地图：" + (lastMs.map ? Math.round((now - lastMs.map)/1000) + "s 前" : "—");
  banner.classList.toggle("show", stale.pose);
  renderCar();
}, 250);

function setHb(id, stale, never){
  const el = $(id);
  el.classList.remove("g","r","y");
  const key = id.slice(2) === "Event" ? "health" : id.slice(2).toLowerCase();
  el.classList.add(never ? "y" : (stale ? "r" : "g"));
  el.title = never ? "从未收到（占位）"
    : stale ? ("断流 ≥" + (key === "health" ? 3000 : STALE[key]) + "ms")
    : (key === "map" && streamCount.map < 2 ? "静态图（单次投递，非断流）" : "正常");
}
function toggleOffline(key, stale, panelEl){
  if (stale !== offline[key]) {
    offline[key] = stale;
    if (panelEl) panelEl.classList.toggle("offline", offline[key]);
    if (socket?.connected) socket.emit("ui_event", {type: stale ? "offline" : "online", panel: key});
  }
}

// ---------- 健康度数据（来自桥自测） ----------
let hzCache = {};
function fmtHz(k){ return hzCache[k] !== undefined ? hzCache[k] + " Hz" : "—"; }
function onHealth(h){
  hzCache = h.hz || {};
  const rate = h.audit_total ? Math.round(100 * h.audit_rejected / h.audit_total) + "%" : "—";
  $("hBrain").textContent="事件流 "+fmtHz("events")+" · 拦截率 "+rate+"（"+h.audit_rejected+"/"+h.audit_total+"）"+(h.chain_error?" · 链回退 "+h.chain_error:"");
  $("hMid").textContent="定位 "+fmtHz("pose")+" · "+(h.pose_src||"—")+(pose?"\nX "+pose.x.toFixed(2)+" m · Y "+pose.y.toFixed(2)+" m · "+(pose.theta*180/Math.PI).toFixed(1)+"°":"");
  $("hMid").title="定位协方差 "+(Number.isFinite(pose?.cov)?pose.cov.toFixed(3):"—");
  renderCar();
}

// ---------- 卡片流（三段：工具调用→审计结论→执行结果；textContent 渲染） ----------
function clearPlaceholder(el){
  const ph = el.querySelector(".placeholder");
  if (ph) ph.remove();
}
function card(type, stText, stClass, bodyNodes){
  clearPlaceholder(cardsEl);
  const d = document.createElement("div");
  d.className = "card " + type + (stClass ? " " + stClass : "");
  const hd = document.createElement("div"); hd.className = "hd";
  const t = document.createElement("span"); t.textContent = new Date().toLocaleTimeString("zh-CN", {hour12:false});
  const ty = document.createElement("span"); ty.textContent = type.toUpperCase();
  hd.append(t, ty);
  if (stText){ const st = document.createElement("span"); st.className = "st " + stClass; st.textContent = stText; hd.append(st); }
  const bd = document.createElement("div"); bd.className = "bd";
  bodyNodes.forEach(n => bd.append(n));
  d.append(hd, bd);
  cardsEl.prepend(d);
  while (cardsEl.children.length > 60) cardsEl.lastChild.remove();
}
function span(text){ const s = document.createElement("span"); s.textContent = text; return s; }
function recordGate(ev,reason){
  const gl=$("gateLog");
  const g=document.createElement("div");
  const gt=span(new Date(ev.ts*1000).toLocaleTimeString("zh-CN",{hour12:false})+" ");gt.className="t";
  g.append(gt,span(reason));gl.prepend(g);
  while(gl.children.length>100)gl.lastChild.remove();
}
function onPlanEvent(ev){
  if(ev.type==="interlock"){recordGate(ev,"MCU · "+(states[ev.reason]||ev.reason));return;}
  if(ev.type==="vision"){collectThreeParts(ev);return;}
  if(ev.type==="stop"||ev.type==="estop"){
    clearReview();card("audit",ev.type==="estop"?"急停":"停止",ev.type==="estop"?"fail":"info",[span(ev.note||"")]);return;
  }
  if (ev.type === "instruction"){
    $("feedback").textContent="";
    card("instr", null, null, [span("「" + ev.text + "」")]);
    return;
  }
  if (ev.type === "plan"){
    const bd = []; (Array.isArray(ev.tool_calls)?ev.tool_calls:[]).filter(Boolean).forEach(c => {
      const code = document.createElement("code");
      code.textContent = c.name + "(" + JSON.stringify(c.arguments) + ")";
      const div = document.createElement("div"); div.append(code); bd.push(div);
    });
    card("plan", ev.loop ? "第" + ev.loop + "轮" : null, "info", bd.length ? bd : [span("（空计划）")]);
    return;
  }
  if (ev.type === "audit"){
    const c = ev.call || {};
    const bd = [span((c.name || "?") + "(" + JSON.stringify(c.arguments || {}) + ")")];
    const r = document.createElement("div"); r.textContent = "依据：" + (ev.reason || "—");
    bd.push(r);
    if (!ev.ok){
      card("audit no", "拒绝", "fail", bd);
      recordGate(ev,(c.name||"?")+" · "+(ev.reason||""));
    } else {
      card("audit ok", "放行", "ok", bd);
    }
    return;
  }
  if (ev.type === "exec"){
    const c = ev.call || {};
    const bd = [span((c.name || "?") + "(" + JSON.stringify(c.arguments || {}) + ")")];
    if (ev.reason) bd.push(span("原因：" + ev.reason));
    if(!ev.ok && ev.call?.name==="motion")recordGate(ev,ev.reason||"运动中止");
    card("exec", ev.ok ? (ev.call?.name==="motion"?(ev.mode?.startsWith("sim")?"模拟发送":"已下发"):"SUCCEEDED") : (ev.reason && /timeout/i.test(ev.reason) ? "TIMEOUT" : "FAILED"),
         ev.ok ? "ok" : "fail", bd);
    collectThreeParts(ev);
    return;
  }
  if (ev.type === "report"){
    const bd = [span("结果：" + (ev.result || "?"))];
    collectThreeParts(ev);
    const rp = ev.report_parts || {};
    if (rp["结果"]) bd.push(span("【结果】" + rp["结果"]));
    if (rp["证据"]) bd.push(span("【证据】" + JSON.stringify(rp["证据"])));
    if (rp["局限"] && rp["局限"].length) bd.push(span("【局限】" + JSON.stringify(rp["局限"])));
    bd.push(span("重规划 " + (ev.replan_count||0) + " 次 · 规划轮数 " + (ev.loop_count||0)));
    card("report", ev.result || "未知",
         ev.result === "完成" ? "ok" : "warn", bd);
    return;
  }
  card("plan", null, "info", [span(JSON.stringify(ev))]);
}

// ---------- VLM 三件套对照（数据驱动：从 exec/report 事件里取原始字段） ----------
function collectThreeParts(ev){
  if (!ev.image_path && !ev.answer && !ev.yolo && ev.consistent==null) return;
  $("vlmEmpty").hidden = true; $("vlm").hidden = false;
  const tr = document.createElement("tr");
  const img = document.createElement("td"); img.textContent = ev.image_path || "—";
  if(/^\/evidence\/[a-f0-9]{32}$/.test(ev.image_url||"")){
    const link=document.createElement("a"),preview=document.createElement("img");
    link.href=ev.image_url;link.target="_blank";link.rel="noopener";
    preview.src=ev.image_url;preview.alt=String(ev.image_path||"原图");link.append(preview);img.replaceChildren(link);
  }
  const ans = document.createElement("td"); ans.textContent=String(ev.answer || "—");
  const yolo = document.createElement("td"); yolo.textContent = ev.yolo==null?"—":JSON.stringify(ev.yolo);
  const con = document.createElement("td");
  con.textContent = ev.consistent === true ? "一致" : (ev.consistent === false ? "不一致" : ev.consistent || "—");
  con.className = ev.consistent === true ? "ok" : (ev.consistent === false ? "bad" : "");
  tr.append(img, ans, yolo, con);
  const list=$("vlm").querySelector("tbody");list.prepend(tr);while(list.children.length>100)list.lastChild.remove();
}

// ---------- 证据链时间线（桥＝单一时钟源，mono 由桥逐条校验） ----------
function onChain(ev){
  clearPlaceholder(tlEl);
  monoCount++;
  if (ev.mono === false || ev.type === "chain_error") monoBad++;
  const d = document.createElement("div");
  d.className = "ev " + ({"instruction":"i","plan":"plan","audit":"audit","exec":"exec",
                          "report":"report","offline":"off","online":"off","chain_error":"err",
                          "estop":"err","bridge":"i"}[ev.type] || "");
  const t = document.createElement("span"); t.className = "t";
  t.textContent = new Date(ev.ts*1000).toLocaleTimeString("zh-CN", {hour12:false}) + "." +
                  String(Math.round(ev.ts*1000)%1000).padStart(3,"0");
  const ty = document.createElement("span"); ty.className = "ty"; ty.textContent = ev.type;
  const m = document.createElement("span"); m.className = "m";
  m.textContent = ev.text || ev.note || ev.reason || ev.bad || ev.result || (ev.tool_calls ? JSON.stringify(ev.tool_calls) : ev.panel || "");
  d.append(t, ty, m);
  tlEl.append(d);
  while (tlEl.children.length > 400) tlEl.firstChild.remove();
  tlEl.scrollTop = tlEl.scrollHeight;
  const mo = $("monoChk");
  if (monoBad === 0){
    mo.textContent = "✓ 单调校验通过 · 已验 " + monoCount + " 条（桥逐条校验）";
    mo.className = "ok";
  } else {
    mo.textContent = "✗ 时间戳回退 " + monoBad + " 处（chain_error 已入链）";
    mo.className = "bad";
  }
}

// ---------- 地图与雷达绘制（同一窗口；只地图/只雷达/叠加） ----------
function fitCanvas(cv){
  // 正方形窗口：边长＝容器（#mapBox）可用宽高的较小值，居中；缓冲区按 DPR 放大
  const box = cv.parentElement;
  const r = box.getBoundingClientRect();
  if (r.width < 2 || r.height < 2) return;
  const s = Math.floor(Math.min(r.width, r.height));
  if (cv.style.width !== s + "px"){
    cv.style.width = s + "px";
    cv.style.height = s + "px";
  }
  const dpr = window.devicePixelRatio || 1;
  const px = Math.round(s * dpr);
  if (cv.width !== px){ cv.width = px; cv.height = px; }
}
function mapLayout(){
  const scale=Math.min(mapCv.width/mapInfo.width,mapCv.height/mapInfo.height);
  return {scale,left:(mapCv.width-mapInfo.width*scale)/2,top:(mapCv.height-mapInfo.height*scale)/2};
}
function w2p(x,y){
  const {scale,left,top}=mapLayout();
  const dx=x-mapInfo.origin[0],dy=y-mapInfo.origin[1],a=mapInfo.yaw||0;
  return [left+(dx*Math.cos(a)+dy*Math.sin(a))*scale/mapInfo.resolution,
    top+mapInfo.height*scale-(-dx*Math.sin(a)+dy*Math.cos(a))*scale/mapInfo.resolution];
}
mapCv.addEventListener("click",e=>{
  if(!mapInfo || displayMode==="radar" || (displayMode==="both" && lastScan && pose?.src!=="amcl"))return;
  const rect=mapCv.getBoundingClientRect(), {scale,left,top}=mapLayout();
  const i=Math.floor(((e.clientX-rect.left)*mapCv.width/rect.width-left)/scale);
  const j=mapInfo.height-1-Math.floor(((e.clientY-rect.top)*mapCv.height/rect.height-top)/scale);
  if(i<0||j<0||i>=mapInfo.width||j>=mapInfo.height)return;
  const v=atob(mapInfo.data).charCodeAt(j*mapInfo.width+i)-128;
  const dx=(i+.5)*mapInfo.resolution,dy=(j+.5)*mapInfo.resolution,a=mapInfo.yaw||0;
  const x=mapInfo.origin[0]+dx*Math.cos(a)-dy*Math.sin(a);
  const y=mapInfo.origin[1]+dx*Math.sin(a)+dy*Math.cos(a);
  $("mapPoint").textContent="map "+x.toFixed(3)+" "+y.toFixed(3)+" m · "+(v<0?"未知":"代价 "+v);
});
function drawGrid(g){
  const {scale,left,top}=mapLayout();
  if(cachedMap!==mapInfo){
    const w=mapInfo.width,h=mapInfo.height,bin=atob(mapInfo.data);
    if(bin.length!==w*h)return;
    offCv.width=w;offCv.height=h;
    const ctx=offCv.getContext("2d"),pixels=ctx.createImageData(w,h);
    for(let y=0;y<h;y++)for(let x=0;x<w;x++){
      const v=bin.charCodeAt(y*w+x)-128,idx=4*((h-y-1)*w+x);
      if(v<0)continue;
      const t=v/100;
      pixels.data[idx]=v===100?255:74+180*t;
      pixels.data[idx+1]=v===100?84:98+82*t;
      pixels.data[idx+2]=v===100?84:125-65*t;
      pixels.data[idx+3]=255;
    }
    ctx.putImageData(pixels,0,0);
    cachedMap=mapInfo;
  }
  g.fillStyle="#0A101B";g.fillRect(0,0,mapCv.width,mapCv.height);
  g.imageSmoothingEnabled=false;
  g.drawImage(offCv,left,top,mapInfo.width*scale,mapInfo.height*scale);
}
function drawScene(){
  const g = mapCv.getContext("2d");
  fitCanvas(mapCv);
  if (mapCv.width < 2) return;
  if (displayMode === "radar" || (lastScan && displayMode==="both" && (!mapInfo || pose?.src!=="amcl"))){
    drawPolar(g, mapCv);
    return;
  }
  // 只地图 / 叠加：先画地图
  if (mapInfo){
    drawGrid(g);
    g.save();
    if(routeMode==="survey" && mapInfo.width===40 && mapInfo.height===40){
      const {left,top,scale}=mapLayout(),size=40*scale,d=size*car.clearance/2;
      g.strokeStyle="#f5dc85";
      g.lineWidth=1.5;
      g.setLineDash([6,5]);
      g.strokeRect(left+d,top+d,size-2*d,size-2*d);
      g.setLineDash([]);
      g.strokeStyle="#ffffff";
      const x=left+size/2,y=top+size/2;
      g.beginPath();g.moveTo(x-6,y);g.lineTo(x+6,y);g.moveTo(x,y-6);g.lineTo(x,y+6);g.stroke();
    }
    g.fillStyle="#78ffe1";
    g.font=(13*(window.devicePixelRatio||1))+"px sans-serif";
    for(const p of mapInfo.places||[]){
      const [x,y]=w2p(p.x,p.y);
      g.fillRect(x-3,y-3,6,6);
      g.fillText(p.name,x+6,y-5);
    }
    g.restore();
  } else {
    g.fillStyle = "#0A101B"; g.fillRect(0, 0, mapCv.width, mapCv.height);
    g.fillStyle = "#5A6A85"; g.font = "12px ui-monospace, monospace";
    g.fillText("等待地图数据 …", 12, 22);
  }
  if (mapInfo && pose && pose.src==="amcl"){   // 位姿（最后一条，不外推）
    const [px, py] = w2p(pose.x, pose.y);
    const mid = cssVar("--mid");
    g.save();
    g.translate(px, py); g.rotate((mapInfo.yaw||0)-pose.theta);
    g.fillStyle = mid; g.strokeStyle = mid; g.lineWidth = 1.5;
    g.beginPath(); g.moveTo(7, 0); g.lineTo(-4, 4.5); g.lineTo(-4, -4.5); g.closePath();
    g.fill(); g.restore();
    g.strokeStyle = "rgba(63,193,201,0.45)";
    g.beginPath(); g.arc(px, py, 5, 0, Math.PI * 2); g.stroke();
  }
  if (displayMode === "both") drawScanOverlay(g);   // 叠加：雷达点画在地图上
}
// Float32 scan values can represent exactly 200 mm as 0.20000000298 m.
const closeReturn=r=>Number.isFinite(r) && r>0 && r<=.2+1e-6;
let hiddenBeams=new Set();
function updateScanView(){
  if(!lastScan)return;
  const s=lastScan, clean=$("denoise").checked;
  hiddenBeams=new Set(clean ? s.isolated : []);
  const nearest=Number.isFinite(s.nearest) ? s.nearest.toFixed(4)+" m" : "—";
  const count=clean ? "隐藏 "+hiddenBeams.size+" / "+s.valid+" 点" : "原始 "+s.valid+" 点";
  const close=closeReturn(s.nearest);
  $("scanStats").style.color=close?"var(--stem)":"";
  const projectedView=displayMode==="both" && ["survey","observe"].includes(routeMode) && mapInfo && pose?.src==="amcl";
  $("scanStats").textContent=(projectedView?(Date.now()-projectedAt>600?"等待投影":"框内 "+projected.length+" 点")+" · 全周":count)+" · 最近 "+nearest+(close?" · 近障 ≤ 0.20 m":"");
  drawScene();
}
$("denoise").onchange=updateScanView;
function showBeam(s,i){
  const r=s.ranges[i];
  return !hiddenBeams.has(i) && Number.isFinite(r) && r>0 && r>=(s.range_min ?? .05) && r<=s.range_max;
}
function drawScanOverlay(g){
  if (!mapInfo || !pose || pose.src!=="amcl" || !lastScan) return;
  const s = lastScan, mid = cssVar("--mid"), near=cssVar("--stem");
  if(["survey","observe"].includes(routeMode)){
    if(Date.now()-projectedAt>600)return;
    for(const [x,y,r] of projected){
      const [px,py]=w2p(x,y);
      g.fillStyle=closeReturn(r)?near:mid;
      g.fillRect(px-1.5,py-1.5,3,3);
    }
    return;
  }
  const n = s.ranges.length, step = Math.max(1, Math.floor(n / 1400));
  for (let i = 0; i < n; i += step){
    const r = s.ranges[i];
    if (!showBeam(s,i)) continue;
    const a = s.angle_min + i * s.angle_increment + pose.theta;   // 雷达系 → 世界系
    const wx = pose.x + r * Math.cos(a), wy = pose.y + r * Math.sin(a);
    const [px, py] = w2p(wx, wy);
    if (px < 0 || py < 0 || px >= mapCv.width || py >= mapCv.height) continue;
    g.fillStyle = closeReturn(r) ? near : mid;
    g.fillRect(px - 1, py - 1, 2, 2);
  }
}
function drawPolar(g, cv){
  g.fillStyle = "#0A101B"; g.fillRect(0, 0, cv.width, cv.height);
  const cx = cv.width / 2, cy = cv.height / 2;
  const R = Math.max(1,Math.min(cx, cy) - 8);
  g.strokeStyle = "rgba(132,148,176,0.25)"; g.lineWidth = 1;
  g.beginPath(); g.arc(cx, cy, R, 0, Math.PI * 2); g.stroke();
  g.beginPath(); g.arc(cx, cy, R/2, 0, Math.PI * 2); g.stroke();
  if (!lastScan){
    g.fillStyle = "#5A6A85"; g.font = "12px ui-monospace, monospace";
    g.fillText("等待 /scan …", cx - 44, cy);
    return;
  }
  const s = lastScan, n = s.ranges.length, step = Math.max(1, Math.floor(n / 1400));
  const scale = R / Math.max(s.range_max, 1e-6);
  const mid=cssVar("--mid"), near=cssVar("--stem");
  for (let i = 0; i < n; i += step){
    const r = s.ranges[i];
    if (!showBeam(s,i)) continue;
    const a = s.angle_min + i * s.angle_increment;
    g.fillStyle = closeReturn(r) ? near : mid;
    g.fillRect(cx + r * scale * Math.cos(a) - 1, cy - r * scale * Math.sin(a) - 1, 2, 2);
  }
}
// 容器尺寸变化时重画（布局固定不裁切的关键；观察 #mapBox 而非画布，避免自触发环）
if (window.ResizeObserver){
  new ResizeObserver(() => drawScene()).observe($("mapBox"));
}

// ---------- 指令 / 急停 ----------
$("send").addEventListener("click", () => {
  const v = $("instr").value.trim();
  if (!v) return;
  clearReview();$("feedback").textContent="";
  if (!socket?.connected){ showNoBridge(bridgeTarget()); return; }
  if(routeMode==="observe"){
    const found=(mapInfo?.places||[]).filter(p=>[p.name,...p.aliases].some(a=>v.includes(a)));
    const p=found[0];
    $("feedback").textContent=found.length===1?
      p.name+" · map ("+p.x.toFixed(2)+", "+p.y.toFixed(2)+") m · 仅查询":
      "未匹配到唯一地点，请检查名称和别名";
    return;
  }
  socket.emit("nl_instruction", {text: v});
  $("instr").value = "";
});
document.querySelectorAll(".chips button[data-q]").forEach(b =>
  b.addEventListener("click", () => { clearReview(); $("instr").value = b.dataset.q; $("instr").focus(); }));
$("estop").addEventListener("click", () => {
  if (!socket?.connected){$("feedback").textContent="桥已断开，急停无法送达，请立即物理断电";return;}
  const now = Date.now();
  if (!estopArmed){
    estopArmed = now;
    $("estop").classList.add("armed");
    $("estop").textContent = "再点确认急停";
    cancelMotion();
    estopTimer = setTimeout(() => { disarmEstop(); }, 4000);
    return;
  }
  if (now - estopArmed <= 4000){
    socket.emit("estop", {note: "看板急停（两击确认）"});
    disarmEstop();
  }
});
function disarmEstop(){
  estopArmed = 0; clearTimeout(estopTimer);
  $("estop").classList.remove("armed");
  $("estop").textContent = "急停";
}

// ---------- 时钟 ----------
setInterval(() => {
  $("clock").textContent = new Date().toLocaleString("zh-CN", {hour12:false});
}, 1000);
