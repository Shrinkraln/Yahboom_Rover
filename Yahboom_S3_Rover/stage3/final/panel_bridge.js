"use strict";
const STALE = {pose:1000, map:2000, scan:1000, image:2000};

// ---------- 状态 ----------
const lastMs = {pose:0, map:0, scan:0, image:0, health:0};
const streamCount = {pose:0, map:0, scan:0, image:0};
const offline = {pose:false, map:false, scan:false, image:false};
let monoCount = 0, monoBad = 0, watchdogTicks = 0;
let projected=[], projectedAt=0;
let mapSession=null, pendingMap=null, motionUntil=0, motionRef=null;
let pose = null, mapInfo = null, lastScan = null, displayMode = "both";
let estopArmed = 0, estopTimer = null;
let socket = null;

// ---------- 元素 ----------
const $ = id => document.getElementById(id);
const connChip = $("conn"), banner = $("banner"), cardsEl = $("cards"), tlEl = $("tl");
const mapCv = $("map"), camImg = $("cam"), camPh = $("camPh");
const offCv = document.createElement("canvas");
let cachedMap=null;

function holdMap(){
  return $("pinMap").checked || jogBusy || !!car?.active || Date.now()<motionUntil;
}
function applyPendingMap(){
  if(!pendingMap || (mapInfo && holdMap()))return;
  mapInfo=pendingMap;
  pendingMap=null;
  drawScene();
}
$("pinMap").onchange=applyPendingMap;
function receivePose(m){
  const now=Date.now();
  if(!motionRef || Math.hypot(m.x-motionRef.x,m.y-motionRef.y)>.003 ||
      Math.cos(m.theta-motionRef.theta)<Math.cos(.01)){
    if(motionRef)motionUntil=now+800;
    motionRef=m;
  }
  lastMs.pose=now;
  streamCount.pose++;
  pose=m;
  $("poseSrc").textContent="源:"+(["survey","observe"].includes(routeMode) && m.src==="amcl"?"SLAM":m.src||"?");
  drawScene();
}


// ---------- 显示模式切换（只地图 / 只雷达 / 叠加） ----------
document.querySelectorAll(".modebtns button").forEach(b =>
  b.addEventListener("click", () => {
    document.querySelectorAll(".modebtns button").forEach(x => x.classList.remove("on"));
    b.classList.add("on");
    displayMode = b.dataset.mode;
    $("denoise").parentElement.hidden=useProjection();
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
function coverageHint(){
  if(!lastScan || Date.now()-lastMs.scan>1000)return "等待原始 /scan";
  const s=lastScan, issues=[];
  if(![361,721].includes(s.ranges.length))issues.push("扫描长度异常");
  if(s.valid<90)issues.push("有效点 "+s.valid+"/90");
  if(s.missing?.length)issues.push("缺 "+s.missing.slice(0,2).map(a=>a+"°～"+(a+30)+"°").join("、")+
      (s.missing.length>2?" 等 "+s.missing.length+" 个扇区":""));
  if(s.scan_time && !(s.scan_time>=.06 && s.scan_time<=.32))issues.push("单圈 "+Math.round(s.scan_time*1000)+" ms");
  return issues.join(" · ") || "本帧覆盖完整，请查串口 X3 bad / missing";
}
function jogBlock(){
  if(!socket?.connected || !car || Date.now()-lastStatus>1200)return "等待桥接服务连接";
  if(car.mode==="observe")return "只读建图";
  if(car.mode==="agent")return "由外部 Agent 控制";
  if(car.local_estop || estopArmed)return "急停处理中或已锁定";
  if(!car.live)return "";
  if(!Number.isFinite(car.age) || car.age>.45)return "等待新的 /car/status";
  if(car.reason==="BLIND")return "扫描覆盖不足 · 点动已拦截 · "+coverageHint();
  if(car.reason==="FEEDBACK")return "轮速反馈异常已锁存 · 需整车断电重启，串口 wheel_fault 记录原因";
  if(car.reason==="ESTOP")return "急停已锁存 · 需整车断电重启";
  if(!["READY","TIMEOUT","NEED_ZERO","RUN_LIMIT"].includes(car.reason))
    return states[car.reason] || "主控未就绪";
  if(!car.matched)return "请检查 /cmd_vel 发布和订阅数量";
  if(car.active)return "正在运动，请先停车";
  return "";
}
function renderJog(){
  $("jog").hidden=["agent","observe","navigate"].includes(car?.mode);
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
let navToken=null, navSeq=0, navPath=[];
function forgetNav(){
  navSeq++;
  navToken=null;
  $("navGo").disabled=true;
}
function previewNav(target){
  if(!socket?.connected || car?.nav?.running || car?.local_estop)return;
  forgetNav();
  const seq=navSeq;
  $("feedback").textContent="";
  socket.timeout(3000).emit("nav_preview",target,(err,plan)=>{
    if(seq!==navSeq)return;
    if(err || !plan?.token){
      $("feedback").textContent=plan?.error||"预览超时";
      return;
    }
    navToken=plan.token;
    navPath=plan.path;
    $("navNote").textContent=plan.note;
    drawScene();
    setTimeout(()=>{if(seq===navSeq)forgetNav();},10000);
  });
}
$("navGo").onclick=()=>{
  if(!navToken || !socket?.connected || jogBlock() || car.nav.running)return;
  const token=navToken;
  forgetNav();
  socket.emit("nav_confirm",{token});
};
$("navStop").onclick=cancelMotion;
setInterval(()=>{
  if(routeMode==="navigate" && socket?.connected && car?.nav?.running &&
     !document.hidden && Date.now()-lastStatus<600)socket.volatile.emit("nav_heartbeat");
},180);
document.addEventListener("visibilitychange",()=>{
  if(document.hidden && routeMode==="navigate" && car?.nav?.running)cancelMotion();
});
function cancelMotion(){
  forgetNav();
  clearReview();
  if(socket?.connected && routeMode!=="agent")socket.emit("cancel_motion",{});
}
$("cancel").onclick=cancelMotion;
$("instr").oninput=()=>{clearReview();forgetNav();};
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
  if(!missing && car.reason==="BLIND" && car.mode==="observe")summary+=" · "+coverageHint();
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
  if(m.active)motionUntil=lastStatus+800;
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
  const nav=m.mode==="navigate";
  $("navPanel").hidden=!nav;
  if(nav){
    $("simChip").textContent=m.live?"实车 · 定点导航":"导航模拟 · 无实车输出";
    $("navTag").textContent="边界 20 cm · 净空 "+Math.round(m.clearance*100)+" cm";
    $("navNote").textContent=m.nav.note;
    $("navGo").textContent=m.live?"确认执行":"开始模拟";
    $("navGo").disabled=!navToken || m.nav.running || !!jogBlock();
    $("send").disabled=m.nav.running||m.local_estop;
    $("cancel").hidden=true;
    navPath=m.nav.path;
    drawScene();
  }
  if(routeMode===m.mode)return;
  routeMode=m.mode;
  sampleButtons.forEach(b=>b.hidden=observe||nav);
  $("instrTag").textContent=nav?"坐标与动作":"自然语言";
  if(nav){
    $("send").textContent="预览任务";
    const examples=[["转圈","去(1.2,1)点转圈"],["拍照","去(1,1)拍照"]];
    sampleButtons.forEach((b,i)=>{
      if(i<examples.length){ b.hidden=false;[b.textContent,b.dataset.q]=examples[i]; }
    });
    $("instr").placeholder="去(1.2,1)点转圈 或 去(1,1)拍照";
    $("route").textContent="点地图仅导航。转圈坐标是车心，拍照坐标是物品。";
    document.querySelector('[data-mode="'+(m.live?"both":"map")+'"]').click();
    return;
  }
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
  socket.on("clear_proposal",()=>{forgetNav();clearReview();});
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
    forgetNav();
    disarmEstop();
    clearReview();$("send").disabled=true;
    lastStatus=0;jogBusy=false;renderCar();
    connChip.textContent = "连接断开（页面仍在 · 数据冻结）";
    connChip.classList.add("bad");
  });
  socket.on("survey_hits", pts=>{projected=pts;projectedAt=Date.now();updateScanView();});
  socket.on("pose",receivePose);
  socket.on("map",m=>{
    if(m.session && m.session!==mapSession){
      mapSession=m.session;
      mapInfo=pendingMap=cachedMap=pose=motionRef=null;
      projected=[];projectedAt=motionUntil=0;
      lastMs.map=lastMs.pose=streamCount.map=streamCount.pose=0;
      $("pinMap").checked=false;
      $("mapPoint").textContent="2 × 2 m · 点击取坐标";
      $("poseSrc").textContent="等待定位";
      clearReview();
      drawScene();
    }
    if(m.waiting)return;
    lastMs.map=Date.now();
    streamCount.map++;
    pendingMap=m;
    applyPendingMap();
  });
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
    map: routeMode!=="navigate" && streamCount.map >= 2 && now - lastMs.map > STALE.map,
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
  if(socket?.connected && !stale.map)applyPendingMap();
  $("mapAge").textContent=displayMode==="radar"?"2 m × 2 m":mapInfo && (holdMap() || routeMode==="navigate")?"底图固定":lastMs.map?"地图 "+Math.round((now-lastMs.map)/1000)+" s 前":"等待地图";
  if(stale.scan && $("scanStats").textContent!=="扫描断流"){$("scanStats").textContent="扫描断流";drawScene();}
  if(projectedAt && now-projectedAt>600){projectedAt=0;projected=[];updateScanView();}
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
// One fixed 2 m viewport, also used before a map arrives and in radar-only mode.
const SIDE=2;
function viewOrigin(){
  return car?.replay && [40,100].includes(mapInfo?.width) && mapInfo.height===mapInfo.width ? mapInfo.origin : [0,0];
}
// Physical map: bottom-left origin, +X right and +Y up. Only invert canvas Y.
function w2p(x,y){
  const [ox,oy]=viewOrigin();
  return [(x-ox)*mapCv.width/SIDE,(1-(y-oy)/SIDE)*mapCv.height];
}
function inside(x,y){
  const [ox,oy]=viewOrigin();
  return x>=ox && x<ox+SIDE && y>=oy && y<oy+SIDE;
}
mapCv.addEventListener("click",e=>{
  const rect=mapCv.getBoundingClientRect(), [ox,oy]=viewOrigin();
  const x=ox+SIDE*(e.clientX-rect.left)/rect.width;
  const y=oy+SIDE*(1-(e.clientY-rect.top)/rect.height);
  let text="("+x.toFixed(3)+", "+y.toFixed(3)+") m";
  if(mapInfo && displayMode!=="radar"){
    const dx=x-mapInfo.origin[0],dy=y-mapInfo.origin[1],a=mapInfo.yaw||0;
    const i=Math.floor((dx*Math.cos(a)+dy*Math.sin(a))/mapInfo.resolution);
    const j=Math.floor((-dx*Math.sin(a)+dy*Math.cos(a))/mapInfo.resolution);
    if(i>=0 && j>=0 && i<mapInfo.width && j<mapInfo.height){
      const v=atob(mapInfo.data).charCodeAt(j*mapInfo.width+i)-128;
      text+=v<0?" · 未知":" · 代价 "+v;
    }
  }
  $("mapPoint").textContent=text;
  if(routeMode==="navigate" && mapInfo && displayMode!=="radar")previewNav({x,y});
});
function drawGrid(g){
  const scale=mapCv.width*mapInfo.resolution/SIDE;
  const [left,bottom]=w2p(...mapInfo.origin);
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
  g.save();
  g.translate(left,bottom);
  g.rotate(-(mapInfo.yaw||0));
  g.drawImage(offCv,0,-mapInfo.height*scale,mapInfo.width*scale,mapInfo.height*scale);
  g.restore();
}
function drawScene(){
  const g = mapCv.getContext("2d");
  fitCanvas(mapCv);
  if (mapCv.width < 2) return;
  const size=mapCv.width, dpr=window.devicePixelRatio||1;
  g.fillStyle="#0A101B";
  g.fillRect(0,0,size,size);
  if(mapInfo && displayMode!=="radar")drawGrid(g);
  g.save();
  g.lineWidth=dpr;
  g.strokeStyle="rgba(156,186,210,.22)";
  for(let i=1;i<4;i++){
    const d=i*size/4;
    g.beginPath();g.moveTo(d,0);g.lineTo(d,size);g.moveTo(0,d);g.lineTo(size,d);g.stroke();
  }
  g.font=(11*dpr)+"px monospace";
  g.fillStyle="#a5bed1";
  const [ox,oy]=viewOrigin();
  g.fillText("+Y ↑   +X →",6*dpr,15*dpr);
  g.fillText(ox.toFixed(1)+", "+oy.toFixed(1),6*dpr,size-6*dpr);
  g.textAlign="right";
  g.fillText((ox+SIDE).toFixed(1)+", "+(oy+SIDE).toFixed(1),size-6*dpr,15*dpr);
  const start=car?.start??.8;
  if(!car?.replay){
    const label="起点 ("+start.toFixed(1)+", "+start.toFixed(1)+") m";
    g.fillText(label,size-6*dpr,size-6*dpr);
  }
  g.textAlign="left";
  if(["survey","navigate"].includes(routeMode) && car.clearance){
    if(routeMode==="navigate"){
      const e=size*.2/SIDE;
      g.strokeStyle="#ffe69b";g.strokeRect(e,e,size-2*e,size-2*e);
    }
    const d=size*car.clearance/SIDE;
    g.strokeStyle="#f5dc85";
    g.setLineDash([6,5]);
    g.strokeRect(d,d,size-2*d,size-2*d);
    g.setLineDash([]);
  }
  if(!car?.replay){
    const [x,y]=w2p(start,start);
    g.strokeStyle="#fff";
    const arm=9*dpr;
    g.beginPath();g.moveTo(x-arm,y);g.lineTo(x+arm,y);g.moveTo(x,y-arm);g.lineTo(x,y+arm);g.stroke();
  }
  if(mapInfo && displayMode!=="radar"){
    g.fillStyle="#78ffe1";
    g.font=(13*dpr)+"px sans-serif";
    for(const p of mapInfo.places||[]){
      if(!inside(p.x,p.y))continue;
      const [x,y]=w2p(p.x,p.y);
      g.fillRect(x-3,y-3,6,6);
      g.fillText(p.name,x+6,y-5);
    }
  }
  if(routeMode==="navigate" && navPath.length && displayMode!=="radar"){
    g.lineWidth=2.5*dpr;
    g.strokeStyle="#53f5db";
    g.lineJoin="round";
    g.beginPath();
    navPath.forEach(([x,y],i)=>i?g.lineTo(...w2p(x,y)):g.moveTo(...w2p(x,y)));
    g.stroke();
    const [gx,gy]=w2p(...navPath[navPath.length-1]);
    g.beginPath();g.arc(gx,gy,6*dpr,0,2*Math.PI);g.stroke();
    if(car?.nav?.action==="拍照" && car.nav.target){
      const [tx,ty]=w2p(...car.nav.target);
      g.strokeStyle="#ff96cb";g.setLineDash([5*dpr,4*dpr]);
      g.beginPath();g.moveTo(gx,gy);g.lineTo(tx,ty);g.stroke();g.setLineDash([]);
      g.beginPath();g.arc(tx,ty,7*dpr,0,2*Math.PI);g.stroke();
      g.fillStyle="#ffd6e9";g.fillText("物品",tx+10*dpr,ty-5*dpr);
    }
  }
  g.restore();
  if (pose && inside(pose.x,pose.y)){   // 位姿（最后一条，不外推）
    const [px, py] = w2p(pose.x, pose.y);
    const mid = pose.src==="odom"?"#efca78":cssVar("--mid");
    g.save();
    g.translate(px, py); g.rotate(-pose.theta); g.scale(dpr,dpr);
    g.fillStyle = mid; g.strokeStyle = mid; g.lineWidth = 1.5;
    g.beginPath(); g.moveTo(7, 0); g.lineTo(-4, 4.5); g.lineTo(-4, -4.5); g.closePath();
    g.fill(); g.restore();
    g.strokeStyle = "rgba(63,193,201,0.45)";
    g.beginPath(); g.arc(px, py, 5*dpr, 0, Math.PI * 2); g.stroke();
  }
  // Keep short returns visible even where they overlap the vehicle marker.
  if(displayMode!=="map")drawScanOverlay(g);

}
// Float32 scan values can represent exactly 200 mm as 0.20000000298 m.
const closeReturn=r=>Number.isFinite(r) && r>0 && r<=.2+1e-6;
let hiddenBeams=new Set();
function useProjection(){
  return ["survey","observe","navigate"].includes(routeMode) && (!!mapInfo || projectedAt>0 || pose?.src==="amcl");
}
function framePoints(){
  if(!lastScan || Date.now()-lastMs.scan>1000)return [];
  if(useProjection())return Date.now()-projectedAt<=600 ? projected.filter(p=>inside(p[0],p[1])) : [];
  const s=lastScan,start=car?.start??.8;
  const p=pose||{x:start,y:start,theta:car?.start_yaw??Math.PI/2};
  const pts=[];
  for(let i=0;i<s.ranges.length;i++){
    const r=s.ranges[i];
    if(hiddenBeams.has(i) || !(r>0 && r>=(s.range_min??.05) && r<=s.range_max))continue;
    const a=s.angle_min+i*s.angle_increment+p.theta;
    const x=p.x+r*Math.cos(a), y=p.y+r*Math.sin(a);
    if(inside(x,y))pts.push([x,y,r]);
  }
  return pts;
}
function updateScanView(){
  if(!lastScan)return;
  hiddenBeams=new Set($("denoise").checked ? lastScan.isolated : []);
  $("denoise").parentElement.hidden=!!useProjection();
  const points=framePoints();
  const nearest=Math.min(...points.map(p=>p[2]));
  const near=closeReturn(nearest);
  const stopped=car?.reason==="OBSTACLE" && car.age<=.45;
  $("scanStats").style.color=near||stopped?"var(--stem)":"";
  $("scanStats").textContent=(useProjection() && !projectedAt?"等待投影":(useProjection()?"框内 ":"估计 ")+points.length+" 点")+
    (Number.isFinite(nearest)?" · 最近 "+nearest.toFixed(3)+" m":"")+
    (closeReturn(lastScan.nearest) && !near?" · 原始近点 "+lastScan.nearest.toFixed(3)+" m":"")+
    (stopped?" · MCU 近障停车":near?" · ≤20 cm":"");
  drawScene();
}
$("denoise").onchange=updateScanView;
function drawScanOverlay(g){
  const mid=cssVar("--mid"),near=cssVar("--stem"),d=1.7*(window.devicePixelRatio||1);
  for(const [x,y,r] of framePoints()){
    const [px,py]=w2p(x,y);
    const close=closeReturn(r), radius=close?1.6*d:d;
    g.fillStyle=close?near:mid;
    g.fillRect(px-radius,py-radius,2*radius,2*radius);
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
  if(routeMode==="navigate"){
    if(["急停","estop"].includes(v.toLowerCase()))socket.emit("estop",{});
    else if(["停","停车","停止","stop"].includes(v.toLowerCase()))cancelMotion();
    else previewNav({text:v});
    return;
  }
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
  b.addEventListener("click", () => { clearReview(); forgetNav(); $("instr").value = b.dataset.q; $("instr").focus(); }));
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
