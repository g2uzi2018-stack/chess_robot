'use strict';

const $ = id => document.getElementById(id);
const names = {row:'摆线',shutdown:'正常停机',home:'回Home','force-home':'强制回Home',
  scan:'扫描工作区',calibrate:'标定棋盘',setup:'摆棋子','game-start':'开始下棋','game-turn':'核对棋盘'};
const glyphs = Object.fromEntries([...('KABNRCPkabnrcp')].map((p,i)=>[p,[...('帥仕相傌俥炮兵將士象馬車砲卒')][i]]));
const classCodes = {};
for(const side of ['red','black']){
  ['king','advisor','elephant','horse','rook','cannon','pawn'].forEach((name,i)=>{
    classCodes[side+'_'+name]=side==='red'?'KABNRCP'[i]:'kabnrcp'[i];
  });
}
let state, issuing=false, online=false;
const metric = (n,unit,precision=3) => Number.isFinite(n)?n.toFixed(precision)+' '+unit:'—';
const sideName = side => side==='red'?'红方':side==='black'?'黑方':'';
const reasons = {checkmate:'将死',stalemate:'困毙',human_resigned:'认输',agreed_draw:'和棋',aborted:'已结束',aborted_by_setup:'重新摆棋'};
const svg = $('board');
const NS='http://www.w3.org/2000/svg';
function element(tag,attrs={},label=''){
  const e=document.createElementNS(NS,tag);
  for(const [k,v] of Object.entries(attrs)) e.setAttribute(k,v);
  if(label) e.textContent=label;
  svg.append(e);
  return e;
}
const x=f=>40+50*f, y=r=>40+50*(9-r);
function line(f,r,g,s){
  element('line',{x1:x(f),y1:y(r),x2:x(g),y2:y(s),stroke:'#80603a','stroke-width':1.4});
}
function board(){
  svg.replaceChildren();
  for(let r=0;r<10;r++) line(0,r,8,r);
  for(let f=0;f<9;f++){
    if(f===0||f===8) line(f,0,f,9);
    else {line(f,0,f,4);line(f,5,f,9);}
  }
  for(const r of [0,7]){line(3,r,5,r+2);line(5,r,3,r+2);}
  element('text',{x:155,y:272,'text-anchor':'middle',fill:'#80603a','font-size':26,'letter-spacing':6},'楚河');
  element('text',{x:325,y:272,'text-anchor':'middle',fill:'#80603a','font-size':26,'letter-spacing':6},'汉界');
  const game=state?.game;
  const pieces=game?.position?.board || Object.fromEntries(Object.entries(state?.observation?.squares||{})
    .map(([sq,p])=>[sq,classCodes[p.class_name]||'?']));
  const last=game?.moves?.at(-1);
  if(last){
    for(const sq of [last.iccs.slice(0,2),last.iccs.slice(2)]){
      element('rect',{x:x(sq.charCodeAt(0)-97)-23,y:y(Number(sq[1]))-23,width:46,height:46,rx:5,fill:'#b6d99c',stroke:'#508948','stroke-width':2});
    }
  }
  for(const [sq,p] of Object.entries(pieces)){
    const cx=x(sq.charCodeAt(0)-97),cy=y(Number(sq[1]));
    const color=p==='?'?'#7d796f':p===p.toUpperCase()?'#b32d29':'#233044';
    element('circle',{cx,cy,r:21.5,fill:'#fff4dc',stroke:color,'stroke-width':1.8});
    element('circle',{cx,cy,r:17.8,fill:'none',stroke:color,'stroke-width':0.65});
    element('text',{x:cx,y:cy+1,fill:color,'text-anchor':'middle','dominant-baseline':'middle','font-size':25,'font-weight':600},glyphs[p]||'?');
  }
  $('last-move').textContent=last?'上一步 '+last.chinese+' · '+last.iccs:'';
  $('turn').textContent=game?('机器人：'+sideName(game.robot_side)+' · '+(game.status==='over'?'棋局结束':sideName(game.position.side)+'走棋')):'尚未开始棋局';
  $('game-banner').hidden=game?.status!=='over';
  if(game?.status==='over'){
    const result=game.result;
    $('game-banner').textContent='棋局结束：'+(result.winner?sideName(result.winner)+'胜 · ':'')+(reasons[result.reason]||result.reason);
  }
}
function enabled(){
  const busy=state?.task.running, locked=!online||issuing||busy;
  document.querySelectorAll('button[data-task],#home,#force-home,#start-game,#speed button').forEach(b=>b.disabled=!!locked);
  $('stop').disabled=!online||issuing||!busy;
  const status=state?.game?.status;
  const recover=['robot_moving','robot_move_incomplete','awaiting_robot'].includes(status);
  $('game-turn').textContent=recover?'核对棋盘后继续':'我走完了';
  $('game-turn').disabled=!!locked||(!recover&&status!=='awaiting_human');
  document.querySelectorAll('[data-end]').forEach(b=>b.disabled=!!locked||status!=='awaiting_human');
}
function setStatus(id,text,okay){
  const e=$(id);e.textContent=text;e.className=okay?'ok':'bad';
}
function render(){
  const {devices,task,game,board_pose:pose,settings,speed_levels:levels}=state;
  const a=devices.arm,g=devices.gripper;
  setStatus('arm',a.feedback_fresh?(a.reference_valid?'反馈有效 · 参考有效':'参考无效'):'反馈陈旧 / 无反馈',a.feedback_fresh&&a.reference_valid);
  $('arm-detail').textContent=[a.phase, a.controller_mode===null?null:'模式 '+a.controller_mode,metric(a.age_s,'s',2),a.diagnostic].filter(Boolean).join(' · ');
  setStatus('gripper',g.connected?(g.initialization===1?'已连接 · 已初始化':'已连接 · 未初始化'):'反馈陈旧 / 未连接',g.connected&&g.initialization===1);
  $('gripper-detail').textContent=[!g.connected?'忙闲未知':g.busy?'运行中':'空闲',!g.connected||g.object_detected===null?'持物未知':g.object_detected?'持物':'空爪',metric(g.position_raw===65535?null:g.position_raw,'raw',0),metric(g.age_s,'s',2)].join(' · ');
  $('current-task').textContent=task.running?(names[task.role]||task.role):'空闲';
  $('stage').textContent=task.progress?.stage||'';
  $('board-state').textContent=pose?'已标定':'等待标定';
  $('board-state').className=pose?'ok':'';
  $('measurements').replaceChildren();
  for(const [label,value] of [['列间距',metric(pose?.file_spacing_m,'m')],['行间距',metric(pose?.rank_spacing_m,'m')],
      ['最大残差',metric(pose?Math.max(...pose.residuals_m):null,'m',4)]]){
    let dt=document.createElement('dt'),dd=document.createElement('dd');dt.textContent=label;dd.textContent=value;$('measurements').append(dt,dd);
  }
  setStatus('grip-state',state.grip_ready?'夹指测量已填写，内间距符合要求':'待现场填写或核对夹指测量',state.grip_ready);
  $('speed').replaceChildren();
  for(let n=1;n<=5;n++){
    const speed=levels.find(v=>v.level===n);
    const b=document.createElement('button');b.textContent=n;
    b.className=n===settings.speed_level?'selected':'';
    b.setAttribute('aria-pressed',String(n===settings.speed_level));
    const rate=document.createElement('small');rate.textContent=metric(speed?.speed_rad_s,'rad/s',2);b.append(rate);
    b.title=metric(speed?.acceleration_rad_s2,'rad/s²',2);
    b.onclick=()=>request('/api/settings',{speed_level:n});$('speed').append(b);
  }
  const result=task.last?.result;
  $('result').textContent=task.last?[(names[task.last.role]||task.last.role),'退出码 '+task.last.exit_code,result?.status,result?.error,
    result?.mismatches?JSON.stringify(result.mismatches):null, result?.skipped?.length?'跳过棋子 '+result.skipped.length+' 枚':null].filter(Boolean).join(' · '):'暂无结果';
  $('log').textContent=task.log_tail.join('\n');
  const warnings=result?.warnings||[];
  const unknown=[...new Set([...warnings.map(w=>w.square).filter(Boolean),
    ...Object.entries(state.observation?.squares||{}).filter(([sq,p])=>p.class_name==='unknown'&&game?.position?.board[sq]).map(([sq])=>sq)])];
  const pending=game?.pending;
  $('warnings').textContent=[unknown.length?'身份未验证：'+unknown.join('、'):'',
    pending?.manual?'请代机器人走 '+(pending.chinese||pending.move)+'（'+pending.move+'），完成后点核对棋盘':'',
    task.progress?.detail?.error||'',task.error||''].filter(Boolean).join('\n');
  board();enabled();
}
async function poll(){
  try{
    const response=await fetch('/api/state',{cache:'no-store'});
    if(!response.ok)throw Error('HTTP '+response.status);
    state=await response.json();online=true;
    setStatus('connection','HTTP 已连接',true);render();
  }catch(error){online=false;setStatus('connection','HTTP 断开',false);enabled();}
}
async function request(path,data={}){
  issuing=true;enabled();$('notice').textContent='请求处理中…';
  try{
    const response=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json','X-Console-Request':'1'},body:JSON.stringify(data)});
    const result=await response.json();
    if(!response.ok) throw Error(result.error||'HTTP '+response.status);
    $('notice').textContent=response.status===202?'任务单元已启动，等待执行结果。':'操作已受理';
  }catch(error){$('notice').textContent=error.message;}
  finally{issuing=false;await poll();}
}
const start=(task,flags={})=>request('/api/task/start',{task,...flags});
document.querySelectorAll('[data-task]').forEach(b=>b.onclick=()=>start(b.dataset.task));
document.querySelectorAll('[data-end]').forEach(b=>b.onclick=()=>dialog(b.textContent,'<p>确认结束当前棋局？</p>',()=>request('/api/game/end',{reason:b.dataset.end})));
$('stop').onclick=()=>request('/api/task/stop');
$('game-turn').onclick=()=>start('game-turn');
function dialog(title,html,accept){
  const d=$('dialog');$('dialog-title').textContent=title;$('dialog-body').innerHTML=html;
  d.returnValue='cancel';d.onclose=()=>{if(d.returnValue==='confirm')accept();};d.showModal();
}
$('home').onclick=()=>dialog('回Home','<label><input type="checkbox" id="attest"> 停机期间无手动拖动/碰撞</label>',()=>start('home',{no_unobserved_motion:$('attest').checked}));
$('force-home').onclick=()=>dialog('清理状态强制从Home开始','<p>请确认现场满足以下条件：</p><ul><li>空爪</li><li>回程畅通</li><li>腕部线缆可回零位</li><li>人员离开</li><li>急停有人值守</li></ul>',()=>start('force-home'));
$('start-game').onclick=()=>{
  const observation=state?.observation?.squares||{};
  const openingSquares=['a0','b0','c0','d0','e0','f0','g0','h0','i0','b2','h2','a3','c3','e3','g3','i3','a9','b9','c9','d9','e9','f9','g9','h9','i9','b7','h7','a6','c6','e6','g6','i6'];
  const unknown=openingSquares.filter(s=>observation[s]?.class_name==='unknown');
  dialog('开始下棋','<label>机器人执方 <select id="robot-side"><option value="">自动（靠近机器人）</option><option value="red">红方</option><option value="black">黑方</option></select></label>'+
    (unknown.length?'<p>身份未识别的位置：'+unknown.join('、')+'</p><label><input type="checkbox" id="identity"> 已目视确认这些位置棋子正确</label>':''),
    ()=>start('game-start',{robot_side:$('robot-side').value||undefined,accept_unverified_identity:!!$('identity')?.checked}));
};
async function refresh(){await poll();setTimeout(refresh,document.hidden?5000:1000);}
board();enabled();refresh();
