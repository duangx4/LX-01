import RobotWindow from 'https://cyberbotics.com/wwi/R2025a/RobotWindow.js';
const panel = new RobotWindow();
panel.setTitle('麦轮搬运控制');
const el = id => document.getElementById(id);
const stages = {idle:'待机',initializing:'初始化',read_code_route:'前往读码区',read_code:'读取任务码',task_confirmed:'任务码已确认',batch_started:'开始本批搬运',raw_route:'前往原料区',raw_pick:'原料抓取',grasp_confirmed:'抓取已确认',tray_store:'存入料盘',tray_confirmed:'料盘确认',tray_retrieve:'料盘取料',batch_loaded:'本批装载完成',roughing_route:'前往加工区',roughing_place:'加工区放料',roughing_confirmed:'加工落点确认',roughing_batch_placed:'加工放料完成',roughing_retrieve:'加工区回收',batch_recovered:'本批回收完成',staging_route:'前往暂存区',staging_place:'暂存区放料',staging_confirmed:'暂存落点确认',stack_lower_observed:'下层物料确认',stack_confirmed:'码垛完成',fixture_replenished:'第二批补料',return_route:'返回启停区',complete:'任务完成',succeeded:'任务成功',stopped:'任务已停止',failed:'任务失败',fault:'故障停止',recovery_decision:'故障处理'};
let lastSeen = 0;
function disconnected() {
  el('connection').textContent='连接中断或仿真已暂停，请恢复仿真';
  el('start').disabled=true;el('mode').disabled=true;
  for (const b of document.querySelectorAll('button[data-key]')) b.disabled=true;
}
panel.receive = message => {
  try {
    const s=JSON.parse(message);lastSeen=Date.now();
    const interactive=s.schema==='mecanum_gui/v1';
    el('connection').textContent=interactive?'已连接 · 搬运控制':'已连接 · 仅手动场景（使用 --gui 启用搬运）';
    el('mode').disabled=!interactive;
    if(interactive)el('mode').value=s.mode;
    el('start').disabled=!interactive||s.mode!=='auto'||s.running||!s.handling_available;
    el('stop').disabled=false;
    for(const b of document.querySelectorAll('button[data-key]'))b.disabled=!!s.running||s.mode==='auto';
    el('attempt').textContent=s.attempt?`· 第 ${s.attempt} 轮`:'';
    el('phase').textContent=(stages[s.phase]||s.phase||'手动点动')+(s.running&&s.batch?` · 第 ${s.batch} 批`:'');
    if(s.running)el('result').textContent='任务执行中，可随时停止';
    else if(s.last_result){const path=s.last_result.output_dir.replaceAll('\\','/');el('result').textContent=`${s.last_result.ok?'搬运及返回完成':s.state==='stopped'?'本轮已终止':'执行失败'}${s.last_result.failure?'\n原因：'+s.last_result.failure:''}\n结果：${path}/result.json${s.last_result.ok?'\n独立审计：.local/webots-python/Scripts/python.exe -m simulation.webots.mecanum.handling_audit "'+path+'"':''}`;}
    else el('result').textContent='尚未运行任务';
    el('ack').textContent=s.notice||'';
    const qr=s.qr_observation;
    el('qr-state').textContent=qr?'扫码成功':s.phase==='read_code'?'正在读取车载相机':s.phase==='read_code_route'?'前往读码区':'尚未取得扫码结果';
    el('qr-result').textContent=qr?'任务码：'+qr.text+'\n格式：'+(qr.format==='competition-four-group'?'四组正式任务码':'两组实验码')+'\n取证时刻：'+qr.time_s.toFixed(3)+' 仿真秒':'成功解码后显示取证画面与结果；本轮尚未确认任务码。';
    const qrImage=el('qr-image');
    if(qr?.image_data_url?.startsWith('data:image/png;base64,')){
      if(qrImage.getAttribute('src')!==qr.image_data_url)qrImage.src=qr.image_data_url;
      qrImage.hidden=false;
    }else{qrImage.hidden=true;qrImage.removeAttribute('src');}
    el('status').textContent=`x ${s.pose[0].toFixed(4)} m · y ${s.pose[1].toFixed(4)} m\n航向 ${(s.pose[2]*180/Math.PI).toFixed(2)}°\n速度 ${s.command.join(', ')}\n边界拦截 ${s.guard_hits} · 输入 ${s.input_count}`;
  }catch{el('ack').textContent='状态读取失败';}
};
el('mode').addEventListener('change',()=>panel.send('MODE:'+el('mode').value));
el('start').addEventListener('click',()=>{panel.send('START');el('start').disabled=true;});
el('stop').addEventListener('click',()=>panel.send('STOP'));
for(const button of document.querySelectorAll('button[data-key]'))button.addEventListener('click',()=>panel.send(button.dataset.key));
setInterval(()=>{if(lastSeen&&Date.now()-lastSeen>4000)disconnected();},1000);
