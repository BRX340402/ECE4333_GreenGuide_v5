
const $=id=>document.getElementById(id);
const states=['IDLE','RUNNING','FINISHED (RED sign passed)','FAULT'];
const phases=['SEEK: driving straight, looking for a sign','APPROACH: heading for the free side of a sign','PASS: straight past the sign','SEARCH: camera sweep / slow turn','DONE'];
const faults=['none','CAMERA STALE','GYRO LOST','RACE TIMEOUT','OPERATOR STOP','NO SIGN FOUND (search failed)','GYRO DIRECTION INVERTED (switch the gyro sign)'];
const kinds=['none','GREEN','RED'];
const FOCAL=866;
function num(id){return encodeURIComponent($(id).value);}
async function post(url){
 const c=new AbortController(),timer=setTimeout(()=>c.abort(),6000);
 try{const r=await fetch(url,{method:'POST',cache:'no-store',signal:c.signal});const t=await r.text();return {ok:r.ok,text:t};}
 catch(e){return {ok:false,text:(e.name==='AbortError'?'No answer within 6 s':'Network error')+' ('+e.message+'). Check the Wi-Fi link to the car and press again.'};}
 finally{clearTimeout(timer);}
}
async function cmd(action){
 const url=action==='start'?'/start?speed='+num('speed')+'&sign='+num('sign')+'&clear='+num('clear')+'&gap='+num('gap')+'&pan='+num('pan')+'&side='+$('side').value:action==='stop'?'/stop':'/clear';
 const r=await post(url);$('feedback').textContent=(r.ok?'OK: ':'Blocked: ')+r.text;
}
async function gyro(v){const r=await post('/gyro?value='+v);$('feedback').textContent=(r.ok?'OK: ':'Blocked: ')+r.text;}
async function setSign(){const r=await post('/gyrosign?value='+$('gsign').value);$('feedback').textContent=(r.ok?'OK: ':'Blocked: ')+r.text;}
async function setRes(){$('resmsg').textContent='Switching...';const r=await post('/framesize?value='+$('res').value);$('resmsg').textContent=(r.ok?'OK: ':'Failed: ')+r.text;}
function place(el,cx,w,top,h){
 if(!w){el.style.display='none';return;}
 el.style.display='block';el.style.left=((cx-w/2)/10)+'%';el.style.width=(w/10)+'%';el.style.top=(top/10)+'%';el.style.height=(h/10)+'%';
}
function describe(name,px,cx,w){
 if(!px)return name+': not detected';
 const bearing=Math.atan((cx-500)/FOCAL)*57.3,dist=$('sign').value*FOCAL/Math.max(w,1);
 return name+': detected, '+Math.abs(bearing).toFixed(0)+'° '+(bearing<0?'left':'right')+', about '+dist.toFixed(0)+' cm';
}
let gsInit=false;
let failures=0;
async function status(){
 const c=new AbortController(),timer=setTimeout(()=>c.abort(),3000);
 try{const r=await fetch('/status',{cache:'no-store',signal:c.signal}),d=await r.json(),u=d.uno||{};failures=0;
 $('gchip').textContent=describe('GREEN',d.gp,d.gx,d.gw);$('gchip').className='chip'+(d.gp?' g':'');
 $('rchip').textContent=describe('RED',d.rp,d.rx,d.rw);$('rchip').className='chip'+(d.rp?' r':'');
 place($('gbox'),d.gx,d.gw,d.gt,d.gh);place($('rbox'),d.rx,d.rw,d.rt,d.rh);
 $('colors').textContent='Pixels: GREEN='+d.gp+' RED='+d.rp+' | analysis '+d.aw+'x'+d.ah+' | camera '+d.res+' | '+d.frames+' valid frames';
 if(!gsInit&&u.GS!==undefined){$('gsign').value=String(d.gs_pref);gsInit=true;}
 $('gyrotxt').textContent='Yaw: '+((u.YW||0)/10).toFixed(1)+'° | gyro working: '+(u.GY?'yes':'NO')+(u.CA?' | re-measuring bias...':'')+' | sign in Uno: '+(u.GS?'+1':'-1');
 $('status').textContent='UNO '+(u.UV||'?')+' | '+(states[u.M]||'Not connected')+
 '\nPhase: '+(phases[u.PH]||'?')+' | target: '+(kinds[u.TK]||'?')+' | signs passed: '+(u.NP||0)+
 '\nEstimated distance: '+((u.D||0)/10).toFixed(1)+' cm | wheel PWM L/R: '+(u.L||0)+' / '+(u.R||0)+
 '\nFault: '+(faults[u.F]||'?')+' | log rows: '+d.rows+' lost: '+d.log_lost+
 '\nCamera age: '+d.cam_age_ms+' ms | Uno age: '+d.uno_age_ms+' ms'+
 '\nAP active: '+d.ap_ready+' | Camera ready: '+d.camera_ready+' | Startup: '+d.startup_issue;
 }catch(e){if(++failures>=3)$('status').textContent='No answer from the car for '+failures+' polls ('+e.message+'). The last values are no longer current. Check the Wi-Fi link and the car power.';}
 finally{clearTimeout(timer);setTimeout(status,500);} // next poll only after this one finished: requests never pile up
}
status();
// The preview comes from its own server on port 81; the next picture is requested only after the last one loaded.
function nextFrame(){const img=$('shot');img.onload=img.onerror=()=>setTimeout(nextFrame,600);img.src='http://'+location.hostname+':81/frame?t='+Date.now();}
nextFrame();
