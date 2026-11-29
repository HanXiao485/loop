#!/usr/bin/env python3
import json
import io
import math
import os
import re
import secrets
import struct
import sys
import threading
import time
from pathlib import Path

import yaml
from flask import Flask, Response, jsonify, request
from werkzeug.serving import make_server


WEB_PAGE = r"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>ROS 参数控制台</title>
  <style>
    :root { --ink:#17201d; --muted:#66736e; --line:#d8dedb; --paper:#f4f6f3; --panel:#fff; --green:#176b4d; --red:#a3342b; }
    * { box-sizing:border-box; }
    body { margin:0; color:var(--ink); background:var(--paper); font:15px/1.45 "Noto Sans SC","Microsoft YaHei",sans-serif; }
    header { display:flex; align-items:center; gap:18px; height:64px; padding:0 24px; color:#fff; background:#173b31; }
    header strong { font-size:19px; }
    header span { color:#bcd1ca; font-size:13px; }
    nav { display:flex; gap:4px; padding:8px 20px 0; background:#173b31; }
    nav button { min-height:36px; border:0; border-radius:5px 5px 0 0; color:#d5e2dd; background:transparent; }
    nav button.active { color:var(--ink); background:var(--paper); }
    .view { height:calc(100vh - 108px); }
    .hidden { display:none!important; }
    main { display:grid; grid-template-columns:minmax(260px,32%) 1fr; height:100%; }
    aside { display:flex; min-height:0; flex-direction:column; border-right:1px solid var(--line); background:var(--panel); }
    .tools { display:flex; gap:8px; padding:14px; border-bottom:1px solid var(--line); }
    input, select, button { min-height:38px; border:1px solid var(--line); border-radius:5px; background:#fff; color:var(--ink); font:inherit; }
    input { min-width:0; width:100%; padding:7px 10px; }
    button { padding:7px 13px; cursor:pointer; font-weight:600; }
    button:hover { border-color:var(--green); }
    button.primary { color:#fff; border-color:var(--green); background:var(--green); }
    button:disabled { cursor:not-allowed; opacity:.5; }
    #files { overflow:auto; padding:8px; }
    .package { margin-bottom:10px; }
    .package-name { padding:7px 9px; color:var(--muted); font-size:12px; font-weight:700; text-transform:uppercase; }
    .file { width:100%; min-height:34px; padding:7px 10px; border:0; text-align:left; font-weight:400; }
    .file.active { color:#fff; background:var(--green); }
    section { display:flex; min-width:0; min-height:0; flex-direction:column; }
    .filebar { display:flex; align-items:center; gap:12px; min-height:62px; padding:11px 18px; border-bottom:1px solid var(--line); background:var(--panel); }
    #current { min-width:0; flex:1; overflow:hidden; text-overflow:ellipsis; white-space:nowrap; font-weight:600; }
    #status { color:var(--muted); font-size:13px; }
    #editor { overflow:auto; padding:18px; }
    table { width:100%; border-collapse:collapse; background:var(--panel); }
    th, td { padding:9px 11px; border:1px solid var(--line); text-align:left; vertical-align:middle; }
    th { position:sticky; top:0; z-index:1; background:#e9eeeb; font-size:13px; }
    td.path { width:45%; font-family:"Noto Sans Mono",monospace; }
    td.type { width:80px; color:var(--muted); }
    tr.group td { color:#365149; background:#f1f4f2; font-weight:700; }
    .empty { padding:48px 20px; color:var(--muted); text-align:center; }
    .error { color:var(--red)!important; }
    #command-main { grid-template-columns:minmax(270px,35%) 1fr; }
    #command-list { overflow:auto; padding:8px; }
    .command-row { display:grid; grid-template-columns:24px minmax(0,1fr); align-items:start; gap:6px; padding:9px; border-bottom:1px solid var(--line); }
    .command-row input[type=checkbox] { width:16px; min-height:16px; margin:4px; }
    .command-description { min-width:0; padding:8px; }
    .command-description strong,.command-description small { display:block; overflow-wrap:anywhere; }
    .command-description small { margin-top:4px; color:var(--muted); font-family:monospace; }
    #image-view-page { display:flex; flex-direction:column; gap:12px; height:100%; padding:16px; }
    .image-controls { display:grid; grid-template-columns:minmax(180px,1fr) minmax(180px,1fr) auto auto; align-items:end; gap:10px; }
    .image-controls label { display:grid; gap:5px; color:var(--muted); font-size:12px; }
    #image-status { min-height:20px; color:var(--muted); }
    #image-stage { display:grid; min-height:0; flex:1; place-items:center; overflow:hidden; background:#111815; }
    #ros-image { display:block; max-width:100%; max-height:100%; object-fit:contain; cursor:crosshair; }
    #image-hint { color:var(--muted); font-size:13px; }
    #cloud-view-page { display:flex; flex-direction:column; gap:10px; height:100%; padding:16px; }
    .cloud-controls { display:grid; grid-template-columns:minmax(220px,1.4fr) minmax(140px,1fr) minmax(140px,1fr) auto auto auto auto; align-items:end; gap:10px; }
    .cloud-controls label { display:grid; gap:5px; color:var(--muted); font-size:12px; }
    #cloud-topics { display:grid; min-height:78px; max-height:150px; overflow:auto; padding:6px; border:1px solid var(--line); border-radius:5px; background:#fff; }
    .cloud-topic-option { display:grid!important; grid-template-columns:20px minmax(0,1fr); align-items:center; gap:7px!important; min-height:30px; color:var(--ink)!important; font-size:13px!important; cursor:pointer; }
    .cloud-topic-option input { width:16px; min-height:16px; margin:0; }
    .cloud-topic-option span { overflow-wrap:anywhere; }
    #cloud-status { min-height:20px; color:var(--muted); }
    #cloud-stage { position:relative; min-height:0; flex:1; overflow:hidden; background:#0d1512; border:1px solid #273a33; }
    #cloud-canvas { display:block; width:100%; height:100%; cursor:grab; touch-action:none; }
    #cloud-canvas.dragging { cursor:grabbing; }
    #cloud-hint { color:var(--muted); font-size:13px; }
    @media (max-width:760px) {
      main { display:block; height:auto; }
      aside { height:38vh; border-right:0; border-bottom:1px solid var(--line); }
      section { height:calc(62vh - 64px); }
      .filebar { flex-wrap:wrap; }
      #current { flex-basis:100%; }
      #editor { padding:8px; }
    #image-view-page { height:calc(100vh - 108px); padding:10px; }
    .image-controls { grid-template-columns:1fr 1fr; }
    #image-stage { min-height:240px; }
    #cloud-view-page { height:calc(100vh - 108px); padding:10px; }
    .cloud-controls { grid-template-columns:1fr 1fr; }
    #cloud-stage { min-height:300px; }
      th, td { padding:7px; }
    }
  </style>
</head>
<body>
<header><strong>ROS 参数控制台</strong><span id="root"></span></header>
<nav><button class="active" data-view="commands-view">Commands</button><button data-view="params-view">Config Parameters</button><button data-view="image-view">Image View</button><button data-view="cloud-view">RViz Point Cloud</button></nav>
<div id="commands-view" class="view">
<main id="command-main">
    <aside>
        <div class="tools"><input id="command-filter" placeholder="搜索本机已保存的命令"><button id="command-load">刷新</button></div>
        <div id="command-list"><div class="empty">正在加载命令...</div></div>
        <div class="tools"><span id="command-status"></span></div>
    </aside>
    <section>
        <div class="filebar"><div id="command-title">仅可运行本机已保存的命令</div></div>
        <div class="command-actions" style="padding:18px">
            <button id="command-run-selected" class="primary">运行选中</button>
            <button id="command-run-all">运行全部</button>
        </div>
    </section>
</main>
</div>
<div id="params-view" class="view hidden">
<main>
  <aside>
    <div class="tools"><input id="filter" placeholder="搜索功能包或配置文件"><button id="refresh" title="重新扫描">刷新</button></div>
    <div id="files"><div class="empty">正在扫描配置文件...</div></div>
  </aside>
  <section>
    <div class="filebar"><div id="current">请选择配置文件</div><div id="status"></div><button id="reload" disabled>重载</button><button id="save" class="primary" disabled>保存修改</button></div>
    <div id="editor"><div class="empty">从左侧选择 YAML 或 JSON 文件后即可编辑参数。</div></div>
  </section>
</main>
</div>
<div id="image-view" class="view hidden">
    <div id="image-view-page">
        <div class="image-controls">
            <label>图像话题<input id="image-topic" value="/cam_detection/image_raw"></label>
            <label>点击坐标话题<input id="pixel-topic" value="/cam_detection/image_raw_mouse_left"></label>
            <button id="image-start" class="primary">开始查看</button>
            <button id="image-stop" disabled>停止</button>
        </div>
        <div id="image-status">输入 ROS 图像话题后开始订阅。</div>
        <div id="image-stage"><img id="ros-image" alt="ROS 图像等待中"></div>
        <div id="image-hint">点击画面会将原图像素坐标发布为 geometry_msgs/Point。保持图像原始宽高比以匹配标定坐标。</div>
    </div>
</div>
<div id="cloud-view" class="view hidden">
    <div id="cloud-view-page">
        <div class="cloud-controls">
            <label>点云话题（可勾选多个）<div id="cloud-topics"><label class="cloud-topic-option"><input type="checkbox" value="/livox/lidar" checked><span>/livox/lidar</span></label></div></label>
            <label>固定坐标系<input id="cloud-frame" value="livox_frame"></label>
            <label>点击发布话题<input id="cloud-click-topic" value="/clicked_point"></label>
            <button id="cloud-refresh">刷新话题</button>
            <button id="cloud-start" class="primary">开始查看</button>
            <button id="cloud-stop" disabled>停止</button>
            <button id="cloud-reset">重置视角</button>
        </div>
        <div id="cloud-status">输入 PointCloud2 或 Livox CustomMsg 话题后开始订阅。</div>
        <div id="cloud-stage"><canvas id="cloud-canvas"></canvas></div>
        <div id="cloud-hint">左键拖动旋转，右键拖动平移，滚轮缩放；单击点云可选点并发布 PointStamped。</div>
    </div>
</div>
<script>
const state={files:[],file:null,data:null,mtime:null,dirty:false};
const commands={items:[],checked:new Set(),mtime:null};
const imageState={active:false,objectUrl:null};
const cloudState={active:false,points:new Float32Array(),topics:[],yaw:-.8,pitch:.45,distance:20,target:[0,0,0],drag:null,moved:false,selected:null};
const el=id=>document.getElementById(id);
function setStatus(text,error=false){el('status').textContent=text;el('status').className=error?'error':'';}
function commandStatus(text,error=false){el('command-status').textContent=text;el('command-status').className=error?'error':'';}
let accessToken=sessionStorage.getItem('ros-command-token')||'';
let tokenPrompt=null;
async function askForToken(){if(accessToken)return accessToken;if(!tokenPrompt)tokenPrompt=Promise.resolve(prompt('请输入桌面端显示的 HTTP 访问密钥')||'').then(value=>{accessToken=value;if(value)sessionStorage.setItem('ros-command-token',value);return value;}).finally(()=>tokenPrompt=null);return tokenPrompt;}
async function authorizedFetch(url,options={}){await askForToken();let r=await fetch(url,{...options,headers:{...(options.headers||{}),Authorization:'Bearer '+accessToken}});if(r.status===401){accessToken='';sessionStorage.removeItem('ros-command-token');await askForToken();r=await fetch(url,{...options,headers:{...(options.headers||{}),Authorization:'Bearer '+accessToken}});}if(!r.ok){const body=await r.json().catch(()=>({error:r.statusText}));throw new Error(body.error||r.statusText);}return r;}
async function api(url,options={}){const r=await authorizedFetch(url,options);return r.json();}
function escapeHtml(v){return String(v).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));}
document.querySelectorAll('nav button').forEach(button=>button.onclick=()=>{document.querySelectorAll('nav button').forEach(b=>b.classList.toggle('active',b===button));document.querySelectorAll('.view').forEach(view=>view.classList.toggle('hidden',view.id!==button.dataset.view));});
function renderCommands(){const q=el('command-filter').value.toLowerCase();const visible=commands.items.map((c,i)=>({c,i})).filter(({c})=>(c.name+' '+c.cmd).toLowerCase().includes(q));el('command-list').innerHTML=visible.length?visible.map(({c,i})=>`<div class="command-row"><input type="checkbox" data-check="${i}" ${commands.checked.has(i)?'checked':''}><div class="command-description"><strong>${escapeHtml(c.name)}</strong><small>${escapeHtml(c.cmd)}</small></div></div>`).join(''):'<div class="empty">没有本机已保存的命令</div>';document.querySelectorAll('[data-check]').forEach(b=>b.onchange=()=>b.checked?commands.checked.add(Number(b.dataset.check)):commands.checked.delete(Number(b.dataset.check)));}
async function loadCommands(){try{const r=await api('/api/commands');commands.items=r.commands;commands.mtime=r.mtime;commands.checked.clear();renderCommands();commandStatus(`已加载 ${commands.items.length} 条本机命令`);}catch(e){commandStatus(e.message,true);}}
async function runCommands(indexes){if(!indexes.length){commandStatus('请先选择命令',true);return;}try{const r=await api('/api/commands/run',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({indexes,mtime:commands.mtime})});commandStatus(r.message);}catch(e){commandStatus(e.message,true);}}
el('command-filter').oninput=renderCommands;el('command-load').onclick=loadCommands;el('command-run-selected').onclick=()=>runCommands([...commands.checked].sort((a,b)=>a-b));el('command-run-all').onclick=()=>runCommands(commands.items.map((_,i)=>i));loadCommands();
function imageStatus(text,error=false){el('image-status').textContent=text;el('image-status').className=error?'error':'';}
async function startImageView(){imageStatus('正在订阅 ROS 图像话题...');try{const result=await api('/api/image/subscribe',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({image_topic:el('image-topic').value.trim(),click_topic:el('pixel-topic').value.trim()})});imageState.active=true;el('image-start').disabled=true;el('image-stop').disabled=false;imageStatus(result.message);pollImageFrame();}catch(e){imageStatus(e.message,true);}}
async function stopImageView(){imageState.active=false;el('image-start').disabled=false;el('image-stop').disabled=true;if(imageState.objectUrl){URL.revokeObjectURL(imageState.objectUrl);imageState.objectUrl=null;}el('ros-image').removeAttribute('src');try{await api('/api/image/stop',{method:'POST'});}catch(e){}imageStatus('图像订阅已停止。');}
async function pollImageFrame(){if(!imageState.active)return;try{const response=await authorizedFetch('/api/image/frame');const blob=await response.blob();const topic=response.headers.get('X-Image-Topic')||'';const width=response.headers.get('X-Image-Width');const height=response.headers.get('X-Image-Height');imageStatus(`正在显示 ${topic} (${width} x ${height})`);const previous=imageState.objectUrl;imageState.objectUrl=URL.createObjectURL(blob);el('ros-image').onload=()=>{if(previous)URL.revokeObjectURL(previous);};el('ros-image').src=imageState.objectUrl;}catch(e){imageStatus(e.message,true);}if(imageState.active)setTimeout(pollImageFrame,100);}
el('image-start').onclick=startImageView;el('image-stop').onclick=stopImageView;
el('ros-image').onclick=async event=>{const image=event.currentTarget;if(!image.naturalWidth||!image.naturalHeight)return;const rect=image.getBoundingClientRect();const scale=Math.min(rect.width/image.naturalWidth,rect.height/image.naturalHeight);const drawnWidth=image.naturalWidth*scale;const drawnHeight=image.naturalHeight*scale;const left=rect.left+(rect.width-drawnWidth)/2;const top=rect.top+(rect.height-drawnHeight)/2;const x=Math.floor((event.clientX-left)/scale);const y=Math.floor((event.clientY-top)/scale);if(x<0||y<0||x>=image.naturalWidth||y>=image.naturalHeight)return;try{await api('/api/image/click',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({x,y})});imageStatus(`已发布像素坐标 (${x}, ${y})`);}catch(e){imageStatus(e.message,true);}};
function cloudStatus(text,error=false){el('cloud-status').textContent=text;el('cloud-status').className=error?'error':'';}
function cloudCamera(){const s=cloudState,cp=Math.cos(s.pitch),sp=Math.sin(s.pitch),cy=Math.cos(s.yaw),sy=Math.sin(s.yaw);const forward=[-cp*cy,-cp*sy,-sp],right=[-sy,cy,0],up=[-sp*cy,-sp*sy,cp];return{forward,right,up};}
function projectCloudPoint(x,y,z,width,height){const s=cloudState,c=cloudCamera(),dx=x-s.target[0],dy=y-s.target[1],dz=z-s.target[2];const cx=dx*c.right[0]+dy*c.right[1]+dz*c.right[2],cy=dx*c.up[0]+dy*c.up[1]+dz*c.up[2],cz=s.distance-(dx*c.forward[0]+dy*c.forward[1]+dz*c.forward[2]);if(cz<=.05)return null;const focal=Math.min(width,height)*.85;return[width/2+cx*focal/cz,height/2-cy*focal/cz,cz];}
function drawCloud(){const canvas=el('cloud-canvas'),rect=canvas.getBoundingClientRect(),dpr=Math.min(devicePixelRatio||1,2),width=Math.max(1,Math.round(rect.width*dpr)),height=Math.max(1,Math.round(rect.height*dpr));if(canvas.width!==width||canvas.height!==height){canvas.width=width;canvas.height=height;}const context=canvas.getContext('2d');context.fillStyle='#0d1512';context.fillRect(0,0,width,height);context.lineWidth=dpr;context.strokeStyle='#284038';context.beginPath();for(let i=-5;i<=5;i++){let a=projectCloudPoint(i*2,-10,0,width,height),b=projectCloudPoint(i*2,10,0,width,height);if(a&&b){context.moveTo(a[0],a[1]);context.lineTo(b[0],b[1]);}a=projectCloudPoint(-10,i*2,0,width,height);b=projectCloudPoint(10,i*2,0,width,height);if(a&&b){context.moveTo(a[0],a[1]);context.lineTo(b[0],b[1]);}}context.stroke();const colors=['#55d6a0','#ffca58','#66a8ff','#ff718c','#c994ff','#62d9e8'];const points=cloudState.points;for(let i=0;i<points.length;i+=5){const p=projectCloudPoint(points[i],points[i+1],points[i+2],width,height);if(!p)continue;context.globalAlpha=.45+.55*Math.max(0,Math.min(1,points[i+3]/255));context.fillStyle=colors[Math.round(points[i+4])%colors.length];const size=Math.max(1.2*dpr,3*dpr-p[2]*.04);context.fillRect(p[0]-size/2,p[1]-size/2,size,size);}context.globalAlpha=1;if(cloudState.selected){const p=projectCloudPoint(...cloudState.selected,width,height);if(p){context.strokeStyle='#ffde59';context.lineWidth=2*dpr;context.beginPath();context.arc(p[0],p[1],7*dpr,0,Math.PI*2);context.stroke();}}}
function resetCloudView(){Object.assign(cloudState,{yaw:-.8,pitch:.45,distance:20,target:[0,0,0],selected:null});drawCloud();}
async function refreshCloudTopics(){const container=el('cloud-topics'),checked=new Set([...container.querySelectorAll('input:checked')].map(input=>input.value));try{const result=await api('/api/cloud/topics');container.innerHTML=result.topics.map(topic=>`<label class="cloud-topic-option"><input type="checkbox" value="${escapeHtml(topic.name)}" ${checked.has(topic.name)||(!checked.size&&topic.name==='/livox/lidar')?'checked':''}><span>${escapeHtml(topic.name)} (${escapeHtml(topic.type)})</span></label>`).join('');if(!result.topics.length){container.innerHTML='<div class="empty">没有可用点云话题</div>';cloudStatus('当前没有正在发布的 PointCloud2 或 Livox 点云话题。',true);}}catch(e){cloudStatus(e.message,true);}}
async function startCloudView(){const cloudTopics=[...el('cloud-topics').querySelectorAll('input:checked')].map(input=>input.value);if(!cloudTopics.length){cloudStatus('请至少勾选一个点云话题。',true);return;}cloudStatus('正在订阅 ROS 点云话题...');try{const result=await api('/api/cloud/subscribe',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({cloud_topics:cloudTopics,fixed_frame:el('cloud-frame').value.trim(),click_topic:el('cloud-click-topic').value.trim()})});cloudState.active=true;cloudState.topics=cloudTopics;el('cloud-start').disabled=true;el('cloud-stop').disabled=false;cloudStatus(result.message);pollCloudFrame();}catch(e){cloudStatus(e.message,true);}}
async function stopCloudView(){cloudState.active=false;cloudState.points=new Float32Array();el('cloud-start').disabled=false;el('cloud-stop').disabled=true;try{await api('/api/cloud/stop',{method:'POST'});}catch(e){}cloudStatus('点云订阅已停止。');drawCloud();}
async function pollCloudFrame(){if(!cloudState.active)return;try{const response=await authorizedFetch('/api/cloud/frame');const buffer=await response.arrayBuffer();cloudState.points=new Float32Array(buffer);const topics=response.headers.get('X-Cloud-Topics')||'';cloudStatus(`正在显示 ${topics} · ${cloudState.points.length/5} 点 · fixed frame: ${response.headers.get('X-Cloud-Frame')}`);drawCloud();}catch(e){cloudStatus(e.message,true);}if(cloudState.active)setTimeout(pollCloudFrame,120);}
const cloudCanvas=el('cloud-canvas');cloudCanvas.oncontextmenu=e=>e.preventDefault();cloudCanvas.onpointerdown=e=>{cloudCanvas.setPointerCapture(e.pointerId);cloudState.drag={x:e.clientX,y:e.clientY,button:e.button};cloudState.moved=false;cloudCanvas.classList.add('dragging');};cloudCanvas.onpointermove=e=>{const d=cloudState.drag;if(!d)return;const dx=e.clientX-d.x,dy=e.clientY-d.y;if(Math.abs(dx)+Math.abs(dy)>2)cloudState.moved=true;d.x=e.clientX;d.y=e.clientY;if(d.button===2){const c=cloudCamera(),scale=cloudState.distance*.0015;for(let i=0;i<3;i++)cloudState.target[i]-=c.right[i]*dx*scale-c.up[i]*dy*scale;}else{cloudState.yaw-=dx*.008;cloudState.pitch=Math.max(-1.5,Math.min(1.5,cloudState.pitch+dy*.008));}drawCloud();};cloudCanvas.onpointerup=async e=>{const wasClick=!cloudState.moved&&cloudState.drag&&cloudState.drag.button===0;cloudState.drag=null;cloudCanvas.classList.remove('dragging');if(!wasClick||!cloudState.points.length)return;const rect=cloudCanvas.getBoundingClientRect(),dpr=Math.min(devicePixelRatio||1,2),mx=(e.clientX-rect.left)*dpr,my=(e.clientY-rect.top)*dpr;let best=null,bestDistance=100;for(let i=0;i<cloudState.points.length;i+=5){const p=projectCloudPoint(cloudState.points[i],cloudState.points[i+1],cloudState.points[i+2],cloudCanvas.width,cloudCanvas.height);if(!p)continue;const distance=(p[0]-mx)**2+(p[1]-my)**2;if(distance<bestDistance){bestDistance=distance;best=[cloudState.points[i],cloudState.points[i+1],cloudState.points[i+2]];}}if(!best)return;cloudState.selected=best;drawCloud();try{const result=await api('/api/cloud/click',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({x:best[0],y:best[1],z:best[2]})});cloudStatus(`已发布点 (${result.x.toFixed(3)}, ${result.y.toFixed(3)}, ${result.z.toFixed(3)})`);}catch(error){cloudStatus(error.message,true);}};cloudCanvas.onwheel=e=>{e.preventDefault();cloudState.distance=Math.max(.2,Math.min(1000,cloudState.distance*Math.exp(e.deltaY*.001)));drawCloud();};
el('cloud-refresh').onclick=refreshCloudTopics;el('cloud-start').onclick=startCloudView;el('cloud-stop').onclick=stopCloudView;el('cloud-reset').onclick=resetCloudView;window.addEventListener('resize',drawCloud);refreshCloudTopics();
function fileList(){const q=el('filter').value.toLowerCase();const groups={};state.files.filter(f=>(f.package+' '+f.name).toLowerCase().includes(q)).forEach(f=>(groups[f.package]??=[]).push(f));el('files').innerHTML=Object.keys(groups).length?Object.entries(groups).map(([pkg,files])=>`<div class="package"><div class="package-name">${escapeHtml(pkg)}</div>${files.map(f=>`<button class="file ${state.file===f.path?'active':''}" data-path="${escapeHtml(f.path)}">${escapeHtml(f.name)}</button>`).join('')}</div>`).join(''):'<div class="empty">没有匹配的配置文件</div>';document.querySelectorAll('.file').forEach(b=>b.onclick=()=>loadFile(b.dataset.path));}
async function scan(){setStatus('扫描中...');try{const r=await api('/api/files');state.files=r.files;el('root').textContent=r.workspace;fileList();setStatus(`${r.files.length} 个文件`);}catch(e){setStatus(e.message,true);}}
function kind(v){if(v===null)return'null';if(Array.isArray(v))return'list';if(typeof v==='object')return'map';if(typeof v==='number')return Number.isInteger(v)?'int':'float';return typeof v;}
function pathLabel(path){return path.map((v,i)=>typeof v==='number'?`[${v}]`:(i?'.':'')+v).join('');}
function rows(value,path=[],result=[]){if(value&&typeof value==='object'){if(path.length)result.push({path,value,group:true});Object.entries(value).forEach(([k,v])=>rows(v,path.concat(Array.isArray(value)?Number(k):k),result));}else result.push({path,value,group:false});return result;}
function render(){const items=rows(state.data);el('editor').innerHTML=`<table><thead><tr><th>参数路径</th><th>数值</th><th>类型</th></tr></thead><tbody>${items.map((r,i)=>r.group?`<tr class="group"><td colspan="2">${escapeHtml(pathLabel(r.path))}</td><td>${kind(r.value)}</td></tr>`:`<tr><td class="path">${escapeHtml(pathLabel(r.path))}</td><td>${inputFor(r.value,i)}</td><td class="type">${kind(r.value)}</td></tr>`).join('')}</tbody></table>`;document.querySelectorAll('[data-index]').forEach(input=>input.onchange=()=>changeValue(input,items[Number(input.dataset.index)]));}
function inputFor(v,i){if(typeof v==='boolean')return`<select data-index="${i}"><option value="true" ${v?'selected':''}>true</option><option value="false" ${!v?'selected':''}>false</option></select>`;return`<input data-index="${i}" value="${escapeHtml(v===null?'null':v)}">`;}
function changeValue(input,row){const old=row.value;let v=input.value;try{if(typeof old==='number'){v=Number(v);if(!Number.isFinite(v)||Number.isInteger(old)&&!Number.isInteger(v))throw Error('数值类型不正确');}else if(typeof old==='boolean')v=v==='true';else if(old===null)v=JSON.parse(v);let target=state.data;row.path.slice(0,-1).forEach(k=>target=target[k]);target[row.path.at(-1)]=v;state.dirty=true;el('save').disabled=false;setStatus('有未保存修改');}catch(e){input.value=old;setStatus(e.message,true);}}
async function loadFile(path){if(state.dirty&&!confirm('当前修改尚未保存，确定放弃吗？'))return;setStatus('加载中...');try{const r=await api('/api/file?path='+encodeURIComponent(path));state.file=path;state.data=r.data;state.mtime=r.mtime;state.dirty=false;el('current').textContent=path;el('save').disabled=true;el('reload').disabled=false;fileList();render();setStatus('已加载');}catch(e){setStatus(e.message,true);}}
async function save(){setStatus('保存中...');try{const r=await api('/api/file',{method:'PUT',headers:{'Content-Type':'application/json'},body:JSON.stringify({path:state.file,data:state.data,mtime:state.mtime})});state.mtime=r.mtime;state.dirty=false;el('save').disabled=true;setStatus('保存成功');}catch(e){setStatus(e.message,true);}}
el('filter').oninput=fileList;el('refresh').onclick=scan;el('reload').onclick=()=>loadFile(state.file);el('save').onclick=save;window.onbeforeunload=()=>state.dirty?'存在未保存修改':undefined;scan();
</script>
</body>
</html>"""


def scan_config_files(workspace_root):
    src_dir = workspace_root / "src"
    files = []
    if not src_dir.is_dir():
        return files
    for path in sorted(src_dir.rglob("*")):
        if not path.is_file() or path.suffix.lower() not in {".yaml", ".yml", ".json"}:
            continue
        relative = path.relative_to(src_dir)
        if "config" not in relative.parts:
            continue
        package_dir = path.parent
        while package_dir != src_dir and src_dir in package_dir.parents:
            if (package_dir / "package.xml").exists():
                break
            package_dir = package_dir.parent
        package = str(package_dir.relative_to(src_dir))
        config_index = max(i for i, part in enumerate(relative.parts) if part == "config")
        name = str(Path(*relative.parts[config_index + 1:]))
        files.append({"path": str(relative), "package": package, "name": name})
    return files


def resolve_config_path(workspace_root, relative_path):
    src_dir = (workspace_root / "src").resolve()
    candidate = (src_dir / relative_path).resolve()
    try:
        relative = candidate.relative_to(src_dir)
    except ValueError as error:
        raise ValueError("配置文件路径超出工作空间") from error
    if "config" not in relative.parts or candidate.suffix.lower() not in {".yaml", ".yml", ".json"}:
        raise ValueError("只允许访问 config 目录中的 YAML/JSON 文件")
    if not candidate.is_file():
        raise ValueError("配置文件不存在")
    return candidate


def read_config(path):
    with open(path, "r", encoding="utf-8") as stream:
        data = json.load(stream) if path.suffix.lower() == ".json" else yaml.safe_load(stream)
    if data is None:
        data = {}
    if not isinstance(data, (dict, list)):
        raise ValueError("配置文件根节点必须是映射或列表")
    return data


def write_config(path, data):
    if not isinstance(data, (dict, list)):
        raise ValueError("配置文件根节点必须是映射或列表")
    temporary_path = path.with_name(path.name + ".tmp")
    try:
        with open(temporary_path, "w", encoding="utf-8") as stream:
            if path.suffix.lower() == ".json":
                json.dump(data, stream, indent=2, ensure_ascii=False)
                stream.write("\n")
            else:
                yaml.safe_dump(data, stream, default_flow_style=False, allow_unicode=True, sort_keys=False)
        os.replace(temporary_path, path)
    finally:
        if temporary_path.exists():
            temporary_path.unlink()


def load_commands(config_path):
    if not config_path.exists():
        return []
    with open(config_path, "r", encoding="utf-8") as stream:
        data = json.load(stream)
    if not isinstance(data, dict) or not isinstance(data.get("commands", []), list):
        raise ValueError("命令配置格式无效")
    commands = []
    for entry in data.get("commands", []):
        if not isinstance(entry, dict) or not isinstance(entry.get("cmd"), str):
            raise ValueError("命令配置包含无效项目")
        commands.append({
            "name": str(entry.get("name", entry["cmd"])),
            "cmd": entry["cmd"],
            "source": bool(entry.get("source", True)),
        })
    return commands


class RosImageBridge:
    TOPIC_PATTERN = re.compile(r"^/[A-Za-z][A-Za-z0-9_]*(?:/[A-Za-z][A-Za-z0-9_]*)*$")

    def __init__(self, workspace_root):
        self.workspace_root = Path(workspace_root)
        self.lock = threading.RLock()
        self.rospy = None
        self.point_type = None
        self.subscriber = None
        self.publisher = None
        self.image_topic = ""
        self.click_topic = ""
        self.latest_jpeg = None
        self.width = 0
        self.height = 0
        self.status = "未订阅图像话题"
        self.last_encode_time = 0.0

    @staticmethod
    def valid_topic(topic):
        return isinstance(topic, str) and RosImageBridge.TOPIC_PATTERN.fullmatch(topic) is not None

    @staticmethod
    def encode_image(message):
        from PIL import Image

        encoding = message.encoding.lower()
        formats = {
            "rgb8": ("RGB", "RGB"),
            "bgr8": ("RGB", "BGR"),
            "rgba8": ("RGBA", "RGBA"),
            "bgra8": ("RGBA", "BGRA"),
            "mono8": ("L", "L"),
            "8uc1": ("L", "L"),
            "8uc3": ("RGB", "BGR"),
        }
        if encoding not in formats:
            raise ValueError(f"不支持的 ROS 图像编码: {message.encoding}")
        mode, raw_mode = formats[encoding]
        if message.width <= 0 or message.height <= 0 or message.step <= 0:
            raise ValueError("图像尺寸或 step 无效")
        if len(message.data) < message.step * message.height:
            raise ValueError("ROS 图像数据长度不足")
        image = Image.frombytes(
            mode,
            (message.width, message.height),
            bytes(message.data),
            "raw",
            raw_mode,
            message.step,
            1,
        ).convert("RGB")
        output = io.BytesIO()
        image.save(output, format="JPEG", quality=85)
        return output.getvalue()

    def ensure_ros(self):
        if self.rospy is not None:
            return
        distro = os.environ.get("ROS_DISTRO") or "noetic"
        ros_python = Path("/opt/ros") / distro / "lib" / "python3" / "dist-packages"
        workspace_python = self.workspace_root / "devel" / "lib" / "python3" / "dist-packages"
        for path in (workspace_python, ros_python):
            if path.is_dir() and str(path) not in sys.path:
                sys.path.insert(0, str(path))

        import rospy
        from geometry_msgs.msg import Point
        from sensor_msgs.msg import Image

        if not rospy.core.is_initialized():
            rospy.init_node("ros_command_ui_web_view", anonymous=True, disable_signals=True)
        self.rospy = rospy
        self.point_type = Point
        self.image_type = Image

    def subscribe(self, image_topic, click_topic):
        if not self.valid_topic(image_topic) or not self.valid_topic(click_topic):
            raise ValueError("请输入以 / 开头且格式有效的 ROS 话题名")
        with self.lock:
            self.ensure_ros()
            if self.subscriber is not None:
                self.subscriber.unregister()
            if self.publisher is not None:
                self.publisher.unregister()
            self.image_topic = image_topic
            self.click_topic = click_topic
            self.latest_jpeg = None
            self.width = 0
            self.height = 0
            self.status = f"等待图像: {image_topic}"
            self.publisher = self.rospy.Publisher(click_topic, self.point_type, queue_size=10)
            self.subscriber = self.rospy.Subscriber(
                image_topic,
                self.image_type,
                lambda message, topic=image_topic: self.on_image(message, topic),
                queue_size=1,
                buff_size=2 ** 24,
            )

    def on_image(self, message, image_topic):
        if time.monotonic() - self.last_encode_time < 0.07:
            return
        self.last_encode_time = time.monotonic()
        try:
            jpeg = self.encode_image(message)
        except Exception as error:
            with self.lock:
                if self.image_topic == image_topic:
                    self.status = f"图像转换失败: {error}"
            return
        with self.lock:
            if self.image_topic != image_topic:
                return
            self.latest_jpeg = jpeg
            self.width = message.width
            self.height = message.height
            self.status = f"正在显示 {image_topic} ({self.width} x {self.height})"

    def get_frame(self):
        with self.lock:
            if self.latest_jpeg is None:
                raise RuntimeError(self.status)
            return self.latest_jpeg

    def publish_click(self, x, y):
        if isinstance(x, bool) or isinstance(y, bool):
            raise ValueError("像素坐标无效")
        try:
            x = float(x)
            y = float(y)
        except (TypeError, ValueError) as error:
            raise ValueError("像素坐标必须是数字") from error
        with self.lock:
            if self.publisher is None or self.latest_jpeg is None:
                raise RuntimeError("请先开始订阅并等待收到图像")
            if not math.isfinite(x) or not math.isfinite(y) or x < 0 or y < 0 or x >= self.width or y >= self.height:
                raise ValueError("点击位置超出图像范围")
            point = self.point_type(x=x, y=y, z=0.0)
            self.publisher.publish(point)
            return {"x": x, "y": y, "topic": self.click_topic}

    def stop(self):
        with self.lock:
            if self.subscriber is not None:
                self.subscriber.unregister()
                self.subscriber = None
            if self.publisher is not None:
                self.publisher.unregister()
                self.publisher = None
            self.image_topic = ""
            self.click_topic = ""
            self.latest_jpeg = None
            self.width = 0
            self.height = 0
            self.status = "图像订阅已停止"

    def get_status(self):
        with self.lock:
            return {
                "status": self.status,
                "image_topic": self.image_topic,
                "click_topic": self.click_topic,
                "width": self.width,
                "height": self.height,
                "ready": self.latest_jpeg is not None,
            }


class RosPointCloudBridge:
    TOPIC_PATTERN = RosImageBridge.TOPIC_PATTERN
    MAX_POINTS = 30000

    def __init__(self, workspace_root):
        self.workspace_root = Path(workspace_root)
        self.lock = threading.RLock()
        self.rospy = None
        self.subscribers = {}
        self.publisher = None
        self.point_stamped_type = None
        self.cloud_topics = []
        self.fixed_frame = ""
        self.click_topic = ""
        self.latest_frames = {}
        self.point_count = 0
        self.status = "未订阅点云话题"
        self.last_encode_times = {}

    def ensure_ros(self):
        if self.rospy is not None:
            return
        distro = os.environ.get("ROS_DISTRO") or "noetic"
        for path in (self.workspace_root / "devel/lib/python3/dist-packages", Path("/opt/ros") / distro / "lib/python3/dist-packages"):
            if path.is_dir() and str(path) not in sys.path:
                sys.path.insert(0, str(path))
        import rospy
        from geometry_msgs.msg import PointStamped
        if not rospy.core.is_initialized():
            rospy.init_node("ros_command_ui_web_view", anonymous=True, disable_signals=True)
        self.rospy = rospy
        self.point_stamped_type = PointStamped

    def list_topics(self):
        self.ensure_ros()
        supported = {"sensor_msgs/PointCloud2", "livox_ros_driver/CustomMsg"}
        return [{"name": name, "type": type_name} for name, type_name in self.rospy.get_published_topics() if type_name in supported]

    def subscribe(self, cloud_topics, fixed_frame, click_topic):
        if not isinstance(cloud_topics, list) or not cloud_topics or len(cloud_topics) > 8:
            raise ValueError("请选择 1 到 8 个点云话题")
        if len(set(cloud_topics)) != len(cloud_topics) or not all(isinstance(value, str) and self.TOPIC_PATTERN.fullmatch(value) for value in cloud_topics + [click_topic]):
            raise ValueError("请输入以 / 开头且格式有效的 ROS 话题名")
        if not isinstance(fixed_frame, str) or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_/]*", fixed_frame):
            raise ValueError("固定坐标系名称无效")
        self.ensure_ros()
        available = {entry["name"]: entry["type"] for entry in self.list_topics()}
        missing = [topic for topic in cloud_topics if topic not in available]
        if missing:
            raise RuntimeError(f"话题不存在或类型不受支持: {', '.join(missing)}")
        import roslib.message
        with self.lock:
            self.stop()
            self.cloud_topics = list(cloud_topics)
            self.fixed_frame = fixed_frame
            self.click_topic = click_topic
            self.status = f"等待点云: {', '.join(cloud_topics)}"
            self.publisher = self.rospy.Publisher(click_topic, self.point_stamped_type, queue_size=10)
            for topic in cloud_topics:
                message_type = roslib.message.get_message_class(available[topic])
                self.subscribers[topic] = self.rospy.Subscriber(
                    topic, message_type, lambda message, source_topic=topic: self.on_cloud(message, source_topic),
                    queue_size=1, buff_size=2 ** 25)

    def on_cloud(self, message, cloud_topic=None):
        cloud_topic = cloud_topic or (self.cloud_topics[0] if self.cloud_topics else "")
        now = time.monotonic()
        if now - self.last_encode_times.get(cloud_topic, 0.0) < 0.1:
            return
        self.last_encode_times[cloud_topic] = now
        try:
            if getattr(message, "_type", "") == "sensor_msgs/PointCloud2":
                from sensor_msgs import point_cloud2
                field_names = {field.name for field in message.fields}
                intensity_name = "intensity" if "intensity" in field_names else "reflectivity" if "reflectivity" in field_names else None
                names = ("x", "y", "z", intensity_name) if intensity_name else ("x", "y", "z")
                source = point_cloud2.read_points(message, field_names=names, skip_nans=True)
            else:
                source = ((point.x, point.y, point.z, point.reflectivity) for point in message.points)
            total = max(1, int(getattr(message, "width", 0)) * max(1, int(getattr(message, "height", 1))) or len(getattr(message, "points", [])))
            topic_limit = max(1, self.MAX_POINTS // max(1, len(self.cloud_topics)))
            stride = max(1, math.ceil(total / topic_limit))
            packed = bytearray()
            count = 0
            topic_index = self.cloud_topics.index(cloud_topic) if cloud_topic in self.cloud_topics else 0
            for index, point in enumerate(source):
                if index % stride:
                    continue
                x, y, z = map(float, point[:3])
                intensity = float(point[3]) if len(point) > 3 else 128.0
                if not all(math.isfinite(value) for value in (x, y, z, intensity)):
                    continue
                packed.extend(struct.pack("<fffff", x, y, z, intensity, float(topic_index)))
                count += 1
                if count >= topic_limit:
                    break
            frame_id = getattr(getattr(message, "header", None), "frame_id", "") or self.fixed_frame
            with self.lock:
                self.latest_frames[cloud_topic] = (bytes(packed), frame_id, count)
                self.point_count = sum(frame[2] for frame in self.latest_frames.values())
                self.frame_id = frame_id
                self.status = f"正在显示 {len(self.latest_frames)}/{len(self.cloud_topics)} 个话题 ({self.point_count} 点)"
        except Exception as error:
            with self.lock:
                self.status = f"点云转换失败: {error}"

    def get_frame(self):
        with self.lock:
            if not self.latest_frames:
                raise RuntimeError(self.status)
            return b"".join(self.latest_frames[topic][0] for topic in self.cloud_topics if topic in self.latest_frames)

    def publish_click(self, x, y, z):
        try:
            values = tuple(float(value) for value in (x, y, z))
        except (TypeError, ValueError) as error:
            raise ValueError("点坐标必须是数字") from error
        if not all(math.isfinite(value) and abs(value) <= 100000 for value in values):
            raise ValueError("点坐标无效")
        with self.lock:
            if self.publisher is None:
                raise RuntimeError("请先开始订阅点云")
            message = self.point_stamped_type()
            message.header.stamp = self.rospy.Time.now()
            message.header.frame_id = self.fixed_frame
            message.point.x, message.point.y, message.point.z = values
            self.publisher.publish(message)
            return {"x": values[0], "y": values[1], "z": values[2], "topic": self.click_topic}

    def stop(self):
        with self.lock:
            for subscriber in self.subscribers.values():
                subscriber.unregister()
            self.subscribers.clear()
            if self.publisher is not None:
                self.publisher.unregister()
                self.publisher = None
            self.cloud_topics = []
            self.latest_frames = {}
            self.last_encode_times = {}
            self.point_count = 0
            self.status = "点云订阅已停止"

    def get_status(self):
        with self.lock:
            return {"status": self.status, "cloud_topics": self.cloud_topics, "fixed_frame": self.fixed_frame,
                    "frame_id": getattr(self, "frame_id", ""), "point_count": self.point_count,
                    "ready": bool(self.latest_frames)}


def create_app(workspace_root, command_server=None):
    workspace_root = Path(workspace_root).resolve()
    config_path = workspace_root / ".ros_cmd_ui_config.json"
    app = Flask(__name__)

    @app.before_request
    def require_access_token():
        if request.endpoint == "index":
            return None
        if command_server is None:
            return jsonify(error="HTTP 命令服务不可用"), 503
        provided = request.headers.get("Authorization", "")
        if not provided.startswith("Bearer ") or not secrets.compare_digest(provided[7:], command_server.access_token):
            return jsonify(error="需要有效的 HTTP 访问密钥"), 401
        return None

    @app.get("/")
    def index():
        return WEB_PAGE

    @app.get("/api/files")
    def files():
        return jsonify(workspace=str(workspace_root), files=scan_config_files(workspace_root))

    @app.get("/api/file")
    def get_file():
        try:
            path = resolve_config_path(workspace_root, request.args.get("path", ""))
            return jsonify(data=read_config(path), mtime=str(path.stat().st_mtime_ns))
        except (ValueError, OSError, json.JSONDecodeError, yaml.YAMLError) as error:
            return jsonify(error=str(error)), 400

    @app.put("/api/file")
    def put_file():
        try:
            body = request.get_json(force=True)
            path = resolve_config_path(workspace_root, body.get("path", ""))
            expected_mtime = body.get("mtime")
            if expected_mtime is None or str(path.stat().st_mtime_ns) != str(expected_mtime):
                return jsonify(error="文件已被其他程序修改，请重载后再编辑"), 409
            write_config(path, body.get("data"))
            return jsonify(ok=True, mtime=str(path.stat().st_mtime_ns))
        except (TypeError, ValueError, OSError, json.JSONDecodeError, yaml.YAMLError) as error:
            return jsonify(error=str(error)), 400

    @app.get("/api/commands")
    def get_commands():
        try:
            commands = load_commands(config_path)
            mtime = str(config_path.stat().st_mtime_ns) if config_path.exists() else None
            return jsonify(commands=commands, mtime=mtime)
        except (ValueError, OSError, json.JSONDecodeError) as error:
            return jsonify(error=str(error)), 400

    @app.post("/api/commands/run")
    def run_commands():
        if command_server is None or command_server.launch_callback is None:
            return jsonify(error="命令运行服务不可用"), 503
        try:
            body = request.get_json(force=True)
            commands = load_commands(config_path)
            current_mtime = str(config_path.stat().st_mtime_ns) if config_path.exists() else None
            if body.get("mtime") != current_mtime:
                return jsonify(error="本机命令列表已更新，请刷新后重试"), 409
            indexes = body.get("indexes")
            if not isinstance(indexes, list) or not indexes or len(indexes) > len(commands) or any(
                not isinstance(index, int) or isinstance(index, bool) or index < 0 or index >= len(commands)
                for index in indexes
            ) or len(set(indexes)) != len(indexes):
                return jsonify(error="请选择有效的本机已保存命令"), 400
            selected = [commands[index] for index in indexes]
            outcomes = [
                command_server.launch_callback(entry["cmd"], entry.get("source", True))
                for entry in selected
            ]
            if not all(outcomes):
                return jsonify(error="部分命令未能启动，请检查本机终端环境"), 500
            return jsonify(ok=True, message=f"已启动 {len(selected)} 条本机已保存命令")
        except (TypeError, ValueError, OSError, json.JSONDecodeError) as error:
            return jsonify(error=str(error)), 400

    @app.post("/api/image/subscribe")
    def subscribe_image():
        if command_server is None or not hasattr(command_server, "image_bridge"):
            return jsonify(error="图像桥接服务不可用"), 503
        try:
            body = request.get_json(force=True)
            image_topic = body.get("image_topic", "")
            click_topic = body.get("click_topic", "")
            command_server.image_bridge.subscribe(image_topic, click_topic)
            return jsonify(ok=True, message=f"正在订阅 {image_topic}")
        except (ImportError, RuntimeError, TypeError, ValueError) as error:
            return jsonify(error=str(error)), 400

    @app.get("/api/image/status")
    def image_status():
        if command_server is None or not hasattr(command_server, "image_bridge"):
            return jsonify(error="图像桥接服务不可用"), 503
        return jsonify(command_server.image_bridge.get_status())

    @app.get("/api/image/frame")
    def image_frame():
        if command_server is None or not hasattr(command_server, "image_bridge"):
            return jsonify(error="图像桥接服务不可用"), 503
        try:
            bridge = command_server.image_bridge
            image_status = bridge.get_status()
            return Response(
                bridge.get_frame(),
                mimetype="image/jpeg",
                headers={
                    "Cache-Control": "no-store",
                    "X-Image-Topic": image_status["image_topic"],
                    "X-Image-Width": str(image_status["width"]),
                    "X-Image-Height": str(image_status["height"]),
                },
            )
        except RuntimeError as error:
            return jsonify(error=str(error)), 503

    @app.post("/api/image/click")
    def publish_image_click():
        if command_server is None or not hasattr(command_server, "image_bridge"):
            return jsonify(error="图像桥接服务不可用"), 503
        try:
            body = request.get_json(force=True)
            return jsonify(ok=True, **command_server.image_bridge.publish_click(body.get("x"), body.get("y")))
        except (TypeError, ValueError, RuntimeError) as error:
            return jsonify(error=str(error)), 400

    @app.post("/api/image/stop")
    def stop_image():
        if command_server is not None and hasattr(command_server, "image_bridge"):
            command_server.image_bridge.stop()
        return jsonify(ok=True)

    @app.post("/api/cloud/subscribe")
    def subscribe_cloud():
        try:
            body = request.get_json(force=True)
            cloud_topics = body.get("cloud_topics", [])
            command_server.cloud_bridge.subscribe(cloud_topics, body.get("fixed_frame", ""), body.get("click_topic", ""))
            return jsonify(ok=True, message=f"正在订阅 {len(cloud_topics)} 个点云话题")
        except (ImportError, RuntimeError, TypeError, ValueError) as error:
            return jsonify(error=str(error)), 400

    @app.get("/api/cloud/topics")
    def cloud_topics():
        try:
            return jsonify(topics=command_server.cloud_bridge.list_topics())
        except (ImportError, RuntimeError) as error:
            return jsonify(error=str(error)), 503

    @app.get("/api/cloud/frame")
    def cloud_frame():
        try:
            bridge = command_server.cloud_bridge
            status = bridge.get_status()
            return Response(bridge.get_frame(), mimetype="application/octet-stream", headers={
                "Cache-Control": "no-store", "X-Cloud-Topics": ", ".join(status["cloud_topics"]),
                "X-Cloud-Frame": status["fixed_frame"], "X-Cloud-Points": str(status["point_count"]),
            })
        except RuntimeError as error:
            return jsonify(error=str(error)), 503

    @app.post("/api/cloud/click")
    def publish_cloud_click():
        try:
            body = request.get_json(force=True)
            return jsonify(ok=True, **command_server.cloud_bridge.publish_click(body.get("x"), body.get("y"), body.get("z")))
        except (RuntimeError, TypeError, ValueError) as error:
            return jsonify(error=str(error)), 400

    @app.post("/api/cloud/stop")
    def stop_cloud():
        command_server.cloud_bridge.stop()
        return jsonify(ok=True)

    return app


class ParameterWebServer(threading.Thread):
    def __init__(self, workspace_root, launch_callback=None, access_token=None, host="0.0.0.0", port=8765):
        super().__init__(daemon=True)
        self.access_token = access_token or secrets.token_urlsafe(24)
        self.launch_callback = launch_callback
        self.image_bridge = RosImageBridge(workspace_root)
        self.cloud_bridge = RosPointCloudBridge(workspace_root)
        self.ready = threading.Event()
        self.server = make_server(host, port, create_app(workspace_root, self), threaded=True)
        self.port = self.server.server_port

    def set_access_token(self, access_token):
        self.access_token = access_token

    def run(self):
        self.ready.set()
        self.server.serve_forever()

    def stop(self):
        self.image_bridge.stop()
        self.cloud_bridge.stop()
        if self.is_alive():
            self.ready.wait(timeout=2)
            self.server.shutdown()
        self.server.server_close()
        if self.is_alive():
            self.join(timeout=2)