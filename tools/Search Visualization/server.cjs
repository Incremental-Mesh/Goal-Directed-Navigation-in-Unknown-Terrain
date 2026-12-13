const fs = require('node:fs');
const path = require('node:path');
const http = require('node:http');
const { execFile } = require('node:child_process');
const { promisify } = require('node:util');
const exec = promisify(execFile);
const root = path.resolve(__dirname, '../..');
const read = file => fs.readFileSync(path.join(root, file), 'utf8');
const maps = fs.readdirSync(path.join(root, 'maps')).filter(f => f.endsWith('.map')).map(f => f.slice(0,-4));
const queries = {};
for (const line of read('data/long_queries.txt').split(/\r?\n/)) {
  if (!line.trim() || line.startsWith('#')) continue;
  const [map, id, ...pose] = line.trim().split(/\s+/);
  (queries[map] ??= []).push({id, pose:pose.map(Number)});
}
const primitives = {};
for (const block of read('data/base_control_set.txt').split('===== prim description: =====').slice(1)) {
  const values = key => block.split(key)[1].split('\n')[0].trim().split(/\s+/).map(Number);
  const samples = block.split('trajectory is:')[1].split('---')[0].trim().split(/\r?\n/);
  primitives[values('prim ID is:')[0]] = {
    end:values('goal state (i, j, heading num):'),
    points:samples.map(line => line.trim().split(/\s+/).map(Number))
  };
}
const rowsFor = map => read('maps/' + map + '.map').trimEnd().split(/\r?\n/).slice(4);
const assets = {'/':['index.html','text/html'], '/app.js':['app.js','text/javascript'], '/gif.js':['gif.js','text/javascript'], '/style.css':['style.css','text/css']};
let busy = false;
const server = http.createServer(async (req,res) => {
  const json = (v,code=200) => { res.writeHead(code,{'Content-Type':'application/json'}); res.end(JSON.stringify(v)); };
  try {
    const host = '127.0.0.1:' + server.address().port;
    if (req.headers.host !== host || (req.headers.origin && req.headers.origin !== 'http://'+host)) return json({error:'Local requests only'},403);
    const url = new URL(req.url,'http://'+host);
    if (req.method === 'GET' && Object.hasOwn(assets,url.pathname)) {
      const [file,type] = assets[url.pathname];
      res.writeHead(200,{'Content-Type':type+'; charset=utf-8'});
      return res.end(fs.readFileSync(path.join(__dirname,file)));
    }
    if (url.pathname === '/catalog') return json({maps,queries,primitives});
    const map = url.searchParams.get('map');
    if (!maps.includes(map)) return json({error:'Unknown map'},404);
    if (url.pathname === '/map') return json(rowsFor(map));
    if (url.pathname !== '/run' || req.method !== 'POST') return json({error:'Unknown request'},404);
    if (busy) return json({error:'A search is already running'},409);
    const rows = rowsFor(map);
    const pose = key => {
      const val = url.searchParams.get(key) || '';
      if (!/^\d+ \d+ \d+$/.test(val)) throw Error('Enter row, column and heading for '+key);
      const [r,c,h] = val.split(' ').map(Number);
      if (!rows[r]?.[c] || !'.GS'.includes(rows[r][c]) || h>15) throw Error('Choose a free '+key+' cell and a heading from 0 to 15');
      return val;
    };
    const number = key => {
      const s = url.searchParams.get(key);
      if (!s?.trim() || !Number.isFinite(Number(s))) throw Error('Invalid '+key);
      return Number(s);
    };
    const radius = number('radius'), variant = number('variant');
    if (radius<0 || !Number.isInteger(variant) || variant<0 || variant>5) throw Error('Invalid search settings');
    const args = ['maps/'+map+'.map',pose('start'),pose('goal'),String(radius),String(variant)];
    if (url.searchParams.has('hidden-obstacles')) {
      args.push(url.searchParams.get('hidden-obstacles'), url.searchParams.get('seed') ?? '42');
    } else if (url.searchParams.has('seed')) {
      throw Error('A seed requires a hidden obstacle percentage');
    }
    busy = true;
    try {
      const exe = path.join(__dirname,'build',process.platform==='win32'?'runner.exe':'runner');
      const {stdout} = await exec(exe,args,{cwd:root,windowsHide:true,maxBuffer:64*1024*1024});
      const stats = {}, plans = [];
      let hiddenObstacles;
      for (const line of stdout.split(/\r?\n/)) {
        const pos = line.indexOf(':');
        if (pos<0) continue;
        const key=line.slice(0,pos), value=line.slice(pos+1).trim();
        if (key==='Plan') {
          const [move,steps,checks,seconds,...path]=value.split(/\s+/).map(Number);
          plans.push({move,steps,checks,seconds,path});
        } else if (key==='Hidden obstacles') {
          hiddenObstacles=value?value.split(' ').map(Number):[];
        } else stats[key]=value;
      }
      const ids=stats['Executed primitive IDs'];
      if (ids===undefined) throw Error('Incomplete planner report');
      json({stats,plans,moves:ids?ids.split(/\s+/).map(Number):[],hiddenObstacles});
    } finally {busy=false;}
  } catch(e) {json({error:e.stderr?.trim() || e.message},400);}
});
server.listen(Number(process.env.VIS_PORT || 0),'127.0.0.1',() => {
  const url='http://127.0.0.1:'+server.address().port;
  console.log('Search visualizer is running at '+url);
  if (process.argv.includes('--open') && process.platform==='win32') execFile('rundll32.exe',['url.dll,FileProtocolHandler',url]);
});

