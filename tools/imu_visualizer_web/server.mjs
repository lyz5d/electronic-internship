import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawn } from 'node:child_process';
import { WebSocketServer } from 'ws';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const PUBLIC_DIR = path.join(__dirname, 'public');
const NODE_MODULES_DIR = path.join(__dirname, 'node_modules');
const REPO_ROOT = path.resolve(__dirname, '..', '..');
const PYTHON_EXE = path.join(REPO_ROOT, '.venv', 'Scripts', 'python.exe');
const BRIDGE_PY = path.join(__dirname, 'serial_bridge.py');
const PORT = Number(process.env.PORT || 3080);

const MIME = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'application/javascript; charset=utf-8',
  '.mjs': 'application/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
};

let bridgeProc = null;
let bridgeEnabled = true;
let lastStatus = { _status: 'waiting', msg: '正在启动串口桥接...' };
const clients = new Set();

function broadcast(rawLine) {
  for (const ws of clients) {
    if (ws.readyState === 1) {
      ws.send(rawLine);
    }
  }
}

function startBridge() {
  if (bridgeProc || !bridgeEnabled) return;
  const py = fs.existsSync(PYTHON_EXE) ? PYTHON_EXE : 'python';
  bridgeProc = spawn(py, ['-u', BRIDGE_PY], {
    stdio: ['ignore', 'pipe', 'pipe'],
    windowsHide: true,
  });

  let buf = '';
  bridgeProc.stdout.on('data', (chunk) => {
    buf += chunk.toString('utf8');
    let idx;
    while ((idx = buf.indexOf('\n')) !== -1) {
      const line = buf.slice(0, idx).trim();
      buf = buf.slice(idx + 1);
      if (!line) continue;
      try {
        const parsed = JSON.parse(line);
        if (parsed._status) lastStatus = parsed;
      } catch {
        // ignore non-json
      }
      broadcast(line);
    }
  });

  bridgeProc.stderr.on('data', (chunk) => {
    const msg = chunk.toString('utf8').trim();
    if (msg) {
      console.error('[serial_bridge stderr]', msg);
    }
  });

  bridgeProc.on('exit', () => {
    bridgeProc = null;
    if (bridgeEnabled) {
      setTimeout(startBridge, 1500);
    }
  });
}

function stopBridge() {
  bridgeEnabled = false;
  if (bridgeProc) {
    bridgeProc.kill();
    bridgeProc = null;
  }
  lastStatus = { _status: 'paused', msg: '串口已释放（可用于 mpremote 烧录）' };
  broadcast(JSON.stringify(lastStatus));
}

function resumeBridge() {
  bridgeEnabled = true;
  lastStatus = { _status: 'waiting', msg: '正在重新连接主控板串口...' };
  broadcast(JSON.stringify(lastStatus));
  startBridge();
}

function sendFile(res, filePath) {
  fs.readFile(filePath, (err, data) => {
    if (err) {
      res.writeHead(404, { 'Content-Type': 'text/plain; charset=utf-8' });
      res.end('Not found');
      return;
    }
    const ext = path.extname(filePath).toLowerCase();
    res.writeHead(200, {
      'Content-Type': MIME[ext] || 'application/octet-stream',
      'Cache-Control': 'no-cache',
    });
    res.end(data);
  });
}

const server = http.createServer((req, res) => {
  const urlPath = (req.url || '/').split('?')[0];

  if (urlPath === '/api/serial/stop') {
    stopBridge();
    res.writeHead(200, { 'Content-Type': 'application/json' });
    res.end(JSON.stringify({ ok: true, status: lastStatus }));
    return;
  }
  if (urlPath === '/api/serial/start') {
    resumeBridge();
    res.writeHead(200, { 'Content-Type': 'application/json' });
    res.end(JSON.stringify({ ok: true, status: lastStatus }));
    return;
  }
  if (urlPath === '/api/status') {
    res.writeHead(200, { 'Content-Type': 'application/json' });
    res.end(JSON.stringify({ bridgeEnabled, lastStatus }));
    return;
  }

  // Serve Three.js offline directly from local node_modules
  if (urlPath.startsWith('/vendor/three/')) {
    const rel = urlPath.replace('/vendor/three/', '');
    const full = path.resolve(NODE_MODULES_DIR, 'three', rel);
    if (!full.startsWith(path.join(NODE_MODULES_DIR, 'three'))) {
      res.writeHead(403);
      res.end('Forbidden');
      return;
    }
    sendFile(res, full);
    return;
  }

  const relPublic = urlPath === '/' ? 'index.html' : urlPath.replace(/^\/+/, '');
  const fullPublic = path.resolve(PUBLIC_DIR, relPublic);
  if (!fullPublic.startsWith(PUBLIC_DIR)) {
    res.writeHead(403);
    res.end('Forbidden');
    return;
  }
  sendFile(res, fullPublic);
});

const wss = new WebSocketServer({ server, path: '/ws' });
wss.on('connection', (ws) => {
  clients.add(ws);
  ws.send(JSON.stringify(lastStatus));
  ws.on('close', () => clients.delete(ws));
});

process.on('SIGINT', () => {
  stopBridge();
  process.exit(0);
});
process.on('SIGTERM', () => {
  stopBridge();
  process.exit(0);
});

server.listen(PORT, '127.0.0.1', () => {
  console.log(`[IMU Visualizer] http://localhost:${PORT}`);
  startBridge();
});
