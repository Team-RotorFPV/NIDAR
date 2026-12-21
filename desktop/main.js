const { app, BrowserWindow, dialog, ipcMain, shell } = require('electron');
const { execFile, spawn } = require('child_process');
const fs = require('fs');
const http = require('http');
const net = require('net');
const path = require('path');

const BUNDLED_MODEL = 'qwen3.5:4b';
const BUNDLED_OLLAMA_PORT = 11435;
const EXTERNAL_OLLAMA_PORT = 11434;
const MAX_LOGS = 250;
const profile = process.argv.find(arg => arg.startsWith('--profile='))?.slice('--profile='.length);

const DEFAULT_CONFIG = {
  modelMode: 'bundled', // 'bundled' | 'external' | 'yolo' | 'none'
  externalModel: 'qwen3.6:35b-a3b',
  yoloPath: '',
  lan: true,
  port: 8000,
  loraPort: '',
  configDir: '', // empty = bundled resources/config (or repo config in dev)
  resumeFolder: '',
};

let mainWindow = null;
let backendProc = null;
let ollamaProc = null;
let activeConfig = { ...DEFAULT_CONFIG };
let activeRunFolder = '';
let activeConfigDir = '';
let activeOllamaUrl = '';
let logs = [];
let shuttingDown = false;
let manualStop = false;

const gotLock = app.requestSingleInstanceLock();
if (!gotLock) {
  app.quit();
} else {
  app.on('second-instance', () => {
    if (mainWindow) {
      if (mainWindow.isMinimized()) mainWindow.restore();
      mainWindow.focus();
    }
  });
}

function resourcesRoot() {
  return app.isPackaged ? process.resourcesPath : path.resolve(__dirname, '..');
}

function paths() {
  if (app.isPackaged) {
    const root = process.resourcesPath;
    return {
      backendExe: path.join(root, 'backend', 'RescueSwarmBackend.exe'),
      ollamaExe: path.join(root, 'ollama', 'ollama.exe'),
      ollamaModelsDir: path.join(root, 'ollama-models'),
      configDir: path.join(root, 'config'),
      frozen: true,
    };
  }
  const repo = path.resolve(__dirname, '..');
  const localOllama = path.join(process.env.LOCALAPPDATA || '', 'Programs', 'Ollama', 'ollama.exe');
  return {
    pythonExe: path.join(repo, '.venv', 'Scripts', 'python.exe'),
    repoDir: repo,
    ollamaExe: fs.existsSync(localOllama) ? localOllama : 'ollama',
    ollamaModelsDir: path.join(process.env.USERPROFILE || '', '.ollama', 'models'),
    configDir: path.join(repo, 'config'),
    frozen: false,
  };
}

function configFile() {
  return path.join(app.getPath('userData'), 'desktop-config.json');
}

function loadConfig() {
  try {
    const saved = JSON.parse(fs.readFileSync(configFile(), 'utf8'));
    return { ...DEFAULT_CONFIG, ...saved };
  } catch {
    return { ...DEFAULT_CONFIG };
  }
}

function saveConfig(cfg) {
  fs.mkdirSync(path.dirname(configFile()), { recursive: true });
  fs.writeFileSync(configFile(), JSON.stringify(cfg, null, 2), 'utf8');
}

function pushLog(source, chunk) {
  const lines = String(chunk || '').split(/\r?\n/).filter(Boolean);
  for (const line of lines) {
    const entry = { ts: Date.now(), source, line };
    logs.push(entry);
    if (logs.length > MAX_LOGS) logs = logs.slice(-MAX_LOGS);
    mainWindow?.webContents.send('desktop:log', entry);
  }
}

function sendPhase(text, detail = '') {
  mainWindow?.webContents.send('desktop:phase', { text, detail });
}

function httpGetJson(url, timeoutMs = 1500) {
  return new Promise((resolve, reject) => {
    const req = http.get(url, { timeout: timeoutMs }, (res) => {
      let body = '';
      res.on('data', (d) => { body += d; });
      res.on('end', () => {
        if (res.statusCode < 200 || res.statusCode >= 300) {
          reject(new Error(`HTTP ${res.statusCode}`));
          return;
        }
        try {
          resolve(JSON.parse(body));
        } catch (err) {
          reject(err);
        }
      });
    });
    req.on('timeout', () => req.destroy(new Error('timeout')));
    req.on('error', reject);
  });
}

function isPortOpen(port, host = '127.0.0.1', timeoutMs = 350) {
  return new Promise((resolve) => {
    const socket = net.connect({ port, host });
    const done = (open) => {
      socket.removeAllListeners();
      socket.destroy();
      resolve(open);
    };
    socket.setTimeout(timeoutMs);
    socket.once('connect', () => done(true));
    socket.once('timeout', () => done(false));
    socket.once('error', () => done(false));
  });
}

function killTree(proc) {
  return new Promise((resolve) => {
    if (!proc || proc.exitCode !== null || !proc.pid) {
      resolve();
      return;
    }
    if (process.platform === 'win32') {
      execFile('taskkill', ['/pid', String(proc.pid), '/T', '/F'], () => resolve());
    } else {
      proc.kill('SIGTERM');
      resolve();
    }
  });
}

async function stopAllProcesses() {
  manualStop = true;
  const b = backendProc;
  const o = ollamaProc;
  backendProc = null;
  ollamaProc = null;
  await Promise.all([killTree(b), killTree(o)]);
}

function timestampName() {
  const d = new Date();
  const p = (n) => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())}_${p(d.getHours())}-${p(d.getMinutes())}-${p(d.getSeconds())}`;
}

function listComPorts() {
  if (process.platform !== 'win32') return Promise.resolve([]);
  const ps = [
    '$labels = @{}',
    'Get-CimInstance Win32_SerialPort -ErrorAction SilentlyContinue | ForEach-Object { $labels[$_.DeviceID] = "$($_.Description) ($($_.DeviceID))" }',
    '$ports = [System.IO.Ports.SerialPort]::GetPortNames() | Sort-Object -Unique',
    '$out = @($ports | ForEach-Object { @{ port = $_; label = $(if ($labels.ContainsKey($_)) { $labels[$_] } else { $_ }) } })',
    'ConvertTo-Json -InputObject $out -Compress',
  ].join('; ');
  return new Promise((resolve) => {
    execFile('powershell.exe', ['-NoProfile', '-Command', ps], { timeout: 6000 }, (err, stdout) => {
      if (err || !stdout.trim()) {
        resolve([]);
        return;
      }
      try {
        const parsed = JSON.parse(stdout);
        resolve(Array.isArray(parsed) ? parsed : [parsed]);
      } catch {
        resolve([]);
      }
    });
  });
}

async function checkOllama(port) {
  try {
    const data = await httpGetJson(`http://127.0.0.1:${port}/api/tags`, 1500);
    return { ok: true, models: (data.models || []).map((m) => m.name) };
  } catch {
    return { ok: false, models: [] };
  }
}

async function waitForOllama(port, timeoutMs, proc) {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    if (proc && proc.exitCode !== null) {
      throw new Error(`Ollama exited early (code ${proc.exitCode})`);
    }
    const status = await checkOllama(port);
    if (status.ok) return status.models;
    await new Promise((r) => setTimeout(r, 350));
  }
  throw new Error(`Ollama did not start on port ${port} within ${Math.round(timeoutMs / 1000)}s`);
}

async function waitForBackend(port, timeoutMs, proc) {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    if (proc && proc.exitCode !== null) {
      throw new Error(`GCS backend exited early (code ${proc.exitCode}). Check the engine log below.`);
    }
    try {
      await httpGetJson(`http://127.0.0.1:${port}/api/state`, 1000);
      return;
    } catch {
      await new Promise((r) => setTimeout(r, 250));
    }
  }
  throw new Error(`GCS backend did not respond on http://127.0.0.1:${port} within ${Math.round(timeoutMs / 1000)}s`);
}

function findSystemOllama() {
  const local = path.join(process.env.LOCALAPPDATA || '', 'Programs', 'Ollama', 'ollama.exe');
  return fs.existsSync(local) ? local : 'ollama';
}

function validateConfig(raw) {
  const port = Number(raw?.port ?? 8000);
  if (!Number.isInteger(port) || port < 1024 || port > 65535) {
    throw new Error('Port must be a number between 1024 and 65535.');
  }
  const modelMode = ['bundled', 'external', 'yolo', 'none'].includes(raw?.modelMode) ? raw.modelMode : 'bundled';
  const externalModel = String(raw?.externalModel || '').trim();
  const yoloPath = String(raw?.yoloPath || '').trim();
  const loraPort = String(raw?.loraPort || '').trim();
  const configDir = String(raw?.configDir || '').trim();
  const resumeFolder = String(raw?.resumeFolder || '').trim();
  if (modelMode === 'external' && !externalModel) {
    throw new Error('Enter an external Ollama model name (for example qwen3.6:35b-a3b).');
  }
  if (modelMode === 'yolo' && (!yoloPath || !fs.existsSync(yoloPath))) {
    throw new Error('Selected YOLO .pt file does not exist.');
  }
  if (configDir && !fs.existsSync(path.join(configDir, 'mission.yaml'))) {
    throw new Error('Selected config folder must contain mission.yaml and drone_*.yaml.');
  }
  if (resumeFolder && !fs.existsSync(resumeFolder)) {
    throw new Error('Selected resume mission folder does not exist.');
  }
  return {
    modelMode,
    externalModel: externalModel || 'qwen3.6:35b-a3b',
    yoloPath,
    lan: Boolean(raw?.lan),
    port,
    loraPort,
    configDir,
    resumeFolder,
  };
}

function spawnBackend(cmd, fullArgs, cwd, env) {
  const proc = spawn(cmd, fullArgs, { cwd, env, windowsHide: true });
  backendProc = proc;
  proc.stdout.on('data', (d) => pushLog('gcs', d));
  proc.stderr.on('data', (d) => pushLog('gcs', d));
  proc.on('exit', (code) => {
    if (backendProc === proc) backendProc = null;
    if (manualStop || shuttingDown || code === 0 || code === 2) return;
    const stateFile = path.join(activeRunFolder, 'state.json');
    if (!fs.existsSync(stateFile)) {
      pushLog('error', `GCS backend exited with code ${code}`);
      return;
    }
    // Auto-restart with the same mission folder so flight state resumes.
    pushLog('error', `GCS backend stopped with code ${code}; restarting in 1 s...`);
    setTimeout(() => {
      if (!manualStop && !shuttingDown && backendProc === null) {
        spawnBackend(cmd, fullArgs, cwd, env);
      }
    }, 1000);
  });
  return proc;
}

async function launchEngine(rawConfig) {
  if (backendProc) throw new Error('The GCS is already running.');
  const cfg = validateConfig(rawConfig);
  if (!profile) saveConfig(cfg);
  activeConfig = cfg;
  logs = [];
  await stopAllProcesses();
  manualStop = false;

  if (await isPortOpen(cfg.port)) {
    throw new Error(`Port ${cfg.port} is already in use. Stop the other GCS instance or pick another port.`);
  }

  try {
    const p = paths();
    let modelArg = null;
    activeOllamaUrl = '';
    activeConfigDir = cfg.configDir || p.configDir;

    if (cfg.modelMode === 'bundled') {
      const port = BUNDLED_OLLAMA_PORT;
      activeOllamaUrl = `http://127.0.0.1:${port}`;
      sendPhase('Starting offline Qwen 3.5 4B runner...', activeOllamaUrl);
      const existing = await checkOllama(port);
      if (!existing.ok) {
        if (!fs.existsSync(p.ollamaExe) && p.frozen) {
          throw new Error(`Bundled Ollama executable not found at ${p.ollamaExe}`);
        }
        if (!fs.existsSync(p.ollamaModelsDir)) {
          throw new Error(`Bundled model folder not found at ${p.ollamaModelsDir}`);
        }
        ollamaProc = spawn(p.ollamaExe, ['serve'], {
          env: {
            ...process.env,
            OLLAMA_HOST: `127.0.0.1:${port}`,
            OLLAMA_MODELS: p.ollamaModelsDir,
            OLLAMA_KEEP_ALIVE: '-1',
          },
          windowsHide: true,
        });
        ollamaProc.stdout.on('data', (d) => pushLog('ollama', d));
        ollamaProc.stderr.on('data', (d) => pushLog('ollama', d));
        ollamaProc.on('exit', (code) => {
          if (code !== null && code !== 0 && !manualStop && !shuttingDown) {
            pushLog('error', `Bundled Ollama exited with code ${code}`);
          }
        });
        const models = await waitForOllama(port, 30000, ollamaProc);
        if (!models.includes(BUNDLED_MODEL)) {
          throw new Error(`Bundled Ollama started, but ${BUNDLED_MODEL} was not found in ${p.ollamaModelsDir}.`);
        }
      } else if (!existing.models.includes(BUNDLED_MODEL)) {
        throw new Error(`Port ${port} is already running Ollama without ${BUNDLED_MODEL}.`);
      }
      modelArg = BUNDLED_MODEL;
    } else if (cfg.modelMode === 'external') {
      const port = EXTERNAL_OLLAMA_PORT;
      activeOllamaUrl = `http://127.0.0.1:${port}`;
      sendPhase(`Connecting to external Ollama (${cfg.externalModel})...`, activeOllamaUrl);
      let check = await checkOllama(port);
      if (!check.ok) {
        const sysOllama = findSystemOllama();
        ollamaProc = spawn(sysOllama, ['serve'], {
          env: { ...process.env, OLLAMA_KEEP_ALIVE: '-1' },
          windowsHide: true,
        });
        ollamaProc.stdout.on('data', (d) => pushLog('ollama', d));
        ollamaProc.stderr.on('data', (d) => pushLog('ollama', d));
        ollamaProc.on('error', (err) => pushLog('error', `Could not start system Ollama: ${err.message}`));
        const models = await waitForOllama(port, 25000, ollamaProc);
        check = { ok: true, models };
      }
      if (!check.models.includes(cfg.externalModel)) {
        throw new Error(`Model "${cfg.externalModel}" is not pulled in Ollama. Found: ${check.models.join(', ') || 'none'}.`);
      }
      modelArg = cfg.externalModel;
    } else if (cfg.modelMode === 'yolo') {
      modelArg = cfg.yoloPath;
    }

    const logsRoot = path.join(app.getPath('userData'), 'logs');
    const tileDir = path.join(app.getPath('userData'), 'map_cache');
    fs.mkdirSync(logsRoot, { recursive: true });
    fs.mkdirSync(tileDir, { recursive: true });
    activeRunFolder = cfg.resumeFolder || path.join(logsRoot, timestampName());
    fs.mkdirSync(activeRunFolder, { recursive: true });

    const args = [
      '--port', String(cfg.port),
      '--folder', activeRunFolder,
      '--config', activeConfigDir,
    ];
    if (cfg.lan) args.push('--lan');
    if (cfg.loraPort) args.push('--lora', cfg.loraPort);
    if (modelArg) args.push('--model', modelArg);

    const cmd = p.frozen ? p.backendExe : p.pythonExe;
    const fullArgs = p.frozen ? args : ['-m', 'gcs.main', ...args];
    if (p.frozen && !fs.existsSync(p.backendExe)) {
      throw new Error(`Bundled GCS backend not found at ${p.backendExe}`);
    }

    sendPhase('Starting RescueSwarm GCS backend...', `http://127.0.0.1:${cfg.port}`);
    const proc = spawnBackend(
      cmd,
      fullArgs,
      p.frozen ? path.dirname(p.backendExe) : p.repoDir,
      {
        ...process.env,
        PYTHONUNBUFFERED: '1',
        NIDAR_TILE_DIR: tileDir,
        ...(activeOllamaUrl ? { OLLAMA_URL: activeOllamaUrl } : {}),
      },
    );

    await waitForBackend(cfg.port, 30000, proc);
    sendPhase('Opening Mission Control...', '');
    await mainWindow.loadURL(`http://127.0.0.1:${cfg.port}/`);
    return { ok: true, port: cfg.port, runFolder: activeRunFolder };
  } catch (err) {
    await stopAllProcesses();
    throw err;
  }
}

function createWindow() {
  const iconPath = path.join(__dirname, 'icons', 'icon.png');
  mainWindow = new BrowserWindow({
    width: 1440,
    height: 860,
    minWidth: 1120,
    minHeight: 700,
    backgroundColor: '#07090d',
    title: 'RescueSwarm GCS',
    autoHideMenuBar: true,
    icon: fs.existsSync(iconPath) ? iconPath : undefined,
    webPreferences: {
      preload: path.join(__dirname, 'preload.js'),
      contextIsolation: true,
      nodeIntegration: false,
      sandbox: true,
    },
  });

  mainWindow.webContents.setWindowOpenHandler(({ url }) => {
    const allowedPrefix = `http://127.0.0.1:${activeConfig.port}/api/pictures/`;
    if (url.startsWith(allowedPrefix)) {
      return {
        action: 'allow',
        overrideBrowserWindowOptions: {
          width: 960,
          height: 640,
          backgroundColor: '#07090d',
          autoHideMenuBar: true,
          webPreferences: { contextIsolation: true, nodeIntegration: false, sandbox: true },
        },
      };
    }
    return { action: 'deny' };
  });

  mainWindow.loadFile(path.join(__dirname, 'launcher.html'));
  mainWindow.on('closed', () => { mainWindow = null; });
}

ipcMain.handle('desktop:get-config', () => {
  const p = paths();
  return {
    config: activeConfig,
    defaultConfigDir: p.configDir,
    hasBundledModel: fs.existsSync(p.ollamaModelsDir) && fs.existsSync(path.join(p.ollamaModelsDir, 'manifests', 'registry.ollama.ai', 'library', 'qwen3.5', '4b')),
    isPackaged: app.isPackaged,
    resourcesRoot: resourcesRoot(),
  };
});

ipcMain.handle('desktop:get-status', () => ({
  config: activeConfig,
  configDir: activeConfigDir,
  backendRunning: Boolean(backendProc && backendProc.exitCode === null),
  ollamaRunning: Boolean(ollamaProc && ollamaProc.exitCode === null),
  ollamaUrl: activeOllamaUrl,
  runFolder: activeRunFolder,
}));

ipcMain.handle('desktop:get-logs', () => logs);
ipcMain.handle('desktop:list-com-ports', () => listComPorts());
ipcMain.handle('desktop:check-external-ollama', () => checkOllama(EXTERNAL_OLLAMA_PORT));

ipcMain.handle('desktop:pick-yolo-file', async () => {
  const res = await dialog.showOpenDialog(mainWindow, {
    title: 'Select YOLO model (.pt)',
    filters: [{ name: 'PyTorch YOLO Model', extensions: ['pt'] }],
    properties: ['openFile'],
  });
  return res.canceled ? '' : res.filePaths[0] || '';
});

ipcMain.handle('desktop:pick-config-dir', async () => {
  const res = await dialog.showOpenDialog(mainWindow, {
    title: 'Select config folder containing mission.yaml and drone_*.yaml',
    properties: ['openDirectory'],
  });
  return res.canceled ? '' : res.filePaths[0] || '';
});

ipcMain.handle('desktop:pick-resume-folder', async () => {
  const res = await dialog.showOpenDialog(mainWindow, {
    title: 'Select previous mission folder to resume',
    defaultPath: path.join(app.getPath('userData'), 'logs'),
    properties: ['openDirectory'],
  });
  return res.canceled ? '' : res.filePaths[0] || '';
});

ipcMain.handle('desktop:launch', async (_event, cfg) => {
  try {
    return await launchEngine(cfg);
  } catch (err) {
    pushLog('error', err.message);
    return { ok: false, error: err.message };
  }
});

ipcMain.handle('desktop:reconfigure', async () => {
  if (backendProc || activeRunFolder) {
    const state = await httpGetJson('http://127.0.0.1:' + activeConfig.port + '/api/state').catch(() => null);
    if (!state || !['Setup', 'Planned', 'Uploaded', 'Ready', 'Done'].includes(state.stage)
        || Object.values(state.drones).some(d => d.armed === true)) {
      return { ok: false, error: 'Restart blocked until the GCS confirms the mission is inactive and no drone is armed.' };
    }
  }
  await stopAllProcesses();
  if (mainWindow) {
    await mainWindow.loadFile(path.join(__dirname, 'launcher.html'));
  }
  return { ok: true };
});

ipcMain.handle('desktop:open-logs-folder', async () => {
  const target = activeRunFolder || path.join(app.getPath('userData'), 'logs');
  fs.mkdirSync(target, { recursive: true });
  await shell.openPath(target);
});

app.whenReady().then(() => {
  if (!gotLock) return;
  activeConfig = loadConfig();
  if (profile) {
    const options = JSON.parse(fs.readFileSync(profile, 'utf8'));
    if (options.configDir) options.configDir = path.resolve(path.dirname(profile), options.configDir);
    activeConfig = { ...activeConfig, ...options };
  }
  createWindow();
});

app.on('before-quit', async (e) => {
  if (shuttingDown) return;
  shuttingDown = true;
  if (backendProc || ollamaProc) {
    e.preventDefault();
    await stopAllProcesses();
    app.quit();
  }
});

app.on('window-all-closed', () => {
  if (process.platform !== 'darwin') app.quit();
});
